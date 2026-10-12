"""Composition and lifecycle for the process's single CAN owner session."""

from __future__ import annotations

from collections import deque
from dataclasses import asdict
from datetime import datetime, timezone
import math
import threading
import uuid
from typing import Any

from gimbalctl.can.rx_dispatcher import CanRxDispatcher
from gimbalctl.encoder.feedback import EncoderFeedback
from gimbalctl.encoder.feedback_models import PollAttempt, PollTicket
from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.clock import MonotonicClock, SYSTEM_MONOTONIC_CLOCK
from gimbalctl.can.errors import CanTimeout, GimbalCanError
from gimbalctl.can.frames import EncoderReading
from gimbalctl.can.tx_scheduler import CanTxScheduler, PositionSetpoint, PositionWriteReceipt

DEFAULT_ENCODER_POLL_INTERVAL_SECONDS = 0.02
AUTO_RETURN_RECONCILIATION_MAX_TOTAL_SECONDS = 2.0
AUTO_RETURN_RECONCILIATION_ACK_TIMEOUT_SECONDS = 0.5
AUTO_RETURN_RECONCILIATION_MAX_ATTEMPTS = 2
MOTION_TICK_POLL_BUDGET_FRACTION = 0.10
MOTION_TICK_REMAINING_BUDGET_FRACTION = 0.5
MIN_MOTION_POLL_WRITE_BUDGET_SECONDS = 0.0001


def encoder_poll_write_budget_seconds(
    *,
    motion_period_seconds: float,
    seconds_until_next_tick: float,
    due_axis_count: int,
) -> float:
    """Return a per-axis poll budget that leaves time for the next F5 tick."""

    if not math.isfinite(motion_period_seconds) or motion_period_seconds <= 0:
        raise ValueError("motion period must be positive and finite")
    if not math.isfinite(seconds_until_next_tick):
        raise ValueError("time until next tick must be finite")
    if isinstance(due_axis_count, bool) or not isinstance(due_axis_count, int) or due_axis_count < 1:
        raise ValueError("due axis count must be a positive integer")
    remaining = max(0.0, seconds_until_next_tick)
    total_budget = min(
        motion_period_seconds * MOTION_TICK_POLL_BUDGET_FRACTION,
        remaining * MOTION_TICK_REMAINING_BUDGET_FRACTION,
    )
    per_axis_budget = total_budget / due_axis_count
    return (
        per_axis_budget
        if per_axis_budget >= MIN_MOTION_POLL_WRITE_BUDGET_SECONDS
        else 0.0
    )


class CanOwnerRuntime:
    """Attach RX feedback and bounded TX scheduling to one existing bus."""

    def __init__(
        self,
        bus: SlcanBus,
        *,
        axis_to_node: dict[int, int] | None = None,
        receive_timeout: float = 0.005,
        sample_ring_capacity: int = 4096,
        clock: MonotonicClock = SYSTEM_MONOTONIC_CLOCK,
    ) -> None:
        self.bus = bus
        self.instance_id = uuid.uuid4().hex
        self._clock = clock
        self.dispatcher = CanRxDispatcher(bus, receive_timeout=receive_timeout, clock=clock)
        self.encoder_feedback = EncoderFeedback(
            bus,
            axis_to_node=axis_to_node,
            dispatcher=self.dispatcher,
            ring_capacity=sample_ring_capacity,
            receive_timeout=receive_timeout,
            monotonic=clock.monotonic,
        )
        self.tx = CanTxScheduler(bus, self.encoder_feedback, clock=clock)
        self.encoder_feedback.set_auto_return_frame_sender(self.tx.send_auto_return_config)
        self._started = False
        self._closed = False
        self._poll_lock = threading.Lock()
        self._auto_return_reconciliation_lock = threading.Lock()
        self._auto_return_state_lock = threading.Lock()
        self._auto_return_reconciliation_incomplete = True
        self._motion_tick_lock = threading.Lock()
        self._last_poll_requested_at = {
            node_id: float("-inf") for node_id in self.encoder_feedback.node_to_axis
        }
        self._motion_tick_sequence = 0
        self._motion_tick_samples = {
            node_id: deque(maxlen=sample_ring_capacity)
            for node_id in self.encoder_feedback.node_to_axis
        }
        self._motion_tick_dropped = {node_id: 0 for node_id in self.encoder_feedback.node_to_axis}
        self._motion_tick_last_encoder_sequence: dict[int, int | None] = {
            node_id: None for node_id in self.encoder_feedback.node_to_axis
        }

    @property
    def running(self) -> bool:
        return self._started and self.dispatcher.running and self.encoder_feedback.running

    def start(self) -> None:
        if self._closed:
            raise GimbalCanError("CAN owner runtime has already been closed")
        if self._started:
            return
        self.dispatcher.start()
        try:
            self.encoder_feedback.start()
        except Exception:
            self.dispatcher.close()
            raise
        self._started = True

    def close(self, *, auto_return_disable_required: bool = True) -> None:
        """Stop telemetry before RX and preserve RX ownership on cleanup failure."""

        if self._closed:
            return
        if self._started:
            # EncoderFeedback disables any acknowledged or uncertain auto-return
            # before releasing its subscription. A failure leaves RX available
            # for a retry and must prevent the bus from closing underneath it.
            self.encoder_feedback.close(
                auto_return_disable_required=auto_return_disable_required
            )
            self.dispatcher.close()
        self._started = False
        self._closed = True

    def reconcile_auto_return_disabled(self, *, force: bool = False) -> None:
        """Confirm disabled auto-return across axes before allowing any polling.

        One ACK timeout receives one retry. Disable transactions quarantine
        their unsequenced ``(node, 0x01)`` key for at least their timeout; the
        feedback layer waits out that quarantine before retrying, so a delayed
        ACK cannot complete the retry. Both axes share a two-second total
        operation budget; dispatcher timeouts bound quarantine, write, and ACK
        waits, with small scheduler or driver overhead possible.
        """

        if not self.running:
            raise GimbalCanError("CAN owner runtime is not running")
        with self._auto_return_reconciliation_lock:
            states = self.encoder_feedback.auto_return_states()
            nodes_to_reconcile = [
                node_id
                for node_id, axis in self.encoder_feedback.node_to_axis.items()
                if force or states[axis] in {"unknown", "uncertain"}
            ]
            if not nodes_to_reconcile:
                # Normal bus sessions often reconcile repeatedly. Do not
                # interrupt polling when both ACKed states are already known.
                with self._auto_return_state_lock:
                    self._auto_return_reconciliation_incomplete = False
                return
            with self._auto_return_state_lock:
                self._auto_return_reconciliation_incomplete = True
            deadline = self._clock.monotonic() + AUTO_RETURN_RECONCILIATION_MAX_TOTAL_SECONDS
            try:
                for node_id in nodes_to_reconcile:
                    self._reconcile_axis_auto_return_disabled(node_id, deadline=deadline)
            except Exception:
                # Preserve the barrier after any partial ACK or expired retry
                # window. A later explicit reconciliation can recover it.
                raise
            with self._auto_return_state_lock:
                self._auto_return_reconciliation_incomplete = False

    def _reconcile_axis_auto_return_disabled(self, node_id: int, *, deadline: float) -> None:
        for attempt_number in range(1, AUTO_RETURN_RECONCILIATION_MAX_ATTEMPTS + 1):
            remaining = deadline - self._clock.monotonic()
            if remaining <= 0:
                raise CanTimeout(
                    "encoder auto-return disable reconciliation exceeded its total time budget"
                )
            # request_many may spend up to `timeout` on quarantine, bus write,
            # and ACK wait. Divide the remaining absolute budget across all
            # three bounded phases so even the dispatcher's 250ms quarantine
            # floor is capped by this operation's timeout.
            timeout = min(AUTO_RETURN_RECONCILIATION_ACK_TIMEOUT_SECONDS, remaining / 3)
            try:
                self.encoder_feedback.configure_auto_return(
                    node_id,
                    period_ms=0,
                    timeout=timeout,
                )
                return
            except CanTimeout:
                if (
                    attempt_number >= AUTO_RETURN_RECONCILIATION_MAX_ATTEMPTS
                    or self._clock.monotonic() >= deadline
                ):
                    raise

    def request_encoder_poll_if_due(
        self,
        node_id: int,
        *,
        now_monotonic: float | None = None,
        interval_seconds: float = DEFAULT_ENCODER_POLL_INTERVAL_SECONDS,
        write_timeout: float = 0.02,
        deadline_monotonic: float | None = None,
    ) -> PollTicket | None:
        """Rate-limit per-axis polls and never wait for the returned sample."""

        attempt = self.request_encoder_poll_attempt(
            node_id,
            now_monotonic=now_monotonic,
            interval_seconds=interval_seconds,
            write_timeout=write_timeout,
            deadline_monotonic=deadline_monotonic,
        )
        if attempt.error is not None:
            if attempt.reason == "tx_deadline":
                return None
            raise attempt.error
        return attempt.ticket

    def request_encoder_poll_attempt(
        self,
        node_id: int,
        *,
        now_monotonic: float | None = None,
        interval_seconds: float = DEFAULT_ENCODER_POLL_INTERVAL_SECONDS,
        write_timeout: float = 0.02,
        deadline_monotonic: float | None = None,
    ) -> PollAttempt:
        """Return a ticket or a reason the current local polling attempt skipped."""

        if not math.isfinite(interval_seconds) or interval_seconds <= 0:
            raise ValueError("encoder poll interval must be positive and finite")
        if not math.isfinite(write_timeout) or write_timeout <= 0:
            raise ValueError("encoder poll write timeout must be positive and finite")
        with self._auto_return_state_lock:
            reconciliation_incomplete = self._auto_return_reconciliation_incomplete
        if reconciliation_incomplete:
            return PollAttempt(
                int(self._clock.monotonic() * 1_000_000_000),
                reason="auto_return_reconciliation_incomplete",
                detail="both-axis disable reconciliation has not completed",
            )
        if deadline_monotonic is None:
            deadline_monotonic = self._clock.monotonic() + write_timeout
        elif not math.isfinite(deadline_monotonic):
            raise ValueError("encoder poll deadline must be finite")
        remaining = deadline_monotonic - self._clock.monotonic()
        if remaining <= 0 or not self._poll_lock.acquire(timeout=remaining):
            return PollAttempt(
                int(self._clock.monotonic() * 1_000_000_000),
                reason="owner_poll_deadline",
            )
        try:
            actual_now = self._clock.monotonic()
            if actual_now >= deadline_monotonic:
                return PollAttempt(
                    int(actual_now * 1_000_000_000),
                    reason="owner_poll_deadline",
                )
            now = actual_now if now_monotonic is None else now_monotonic
            last_requested = self._last_poll_requested_at.get(node_id)
            if last_requested is None:
                raise ValueError(f"CAN node 0x{node_id:03x} has no configured encoder axis")
            if now - last_requested < interval_seconds:
                return PollAttempt(
                    int(actual_now * 1_000_000_000),
                    reason="rate_limit_not_due",
                    detail=f"elapsed_seconds={max(0.0, now - last_requested):.9f}",
                )
            self._last_poll_requested_at[node_id] = now
        finally:
            self._poll_lock.release()
        return self.tx.request_encoder_poll_attempt(
            node_id,
            write_timeout=write_timeout,
            deadline_monotonic=deadline_monotonic,
        )

    def send_latest_position(
        self,
        *,
        node_id: int,
        target_counts: int,
        speed_rpm: int,
        acceleration: int,
        write_timeout: float,
    ) -> PositionWriteReceipt:
        return self.tx.send_latest_position(
            PositionSetpoint(
                node_id=node_id,
                target_counts=target_counts,
                speed_rpm=speed_rpm,
                acceleration=acceleration,
                write_timeout_seconds=write_timeout,
            )
        )

    def latest_encoder_snapshot(
        self,
        node_id: int,
        *,
        now_monotonic: float | None = None,
    ) -> dict[str, Any] | None:
        sample = self.encoder_feedback.latest(node_id)
        return None if sample is None else self._sample_snapshot(sample, now_monotonic=now_monotonic)

    def read_latest_encoder_snapshot(
        self,
        node_id: int,
        *,
        request_next: bool,
        interval_seconds: float = DEFAULT_ENCODER_POLL_INTERVAL_SECONDS,
        write_timeout: float = 0.02,
    ) -> dict[str, Any] | None:
        """Read the prior sample, then optionally queue one bounded next poll."""

        snapshot = self.latest_encoder_snapshot(node_id)
        if request_next:
            self.request_encoder_poll_if_due(
                node_id,
                interval_seconds=interval_seconds,
                write_timeout=write_timeout,
            )
        return snapshot

    def record_motion_tick_snapshot(
        self,
        node_ids: set[int] | tuple[int, ...] | list[int],
        *,
        observed_at_monotonic: float | None = None,
    ) -> dict[str, dict[str, Any]]:
        """Record the prior RX snapshot for a motion tick; this is telemetry only."""

        now = self._clock.monotonic() if observed_at_monotonic is None else observed_at_monotonic
        if not math.isfinite(now):
            raise ValueError("motion tick time must be finite monotonic time")
        node_ids = sorted(set(node_ids))
        for node_id in node_ids:
            if node_id not in self._motion_tick_samples:
                raise ValueError(f"CAN node 0x{node_id:03x} has no configured encoder axis")

        with self._motion_tick_lock:
            self._motion_tick_sequence += 1
            tick_sequence = self._motion_tick_sequence
            captured: dict[str, dict[str, Any]] = {}
            for node_id in node_ids:
                encoder_sample = self.encoder_feedback.latest(node_id)
                sample_time = (
                    None if encoder_sample is None else encoder_sample.received_at_monotonic
                )
                tick_observed_at = now if sample_time is None else max(now, sample_time)
                sample = (
                    None
                    if encoder_sample is None
                    else self._sample_snapshot(encoder_sample, now_monotonic=tick_observed_at)
                )
                encoder_sequence = None if sample is None else sample["sequence"]
                payload = {
                    "tick_sequence": tick_sequence,
                    "tick_monotonic_seconds": now,
                    "encoder_snapshot_observed_at_monotonic_seconds": tick_observed_at,
                    "encoder_sample_sequence": encoder_sequence,
                    "encoder_raw_counts_0x35": (
                        None if sample is None else sample["raw_counts_0x35"]
                    ),
                    "encoder_sample_received_at_monotonic_seconds": (
                        None if sample is None else sample["received_at_monotonic_seconds"]
                    ),
                    "encoder_sample_age_seconds": (
                        None if sample is None else sample["age_seconds"]
                    ),
                    "encoder_sample_new_since_previous_tick": (
                        encoder_sequence is not None
                        and encoder_sequence != self._motion_tick_last_encoder_sequence[node_id]
                    ),
                    "planner_feedback": False,
                }
                ring = self._motion_tick_samples[node_id]
                if len(ring) == ring.maxlen:
                    self._motion_tick_dropped[node_id] += 1
                ring.append(payload)
                if encoder_sequence is not None:
                    self._motion_tick_last_encoder_sequence[node_id] = encoder_sequence
                captured[str(node_id)] = dict(payload)
            return captured

    def motion_tick_snapshot(self, node_id: int) -> dict[str, Any] | None:
        if node_id not in self._motion_tick_samples:
            raise ValueError(f"CAN node 0x{node_id:03x} has no configured encoder axis")
        with self._motion_tick_lock:
            if not self._motion_tick_samples[node_id]:
                return None
            return dict(self._motion_tick_samples[node_id][-1])

    def motion_tick_history(
        self,
        node_id: int,
        *,
        after_sequence: int = 0,
        limit: int = 128,
    ) -> list[dict[str, Any]]:
        if node_id not in self._motion_tick_samples:
            raise ValueError(f"CAN node 0x{node_id:03x} has no configured encoder axis")
        if isinstance(after_sequence, bool) or not isinstance(after_sequence, int) or after_sequence < 0:
            raise ValueError("after_sequence must be a non-negative integer")
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 4096:
            raise ValueError("limit must be an integer from 1 to 4096")
        with self._motion_tick_lock:
            return [
                dict(sample)
                for sample in self._motion_tick_samples[node_id]
                if sample["tick_sequence"] > after_sequence
            ][:limit]

    def feedback_snapshot(self, *, now_monotonic: float | None = None) -> dict[str, Any]:
        """Return JSON-safe receive metrics and the newest timestamped raw sample."""

        now = self._clock.monotonic() if now_monotonic is None else now_monotonic
        metrics = self.encoder_feedback.metrics()
        axes: dict[str, dict[str, Any]] = {}
        for axis, axis_metrics in metrics.axes.items():
            latest_payload = self.latest_encoder_snapshot(
                axis_metrics.node_id,
                now_monotonic=now,
            )
            axes[str(axis)] = {**asdict(axis_metrics), "latest": latest_payload}
            axes[str(axis)]["motion_tick_latest"] = self.motion_tick_snapshot(axis_metrics.node_id)
            axes[str(axis)]["motion_tick_dropped"] = self._motion_tick_dropped[axis_metrics.node_id]
        adapter = getattr(self.bus, "adapter", None)
        return {
            "state": "running" if self.running else "stopped",
            "receive": asdict(metrics.receive),
            "adapter": None if adapter is None else adapter.snapshot(),
            "axes": axes,
            "tx": asdict(self.tx.snapshot()),
        }

    def _sample_snapshot(self, sample, *, now_monotonic: float | None) -> dict[str, Any]:
        now = self._clock.monotonic() if now_monotonic is None else now_monotonic
        return {
            "sequence": sample.sequence,
            "raw_counts_0x35": sample.raw_counts,
            "source": sample.source,
            "request_sequence": sample.request_sequence,
            "received_at_utc": datetime.fromtimestamp(
                sample.received_at_utc, tz=timezone.utc
            ).isoformat(timespec="microseconds"),
            "received_at_unix_ms": int(sample.received_at_utc * 1_000),
            "received_at_monotonic_seconds": sample.received_at_monotonic,
            "age_seconds": max(0.0, now - sample.received_at_monotonic),
            "period_seconds": sample.period_seconds,
        }


def send_position_setpoint(
    bus: SlcanBus,
    owner: CanOwnerRuntime | None,
    *,
    node_id: int,
    target_counts: int,
    speed_rpm: int,
    acceleration: int,
    write_timeout: float,
) -> PositionWriteReceipt | None:
    """Use the composed owner's TX port, retaining isolated fake-bus support."""

    if owner is not None and owner.bus is bus:
        return owner.send_latest_position(
            node_id=node_id,
            target_counts=target_counts,
            speed_rpm=speed_rpm,
            acceleration=acceleration,
            write_timeout=write_timeout,
        )
    bus.send_absolute_position(
        node_id,
        speed_rpm=speed_rpm,
        acceleration=acceleration,
        counts=target_counts,
        write_timeout=write_timeout,
    )
    return None


def read_raw_encoder_observation(
    bus: SlcanBus,
    owner: CanOwnerRuntime | None,
    node_id: int,
    *,
    timeout: float,
    request_next: bool,
    poll_interval_seconds: float,
    poll_write_timeout: float,
) -> dict[str, Any] | EncoderReading | None:
    """Prefer the async sample; preserve a direct read only without an owner."""

    if owner is None or owner.bus is not bus:
        return bus.read_raw_encoder(node_id, timeout=timeout)
    try:
        return owner.read_latest_encoder_snapshot(
            node_id,
            request_next=request_next,
            interval_seconds=poll_interval_seconds,
            write_timeout=poll_write_timeout,
        )
    except (GimbalCanError, OSError, TimeoutError, ValueError):
        # A telemetry query must not replace or delay a successful control read.
        return owner.latest_encoder_snapshot(node_id)
