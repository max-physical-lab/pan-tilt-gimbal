"""Composition and lifecycle for the process's single CAN owner session."""

from __future__ import annotations

from dataclasses import asdict
from datetime import datetime, timezone
import math
import threading
import time
from typing import Any

from .can_rx_dispatcher import CanRxDispatcher
from .encoder_feedback import EncoderFeedback, PollTicket
from .gimbal_can import EncoderReading, GimbalCanError, SlcanBus
from .can_tx_scheduler import CanTxScheduler, PositionSetpoint, PositionWriteReceipt

DEFAULT_ENCODER_POLL_INTERVAL_SECONDS = 0.02


class CanOwnerRuntime:
    """Attach RX feedback and bounded TX scheduling to one existing bus."""

    def __init__(
        self,
        bus: SlcanBus,
        *,
        axis_to_node: dict[int, int] | None = None,
        receive_timeout: float = 0.005,
        sample_ring_capacity: int = 4096,
    ) -> None:
        self.bus = bus
        self.dispatcher = CanRxDispatcher(bus, receive_timeout=receive_timeout)
        self.encoder_feedback = EncoderFeedback(
            bus,
            axis_to_node=axis_to_node,
            dispatcher=self.dispatcher,
            ring_capacity=sample_ring_capacity,
            receive_timeout=receive_timeout,
        )
        self.tx = CanTxScheduler(bus, self.encoder_feedback)
        self._started = False
        self._closed = False
        self._poll_lock = threading.Lock()
        self._last_poll_requested_at = {
            node_id: float("-inf") for node_id in self.encoder_feedback.node_to_axis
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

    def close(self) -> None:
        """Stop telemetry before RX and preserve RX ownership on cleanup failure."""

        if self._closed:
            return
        if self._started:
            # EncoderFeedback disables any acknowledged or uncertain auto-return
            # before releasing its subscription. A failure leaves RX available
            # for a retry and must prevent the bus from closing underneath it.
            self.encoder_feedback.close()
            self.dispatcher.close()
        self._started = False
        self._closed = True

    def request_encoder_poll_if_due(
        self,
        node_id: int,
        *,
        now_monotonic: float | None = None,
        interval_seconds: float = DEFAULT_ENCODER_POLL_INTERVAL_SECONDS,
        write_timeout: float = 0.02,
    ) -> PollTicket | None:
        """Rate-limit per-axis polls and never wait for the returned sample."""

        if not math.isfinite(interval_seconds) or interval_seconds <= 0:
            raise ValueError("encoder poll interval must be positive and finite")
        now = time.monotonic() if now_monotonic is None else now_monotonic
        with self._poll_lock:
            last_requested = self._last_poll_requested_at.get(node_id)
            if last_requested is None:
                raise ValueError(f"CAN node 0x{node_id:03x} has no configured encoder axis")
            if now - last_requested < interval_seconds:
                return None
            self._last_poll_requested_at[node_id] = now
        return self.tx.request_encoder_poll(node_id, write_timeout=write_timeout)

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

    def feedback_snapshot(self, *, now_monotonic: float | None = None) -> dict[str, Any]:
        """Return JSON-safe receive metrics and the newest timestamped raw sample."""

        now = time.monotonic() if now_monotonic is None else now_monotonic
        metrics = self.encoder_feedback.metrics()
        axes: dict[str, dict[str, Any]] = {}
        for axis, axis_metrics in metrics.axes.items():
            latest_payload = self.latest_encoder_snapshot(
                axis_metrics.node_id,
                now_monotonic=now,
            )
            axes[str(axis)] = {**asdict(axis_metrics), "latest": latest_payload}
        return {
            "state": "running" if self.running else "stopped",
            "receive": asdict(metrics.receive),
            "axes": axes,
            "tx": asdict(self.tx.snapshot()),
        }

    @staticmethod
    def _sample_snapshot(sample, *, now_monotonic: float | None) -> dict[str, Any]:
        now = time.monotonic() if now_monotonic is None else now_monotonic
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
