"""SERVO42D 0x35 polling and auto-return telemetry semantics."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
import threading
import time
from typing import Callable, Mapping

from gimbalctl.can.rx_dispatcher import CanRxDispatcher, CanRxMetrics
from gimbalctl.can.bus import (
    AutoReturnAckStatus,
    CanFrame,
    CanProtocolError,
    CanTimeout,
    GimbalCanError,
    SlcanBus,
    auto_return_command,
    decode_auto_return_ack,
    decode_raw_encoder,
    mks_command,
)


ENCODER_PARAMETER_CODE = 0x35
DEFAULT_RING_CAPACITY = 4096
DEFAULT_POLL_RESPONSE_TIMEOUT_SECONDS = 0.25
DEFAULT_AUTO_RETURN_ACK_TIMEOUT_SECONDS = 0.5
AUTO_RETURN_DISABLE_DRAIN_SECONDS = 0.5
AUTO_RETURN_STATES = frozenset({"unknown", "disabled", "enabled", "uncertain"})


class AutoReturnCleanupError(GimbalCanError):
    """Auto-return disable lacked an ACK; the live RX owner must be retained."""


@dataclass(frozen=True)
class EncoderSample:
    axis: int
    node_id: int
    sequence: int
    raw_counts: int
    received_at_utc: float
    received_at_monotonic: float
    source: str
    request_sequence: int | None
    period_seconds: float | None
    raw_frame: CanFrame
    poll_requested_at_monotonic_ns: int | None = None

    @property
    def motor_degrees(self) -> float:
        return self.raw_counts * 360.0 / 0x4000


@dataclass(frozen=True)
class PollTicket:
    node_id: int
    request_sequence: int
    requested_at_monotonic: float
    requested_at_monotonic_ns: int


@dataclass(frozen=True)
class PollAttempt:
    """Attributable result of one local request to poll an Encoder."""

    attempted_at_monotonic_ns: int
    ticket: PollTicket | None = None
    reason: str | None = None
    detail: str | None = None
    error: Exception | None = None

    def __post_init__(self) -> None:
        if (self.ticket is None) == (self.reason is None):
            raise ValueError("a poll attempt must contain either a ticket or a skip reason")


@dataclass(frozen=True)
class AxisFeedbackMetrics:
    axis: int
    node_id: int
    sample_count: int
    latest_sequence: int
    latest_age_seconds: float | None
    mean_period_seconds: float | None
    minimum_period_seconds: float | None
    maximum_period_seconds: float | None
    measured_rate_hz: float | None
    poll_requests: int
    poll_responses: int
    poll_timeouts: int
    late_poll_responses: int
    request_errors: int
    protocol_errors: int
    backpressure_events: int
    ring_overwrites: int
    auto_return_state: str
    auto_return_period_ms: int | None
    auto_return_uncertain: bool
    auto_return_sample_count: int
    auto_return_latest_age_seconds: float | None
    auto_return_mean_period_seconds: float | None
    auto_return_measured_rate_hz: float | None
    last_error: str | None


@dataclass(frozen=True)
class FeedbackMetrics:
    receive: CanRxMetrics
    axes: Mapping[int, AxisFeedbackMetrics]


@dataclass(frozen=True)
class EncoderAxisSampleWindow:
    """Loss-explicit snapshot of one axis after a software receive cursor."""

    axis: int
    node_id: int
    after_sequence: int
    oldest_sequence: int | None
    latest_sequence: int
    ring_overwrites: int
    missing_sequences: int
    samples: tuple[EncoderSample, ...]


@dataclass
class _PendingPoll:
    ticket: PollTicket
    cancelled: bool = False


@dataclass
class _AxisState:
    sequence: int = 0
    poll_sequence: int = 0
    pending_poll: _PendingPoll | None = None
    samples: deque[EncoderSample] = field(default_factory=deque)
    periods: deque[float] = field(default_factory=lambda: deque(maxlen=1024))
    last_sample_monotonic: float | None = None
    poll_requests: int = 0
    poll_responses: int = 0
    poll_timeouts: int = 0
    late_poll_responses: int = 0
    poll_quarantine_until: float = 0.0
    request_errors: int = 0
    protocol_errors: int = 0
    backpressure_events: int = 0
    ring_overwrites: int = 0
    auto_return_state: str = "unknown"
    auto_return_period_ms: int | None = None
    auto_return_uncertain: bool = True
    auto_return_drain_until: float = 0.0
    auto_return_sample_count: int = 0
    auto_return_last_sample_monotonic: float | None = None
    auto_return_periods: deque[float] = field(default_factory=lambda: deque(maxlen=1024))
    last_error: str | None = None


class EncoderFeedback:
    """Maintain timestamped latest samples and a bounded per-axis 0x35 ring.

    The service composes a generic :class:`CanRxDispatcher`; it does not open a
    device or create another CAN owner. If no dispatcher is injected, this
    service owns and closes one around the caller-provided ``SlcanBus``.
    """

    def __init__(
        self,
        bus: SlcanBus,
        *,
        axis_to_node: Mapping[int, int] | None = None,
        dispatcher: CanRxDispatcher | None = None,
        ring_capacity: int = DEFAULT_RING_CAPACITY,
        poll_response_timeout: float = DEFAULT_POLL_RESPONSE_TIMEOUT_SECONDS,
        receive_timeout: float = 0.02,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        if isinstance(ring_capacity, bool) or not isinstance(ring_capacity, int) or ring_capacity < 1:
            raise ValueError("ring_capacity must be a positive integer")
        if not math.isfinite(poll_response_timeout) or poll_response_timeout <= 0:
            raise ValueError("poll_response_timeout must be positive and finite")
        mapping = dict({1: 1, 2: 2} if axis_to_node is None else axis_to_node)
        if not mapping:
            raise ValueError("at least one axis mapping is required")
        if any(isinstance(axis, bool) or not isinstance(axis, int) or axis < 1 for axis in mapping):
            raise ValueError("axis numbers must be positive integers")
        if len(set(mapping.values())) != len(mapping):
            raise ValueError("each axis must map to a distinct CAN ID")
        if any(
            isinstance(node_id, bool) or not isinstance(node_id, int) or not 0 <= node_id <= 0x7FF
            for node_id in mapping.values()
        ):
            raise ValueError("node IDs must be standard 11-bit CAN IDs")

        self.bus = bus
        self.dispatcher = dispatcher or CanRxDispatcher(bus, receive_timeout=receive_timeout)
        self._owns_dispatcher = dispatcher is None
        self.axis_to_node = mapping
        self.node_to_axis = {node_id: axis for axis, node_id in mapping.items()}
        self.ring_capacity = ring_capacity
        self.poll_response_timeout = poll_response_timeout
        self._auto_return_frame_sender: Callable[[CanFrame, float], None] | None = None
        self._monotonic = monotonic
        self._condition = threading.Condition()
        self._lifecycle_lock = threading.Lock()
        self._config_lock = threading.Lock()
        self._started = False
        self._closing = False
        self._subscriber_token: int | None = None
        self._reserved_nodes: list[int] = []
        self._axis_state = {
            axis: _AxisState(samples=deque(maxlen=ring_capacity)) for axis in mapping
        }

    def __enter__(self) -> "EncoderFeedback":
        self.start()
        return self

    def __exit__(self, exc_type: object, exc: object, _traceback: object) -> None:
        try:
            self.close()
        except Exception as cleanup_error:
            if exc is None:
                raise
            if isinstance(exc, BaseException):
                exc.add_note(f"CAN encoder feedback cleanup also failed: {cleanup_error}")

    @property
    def running(self) -> bool:
        with self._condition:
            return self._started and self.dispatcher.running

    def start(self) -> None:
        with self._lifecycle_lock:
            self._start()

    def _start(self) -> None:
        with self._condition:
            if self._started:
                return
            if self._closing:
                raise GimbalCanError("encoder feedback service has already been closed")
        if self._owns_dispatcher:
            self.dispatcher.start()
        elif not self.dispatcher.running:
            raise GimbalCanError("the injected CAN RX dispatcher must already be running")
        reserved: list[int] = []
        try:
            for node_id in self.node_to_axis:
                self.dispatcher.reserve_response_key(node_id, ENCODER_PARAMETER_CODE, self)
                reserved.append(node_id)
            token = self.dispatcher.subscribe(
                self._on_encoder_frame,
                response_code=ENCODER_PARAMETER_CODE,
            )
        except Exception:
            for node_id in reserved:
                self.dispatcher.release_response_key(node_id, ENCODER_PARAMETER_CODE, self)
            if self._owns_dispatcher:
                self.dispatcher.close()
            raise
        with self._condition:
            self._reserved_nodes = reserved
            self._subscriber_token = token
            self._started = True

    def close(self, *, auto_return_disable_required: bool = True) -> None:
        """Try to disable every configured stream, then release this service."""

        with self._lifecycle_lock:
            self._close(auto_return_disable_required=auto_return_disable_required)

    def _close(self, *, auto_return_disable_required: bool) -> None:
        with self._condition:
            if not self._started:
                self._closing = True
                return
            self._closing = True
        with self._config_lock:
            with self._condition:
                active_nodes = [
                    self.axis_to_node[axis]
                    for axis, state in self._axis_state.items()
                    if auto_return_disable_required and state.auto_return_state != "disabled"
                ]

        disable_failures: list[str] = []
        for node_id in active_nodes:
            try:
                self.configure_auto_return(
                    node_id,
                    period_ms=0,
                    timeout=DEFAULT_AUTO_RETURN_ACK_TIMEOUT_SECONDS,
                    _during_close=True,
                )
            except Exception as error:
                disable_failures.append(f"node 0x{node_id:03x}: {error}")

        if disable_failures:
            # The service stays started with RX ownership, so it is not closed: leaving
            # `_closing` set would make every later command fail with "is closing" and no
            # reconcile could ever succeed once the drive answers again.
            with self._condition:
                self._closing = False
            raise AutoReturnCleanupError(
                "auto-return disable is unconfirmed; RX ownership remains active for retry: "
                + "; ".join(disable_failures)
            )

        if not auto_return_disable_required:
            # GPIO17 readback is low, so the drive cannot currently transmit.
            # Do not infer that its stored 0x01 setting is disabled; a later
            # process must reconcile after power-on before polling.
            self.mark_auto_return_unknown()

        if self._owns_dispatcher:
            # Keep the subscriber and response-key reservations until the RX
            # thread has stopped. If shutdown fails, a retry remains possible.
            self.dispatcher.close()

        token = self._subscriber_token
        if token is not None:
            self.dispatcher.unsubscribe(token)
            self._subscriber_token = None
        for node_id in self._reserved_nodes:
            try:
                self.dispatcher.release_response_key(node_id, ENCODER_PARAMETER_CODE, self)
            except Exception as error:
                raise GimbalCanError(
                    f"failed to release 0x35 reservation for node 0x{node_id:03x}: {error}"
                ) from error
        self._reserved_nodes.clear()
        with self._condition:
            self._started = False

    def request_poll(
        self,
        node_id: int,
        *,
        write_timeout: float = 0.02,
        deadline_monotonic: float | None = None,
    ) -> PollTicket | None:
        """Send one non-blocking 0x35 poll; never queue duplicate requests."""

        attempt = self.request_poll_attempt(
            node_id,
            write_timeout=write_timeout,
            deadline_monotonic=deadline_monotonic,
        )
        if attempt.error is not None:
            raise attempt.error
        return attempt.ticket

    def request_poll_attempt(
        self,
        node_id: int,
        *,
        write_timeout: float = 0.02,
        deadline_monotonic: float | None = None,
    ) -> PollAttempt:
        """Return a ticket or the exact local reason this poll was not sent."""

        axis = self._axis_for_node(node_id)
        if not math.isfinite(write_timeout) or write_timeout <= 0:
            raise ValueError("write_timeout must be positive and finite")
        if deadline_monotonic is None:
            deadline_monotonic = self._monotonic() + write_timeout
        elif not math.isfinite(deadline_monotonic):
            raise ValueError("deadline_monotonic must be finite")

        request_started = self._monotonic()
        attempted_at_ns = int(request_started * 1_000_000_000)
        remaining = deadline_monotonic - request_started
        if remaining <= 0 or not self._condition.acquire(timeout=remaining):
            return PollAttempt(attempted_at_ns, reason="feedback_deadline")
        try:
            now = self._monotonic()
            if now >= deadline_monotonic:
                return PollAttempt(attempted_at_ns, reason="feedback_deadline")
            if not self._started or self._closing:
                raise GimbalCanError("encoder feedback service is not running")
            state = self._axis_state[axis]
            self._expire_poll_locked(state, now)
            if state.auto_return_state != "disabled":
                state.backpressure_events += 1
                state.last_error = f"poll rejected while auto-return state is {state.auto_return_state}"
                return PollAttempt(
                    attempted_at_ns,
                    reason="auto_return_backpressure",
                    detail=state.auto_return_state,
                )
            if now < state.auto_return_drain_until:
                state.backpressure_events += 1
                state.last_error = "poll rejected while draining encoder auto-return frames"
                return PollAttempt(attempted_at_ns, reason="auto_return_drain")
            if now < state.poll_quarantine_until:
                state.backpressure_events += 1
                return PollAttempt(attempted_at_ns, reason="response_quarantine")
            if state.pending_poll is not None:
                state.backpressure_events += 1
                return PollAttempt(attempted_at_ns, reason="response_pending")
            state.poll_sequence += 1
            ticket = PollTicket(
                node_id,
                state.poll_sequence,
                now,
                int(now * 1_000_000_000),
            )
            pending_poll = _PendingPoll(ticket)
            state.pending_poll = pending_poll
            state.poll_requests += 1
        finally:
            self._condition.release()

        remaining = deadline_monotonic - self._monotonic()
        if remaining <= 0:
            self._cleanup_failed_poll(
                axis,
                pending_poll,
                definitely_not_sent=True,
            )
            error = TimeoutError("encoder poll deadline expired before the CAN write")
            return PollAttempt(attempted_at_ns, reason="write_deadline", detail=str(error), error=error)
        try:
            self.bus.send(
                CanFrame(node_id, mks_command(node_id, ENCODER_PARAMETER_CODE)),
                timeout=remaining,
                deadline_monotonic=deadline_monotonic,
            )
        except Exception as error:
            self._cleanup_failed_poll(
                axis,
                pending_poll,
                error=error,
                definitely_not_sent=isinstance(error, TimeoutError),
            )
            if isinstance(error, TimeoutError):
                return PollAttempt(
                    attempted_at_ns,
                    reason="write_deadline",
                    detail=str(error),
                    error=error,
                )
            return PollAttempt(
                attempted_at_ns,
                reason="write_failure",
                detail=f"{type(error).__name__}: {error}",
                error=error,
            )
        return PollAttempt(attempted_at_ns, ticket=ticket)

    def _cleanup_failed_poll(
        self,
        axis: int,
        pending_poll: _PendingPoll,
        *,
        error: Exception | None = None,
        definitely_not_sent: bool = False,
    ) -> None:
        """Cancel unsent reservations without waiting past the TX deadline."""

        if definitely_not_sent:
            # This flag is read under _condition by the RX and poll paths. Set it
            # first so lock contention cannot turn an unsent request into a
            # phantom in-flight poll until its response timeout and quarantine.
            pending_poll.cancelled = True
        if not self._condition.acquire(blocking=False):
            return
        try:
            state = self._axis_state[axis]
            if state.pending_poll is pending_poll:
                state.pending_poll = None
                if pending_poll.cancelled:
                    state.poll_requests = max(0, state.poll_requests - 1)
            if error is not None:
                state.request_errors += 1
                state.last_error = str(error)
        finally:
            self._condition.release()

    def configure_auto_return(
        self,
        node_id: int,
        *,
        period_ms: int,
        timeout: float = DEFAULT_AUTO_RETURN_ACK_TIMEOUT_SECONDS,
        _during_close: bool = False,
    ) -> None:
        """Set the SERVO42D 0x01 interval for raw accumulated encoder 0x35."""

        axis = self._axis_for_node(node_id)
        if isinstance(period_ms, bool) or not isinstance(period_ms, int) or not 0 <= period_ms <= 0xFFFF:
            raise ValueError("period_ms must be an integer from 0 to 65535")
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be positive and finite")
        self._require_running()
        if self._closing and not _during_close:
            raise GimbalCanError("encoder feedback service is closing")

        with self._config_lock:
            with self._condition:
                if self._closing and not _during_close:
                    raise GimbalCanError("encoder feedback service is closing")
                state = self._axis_state[axis]
                if state.pending_poll is not None:
                    state.backpressure_events += 1
                    raise GimbalCanError("cannot configure auto-return while a 0x35 poll is in flight")
                previous_period = state.auto_return_period_ms
                previous_uncertain = state.auto_return_uncertain
                previous_state = state.auto_return_state
                if period_ms > 0:
                    # A lost ACK leaves the driver state uncertain, so close()
                    # must still attempt to disable this stream.
                    state.auto_return_period_ms = period_ms
                    state.auto_return_uncertain = True
                    state.auto_return_state = "uncertain"
                else:
                    # Until a disable ACK arrives, the previous device state
                    # remains unknown or potentially enabled.
                    state.auto_return_state = "uncertain"
            acknowledged_rejection = False
            try:
                replies = self.dispatcher.request_many(
                    auto_return_command(node_id, ENCODER_PARAMETER_CODE, period_ms),
                    expected_code=0x01,
                    timeout=timeout,
                    wait_for_quarantine=period_ms == 0,
                    send_frame=self._send_auto_return_frame,
                )
                if not replies:
                    raise CanTimeout(f"no 0x01 auto-return acknowledgement from CAN ID 0x{node_id:03x}")
                acknowledgement = decode_auto_return_ack(
                    replies[0], expected_code=ENCODER_PARAMETER_CODE
                )
                if acknowledgement is AutoReturnAckStatus.REJECTED:
                    acknowledged_rejection = True
                    raise GimbalCanError(
                        f"SERVO42D rejected encoder auto-return on CAN ID 0x{node_id:03x}"
                    )

            except Exception as error:
                if isinstance(error, CanProtocolError):
                    self.dispatcher.quarantine_response_key(node_id, 0x01)
                with self._condition:
                    state = self._axis_state[axis]
                    if acknowledged_rejection:
                        state.auto_return_period_ms = previous_period
                        state.auto_return_uncertain = (
                            previous_uncertain if period_ms > 0 else True
                        )
                        state.auto_return_state = (
                            previous_state if period_ms > 0 else "uncertain"
                        )
                    elif period_ms == 0:
                        # A failed or rejected disable never proves the prior
                        # stream stopped, even if it was not previously known.
                        state.auto_return_period_ms = previous_period
                        state.auto_return_uncertain = True
                        state.auto_return_state = "uncertain"
                    else:
                        # Timeout, malformed ACK, and transport write errors
                        # all leave the device state uncertain. Retain the
                        # attempted nonzero interval so close() retries disable.
                        state.auto_return_period_ms = period_ms
                        state.auto_return_uncertain = True
                        state.auto_return_state = "uncertain"
                    state.request_errors += 1
                    state.protocol_errors += int(isinstance(error, CanProtocolError))
                    state.last_error = str(error)
                raise
            with self._condition:
                state = self._axis_state[axis]
                state.auto_return_period_ms = period_ms or None
                state.auto_return_uncertain = False
                state.auto_return_state = "enabled" if period_ms > 0 else "disabled"
                if period_ms > 0:
                    # Rate measurements belong to the newly acknowledged
                    # configuration; do not mix them with earlier polling or
                    # a previous auto-return period.
                    state.auto_return_sample_count = 0
                    state.auto_return_last_sample_monotonic = None
                    state.auto_return_periods.clear()
                    state.auto_return_drain_until = 0.0
                else:
                    state.auto_return_drain_until = max(
                        state.auto_return_drain_until,
                        self._monotonic() + AUTO_RETURN_DISABLE_DRAIN_SECONDS,
                    )

    def set_auto_return_frame_sender(
        self,
        sender: Callable[[CanFrame, float], None] | None,
    ) -> None:
        """Route config writes through the owner TX arbiter when one is present."""

        self._auto_return_frame_sender = sender

    def _send_auto_return_frame(self, frame: CanFrame, timeout: float) -> None:
        sender = self._auto_return_frame_sender
        if sender is None:
            self.bus.send(frame, timeout=timeout)
        else:
            sender(frame, timeout)

    def mark_auto_return_unknown(self) -> None:
        """Invalidate device configuration knowledge after GPIO17 goes low."""

        with self._config_lock:
            with self._condition:
                now = self._monotonic()
                for state in self._axis_state.values():
                    if state.pending_poll is not None:
                        state.pending_poll.cancelled = True
                        state.pending_poll = None
                        state.poll_quarantine_until = max(
                            state.poll_quarantine_until,
                            now + self.poll_response_timeout,
                        )
                    state.auto_return_state = "unknown"
                    state.auto_return_period_ms = None
                    state.auto_return_uncertain = True
                    state.auto_return_drain_until = max(
                        state.auto_return_drain_until,
                        now + AUTO_RETURN_DISABLE_DRAIN_SECONDS,
                    )

    def latest(self, node_id: int) -> EncoderSample | None:
        axis = self._axis_for_node(node_id)
        with self._condition:
            samples = self._axis_state[axis].samples
            return samples[-1] if samples else None

    def samples(
        self,
        node_id: int,
        *,
        after_sequence: int = 0,
        limit: int | None = None,
    ) -> tuple[EncoderSample, ...]:
        axis = self._axis_for_node(node_id)
        if isinstance(after_sequence, bool) or not isinstance(after_sequence, int) or after_sequence < 0:
            raise ValueError("after_sequence must be a non-negative integer")
        if limit is not None and (isinstance(limit, bool) or not isinstance(limit, int) or limit < 1):
            raise ValueError("limit must be a positive integer when supplied")
        with self._condition:
            # Sequences only grow along the ring: walk back from the newest so
            # the control loop's per-tick cursor read costs O(new samples)
            # under this lock, not O(ring) (it was ~20 % of all GIL time).
            newer: list[EncoderSample] = []
            for sample in reversed(self._axis_state[axis].samples):
                if sample.sequence <= after_sequence:
                    break
                newer.append(sample)
        newer.reverse()
        return tuple(newer if limit is None else newer[:limit])

    def samples_since_sequences(
        self,
        after_sequence_by_axis: Mapping[int, int],
    ) -> tuple[EncoderAxisSampleWindow, ...]:
        """Atomically snapshot each axis after declared software receive cursors.

        ``missing_sequences`` counts samples that advanced the software receive
        sequence but were already evicted from the bounded ring. These sequence
        numbers are assigned by this process; SERVO42D 0x35 frames do not carry
        a device-side frame sequence.
        """

        if not isinstance(after_sequence_by_axis, Mapping):
            raise TypeError("after_sequence_by_axis must be a mapping")
        if set(after_sequence_by_axis) != set(self._axis_state):
            raise ValueError("cursor axes must exactly match configured encoder axes")
        for axis, sequence in after_sequence_by_axis.items():
            if isinstance(axis, bool) or not isinstance(axis, int) or axis not in self._axis_state:
                raise ValueError("cursor contains an unknown encoder axis")
            if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
                raise ValueError("encoder cursors must be non-negative integers")

        with self._condition:
            windows: list[EncoderAxisSampleWindow] = []
            for axis, state in self._axis_state.items():
                cursor = after_sequence_by_axis[axis]
                if cursor > state.sequence:
                    raise ValueError(f"axis {axis} cursor is ahead of its latest software sequence")
                retained = tuple(sample for sample in state.samples if sample.sequence > cursor)
                missing = (
                    max(0, retained[0].sequence - cursor - 1)
                    if retained
                    else max(0, state.sequence - cursor)
                )
                windows.append(
                    EncoderAxisSampleWindow(
                        axis=axis,
                        node_id=self.axis_to_node[axis],
                        after_sequence=cursor,
                        oldest_sequence=state.samples[0].sequence if state.samples else None,
                        latest_sequence=state.sequence,
                        ring_overwrites=state.ring_overwrites,
                        missing_sequences=missing,
                        samples=retained,
                    )
                )
            return tuple(windows)

    def auto_return_states(self) -> dict[int, str]:
        """Per-axis auto-return state without building the full metrics.

        Every bus session entry (once per 500 Hz control pass) asks this; the
        full ``metrics()`` snapshot cost ~16 % of all interpreter time.
        """

        now = self._monotonic()
        with self._condition:
            for state in self._axis_state.values():
                self._expire_poll_locked(state, now)
            return {axis: state.auto_return_state for axis, state in self._axis_state.items()}

    def metrics(self) -> FeedbackMetrics:
        now = self._monotonic()
        with self._condition:
            axis_metrics: dict[int, AxisFeedbackMetrics] = {}
            for axis, state in self._axis_state.items():
                self._expire_poll_locked(state, now)
                periods = tuple(state.periods)
                mean_period = sum(periods) / len(periods) if periods else None
                latest_age = (
                    max(0.0, now - state.last_sample_monotonic)
                    if state.last_sample_monotonic is not None
                    else None
                )
                auto_return_latest_age = (
                    max(0.0, now - state.auto_return_last_sample_monotonic)
                    if state.auto_return_last_sample_monotonic is not None
                    else None
                )
                axis_metrics[axis] = AxisFeedbackMetrics(
                    axis=axis,
                    node_id=self.axis_to_node[axis],
                    sample_count=state.sequence,
                    latest_sequence=state.sequence,
                    latest_age_seconds=latest_age,
                    mean_period_seconds=mean_period,
                    minimum_period_seconds=min(periods) if periods else None,
                    maximum_period_seconds=max(periods) if periods else None,
                    measured_rate_hz=(1.0 / mean_period) if mean_period and mean_period > 0 else None,
                    poll_requests=state.poll_requests,
                    poll_responses=state.poll_responses,
                    poll_timeouts=state.poll_timeouts,
                    late_poll_responses=state.late_poll_responses,
                    request_errors=state.request_errors,
                    protocol_errors=state.protocol_errors,
                    backpressure_events=state.backpressure_events,
                    ring_overwrites=state.ring_overwrites,
                    auto_return_state=state.auto_return_state,
                    auto_return_period_ms=state.auto_return_period_ms,
                    auto_return_uncertain=state.auto_return_uncertain,
                    auto_return_sample_count=state.auto_return_sample_count,
                    auto_return_latest_age_seconds=auto_return_latest_age,
                    auto_return_mean_period_seconds=(
                        sum(state.auto_return_periods) / len(state.auto_return_periods)
                        if state.auto_return_periods
                        else None
                    ),
                    auto_return_measured_rate_hz=(
                        1.0 / (sum(state.auto_return_periods) / len(state.auto_return_periods))
                        if state.auto_return_periods
                        and sum(state.auto_return_periods) / len(state.auto_return_periods) > 0
                        else None
                    ),
                    last_error=state.last_error,
                )
        return FeedbackMetrics(receive=self.dispatcher.metrics(), axes=axis_metrics)

    def _on_encoder_frame(self, frame: CanFrame, received_at: float) -> None:
        axis = self.node_to_axis.get(frame.arbitration_id)
        if axis is None:
            return
        try:
            raw_counts = decode_raw_encoder(frame)
        except CanProtocolError as error:
            with self._condition:
                state = self._axis_state[axis]
                state.protocol_errors += 1
                state.last_error = str(error)
            return
        with self._condition:
            state = self._axis_state[axis]
            self._expire_poll_locked(state, received_at)
            ticket: PollTicket | None = None
            if state.auto_return_state in {"unknown", "uncertain"}:
                # A 0x35 frame in these states can be a stale auto-return
                # frame. Never consume a polling ticket or report its source
                # as polling until a 0x01 disable ACK has reconciled state.
                source = "unknown"
            elif received_at < state.auto_return_drain_until:
                source = "unknown"
            elif state.auto_return_state == "enabled":
                source = "auto_return"
            elif state.pending_poll is not None:
                ticket = state.pending_poll.ticket
                state.pending_poll = None
                state.poll_responses += 1
                source = "poll"
            elif received_at < state.poll_quarantine_until:
                state.late_poll_responses += 1
                source = "late_poll_response"
            else:
                source = "unsolicited"
            period = None
            if state.last_sample_monotonic is not None:
                period = max(0.0, received_at - state.last_sample_monotonic)
                state.periods.append(period)
            if source == "auto_return":
                state.auto_return_sample_count += 1
                if state.auto_return_last_sample_monotonic is not None:
                    state.auto_return_periods.append(
                        max(0.0, received_at - state.auto_return_last_sample_monotonic)
                    )
                state.auto_return_last_sample_monotonic = received_at
            state.sequence += 1
            if len(state.samples) == state.samples.maxlen:
                state.ring_overwrites += 1
            state.samples.append(
                EncoderSample(
                    axis=axis,
                    node_id=frame.arbitration_id,
                    sequence=state.sequence,
                    raw_counts=raw_counts,
                    received_at_utc=time.time(),
                    received_at_monotonic=received_at,
                    source=source,
                    request_sequence=ticket.request_sequence if ticket else None,
                    period_seconds=period,
                    raw_frame=frame,
                    poll_requested_at_monotonic_ns=(
                        ticket.requested_at_monotonic_ns if ticket else None
                    ),
                )
            )
            state.last_sample_monotonic = received_at
            state.last_error = None

    def _expire_poll_locked(self, state: _AxisState, now: float) -> None:
        pending = state.pending_poll
        if pending is None:
            return
        if pending.cancelled:
            state.pending_poll = None
            state.poll_requests = max(0, state.poll_requests - 1)
            return
        if now - pending.ticket.requested_at_monotonic < self.poll_response_timeout:
            return
        state.pending_poll = None
        state.poll_timeouts += 1
        state.request_errors += 1
        state.poll_quarantine_until = now + self.poll_response_timeout
        state.last_error = f"0x35 poll response timed out after {self.poll_response_timeout:.3f}s"

    def _axis_for_node(self, node_id: int) -> int:
        try:
            return self.node_to_axis[node_id]
        except KeyError as error:
            raise ValueError(f"CAN ID 0x{node_id:03x} is not mapped to an encoder axis") from error

    def _require_running(self) -> None:
        if not self.running:
            raise GimbalCanError("encoder feedback service is not running")
