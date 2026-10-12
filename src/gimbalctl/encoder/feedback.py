"""SERVO42D 0x35 polling and auto-return telemetry semantics."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
import threading
import time
from typing import Callable, Mapping

from gimbalctl.can.rx_dispatcher import CanRxDispatcher
from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.codec import decode_raw_encoder
from gimbalctl.can.errors import CanProtocolError, GimbalCanError
from gimbalctl.can.frames import CanFrame

from gimbalctl.encoder.feedback_auto_return import EncoderFeedbackAutoReturnMixin
from gimbalctl.encoder.feedback_models import (
    AutoReturnCleanupError,
    AxisFeedbackMetrics,
    DEFAULT_AUTO_RETURN_ACK_TIMEOUT_SECONDS,
    ENCODER_PARAMETER_CODE,
    EncoderAxisSampleWindow,
    EncoderSample,
    FeedbackMetrics,
    PollTicket,
    SlotPollState,
)
from gimbalctl.encoder.feedback_polling import EncoderFeedbackPollMixin, _PendingPoll


DEFAULT_RING_CAPACITY = 4096
DEFAULT_POLL_RESPONSE_TIMEOUT_SECONDS = 0.25
AUTO_RETURN_STATES = frozenset({"unknown", "disabled", "enabled", "uncertain"})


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
    slot: SlotPollState = field(default_factory=SlotPollState)  # encoder_poll_hz: polls the pacer writes


class EncoderFeedback(EncoderFeedbackPollMixin, EncoderFeedbackAutoReturnMixin):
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
                    **state.slot.metric_fields(now),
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
            outstanding = 0
            if state.auto_return_state in {"unknown", "uncertain"}:
                # A 0x35 frame in these states can be a stale auto-return
                # frame. Never consume a polling ticket or report its source
                # as polling until a 0x01 disable ACK has reconciled state.
                source = "unknown"
            elif received_at < state.auto_return_drain_until:
                source = "unknown"
            elif state.auto_return_state == "enabled":
                source = "auto_return"
            elif state.slot.polls:
                ticket, outstanding = self._claim_slot_poll_locked(state, received_at)
                if ticket is None:
                    source = "unsolicited"  # none of the slot polls was on the wire yet: this frame answers none of them
                else:
                    state.poll_responses += 1
                    source = "poll"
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
                    poll_next_f5_deadline_ns=ticket.next_f5_deadline_ns if ticket else None,
                    poll_outstanding=outstanding,
                )
            )
            state.last_sample_monotonic = received_at
            state.slot.unanswered_since = None
            state.last_error = None

    def _expire_poll_locked(self, state: _AxisState, now: float) -> None:
        self._expire_slot_polls_locked(state, now)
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
