"""Bounded transmit port for position setpoints and encoder polls.

The control tick submits only its newest position setpoint. This adapter has no
FIFO to accumulate stale targets: writes are serialized, bounded by the caller's
CAN write timeout, and timestamped. Encoder replies are received independently
by ``CanRxDispatcher`` and never awaited here.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import threading
import time

from gimbalctl.encoder.feedback import EncoderFeedback
from gimbalctl.encoder.feedback_models import PollAttempt, PollTicket
from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.clock import MonotonicClock, SYSTEM_MONOTONIC_CLOCK
from gimbalctl.can.frames import CanFrame


@dataclass(frozen=True)
class PositionSetpoint:
    node_id: int
    target_counts: int
    speed_rpm: int
    acceleration: int
    write_timeout_seconds: float


@dataclass(frozen=True)
class PositionWriteReceipt:
    sequence: int
    node_id: int
    target_counts: int
    requested_at_monotonic_ns: int
    write_started_at_monotonic_ns: int
    write_completed_at_monotonic_ns: int

    @property
    def write_duration_ms(self) -> float:
        return (self.write_completed_at_monotonic_ns - self.write_started_at_monotonic_ns) / 1_000_000

    @property
    def queue_wait_ms(self) -> float:
        return (self.write_started_at_monotonic_ns - self.requested_at_monotonic_ns) / 1_000_000


@dataclass(frozen=True)
class TxOperationSnapshot:
    count: int
    errors: int
    skipped_busy: int
    skipped_deadline: int
    last_requested_at_monotonic_ns: int | None
    last_write_started_at_monotonic_ns: int | None
    last_write_completed_at_monotonic_ns: int | None
    last_write_duration_ms: float | None
    last_queue_wait_ms: float | None
    last_error: str | None


@dataclass(frozen=True)
class CanTxSnapshot:
    position: TxOperationSnapshot
    encoder_poll: TxOperationSnapshot


@dataclass
class _OperationState:
    count: int = 0
    errors: int = 0
    skipped_busy: int = 0
    skipped_deadline: int = 0
    requested_at_ns: int | None = None
    started_at_ns: int | None = None
    completed_at_ns: int | None = None
    duration_ms: float | None = None
    queue_wait_ms: float | None = None
    last_error: str | None = None

    def snapshot(self) -> TxOperationSnapshot:
        return TxOperationSnapshot(
            count=self.count,
            errors=self.errors,
            skipped_busy=self.skipped_busy,
            skipped_deadline=self.skipped_deadline,
            last_requested_at_monotonic_ns=self.requested_at_ns,
            last_write_started_at_monotonic_ns=self.started_at_ns,
            last_write_completed_at_monotonic_ns=self.completed_at_ns,
            last_write_duration_ms=self.duration_ms,
            last_queue_wait_ms=self.queue_wait_ms,
            last_error=self.last_error,
        )


class CanTxScheduler:
    """Serialize bounded TX operations while leaving response handling to RX."""

    def __init__(
        self,
        bus: SlcanBus,
        encoder_feedback: EncoderFeedback,
        *,
        clock: MonotonicClock = SYSTEM_MONOTONIC_CLOCK,
    ) -> None:
        self._bus = bus
        self._encoder_feedback = encoder_feedback
        self._clock = clock
        self._write_lock = threading.Lock()
        self._write_condition = threading.Condition()
        self._position_waiters = 0
        self._auto_return_waiters = 0
        self._state_lock = threading.Lock()
        self._sequence = 0
        self._position = _OperationState()
        self._encoder_poll = _OperationState()

    def send_latest_position(self, setpoint: PositionSetpoint) -> PositionWriteReceipt:
        """Write the current target directly; never enqueue an obsolete F5."""

        timeout = setpoint.write_timeout_seconds
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("position write timeout must be positive and finite")
        requested_at = self._clock.monotonic_ns()
        deadline = requested_at + int(timeout * 1_000_000_000)
        acquired = False
        started_at: int | None = None
        try:
            acquired = self._acquire_write_slot(
                priority="position",
                timeout=timeout,
            )
            if not acquired:
                raise TimeoutError("CAN TX scheduler timed out waiting for the write slot")
            started_at = self._clock.monotonic_ns()
            remaining = max(0.0, (deadline - started_at) / 1_000_000_000)
            if remaining <= 0:
                raise TimeoutError("CAN TX scheduler exceeded the position write deadline")
            self._bus.send_absolute_position(
                setpoint.node_id,
                speed_rpm=setpoint.speed_rpm,
                acceleration=setpoint.acceleration,
                counts=setpoint.target_counts,
                write_timeout=remaining,
            )
            completed_at = self._clock.monotonic_ns()
            with self._state_lock:
                self._sequence += 1
                self._record_write(self._position, requested_at, started_at, completed_at)
                self._position.last_error = None
                return PositionWriteReceipt(
                    sequence=self._sequence,
                    node_id=setpoint.node_id,
                    target_counts=setpoint.target_counts,
                    requested_at_monotonic_ns=requested_at,
                    write_started_at_monotonic_ns=started_at,
                    write_completed_at_monotonic_ns=completed_at,
                )
        except Exception as error:
            completed_at = self._clock.monotonic_ns()
            with self._state_lock:
                self._position.errors += 1
                self._record_write(
                    self._position,
                    requested_at,
                    completed_at if started_at is None else started_at,
                    completed_at,
                )
                self._position.last_error = f"{type(error).__name__}: {error}"
            raise
        finally:
            if acquired:
                self._release_write_slot()

    def request_encoder_poll(
        self,
        node_id: int,
        *,
        write_timeout: float,
        deadline_monotonic: float | None = None,
    ) -> PollTicket | None:
        """Send one 0x35 query without waiting for its reply."""

        attempt = self.request_encoder_poll_attempt(
            node_id,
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
        write_timeout: float,
        deadline_monotonic: float | None = None,
    ) -> PollAttempt:
        """Return a ticket or an attributable reason the local poll was skipped."""

        if not math.isfinite(write_timeout) or write_timeout <= 0:
            raise ValueError("encoder poll write timeout must be positive and finite")
        requested_at = self._clock.monotonic_ns()
        if deadline_monotonic is None:
            deadline = self._clock.monotonic() + write_timeout
        elif not math.isfinite(deadline_monotonic):
            raise ValueError("encoder poll deadline must be finite")
        else:
            deadline = deadline_monotonic
        acquired = False
        started_at: int | None = None
        try:
            acquired = self._acquire_write_slot(priority="poll", timeout=0.0)
            if not acquired:
                with self._state_lock:
                    self._encoder_poll.skipped_busy += 1
                    self._encoder_poll.last_error = "poll dropped: CAN TX port is busy"
                return PollAttempt(requested_at, reason="tx_busy")
            started_at = self._clock.monotonic_ns()
            remaining = deadline - self._clock.monotonic()
            if remaining <= 0:
                self._record_deadline_skip("poll dropped: encoder poll deadline expired before scheduling")
                return PollAttempt(requested_at, reason="tx_deadline")
            attempt = self._encoder_feedback.request_poll_attempt(
                node_id,
                write_timeout=remaining,
                deadline_monotonic=deadline,
            )
            ticket = attempt.ticket
            if ticket is None:
                if attempt.error is not None and isinstance(attempt.error, TimeoutError):
                    self._record_deadline_skip("poll dropped: encoder poll deadline expired before write")
                    return PollAttempt(
                        requested_at,
                        reason="tx_deadline",
                        detail=attempt.detail,
                        error=attempt.error,
                    )
                if attempt.error is not None:
                    with self._state_lock:
                        self._encoder_poll.errors += 1
                        self._encoder_poll.last_error = attempt.detail
                    return PollAttempt(
                        requested_at,
                        reason="write_failure",
                        detail=attempt.detail,
                        error=attempt.error,
                    )
                if attempt.reason == "write_deadline":
                    self._record_deadline_skip("poll dropped: encoder poll deadline expired before write")
                    return PollAttempt(requested_at, reason="tx_deadline", detail=attempt.detail)
                else:
                    if attempt.reason == "feedback_deadline":
                        self._record_deadline_skip("poll dropped: Encoder feedback reservation deadline expired")
                    with self._state_lock:
                        self._encoder_poll.last_error = f"poll skipped: {attempt.reason}"
                return PollAttempt(
                    requested_at,
                    reason=attempt.reason or "feedback_backpressure",
                    detail=attempt.detail,
                )
            completed_at = self._clock.monotonic_ns()
            with self._state_lock:
                self._record_write(self._encoder_poll, requested_at, started_at, completed_at)
                self._encoder_poll.last_error = None
            return PollAttempt(requested_at, ticket=ticket)
        except Exception as error:
            completed_at = self._clock.monotonic_ns()
            if isinstance(error, TimeoutError) and self._clock.monotonic() >= deadline:
                self._record_deadline_skip(f"poll dropped: {error}")
                return PollAttempt(requested_at, reason="tx_deadline", detail=str(error), error=error)
            with self._state_lock:
                self._encoder_poll.errors += 1
                self._record_write(
                    self._encoder_poll,
                    requested_at,
                    completed_at if started_at is None else started_at,
                    completed_at,
                )
                self._encoder_poll.last_error = f"{type(error).__name__}: {error}"
            return PollAttempt(
                requested_at,
                reason="write_failure",
                detail=f"{type(error).__name__}: {error}",
                error=error,
            )
        finally:
            if acquired:
                self._release_write_slot()

    def send_auto_return_config(self, frame: CanFrame, timeout: float) -> None:
        """Write one 0x01 config frame below F5 priority, without holding TX for ACK."""

        if frame.data[0] != 0x01:
            raise ValueError("auto-return scheduler accepts only 0x01 frames")
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("auto-return write timeout must be positive and finite")
        deadline = time.monotonic() + timeout
        acquired = False
        try:
            acquired = self._acquire_write_slot(
                priority="auto_return",
                timeout=timeout,
                deadline_monotonic=deadline,
            )
            if not acquired:
                raise TimeoutError("CAN TX scheduler timed out waiting for the write slot")
            remaining = max(0.0, deadline - time.monotonic())
            if remaining <= 0:
                raise TimeoutError("CAN TX scheduler exceeded the auto-return write deadline")
            self._bus.send(
                frame,
                timeout=remaining,
                deadline_monotonic=deadline,
            )
        finally:
            if acquired:
                self._release_write_slot()

    def _acquire_write_slot(
        self,
        *,
        priority: str,
        timeout: float,
        deadline_monotonic: float | None = None,
    ) -> bool:
        """Arbitrate a bounded physical write slot: F5, 0x01, then discardable poll."""

        wait_deadline = (
            time.monotonic() + timeout
            if deadline_monotonic is None
            else deadline_monotonic
        )
        with self._write_condition:
            if priority == "position":
                self._position_waiters += 1
            elif priority == "auto_return":
                self._auto_return_waiters += 1
            try:
                while True:
                    higher_priority_waiting = (
                        self._position_waiters > 0 if priority != "position" else self._position_waiters > 1
                    )
                    eligible = (
                        priority == "position"
                        or (priority == "auto_return" and not higher_priority_waiting)
                        or (
                            priority == "poll"
                            and not higher_priority_waiting
                            and self._auto_return_waiters == 0
                        )
                    )
                    if eligible and self._write_lock.acquire(blocking=False):
                        return True
                    if priority == "poll":
                        return False
                    remaining = wait_deadline - time.monotonic()
                    if remaining <= 0:
                        return False
                    self._write_condition.wait(timeout=remaining)
            finally:
                if priority == "position":
                    self._position_waiters -= 1
                elif priority == "auto_return":
                    self._auto_return_waiters -= 1
                self._write_condition.notify_all()

    def _release_write_slot(self) -> None:
        self._write_lock.release()
        with self._write_condition:
            self._write_condition.notify_all()

    def snapshot(self) -> CanTxSnapshot:
        with self._state_lock:
            return CanTxSnapshot(
                position=self._position.snapshot(),
                encoder_poll=self._encoder_poll.snapshot(),
            )

    def _record_deadline_skip(self, message: str) -> None:
        with self._state_lock:
            self._encoder_poll.skipped_deadline += 1
            self._encoder_poll.last_error = message

    @staticmethod
    def _record_write(state: _OperationState, requested_at: int, started_at: int, completed_at: int) -> None:
        state.count += 1
        state.requested_at_ns = requested_at
        state.started_at_ns = started_at
        state.completed_at_ns = completed_at
        state.duration_ms = (completed_at - started_at) / 1_000_000
        state.queue_wait_ms = (started_at - requested_at) / 1_000_000
