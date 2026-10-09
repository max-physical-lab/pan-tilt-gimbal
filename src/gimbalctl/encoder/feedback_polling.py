"""Poll request submission and ticket lifecycle management."""

from __future__ import annotations

import math
from dataclasses import dataclass

from gimbalctl.can.codec import mks_command
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.can.frames import CanFrame
from gimbalctl.encoder.feedback_models import ENCODER_PARAMETER_CODE, PollAttempt, PollTicket


@dataclass
class _PendingPoll:
    ticket: PollTicket
    cancelled: bool = False


class EncoderFeedbackPollMixin:
    """Poll request handling and ticket lifecycle."""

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
