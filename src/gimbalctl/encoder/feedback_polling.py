"""Poll request submission and ticket lifecycle management.

A 0x35 query is a ticket: reserved (the state allows a reply to be attributed), sent, then answered or cancelled. Two kinds
share that lifecycle.

* A timer poll is requested by whoever wants a sample now (``request_poll_attempt`` is reserve plus send). At most one is
  outstanding per axis, so the next 0x35 frame is its reply.
* A slot poll is reserved by the F5 stream when it plans a slot, for the wire time the pacer will write it at (up to the
  planning horizon ahead), and written by the pacer child right behind the slot's F5 frames. Several are therefore
  outstanding per axis, in wire order; the servo answers each in order, so a reply belongs to the oldest one that was on
  the wire when it arrived. Replies that arrive with an earlier poll still unanswered are counted (``poll_outstanding``)
  so that a lost reply, which shifts the pairing by one, is visible instead of silently skewing the round trip.

``confirm_poll_sent`` and ``cancel_poll`` are what the stream does with the pacer's receipts; a cancelled ticket was never
on the wire, so it triggers no quarantine.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from gimbalctl.can.codec import mks_command
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.can.frames import CanFrame
from gimbalctl.encoder.feedback_models import (
    ENCODER_PARAMETER_CODE,
    SLOT_POLL_HANDOFF_SECONDS,
    SLOT_POLL_PIPELINE_MAX,
    SLOT_POLL_REPLY_WINDOW_SECONDS,
    TIMER_POLL_PAUSE_SECONDS,
    TIMER_POLLS_UNANSWERED,
    PollAttempt,
    PollTicket,
)

# The stream reserves up to a dozen polls per planning pass, between F5 frames it must not delay: a contended lock costs
# that poll (counted as skipped), never more than this much planning time.
_SLOT_RESERVE_LOCK_SECONDS = 0.0005
_SLOT_REPLY_WINDOW_NS = round(SLOT_POLL_REPLY_WINDOW_SECONDS * 1_000_000_000)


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

        attempt, pending_poll = self._reserve_timer_poll(node_id, axis, deadline_monotonic)
        if pending_poll is None:
            return attempt
        attempted_at_ns = attempt.attempted_at_monotonic_ns
        ticket = attempt.ticket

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

    # -- reservation ---------------------------------------------------------------------------------------------

    def reserve_poll(
        self,
        node_id: int,
        *,
        write_timeout: float = 0.02,
        deadline_monotonic: float | None = None,
        wire_deadline_ns: int | None = None,
        next_f5_deadline_ns: int | None = None,
    ) -> PollAttempt:
        """Check that a reply to a 0x35 query could be attributed and hang the ticket for it; send nothing.

        Without ``wire_deadline_ns`` this is the timer poll's reservation (one outstanding per axis). With it, the ticket is a
        slot poll: ``wire_deadline_ns`` is when the pacer is to write it and ``next_f5_deadline_ns`` when the node's next F5
        frame is due, both in the monotonic clock this service uses. A refused slot poll skips only itself: the stream never
        holds back an F5 frame for it.
        """

        axis = self._axis_for_node(node_id)
        if wire_deadline_ns is not None:
            return self._reserve_slot_poll(node_id, axis, wire_deadline_ns, next_f5_deadline_ns)
        if not math.isfinite(write_timeout) or write_timeout <= 0:
            raise ValueError("write_timeout must be positive and finite")
        if deadline_monotonic is None:
            deadline_monotonic = self._monotonic() + write_timeout
        return self._reserve_timer_poll(node_id, axis, deadline_monotonic)[0]

    def _reserve_timer_poll(
        self, node_id: int, axis: int, deadline_monotonic: float
    ) -> tuple[PollAttempt, _PendingPoll | None]:
        request_started = self._monotonic()
        attempted_at_ns = int(request_started * 1_000_000_000)
        remaining = deadline_monotonic - request_started
        if remaining <= 0 or not self._condition.acquire(timeout=remaining):
            return PollAttempt(attempted_at_ns, reason="feedback_deadline"), None
        try:
            now = self._monotonic()
            if now >= deadline_monotonic:
                return PollAttempt(attempted_at_ns, reason="feedback_deadline"), None
            if not self._started or self._closing:
                raise GimbalCanError("encoder feedback service is not running")
            state = self._axis_state[axis]
            self._expire_poll_locked(state, now)
            refusal = self._poll_refusal_locked(state, now)
            if refusal is not None:
                return PollAttempt(attempted_at_ns, reason=refusal[0], detail=refusal[1]), None
            if state.slot.polls or now < state.slot.hold_until:
                # The pacer polls this axis on its F5 grid: a second, unsynchronised query would add the very sender
                # the grid exists to avoid, and its reply could not be told from a slot poll's.
                return PollAttempt(attempted_at_ns, reason="slot_polling"), None
            if state.pending_poll is not None:
                state.backpressure_events += 1
                return PollAttempt(attempted_at_ns, reason="response_pending"), None
            if now > state.timer_reserved_at + TIMER_POLL_PAUSE_SECONDS:
                state.timer_unanswered = 0  # a new stretch of polling: the last path's silence is not this one's
            state.timer_reserved_at = now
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
            return PollAttempt(attempted_at_ns, ticket=ticket), pending_poll
        finally:
            self._condition.release()

    def _reserve_slot_poll(
        self, node_id: int, axis: int, wire_deadline_ns: int, next_f5_deadline_ns: int | None
    ) -> PollAttempt:
        if isinstance(wire_deadline_ns, bool) or not isinstance(wire_deadline_ns, int):
            raise ValueError("wire_deadline_ns must be an integer")
        attempted_at_ns = int(self._monotonic() * 1_000_000_000)
        if not self._condition.acquire(timeout=_SLOT_RESERVE_LOCK_SECONDS):
            return PollAttempt(attempted_at_ns, reason="feedback_deadline")
        try:
            if not self._started or self._closing:
                raise GimbalCanError("encoder feedback service is not running")
            state = self._axis_state[axis]
            now = self._monotonic()
            self._expire_poll_locked(state, now)
            refusal = self._poll_refusal_locked(state, now)
            if refusal is None and state.pending_poll is not None:
                refusal = ("response_pending", None)  # a timer poll is still outstanding: its reply must not be confused
            if refusal is None and len(state.slot.polls) >= SLOT_POLL_PIPELINE_MAX:
                refusal = ("slot_pipeline_full", None)
            if refusal is not None:
                state.slot.skipped += 1
                return PollAttempt(attempted_at_ns, reason=refusal[0], detail=refusal[1])
            state.poll_sequence += 1
            ticket = PollTicket(
                node_id,
                state.poll_sequence,
                wire_deadline_ns / 1_000_000_000,
                wire_deadline_ns,
                next_f5_deadline_ns,
                True,
            )
            slot, wire_seconds = state.slot, wire_deadline_ns / 1_000_000_000
            if not slot.polls and wire_seconds > slot.hold_until:
                slot.unanswered_since = None  # a new stretch of polling: the last path's silence is not this one's
            slot.polls.append(ticket)
            state.poll_requests += 1
            slot.hold_until = max(slot.hold_until, wire_seconds + SLOT_POLL_HANDOFF_SECONDS)
            return PollAttempt(attempted_at_ns, ticket=ticket)
        finally:
            self._condition.release()

    def poll_silence(self, node_id: int, now: float) -> float | None:
        """Seconds a polled axis has been sent queries without sending anything back; None when it is not in that state.

        Timer polls go out one at a time and yield to the F5 frames, so a single lost reply already leaves a long gap: they
        count once ``TIMER_POLLS_UNANSWERED`` of them in a row got no reply.

        The receive-path watchdog judges this: an axis whose queries go out and whose bus stays silent has a dead receive path
        or a stuck drive, whichever the F5 writes (which only reach the adapter's buffer) claim.
        """

        with self._condition:
            state = self._axis_state[self._axis_for_node(node_id)]
            self._expire_poll_locked(state, now)
            slot = state.slot
            if slot.polls or now < slot.hold_until:
                since = slot.unanswered_since
            else:
                since = state.timer_unanswered_since if state.timer_unanswered >= TIMER_POLLS_UNANSWERED else None
        return None if since is None or now <= since else now - since

    def _poll_refusal_locked(self, state, now: float) -> tuple[str, str | None] | None:
        """The reason no poll may be reserved for this axis now (shared by both kinds), or None."""

        if state.auto_return_state != "disabled":
            state.backpressure_events += 1
            state.last_error = f"poll rejected while auto-return state is {state.auto_return_state}"
            return "auto_return_backpressure", state.auto_return_state
        if now < state.auto_return_drain_until:
            state.backpressure_events += 1
            state.last_error = "poll rejected while draining encoder auto-return frames"
            return "auto_return_drain", None
        if now < state.poll_quarantine_until:
            state.backpressure_events += 1
            return "response_quarantine", None
        return None

    # -- what the pacer's receipts do to a ticket ----------------------------------------------------------------

    def confirm_poll_sent(self, ticket: PollTicket, write_started_ns: int) -> bool:
        """The pacer wrote the query at ``write_started_ns``: take that as its request time while it still waits for its reply.

        Returns False when the reply (or the reply window) got to the ticket first; its sample then keeps the deadline.
        """

        axis = self._axis_for_node(ticket.node_id)
        with self._condition:
            state = self._axis_state[axis]
            if ticket.slot:
                for index, held in enumerate(state.slot.polls):
                    if held.request_sequence == ticket.request_sequence:
                        state.slot.polls[index] = replace(
                            held,
                            requested_at_monotonic=write_started_ns / 1_000_000_000,
                            requested_at_monotonic_ns=write_started_ns,
                        )
                        if state.slot.unanswered_since is None:
                            # On the wire and not answered yet: the axis' silence is counted from here.
                            state.slot.unanswered_since = write_started_ns / 1_000_000_000
                        return True
                return False
            pending = state.pending_poll
            if pending is None or pending.ticket.request_sequence != ticket.request_sequence:
                return False
            pending.ticket = replace(
                pending.ticket,
                requested_at_monotonic=write_started_ns / 1_000_000_000,
                requested_at_monotonic_ns=write_started_ns,
            )
            return True

    def cancel_poll(self, ticket: PollTicket, *, error: bool = False) -> bool:
        """The query never reached the wire (fenced, or its write failed): free the ticket without a quarantine.

        ``error`` counts a failed write as a request error. Returns False when the ticket was already gone.
        """

        axis = self._axis_for_node(ticket.node_id)
        with self._condition:
            state = self._axis_state[axis]
            if ticket.slot:
                for held in state.slot.polls:
                    if held.request_sequence == ticket.request_sequence:
                        state.slot.polls.remove(held)
                        state.slot.cancelled += 1
                        break
                else:
                    return False
            else:
                pending = state.pending_poll
                if pending is None or pending.ticket.request_sequence != ticket.request_sequence:
                    return False
                state.pending_poll = None
            state.poll_requests = max(0, state.poll_requests - 1)
            if error:
                state.request_errors += 1
                state.last_error = "poll write failed in the F5 pacer"
            return True

    def _expire_slot_polls_locked(self, state, now: float) -> None:
        polls = state.slot.polls
        if not polls:
            return
        limit_ns = round(now * 1_000_000_000) - _SLOT_REPLY_WINDOW_NS
        while polls and polls[0].requested_at_monotonic_ns < limit_ns:
            polls.popleft()
            state.poll_timeouts += 1
            state.request_errors += 1
            state.last_error = f"slot poll reply timed out after {SLOT_POLL_REPLY_WINDOW_SECONDS:.3f}s"

    def _claim_slot_poll_locked(self, state, received_at: float) -> tuple[PollTicket | None, int]:
        """The slot poll a reply received at ``received_at`` answers, and how many were waiting for one (0: none was due).

        The caller has expired the polls the reply window gave up on (``_expire_poll_locked``).
        """

        received_ns = round(received_at * 1_000_000_000)
        waiting = 0
        for ticket in state.slot.polls:
            if ticket.requested_at_monotonic_ns > received_ns:
                break
            waiting += 1
        if not waiting:
            return None, 0
        if waiting > 1:
            state.slot.ambiguous += 1
        return state.slot.polls.popleft(), waiting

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
