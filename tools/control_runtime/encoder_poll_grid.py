"""Encoder polling while a position path runs: slot polls on the F5 grid, and the timer polls they stand in for.

A free-running servo (0x35 auto-return) shares its CAN ID with the host's F5 frames and talks whenever it likes; the host
has to be the only talker. A path started with ``encoder_poll_hz`` therefore asks for the encoder itself: the F5 pacer
writes each query with the F5 frames of a grid slot (``f5_pacer_stream``), the servo answers once, and the reply is an
ordinary encoder sample (source ``poll``) for every consumer of the feedback ring. ``FeedbackSlotPolls`` is the
stream's port to the live owner's ``EncoderFeedback``, which owns the tickets and decides whether a reply could be
attributed ("reserve it, or skip this poll").

Without ``encoder_poll_hz`` the loop keeps polling from a timer (``poll_on_timer``), as before.
"""

from __future__ import annotations

import time
from collections.abc import Callable, Iterable

from control_runtime.state_constants import (
    ENCODER_FEEDBACK_POLL_INTERVAL_SECONDS,
    ENCODER_POLL_MIN_HZ,
    EXPERIMENT_CAN_WRITE_TIMEOUT,
)
from gimbalctl.can.codec import encode_slcan, mks_command
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.can.frames import CanFrame
from gimbalctl.can.owner_runtime import CanOwnerRuntime, encoder_poll_write_budget_seconds
from gimbalctl.encoder.feedback import EncoderFeedback
from gimbalctl.encoder.feedback_models import ENCODER_PARAMETER_CODE, PollTicket


def poll_every_slots(encoder_poll_hz: int, update_rate_hz: int) -> int:
    """How many grid slots lie between two slot polls; ValueError unless ``encoder_poll_hz`` is a whole divisor of the rate."""

    if isinstance(encoder_poll_hz, bool) or not isinstance(encoder_poll_hz, int):
        raise ValueError("encoder_poll_hz must be an integer")
    if not ENCODER_POLL_MIN_HZ <= encoder_poll_hz <= update_rate_hz:
        raise ValueError(f"encoder_poll_hz must be between {ENCODER_POLL_MIN_HZ} Hz and update_rate_hz ({update_rate_hz})")
    if update_rate_hz % encoder_poll_hz:
        raise ValueError(f"encoder_poll_hz must divide update_rate_hz ({update_rate_hz}): one poll every whole number of slots")
    return update_rate_hz // encoder_poll_hz


class FeedbackSlotPolls:
    """``SlotPollPort`` over whichever CAN owner is live: a handle is the feedback service that issued the ticket and the
    ticket, so a ticket can never be confused with one of a replacement owner."""

    def __init__(self, current_owner: Callable[[], CanOwnerRuntime | None]) -> None:
        self._current_owner = current_owner
        self._queries: dict[int, bytes] = {}

    def reserve(
        self, node_id: int, *, wire_deadline_ns: int, next_f5_deadline_ns: int
    ) -> tuple[tuple[EncoderFeedback, PollTicket], bytes] | None:
        owner = self._current_owner()
        if owner is None or not owner.running:
            return None
        feedback = owner.encoder_feedback
        attempt = feedback.reserve_poll(
            node_id, wire_deadline_ns=wire_deadline_ns, next_f5_deadline_ns=next_f5_deadline_ns
        )
        if attempt.ticket is None:
            return None
        query = self._queries.get(node_id)
        if query is None:
            query = self._queries[node_id] = encode_slcan(CanFrame(node_id, mks_command(node_id, ENCODER_PARAMETER_CODE)))
        return (feedback, attempt.ticket), query

    def confirm(self, handle: tuple[EncoderFeedback, PollTicket], write_started_ns: int) -> None:
        feedback, ticket = handle
        feedback.confirm_poll_sent(ticket, write_started_ns)

    def cancel(self, handle: tuple[EncoderFeedback, PollTicket], *, error: bool) -> None:
        feedback, ticket = handle
        feedback.cancel_poll(ticket, error=error)


def poll_on_timer(
    owner: CanOwnerRuntime,
    axes: Iterable[int],
    *,
    period_seconds: float,
    next_deadline: float,
) -> None:
    """Request the next 0x35 sample of each axis, after the newest F5 writes.

    Requests have one in-flight slot per axis. Poll writes are low priority and receive only a fraction of the slack before
    the next F5. If the budget is exhausted, skip/coalesce the query. An axis the pacer polls on its grid is refused by the
    feedback service (one kind of poll at a time), so this stays safe to call for every axis.
    """

    axes = sorted(axes)
    started_at = time.monotonic()
    write_budget = encoder_poll_write_budget_seconds(
        motion_period_seconds=period_seconds,
        seconds_until_next_tick=max(0.0, next_deadline + period_seconds - started_at),
        due_axis_count=len(axes),
    )
    if write_budget <= 0:
        return
    batch_deadline = started_at + write_budget * len(axes)
    for node_id in axes:
        try:
            owner.request_encoder_poll_if_due(
                node_id,
                interval_seconds=ENCODER_FEEDBACK_POLL_INTERVAL_SECONDS,
                write_timeout=min(EXPERIMENT_CAN_WRITE_TIMEOUT, write_budget),
                deadline_monotonic=min(
                    batch_deadline, time.monotonic() + min(EXPERIMENT_CAN_WRITE_TIMEOUT, write_budget)
                ),
            )
        except (GimbalCanError, OSError, TimeoutError, ValueError):
            # F5 remains authoritative; polling is best effort.
            continue
