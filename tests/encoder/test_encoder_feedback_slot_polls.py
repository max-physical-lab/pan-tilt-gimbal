"""Slot polls: queries the F5 pacer writes with a grid slot's F5 frames, answered in wire order (encoder_poll_hz)."""

from __future__ import annotations

import pytest
from encoder.encoder_feedback_support import FakeCanBus, FakeMonotonicClock, _encoder_reply, _mark_disable_acknowledged_for_poll_test
from gimbalctl.encoder.feedback import EncoderFeedback
from gimbalctl.encoder.feedback_models import SLOT_POLL_PIPELINE_MAX, SLOT_POLL_REPLY_WINDOW_SECONDS

MS = 1_000_000
SLOT_NS = 2 * MS


@pytest.fixture
def feedback():
    clock = FakeMonotonicClock(100.0)
    bus = FakeCanBus()
    bus.respond_to_poll = False
    service = EncoderFeedback(bus, receive_timeout=0.003, monotonic=clock.monotonic)
    service.start()
    _mark_disable_acknowledged_for_poll_test(service)
    service.clock = clock  # type: ignore[attr-defined]
    try:
        yield service
    finally:
        service.close(auto_return_disable_required=False)


def wire_ns(feedback, offset_ms: float) -> int:
    return int(feedback.clock.now * 1_000_000_000) + round(offset_ms * MS)


def reserve(feedback, offset_ms: float, node_id: int = 1):
    wire = wire_ns(feedback, offset_ms)
    attempt = feedback.reserve_poll(node_id, wire_deadline_ns=wire, next_f5_deadline_ns=wire + SLOT_NS)
    return attempt, wire


def reply(feedback, node_id: int, at_offset_ms: float, counts: int = 1000) -> None:
    feedback._on_encoder_frame(_encoder_reply(node_id, counts), feedback.clock.now + at_offset_ms / 1000)


def test_a_reply_after_the_wire_time_is_the_slot_polls_sample_with_its_round_trip_and_margin(feedback) -> None:
    attempt, wire = reserve(feedback, 1.0)
    ticket = attempt.ticket
    assert ticket is not None and ticket.slot and ticket.requested_at_monotonic_ns == wire
    assert feedback.confirm_poll_sent(ticket, wire + 40_000)  # the pacer's real write time refines the request time
    reply(feedback, 1, at_offset_ms=2.5)
    sample = feedback.latest(1)
    assert sample.source == "poll" and sample.request_sequence == ticket.request_sequence
    assert sample.poll_requested_at_monotonic_ns == wire + 40_000
    fields = sample.poll_trace_fields()
    assert fields["poll_rtt_ms"] == pytest.approx(1.46, abs=0.001)  # 2.5 ms reply, minus 1 ms to the deadline, minus 40 us
    assert fields["reply_to_next_f5_margin_ms"] == pytest.approx(0.5, abs=0.001)  # next F5 due at +3 ms
    assert "poll_outstanding" not in fields
    metrics = feedback.metrics().axes[1]
    assert (metrics.poll_requests, metrics.poll_responses, metrics.poll_ambiguous_replies) == (1, 1, 0)


def test_a_late_confirmation_does_not_rewrite_a_ticket_the_reply_already_claimed(feedback) -> None:
    attempt, wire = reserve(feedback, 1.0)
    reply(feedback, 1, at_offset_ms=2.0)
    assert feedback.confirm_poll_sent(attempt.ticket, wire + 40_000) is False
    assert feedback.latest(1).poll_requested_at_monotonic_ns == wire  # keeps the deadline: the receipt came too late to know better


def test_a_frame_before_any_slot_poll_is_on_the_wire_answers_none_of_them(feedback) -> None:
    attempt, _wire = reserve(feedback, 5.0)
    reply(feedback, 1, at_offset_ms=1.0)
    assert feedback.latest(1).source == "unsolicited"
    reply(feedback, 1, at_offset_ms=6.0)
    assert feedback.latest(1).source == "poll" and feedback.latest(1).request_sequence == attempt.ticket.request_sequence


def test_pipelined_polls_are_answered_in_wire_order_and_a_double_wait_is_counted(feedback) -> None:
    first, _ = reserve(feedback, 1.0)
    second, _ = reserve(feedback, 3.0)
    third, _ = reserve(feedback, 5.0)
    reply(feedback, 1, at_offset_ms=2.0)  # only the first is on the wire
    reply(feedback, 1, at_offset_ms=6.0)  # the second and third are, the reply is the oldest one's
    reply(feedback, 1, at_offset_ms=7.0)
    samples = feedback.samples(1)
    assert [sample.request_sequence for sample in samples] == [
        first.ticket.request_sequence,
        second.ticket.request_sequence,
        third.ticket.request_sequence,
    ]
    assert [sample.poll_outstanding for sample in samples] == [1, 2, 1]
    assert "poll_outstanding" in samples[1].poll_trace_fields() and "poll_outstanding" not in samples[0].poll_trace_fields()
    assert feedback.metrics().axes[1].poll_ambiguous_replies == 1


def test_a_lost_reply_expires_its_ticket_after_the_window_without_quarantining_the_axis(feedback) -> None:
    lost, _ = reserve(feedback, 1.0)
    feedback.clock.advance(1.0 / 1000 + SLOT_POLL_REPLY_WINDOW_SECONDS + 0.001)
    survivor, _ = reserve(feedback, 1.0)  # reserving again expires the lost one first
    metrics = feedback.metrics().axes[1]
    assert (metrics.poll_timeouts, metrics.request_errors) == (1, 1)
    assert survivor.ticket is not None and lost.ticket.request_sequence != survivor.ticket.request_sequence
    assert feedback.request_poll_attempt(1).reason != "response_quarantine"


def test_cancelling_a_poll_that_never_reached_the_wire_leaves_no_trace_but_its_counter(feedback) -> None:
    attempt, _ = reserve(feedback, 1.0)
    assert feedback.cancel_poll(attempt.ticket) is True
    assert feedback.cancel_poll(attempt.ticket) is False
    reply(feedback, 1, at_offset_ms=2.0)
    assert feedback.latest(1).source == "unsolicited"
    metrics = feedback.metrics().axes[1]
    assert (metrics.poll_requests, metrics.poll_slots_cancelled, metrics.request_errors, metrics.poll_timeouts) == (0, 1, 0, 0)

    failed, _ = reserve(feedback, 4.0)
    assert feedback.cancel_poll(failed.ticket, error=True)
    assert feedback.metrics().axes[1].request_errors == 1


def test_timer_and_slot_polls_never_run_at_once_on_an_axis(feedback) -> None:
    assert reserve(feedback, 1.0)[0].ticket is not None
    assert feedback.request_poll_attempt(1).reason == "slot_polling"  # a second talker would confuse the pairing
    assert feedback.request_poll_attempt(2).ticket is not None  # the other axis is not polled on the grid
    reply(feedback, 1, at_offset_ms=2.0)
    assert feedback.request_poll_attempt(1).reason == "slot_polling"  # and it keeps standing aside through the hand-off
    feedback.clock.advance(0.2)
    assert feedback.request_poll_attempt(1).ticket is not None
    refused, _ = reserve(feedback, 1.0)
    assert refused.reason == "response_pending"  # a timer poll is outstanding: a slot poll is skipped, not queued behind it
    assert feedback.metrics().axes[1].poll_slots_skipped == 1


def test_a_slot_poll_is_refused_where_a_reply_could_not_be_attributed(feedback) -> None:
    with feedback._condition:
        feedback._axis_state[1].auto_return_state = "enabled"
    assert reserve(feedback, 1.0)[0].reason == "auto_return_backpressure"
    with feedback._condition:
        feedback._axis_state[1].auto_return_state = "disabled"
        feedback._axis_state[1].poll_quarantine_until = feedback.clock.now + 1
    assert reserve(feedback, 1.0)[0].reason == "response_quarantine"
    assert feedback.metrics().axes[1].poll_slots_skipped == 2


def test_the_slot_pipeline_is_bounded(feedback) -> None:
    for index in range(SLOT_POLL_PIPELINE_MAX):
        assert reserve(feedback, 1.0 + index * 0.001)[0].ticket is not None
    assert reserve(feedback, 100.0)[0].reason == "slot_pipeline_full"


def test_silence_is_counted_from_the_first_confirmed_poll_nobody_answered(feedback) -> None:
    now = feedback.clock.now
    assert feedback.poll_silence(1, now) is None
    attempt, wire = reserve(feedback, 1.0)
    assert feedback.poll_silence(1, now + 0.01) is None  # reserved, not known to be on the wire
    feedback.confirm_poll_sent(attempt.ticket, wire + 40_000)
    assert feedback.poll_silence(1, now) is None  # not yet due
    for _ in range(14):  # a poll every 5 ms for 70 ms, none answered; each expires 25 ms after it was due
        feedback.clock.advance(0.005)
        again, again_wire = reserve(feedback, 1.0)
        feedback.confirm_poll_sent(again.ticket, again_wire + 40_000)
    silence = feedback.poll_silence(1, feedback.clock.now + 0.002)
    assert silence == pytest.approx(0.072 - 0.00104, abs=0.0005)  # counted from the first query, not the oldest live ticket
    reply(feedback, 1, at_offset_ms=3.0)
    assert feedback.poll_silence(1, feedback.clock.now + 0.05) is None  # any frame from the axis ends the silence


def test_silence_of_a_finished_path_is_not_charged_to_the_next_one(feedback) -> None:
    attempt, wire = reserve(feedback, 1.0)
    feedback.confirm_poll_sent(attempt.ticket, wire)
    feedback.clock.advance(1.0)  # the path ended with its last query unanswered; nothing is polled for a second
    assert feedback.poll_silence(1, feedback.clock.now) is None
    again, again_wire = reserve(feedback, 1.0)
    assert again.ticket is not None
    feedback.confirm_poll_sent(again.ticket, again_wire)
    assert feedback.poll_silence(1, feedback.clock.now + 0.01) == pytest.approx(0.009, abs=0.001)


def test_timer_polls_count_as_silence_when_two_in_a_row_get_no_reply(feedback) -> None:
    def ask_in_vain() -> None:
        assert feedback.reserve_poll(1).ticket is not None
        feedback.clock.advance(0.26)  # no reply inside the window: the axis is then held for as long again
        silences.append(feedback.poll_silence(1, feedback.clock.now))
        feedback.clock.advance(0.26)

    silences: list[float | None] = []
    ask_in_vain()
    ask_in_vain()
    assert silences == [None, pytest.approx(0.78)]  # one lost frame is no silence
    feedback.clock.advance(1.0)
    ask_in_vain()
    assert silences[-1] is None  # another path: it starts counting anew


def test_poll_mode_reports_who_is_polling(feedback) -> None:
    assert feedback.metrics().axes[1].poll_mode == "timer"
    reserve(feedback, 1.0)
    assert feedback.metrics().axes[1].poll_mode == "slot"
    assert feedback.metrics().axes[2].poll_mode == "timer"
