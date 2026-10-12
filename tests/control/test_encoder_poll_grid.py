"""encoder_poll_hz validation, the stream's port to the live owner, and the timer polls the loop keeps for everything else."""

from __future__ import annotations

import time
from types import SimpleNamespace

import pytest
from control_runtime.encoder_poll_grid import FeedbackSlotPolls, poll_every_slots, poll_on_timer
from encoder.encoder_feedback_support import FakeCanBus, _mark_disable_acknowledged_for_poll_test
from gimbalctl.can.codec import encode_slcan, mks_command
from gimbalctl.can.frames import CanFrame
from gimbalctl.encoder.feedback import EncoderFeedback


@pytest.mark.parametrize(
    ("poll_hz", "rate_hz", "every"),
    [(50, 100, 2), (100, 200, 2), (50, 200, 4), (250, 500, 2), (100, 500, 5), (500, 500, 1), (125, 500, 4)],
)
def test_the_poll_rate_is_a_whole_number_of_slots_between_the_floor_and_the_update_rate(poll_hz, rate_hz, every) -> None:
    assert poll_every_slots(poll_hz, rate_hz) == every


@pytest.mark.parametrize(
    ("poll_hz", "rate_hz", "message"),
    [
        (150, 200, "divide"),
        (30, 200, "between 50"),
        (400, 200, "between 50"),
        (0, 200, "between 50"),
        (True, 200, "integer"),
        (100.0, 200, "integer"),
        ("100", 200, "integer"),
    ],
)
def test_a_poll_rate_off_the_grid_is_refused(poll_hz, rate_hz, message) -> None:
    with pytest.raises(ValueError, match=message):
        poll_every_slots(poll_hz, rate_hz)


def live_owner():
    bus = FakeCanBus()
    bus.respond_to_poll = False
    feedback = EncoderFeedback(bus, receive_timeout=0.003)
    feedback.start()
    _mark_disable_acknowledged_for_poll_test(feedback)
    return SimpleNamespace(running=True, encoder_feedback=feedback, bus=bus), feedback, bus


def test_the_port_reserves_a_ticket_and_hands_back_the_exact_bytes_of_a_timer_poll() -> None:
    owner, feedback, bus = live_owner()
    try:
        port = FeedbackSlotPolls(lambda: owner)
        wire = time.monotonic_ns() + 3_000_000
        handle, query = port.reserve(2, wire_deadline_ns=wire, next_f5_deadline_ns=wire + 2_000_000)
        assert query == encode_slcan(CanFrame(2, mks_command(2, 0x35)))  # what bus.send(...) writes for a timer poll
        assert query == b"t002" + b"2" + b"35" + f"{(2 + 0x35) & 0xFF:02X}".encode() + b"\r"
        ticket = handle[1]
        assert ticket.slot and ticket.node_id == 2 and ticket.next_f5_deadline_ns == wire + 2_000_000
        port.confirm(handle, wire + 50_000)
        assert feedback.metrics().axes[2].poll_mode == "slot"
        port.cancel(handle, error=False)
        assert feedback.metrics().axes[2].poll_slots_cancelled == 1
        assert bus.sent == []  # reserving and settling tickets never writes: the pacer does
    finally:
        feedback.close(auto_return_disable_required=False)


def test_the_port_skips_when_there_is_no_live_owner_or_the_feedback_refuses() -> None:
    owner, feedback, _bus = live_owner()
    try:
        wire = time.monotonic_ns()
        assert FeedbackSlotPolls(lambda: None).reserve(1, wire_deadline_ns=wire, next_f5_deadline_ns=wire + 1) is None
        owner.running = False
        assert FeedbackSlotPolls(lambda: owner).reserve(1, wire_deadline_ns=wire, next_f5_deadline_ns=wire + 1) is None
        owner.running = True
        with feedback._condition:
            feedback._axis_state[1].auto_return_state = "enabled"
        assert FeedbackSlotPolls(lambda: owner).reserve(1, wire_deadline_ns=wire, next_f5_deadline_ns=wire + 1) is None
    finally:
        feedback.close(auto_return_disable_required=False)


def test_a_handle_stays_with_the_feedback_service_that_issued_it() -> None:
    first, first_feedback, _ = live_owner()
    second, second_feedback, _ = live_owner()
    try:
        current = [first]
        port = FeedbackSlotPolls(lambda: current[0])
        wire = time.monotonic_ns()
        stale, _query = port.reserve(1, wire_deadline_ns=wire, next_f5_deadline_ns=wire + 1)
        current[0] = second  # the bus was replaced: a new owner, tickets numbered from 1 again
        fresh, _query = port.reserve(1, wire_deadline_ns=wire, next_f5_deadline_ns=wire + 1)
        assert stale[1].request_sequence == fresh[1].request_sequence
        port.cancel(stale, error=False)  # must not cancel the new owner's ticket that happens to carry the same number
        assert second_feedback.metrics().axes[1].poll_slots_cancelled == 0
        assert first_feedback.metrics().axes[1].poll_slots_cancelled == 1
    finally:
        first_feedback.close(auto_return_disable_required=False)
        second_feedback.close(auto_return_disable_required=False)


def test_timer_polls_skip_what_the_budget_cannot_afford_and_survive_a_refusing_owner() -> None:
    requested: list[int] = []

    def request(node_id: int, **_kwargs) -> None:
        requested.append(node_id)
        if node_id == 1:
            raise OSError("write failed")  # polling is best effort: the other axis is still polled

    owner = SimpleNamespace(request_encoder_poll_if_due=request)
    now = time.monotonic()
    poll_on_timer(owner, {2, 1}, period_seconds=0.01, next_deadline=now)
    assert requested == [1, 2]
    requested.clear()
    poll_on_timer(owner, {1, 2}, period_seconds=0.01, next_deadline=now - 1.0)  # no slack before the next F5: nothing is asked
    assert requested == []
