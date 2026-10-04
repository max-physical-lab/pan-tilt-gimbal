from __future__ import annotations

from gimbalctl.stationary_encoder_capture import _PerAxisPollSchedule


class _FakeOwnerPollGuard:
    def __init__(self, last_poll_us: dict[int, int], interval_us: int) -> None:
        self.last_poll_us = dict(last_poll_us)
        self.interval_us = interval_us
        self.accepted = {node_id: 0 for node_id in last_poll_us}
        self.rate_limited = {node_id: 0 for node_id in last_poll_us}

    def request(self, node_id: int, now_us: int) -> bool:
        if now_us - self.last_poll_us[node_id] < self.interval_us:
            self.rate_limited[node_id] += 1
            return False
        self.last_poll_us[node_id] = now_us
        self.accepted[node_id] += 1
        return True


def test_two_axis_50ms_deadlines_do_not_systematically_skip_tilt() -> None:
    interval_us = 50_000
    started_us = 1_000_000
    schedule = _PerAxisPollSchedule((1, 2), interval_us=interval_us, started_us=started_us)
    owner = _FakeOwnerPollGuard({1: started_us - 25_000, 2: started_us - 24_500}, interval_us)
    now_us = started_us
    deadline_misses = {1: 0, 2: 0}

    while min(owner.accepted.values()) < 20:
        now_us = max(now_us, schedule.next_deadline_us())
        for node_id in (1, 2):
            deadline = schedule.inspect(node_id, now_us=now_us)
            if deadline is None:
                continue
            if not deadline.should_poll:
                deadline_misses[node_id] += deadline.missed_slots
                continue
            assert owner.request(node_id, now_us)
            schedule.complete_attempt(node_id, attempted_at_us=now_us)
            # Model bounded serial CAN write time between the two axes.
            now_us += 750

    assert owner.accepted == {1: 20, 2: 20}
    assert owner.rate_limited == {1: 0, 2: 0}
    assert deadline_misses == {1: 0, 2: 0}


def test_12_5ms_deadlines_are_per_axis_integer_microseconds_and_never_early() -> None:
    interval_us = 12_500
    started_us = 9_000_000
    schedule = _PerAxisPollSchedule((1, 2), interval_us=interval_us, started_us=started_us)
    due_us = started_us + interval_us

    assert schedule.inspect(1, now_us=due_us - 1) is None
    assert schedule.inspect(2, now_us=due_us - 1) is None

    pan = schedule.inspect(1, now_us=due_us)
    tilt = schedule.inspect(2, now_us=due_us)
    assert pan is not None and pan.should_poll and pan.deadline_us == due_us
    assert tilt is not None and tilt.should_poll and tilt.deadline_us == due_us
    schedule.complete_attempt(1, attempted_at_us=due_us)
    schedule.complete_attempt(2, attempted_at_us=due_us + 400)

    assert schedule.inspect(1, now_us=due_us + interval_us - 1) is None
    assert schedule.inspect(2, now_us=due_us + 400 + interval_us - 1) is None
    pan_next = schedule.inspect(1, now_us=due_us + interval_us)
    tilt_next = schedule.inspect(2, now_us=due_us + 400 + interval_us)
    assert pan_next is not None and pan_next.should_poll
    assert tilt_next is not None and tilt_next.should_poll


def test_missed_deadlines_count_and_advance_to_future_without_catch_up() -> None:
    interval_us = 12_500
    started_us = 2_000_000
    schedule = _PerAxisPollSchedule((1, 2), interval_us=interval_us, started_us=started_us)
    first_due_us = started_us + interval_us
    late_now_us = first_due_us + (3 * interval_us)

    missed = schedule.inspect(2, now_us=late_now_us)

    assert missed is not None
    assert missed.should_poll is False
    assert missed.missed_slots == 4
    assert missed.deadline_us > late_now_us
    assert schedule.inspect(2, now_us=late_now_us) is None
    assert schedule.inspect(2, now_us=missed.deadline_us) == type(missed)(
        True,
        0,
        missed.deadline_us,
        0,
    )


def test_initial_deadline_waits_out_owner_last_poll_guard() -> None:
    interval_us = 12_500
    started_us = 7_500_000
    owner = _FakeOwnerPollGuard({1: started_us - 100}, interval_us)
    schedule = _PerAxisPollSchedule((1,), interval_us=interval_us, started_us=started_us)

    assert schedule.inspect(1, now_us=started_us) is None
    first_due = schedule.inspect(1, now_us=started_us + interval_us)
    assert first_due is not None and first_due.should_poll
    assert owner.request(1, started_us + interval_us)
    assert owner.rate_limited[1] == 0
