from __future__ import annotations

import threading

import pytest

from gimbalctl.can.f5_pacer_constants import (
    F5_PACER_PLAN_AHEAD_SECONDS,
    KIND_F5,
    KIND_POLL,
    STATUS_ERROR,
    STATUS_FENCED,
    STATUS_SENT,
)
from gimbalctl.can.f5_pacer_protocol import F5PacerError, FrameReceipt, StreamFrame
from gimbalctl.can.f5_pacer_stream import PacedF5Stream, encode_setpoint
from gimbalctl.can.codec import absolute_motion_command, parse_slcan
from gimbalctl.motion.runtime import PlannedMotionRuntime
from motion.motion_runtime_support import _confirm_settled

MS = 1_000_000
PERIOD = 0.002
PERIOD_NS = 2 * MS


class FakePacer:
    def __init__(self) -> None:
        self.scheduled: list[StreamFrame] = []
        self.fences: list[int | None] = []
        self.receipts: list[FrameReceipt] = []
        self.fail_schedule = False
        self.running = True

    def schedule(self, frames: list[StreamFrame]) -> None:
        if self.fail_schedule:
            raise F5PacerError(32, "pacer gone")
        self.scheduled.extend(frames)

    def fence(self, node_id: int | None) -> None:
        self.fences.append(node_id)
        dropped = [frame for frame in self.scheduled if node_id is None or frame.node_id == node_id]
        self.receipts.extend(FrameReceipt(f.frame_id, f.node_id, STATUS_FENCED, 0, 0, kind=f.kind) for f in dropped)
        self.scheduled = [frame for frame in self.scheduled if frame not in dropped]

    def emit_until(self, now_ns: int, *, status: int = STATUS_SENT) -> list[StreamFrame]:
        due = [frame for frame in self.scheduled if frame.deadline_ns <= now_ns]
        self.scheduled = [frame for frame in self.scheduled if frame.deadline_ns > now_ns]
        for frame in due:
            started = frame.deadline_ns + 20_000
            self.receipts.append(
                FrameReceipt(frame.frame_id, frame.node_id, status, started, started + 30_000,
                             0 if status == STATUS_SENT else 5, kind=frame.kind)
            )
        return due

    def drain_receipts(self) -> list[FrameReceipt]:
        receipts, self.receipts = self.receipts, []
        return receipts


class Clock:
    def __init__(self, now_ns: int) -> None:
        self.now_ns = now_ns

    def __call__(self) -> int:
        return self.now_ns


def moving_runtime(*, now: float, axes: tuple[int, ...] = (1, 2)) -> PlannedMotionRuntime:
    runtime = PlannedMotionRuntime(update_rate_hz=500)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id, coordinate_counts=0, speed_rpm=0, minimum_angle_deg=-60, maximum_angle_deg=60, now=now
        )
    runtime.set_waypoints([{node_id: 10.0 if node_id in axes else 0.0 for node_id in (1, 2)}], now=now)
    return runtime


def make_stream(start_ns: int = 1_000_000 * MS, axes: tuple[int, ...] = (1, 2)):
    clock = Clock(start_ns)
    runtime = moving_runtime(now=start_ns / 1e9, axes=axes)
    stream = PacedF5Stream(runtime, threading.RLock(), clock_ns=clock)
    pacer = FakePacer()
    assert stream.bind(pacer) == frozenset()
    return runtime, stream, pacer, clock


def test_plan_fills_the_horizon_on_an_exact_grid_stepping_at_each_deadline() -> None:
    runtime, stream, pacer, clock = make_stream()
    stepped: list[tuple[float, float]] = []
    original = runtime.step

    def recording_step(dt: float, *, now: float):
        stepped.append((dt, now))
        return original(dt, now=now)

    runtime.step = recording_step  # type: ignore[method-assign]
    planned = stream.plan(period_seconds=PERIOD)
    deadlines = sorted({frame.deadline_ns for frame in pacer.scheduled})
    assert deadlines[0] == clock.now_ns + MS
    assert all(b - a == PERIOD_NS for a, b in zip(deadlines, deadlines[1:]))
    assert deadlines[-1] <= clock.now_ns + round(F5_PACER_PLAN_AHEAD_SECONDS * 1e9) < deadlines[-1] + PERIOD_NS
    assert [now for _dt, now in stepped] == [deadline / 1e9 for deadline in deadlines]
    assert all(dt == pytest.approx(PERIOD) for dt, _now in stepped)
    # Both axes per slot, payloads are the exact F5 frames of the planned setpoints.
    assert len(planned) == len(pacer.scheduled) == 2 * len(deadlines)
    for setpoint, frame in zip(planned, pacer.scheduled):
        assert frame.node_id == setpoint.node_id
        assert parse_slcan(frame.payload.rstrip(b"\r")) == absolute_motion_command(
            setpoint.node_id,
            speed_rpm=setpoint.speed_limit_rpm,
            acceleration=setpoint.acceleration,
            counts=setpoint.target_coordinate_counts,
        )
        assert frame.payload == encode_setpoint(setpoint)
    assert stream.inflight_nodes == frozenset({1, 2})
    axis = runtime.snapshot(now=clock.now_ns / 1e9)["axes"]["1"]
    assert axis["scheduled_tick_count"] == len(deadlines)


def test_later_passes_continue_the_grid_without_duplicates() -> None:
    _runtime, stream, pacer, clock = make_stream()
    stream.plan(period_seconds=PERIOD)
    first = sorted({frame.deadline_ns for frame in pacer.scheduled})
    clock.now_ns += 3 * MS
    stream.plan(period_seconds=PERIOD)
    deadlines = sorted({frame.deadline_ns for frame in pacer.scheduled})
    assert deadlines[: len(first)] == first
    assert all(b - a == PERIOD_NS for a, b in zip(deadlines, deadlines[1:]))
    assert len(pacer.scheduled) == 2 * len(deadlines)


def test_stall_past_the_horizon_counts_missed_slots_and_resumes_on_the_grid() -> None:
    runtime, stream, pacer, clock = make_stream()
    stream.plan(period_seconds=PERIOD)
    last = max(frame.deadline_ns for frame in pacer.scheduled)
    clock.now_ns += 150 * MS
    pacer.scheduled.clear()
    stream.plan(period_seconds=PERIOD)
    first_new = min(frame.deadline_ns for frame in pacer.scheduled)
    assert (first_new - last) % PERIOD_NS == 0
    assert first_new >= clock.now_ns + MS
    missed = (first_new - last) // PERIOD_NS - 1
    assert stream.missed_slots == missed > 0
    assert runtime.snapshot(now=clock.now_ns / 1e9)["axes"]["1"]["missed_deadline_count"] == missed


def test_sent_receipts_become_wire_timed_attempts_and_fenced_frames_none() -> None:
    runtime, stream, pacer, clock = make_stream(axes=(1,))
    stream.plan(period_seconds=PERIOD)
    first_deadline = min(frame.deadline_ns for frame in pacer.scheduled)
    emitted = pacer.emit_until(first_deadline + 2 * PERIOD_NS)
    pacer.fence(1)
    assert stream.collect_receipts() == []
    assert not stream.has_inflight()
    trace = runtime.trace_snapshot(1)["samples"]
    assert len(trace) == len(emitted) == 3
    for sample, frame in zip(trace, emitted):
        assert sample["write_timing_source"] == "can_tx_receipt"
        assert sample["write_started_monotonic_seconds"] == pytest.approx((frame.deadline_ns + 20_000) / 1e9)
        assert sample["attempt_started_monotonic_seconds"] == pytest.approx(frame.deadline_ns / 1e9)
        assert sample["can_write_duration_ms"] == pytest.approx(0.03)
    del clock


def test_error_receipts_are_recorded_and_returned() -> None:
    runtime, stream, pacer, _clock = make_stream(axes=(1,))
    stream.plan(period_seconds=PERIOD)
    pacer.emit_until(max(frame.deadline_ns for frame in pacer.scheduled), status=STATUS_ERROR)
    failures = stream.collect_receipts()
    assert failures and all(receipt.status == STATUS_ERROR for receipt in failures)
    sample = runtime.trace_snapshot(1)["samples"][0]
    assert sample["write_status"] == "write_error"
    assert runtime.snapshot()["axes"]["1"]["f5_write_error_count"] == len(failures)


def test_failed_axis_is_fenced_and_the_other_keeps_streaming() -> None:
    runtime, stream, pacer, clock = make_stream()
    runtime.deactivate_all(now=clock.now_ns / 1e9)
    for node_id in (1, 2):  # each axis brakes on its own from the speed it had
        runtime.capture_reference(
            node_id, coordinate_counts=0, speed_rpm=8, minimum_angle_deg=-60, maximum_angle_deg=60, now=clock.now_ns / 1e9
        )
    stream.plan(period_seconds=PERIOD)
    runtime.fail(2, "drive fault")
    assert stream.fence_inactive_axes() == frozenset({2})
    assert pacer.fences == [2]
    stream.collect_receipts()
    assert stream.inflight_nodes == frozenset({1})


def test_a_new_stream_never_overtakes_the_previous_streams_tail() -> None:
    runtime, stream, pacer, clock = make_stream(axes=(1,))
    stream.plan(period_seconds=PERIOD)
    tail = max(frame.deadline_ns for frame in pacer.scheduled)
    # The planner's time runs a horizon ahead of the wire, so axis 1 can leave
    # its trajectory while its last frames are still queued.
    while runtime.has_trajectory_in_progress():
        runtime.step(PERIOD, now=clock.now_ns / 1e9)
    assert stream.plan(period_seconds=PERIOD) == []
    before = len(pacer.scheduled)
    held = {node_id: runtime.hold_setpoint(node_id).target_coordinate_counts for node_id in (1, 2)}
    runtime.set_waypoints([{1: 10.0, 2: 5.0}], now=_confirm_settled(runtime, held, now=clock.now_ns / 1e9))
    stream.plan(period_seconds=PERIOD)
    # The queued tail still fills the horizon; the next pass continues after it.
    assert len(pacer.scheduled) == before
    clock.now_ns += 4 * MS
    stream.plan(period_seconds=PERIOD)
    new_deadlines = [frame.deadline_ns for frame in pacer.scheduled[before:]]
    assert new_deadlines and min(new_deadlines) == tail + PERIOD_NS


def test_rebinding_orphans_frames_of_the_lost_pacer() -> None:
    _runtime, stream, _pacer, _clock = make_stream()
    stream.plan(period_seconds=PERIOD)
    replacement = FakePacer()
    assert stream.bind(replacement) == frozenset({1, 2})
    assert not stream.has_inflight()
    assert stream.bind(replacement) == frozenset()


def test_schedule_failure_leaves_nothing_in_flight() -> None:
    _runtime, stream, pacer, _clock = make_stream()
    pacer.fail_schedule = True
    with pytest.raises(F5PacerError):
        stream.plan(period_seconds=PERIOD)
    assert not stream.has_inflight()


def test_planning_requires_a_pacer() -> None:
    runtime = moving_runtime(now=1.0)
    stream = PacedF5Stream(runtime, threading.RLock())
    with pytest.raises(RuntimeError):
        stream.plan(period_seconds=PERIOD)


def test_queued_frames_of_a_dead_pacer_fail_instead_of_holding_the_drain_barrier() -> None:
    _runtime, stream, pacer, _clock = make_stream()
    stream.plan(period_seconds=PERIOD)
    pacer.running = False
    with pytest.raises(F5PacerError, match="stopped"):
        stream.collect_receipts()


def test_overdue_receipts_fail_the_stream() -> None:
    _runtime, stream, _pacer, clock = make_stream()
    stream.plan(period_seconds=PERIOD)
    clock.now_ns += 500 * MS
    stream.collect_receipts()  # late but within the grace
    clock.now_ns += 600 * MS
    with pytest.raises(F5PacerError, match="overdue"):
        stream.collect_receipts()


def test_planning_error_midway_leaves_nothing_in_flight() -> None:
    runtime, stream, pacer, _clock = make_stream()
    original = runtime.step
    calls = []

    def failing_step(dt: float, *, now: float):
        calls.append(now)
        if len(calls) == 3:
            raise ValueError("F5 target exceeds the signed 24-bit coordinate range")
        return original(dt, now=now)

    runtime.step = failing_step  # type: ignore[method-assign]
    with pytest.raises(ValueError):
        stream.plan(period_seconds=PERIOD)
    # Exactly the frames the pacer accepted (urgent ones go out at once) stay
    # in flight; nothing planned but unsent can block the drain barrier.
    assert stream.inflight_nodes == {frame.node_id for frame in pacer.scheduled}
    pacer.emit_until(max(frame.deadline_ns for frame in pacer.scheduled))
    stream.collect_receipts()
    assert not stream.has_inflight()


def test_a_fenced_stream_does_not_charge_the_next_path_for_the_idle_time() -> None:
    runtime, stream, pacer, clock = make_stream()
    stream.plan(period_seconds=PERIOD)
    stream.fence_all()
    stream.collect_receipts()
    clock.now_ns += 60_000 * MS  # power restored a minute later
    stepped: list[float] = []
    original = runtime.step

    def recording_step(dt: float, *, now: float):
        stepped.append(dt)
        return original(dt, now=now)

    runtime.step = recording_step  # type: ignore[method-assign]
    pacer.scheduled.clear()
    stream.plan(period_seconds=PERIOD)
    assert stream.missed_slots == 0
    assert stepped and stepped[0] == pytest.approx(PERIOD)
    assert min(frame.deadline_ns for frame in pacer.scheduled) == clock.now_ns + MS


def test_frames_due_soon_are_sent_before_the_rest_of_the_horizon_is_planned() -> None:
    runtime, stream, pacer, clock = make_stream()
    original = runtime.step
    batches: list[list[int]] = []
    original_schedule = pacer.schedule

    def slow_step(dt: float, *, now: float):
        clock.now_ns += MS // 2  # a Pi plans one slot in about half a millisecond
        return original(dt, now=now)

    def recording_schedule(frames):
        batches.append(sorted({frame.deadline_ns for frame in frames}))
        assert min(frame.deadline_ns for frame in frames) > clock.now_ns, "frame submitted after its deadline"
        original_schedule(frames)

    runtime.step = slow_step  # type: ignore[method-assign]
    pacer.schedule = recording_schedule  # type: ignore[method-assign]
    stream.plan(period_seconds=PERIOD)
    assert len(batches) > 1 and len(batches[0]) == 1
    deadlines = [deadline for batch in batches for deadline in batch]
    assert deadlines == sorted(deadlines) and len(set(deadlines)) == len(deadlines)


# -- slot polling -------------------------------------------------------------------------------------------------------

QUERY = b"t00122A2\r"


class FakePollPort:
    def __init__(self) -> None:
        self.reserved: list[tuple[int, int, int, int]] = []  # handle, node, wire deadline, next F5 deadline
        self.confirmed: list[tuple[int, int]] = []
        self.cancelled: list[tuple[int, bool]] = []
        self.refused_nodes: set[int] = set()
        self.raising_nodes: set[int] = set()

    def reserve(self, node_id: int, *, wire_deadline_ns: int, next_f5_deadline_ns: int):
        if node_id in self.raising_nodes:
            raise RuntimeError("feedback service is not running")
        if node_id in self.refused_nodes:
            return None
        handle = len(self.reserved)
        self.reserved.append((handle, node_id, wire_deadline_ns, next_f5_deadline_ns))
        return handle, QUERY

    def confirm(self, handle: int, write_started_ns: int) -> None:
        self.confirmed.append((handle, write_started_ns))

    def cancel(self, handle: int, *, error: bool) -> None:
        self.cancelled.append((handle, error))


def polling_stream(every: int, **kwargs):
    runtime, stream, pacer, clock = make_stream(**kwargs)
    port = FakePollPort()
    stream.arm_slot_polls(port, every=every)
    return runtime, stream, pacer, clock, port


def by_deadline(frames: list[StreamFrame]) -> dict[int, list[StreamFrame]]:
    slots: dict[int, list[StreamFrame]] = {}
    for frame in frames:
        slots.setdefault(frame.deadline_ns, []).append(frame)
    return slots


def test_every_nth_slot_carries_one_poll_per_axis_behind_the_slots_f5_frames() -> None:
    _runtime, stream, pacer, _clock, port = polling_stream(every=2)
    stream.plan(period_seconds=PERIOD)
    slots = by_deadline(pacer.scheduled)
    for index, deadline in enumerate(sorted(slots)):
        kinds = [(frame.kind, frame.node_id) for frame in slots[deadline]]
        expected = [(KIND_F5, 1), (KIND_F5, 2)] + ([(KIND_POLL, 1), (KIND_POLL, 2)] if index % 2 == 0 else [])
        assert kinds == expected, (index, kinds)  # submission order is wire order: every F5 first, then the queries
    assert {frame.payload for frame in pacer.scheduled if frame.kind == KIND_POLL} == {QUERY}
    assert all(wire == deadline and following == deadline + PERIOD_NS for _h, _n, wire, following in port.reserved
               for deadline in [wire])
    assert stream.poll_counts == {"planned": len(port.reserved), "skipped": 0, "errors": 0}
    # Polls leave in the write of the F5 frames they follow: they never hold the drain barrier.
    assert stream.inflight_nodes == frozenset({1, 2})
    f5_only = [frame for frame in pacer.scheduled if frame.kind == KIND_F5]
    pacer.scheduled = f5_only
    pacer.emit_until(max(frame.deadline_ns for frame in f5_only))
    stream.collect_receipts()
    assert not stream.has_inflight()


def test_without_arming_no_poll_is_planned() -> None:
    _runtime, stream, pacer, _clock = make_stream()
    stream.plan(period_seconds=PERIOD)
    assert {frame.kind for frame in pacer.scheduled} == {KIND_F5}
    assert not stream.slot_polling and stream.poll_counts == {"planned": 0, "skipped": 0, "errors": 0}


def test_poll_receipts_settle_tickets_and_are_never_f5_failures() -> None:
    runtime, stream, pacer, _clock, port = polling_stream(every=1, axes=(1,))
    stream.plan(period_seconds=PERIOD)
    polls = [frame for frame in pacer.scheduled if frame.kind == KIND_POLL]
    sent, fenced = polls[0], polls[1:3]
    pacer.scheduled = [sent, *fenced]  # only these three queries are still queued in the pacer
    pacer.emit_until(sent.deadline_ns)
    assert stream.collect_receipts() == []
    assert port.confirmed == [(0, sent.deadline_ns + 20_000)]  # the pacer's real write time, not the deadline
    pacer.fence(1)
    assert stream.collect_receipts() == []
    assert port.cancelled == [(1, False), (2, False)]  # never on the wire: no error, no quarantine
    assert runtime.snapshot()["axes"]["1"]["f5_write_error_count"] == 0


def test_a_failed_poll_write_cancels_the_ticket_as_an_error_without_failing_the_stream() -> None:
    _runtime, stream, pacer, _clock, port = polling_stream(every=1, axes=(1,))
    stream.plan(period_seconds=PERIOD)
    first = min(frame.deadline_ns for frame in pacer.scheduled)
    pacer.scheduled = [frame for frame in pacer.scheduled if frame.kind == KIND_POLL and frame.deadline_ns == first]
    pacer.emit_until(first, status=STATUS_ERROR)
    assert stream.collect_receipts() == []  # a poll is not an F5 failure: the next F5 write fails (and faults) on its own
    assert port.cancelled == [(0, True)]


def test_a_refused_or_failing_reservation_skips_only_that_poll() -> None:
    _runtime, stream, pacer, _clock, port = polling_stream(every=1)
    port.refused_nodes.add(1)
    port.raising_nodes.add(2)
    planned = stream.plan(period_seconds=PERIOD)
    f5 = [frame for frame in pacer.scheduled if frame.kind == KIND_F5]
    assert len(f5) == len(planned) > 0  # every F5 frame of every slot was scheduled regardless
    assert not [frame for frame in pacer.scheduled if frame.kind == KIND_POLL]
    slots = len(by_deadline(f5))
    assert stream.poll_counts == {"planned": 0, "skipped": slots, "errors": slots}
    assert stream.inflight_nodes == frozenset({1, 2})


def test_fencing_the_axes_cancels_the_polls_queued_with_their_frames() -> None:
    _runtime, stream, pacer, _clock, port = polling_stream(every=2)
    stream.plan(period_seconds=PERIOD)
    queued = len(port.reserved)
    stream.fence_all()
    stream.collect_receipts()
    assert sorted(handle for handle, error in port.cancelled) == list(range(queued)) and not any(e for _h, e in port.cancelled)
    assert not stream.has_inflight()
    assert not stream._inflight_polls


def test_rebinding_cancels_polls_the_lost_pacer_still_held() -> None:
    _runtime, stream, _pacer, _clock, port = polling_stream(every=2)
    stream.plan(period_seconds=PERIOD)
    queued = len(port.reserved)
    assert queued > 0
    stream.bind(FakePacer())
    assert sorted(handle for handle, _error in port.cancelled) == list(range(queued))


def test_polls_that_never_got_a_receipt_are_dropped_quietly_not_held_forever() -> None:
    _runtime, stream, pacer, clock, port = polling_stream(every=2)
    stream.plan(period_seconds=PERIOD)
    queued = len(port.reserved)
    first_f5_receipts = [frame for frame in pacer.scheduled if frame.kind == KIND_F5]
    pacer.scheduled = first_f5_receipts
    pacer.emit_until(max(frame.deadline_ns for frame in first_f5_receipts))
    clock.now_ns += 1_500 * MS
    stream.collect_receipts()  # the F5 receipts all arrived; the polls' did not
    assert sorted(handle for handle, _error in port.cancelled) == list(range(queued))
    assert all(error for _handle, error in port.cancelled)


def test_the_poll_cadence_follows_the_grid_across_a_stall() -> None:
    _runtime, stream, pacer, clock, _port = polling_stream(every=4, axes=(1,))
    stream.plan(period_seconds=PERIOD)
    anchor = min(frame.deadline_ns for frame in pacer.scheduled)
    clock.now_ns += 150 * MS
    pacer.scheduled.clear()
    stream.plan(period_seconds=PERIOD)
    for deadline in (frame.deadline_ns for frame in pacer.scheduled if frame.kind == KIND_POLL):
        assert (deadline - anchor) % (4 * PERIOD_NS) == 0


def test_polling_ends_with_the_trajectory_and_cannot_outlive_an_idle_runtime() -> None:
    runtime, stream, _pacer, clock, _port = polling_stream(every=2, axes=(1,))
    stream.plan(period_seconds=PERIOD)
    assert stream.slot_polling
    while runtime.has_trajectory_in_progress():
        runtime.step(PERIOD, now=clock.now_ns / 1e9)
    stream.plan(period_seconds=PERIOD)
    assert not stream.slot_polling
    # Arming belongs right after the runtime accepted a path (under the gate); one armed for an idle runtime is dropped.
    stream.arm_slot_polls(FakePollPort(), every=1)
    stream.reset_grid()
    assert not stream.slot_polling


def test_arming_needs_a_whole_number_of_slots() -> None:
    _runtime, stream, _pacer, _clock = make_stream()
    for bad in (0, -1, True, 1.5):
        with pytest.raises(ValueError):
            stream.arm_slot_polls(FakePollPort(), every=bad)  # type: ignore[arg-type]
