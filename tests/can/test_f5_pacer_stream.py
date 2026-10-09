from __future__ import annotations

import threading

import pytest

from gimbalctl.can.f5_pacer_constants import F5_PACER_PLAN_AHEAD_SECONDS, STATUS_ERROR, STATUS_FENCED, STATUS_SENT
from gimbalctl.can.f5_pacer_protocol import F5PacerError, FrameReceipt, StreamFrame
from gimbalctl.can.f5_pacer_stream import PacedF5Stream, encode_setpoint
from gimbalctl.can.codec import absolute_motion_command, parse_slcan
from gimbalctl.motion.runtime import PlannedMotionRuntime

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
        self.receipts.extend(FrameReceipt(f.frame_id, f.node_id, STATUS_FENCED, 0, 0) for f in dropped)
        self.scheduled = [frame for frame in self.scheduled if frame not in dropped]

    def emit_until(self, now_ns: int, *, status: int = STATUS_SENT) -> list[StreamFrame]:
        due = [frame for frame in self.scheduled if frame.deadline_ns <= now_ns]
        self.scheduled = [frame for frame in self.scheduled if frame.deadline_ns > now_ns]
        for frame in due:
            started = frame.deadline_ns + 20_000
            self.receipts.append(
                FrameReceipt(frame.frame_id, frame.node_id, status, started, started + 30_000,
                             0 if status == STATUS_SENT else 5)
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
    for node_id in axes:
        runtime.capture_reference(
            node_id, coordinate_counts=0, speed_rpm=0, minimum_angle_deg=-60, maximum_angle_deg=60, now=now
        )
        runtime.set_target(node_id, 10.0, now=now)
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
    runtime, stream, pacer, _clock = make_stream()
    stream.plan(period_seconds=PERIOD)
    runtime.fail(2, "drive fault")
    assert stream.fence_inactive_axes() == frozenset({2})
    assert pacer.fences == [2]
    stream.collect_receipts()
    assert stream.inflight_nodes == frozenset({1})


def test_a_new_stream_never_overtakes_the_previous_streams_tail() -> None:
    runtime, stream, pacer, clock = make_stream(axes=(1,))
    runtime.capture_reference(
        2, coordinate_counts=0, speed_rpm=0, minimum_angle_deg=-60, maximum_angle_deg=60, now=clock.now_ns / 1e9
    )
    stream.plan(period_seconds=PERIOD)
    tail = max(frame.deadline_ns for frame in pacer.scheduled)
    # The planner's time runs a horizon ahead of the wire, so axis 1 can leave
    # its trajectory while its last frames are still queued.
    while runtime.has_trajectory_in_progress():
        runtime.step(PERIOD, now=clock.now_ns / 1e9)
    assert stream.plan(period_seconds=PERIOD) == []
    before = len(pacer.scheduled)
    runtime.set_target(2, 5.0, now=clock.now_ns / 1e9)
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
