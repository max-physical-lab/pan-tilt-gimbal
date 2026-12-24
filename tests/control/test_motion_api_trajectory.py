"""Tests for setpoint writes, trajectory execution, control loop, and paced loop scheduling."""

from __future__ import annotations

import math
import os
import threading
import time
from contextlib import nullcontext
from types import SimpleNamespace

import gimbal_control_api as control_api_module
import pytest
from control.motion_api_support import (
    LoopPacer,
    TEST_CONTROL_OWNER_ID,
    _ContendedRLock,
    _capture_both_position_references,
    _paced_api,
    _run_loop_until,
    bare_api,
)
from control_runtime import state_constants, state_motion_loop
from gimbalctl.can.f5_pacer_constants import F5_PACER_PLAN_AHEAD_SECONDS
from gimbalctl.can.f5_pacer_protocol import F5PacerError
from gimbalctl.can.tx_scheduler import PositionWriteReceipt


@pytest.mark.parametrize("mutation", ["retarget", "stop"])
def test_position_setpoint_write_serializes_generation_change(mutation: str) -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    setpoint = api.motion_runtime.step(0.01)[0]

    gate = _ContendedRLock()
    api._position_setpoint_gate = gate
    api.position_control_service = api._build_position_control_service()
    can_write_started = threading.Event()
    finish_can_write = threading.Event()
    mutation_finished = threading.Event()
    write_results: list[bool] = []
    mutation_results: list[dict[str, object]] = []

    class BlockingBus:
        def send_absolute_position(self, _node_id: int, **_kwargs: object) -> None:
            can_write_started.set()
            if not finish_can_write.wait(timeout=2):
                raise AssertionError("test did not release the blocked CAN write")

    bus = BlockingBus()
    writer = threading.Thread(
        target=lambda: write_results.append(api._write_position_setpoint(bus, setpoint)),
        daemon=True,
    )
    writer.start()
    assert can_write_started.wait(timeout=1)

    def mutate_generation() -> None:
        if mutation == "retarget":
            result = api.set_latest_planned_pose([{1: -10.0, 2: 5.0}])
        else:
            result = api.stop_planned_position(1)
        mutation_results.append(result)
        mutation_finished.set()

    mutator = threading.Thread(target=mutate_generation, daemon=True)
    mutator.start()
    assert gate.contended.wait(timeout=1), "generation mutation never reached the write gate"
    assert not mutation_finished.is_set()

    finish_can_write.set()
    writer.join(timeout=2)
    mutator.join(timeout=2)
    assert not writer.is_alive()
    assert not mutator.is_alive()
    assert write_results == [True]
    assert gate.acquisitions_by_thread[writer.ident] == 1
    assert mutation_results
    assert not api.motion_runtime.is_current(setpoint)


def test_stale_position_setpoint_is_skipped_without_creating_an_attempt() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    stale_setpoint = api.motion_runtime.step(0.01)[0]
    api.motion_runtime.set_waypoints([{1: -10.0, 2: 5.0}])
    attempted_nodes: set[int] = set()

    def unexpected_write(*_args: object, **_kwargs: object) -> None:
        raise AssertionError("stale setpoint must not begin a CAN write")

    api._send_position_setpoint = unexpected_write
    api._write_position_setpoints(
        object(),  # type: ignore[arg-type]
        [stale_setpoint],
        attempted_nodes=attempted_nodes,
    )

    assert attempted_nodes == set()
    trace = api.motion_runtime.trace_snapshot(stale_setpoint.node_id)
    assert trace["latest_sequence"] == 0
    assert trace["samples"] == []


def test_position_write_failure_is_recorded_once_without_success_accounting() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    setpoint = api.motion_runtime.step(0.01)[0]
    attempted_nodes: set[int] = set()

    def failed_write(*_args: object, **_kwargs: object) -> None:
        raise TimeoutError("CAN TX deadline exceeded")

    api._send_position_setpoint = failed_write
    with pytest.raises(TimeoutError, match="CAN TX deadline"):
        api._write_position_setpoints(
            object(),  # type: ignore[arg-type]
            [setpoint],
            attempted_nodes=attempted_nodes,
        )

    trace = api.motion_runtime.trace_snapshot(setpoint.node_id)
    row = trace["samples"][0]
    axis = api.motion_runtime.snapshot()["axes"][str(setpoint.node_id)]
    assert attempted_nodes == {setpoint.node_id}
    assert trace["latest_sequence"] == 1
    assert row["write_status"] == "write_error"
    assert row["write_error_type"] == "TimeoutError"
    assert row["write_error_message"] == "CAN TX deadline exceeded"
    assert row["attempt_completed_monotonic_seconds"] >= row[
        "attempt_started_monotonic_seconds"
    ]
    assert row["attempt_duration_ms"] >= 0
    assert row["write_timing_source"] == "attempt_envelope"
    assert row["write_started_monotonic_seconds"] is None
    assert row["write_completed_monotonic_seconds"] is None
    assert row["can_write_duration_ms"] is None
    assert axis["successful_f5_write_count"] == 0
    assert axis["f5_write_error_count"] == 1


def test_position_write_without_can_receipt_keeps_wire_timing_null() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    setpoint = api.motion_runtime.step(0.01)[0]
    api._send_position_setpoint = lambda *_args, **_kwargs: None

    api._write_position_setpoints(object(), [setpoint])  # type: ignore[arg-type]

    row = api.motion_runtime.trace_snapshot(setpoint.node_id)["samples"][0]
    assert row["write_status"] == "success"
    assert row["write_timing_source"] == "attempt_envelope"
    assert row["attempt_duration_ms"] >= 0
    assert row["write_started_monotonic_seconds"] is None
    assert row["write_completed_monotonic_seconds"] is None
    assert row["can_write_duration_ms"] is None


def test_position_write_receipt_populates_only_exact_wire_timing(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    setpoint = api.motion_runtime.step(0.01)[0]
    ticks = iter((1_000_000_000, 1_005_000_000))
    monkeypatch.setattr(control_api_module.time, "monotonic_ns", lambda: next(ticks))
    api._send_position_setpoint = lambda *_args, **_kwargs: PositionWriteReceipt(
        sequence=7,
        node_id=setpoint.node_id,
        target_counts=setpoint.target_coordinate_counts,
        requested_at_monotonic_ns=1_000_000_000,
        write_started_at_monotonic_ns=1_001_000_000,
        write_completed_at_monotonic_ns=1_003_000_000,
    )

    api._write_position_setpoints(object(), [setpoint])  # type: ignore[arg-type]

    row = api.motion_runtime.trace_snapshot(setpoint.node_id)["samples"][0]
    assert row["write_status"] == "success"
    assert row["write_timing_source"] == "can_tx_receipt"
    assert row["attempt_started_monotonic_seconds"] == pytest.approx(1.0)
    assert row["attempt_completed_monotonic_seconds"] == pytest.approx(1.005)
    assert row["attempt_duration_ms"] == pytest.approx(5.0)
    assert row["write_started_monotonic_seconds"] == pytest.approx(1.001)
    assert row["write_completed_monotonic_seconds"] == pytest.approx(1.003)
    assert row["can_write_duration_ms"] == pytest.approx(2.0)


def test_two_axis_trajectory_tick_finishes_both_old_writes_before_retarget() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    setpoints = api.motion_runtime.step(0.01)
    assert {setpoint.node_id for setpoint in setpoints} == {1, 2}

    gate = _ContendedRLock()
    api._position_setpoint_gate = gate
    api.position_control_service = api._build_position_control_service()
    first_write_started = threading.Event()
    finish_first_write = threading.Event()
    mutation_finished = threading.Event()
    events: list[str] = []
    events_lock = threading.Lock()
    write_results: list[set[int]] = []

    def add_event(name: str) -> None:
        with events_lock:
            events.append(name)

    class BlockingFirstAxisBus:
        def send_absolute_position(self, node_id: int, **_kwargs: object) -> None:
            if node_id == 1:
                add_event("pan_write_started")
                first_write_started.set()
                if not finish_first_write.wait(timeout=2):
                    raise AssertionError("test did not release the blocked Pan write")
                add_event("pan_write_finished")
            else:
                add_event("tilt_write_finished")

    bus = BlockingFirstAxisBus()
    writer = threading.Thread(
        target=lambda: write_results.append(api._write_position_setpoints(bus, setpoints)),
        daemon=True,
    )
    writer.start()
    assert first_write_started.wait(timeout=1)

    def retarget() -> None:
        result = api.set_latest_planned_pose([{1: -10.0, 2: 5.0}])
        assert result["status"] == "accepted"
        add_event("retarget_accepted")
        mutation_finished.set()

    mutator = threading.Thread(target=retarget, daemon=True)
    mutator.start()
    assert gate.contended.wait(timeout=1), "retarget never reached the trajectory write gate"
    assert not mutation_finished.is_set()
    finish_first_write.set()
    writer.join(timeout=2)
    mutator.join(timeout=2)

    assert not writer.is_alive()
    assert not mutator.is_alive()
    assert mutation_finished.is_set()
    assert write_results == [{1, 2}]
    assert gate.acquisitions_by_thread[writer.ident] == 1
    assert events.index("pan_write_started") < events.index("pan_write_finished")
    assert events.index("pan_write_finished") < events.index("tilt_write_finished")
    assert events.index("tilt_write_finished") < events.index("retarget_accepted")
    assert all(not api.motion_runtime.is_current(setpoint) for setpoint in setpoints)
    for setpoint in setpoints:
        row = api.motion_runtime.trace_snapshot(setpoint.node_id)["samples"][0]
        assert row["write_status"] == "success"
        assert row["path_id"] == setpoint.path_id
        assert row["path_progress_normalized"] == pytest.approx(
            setpoint.path_progress_normalized
        )
        assert row["path_segment_index"] == setpoint.path_segment_index
        assert row["attempt_completed_monotonic_seconds"] >= row[
            "attempt_started_monotonic_seconds"
        ]


def test_control_loop_writes_the_planned_tick_before_planning_the_next() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_update_rate(500)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    api._motion_control_stop = threading.Event()
    api._control_priority = threading.Event()
    api.current_can_owner = lambda: None
    api._motion_motor_power_state = lambda **_kwargs: (True, None)
    # No 0x32 speed readback falls due inside this short window.
    api._position_speed_feedback_at = {1: math.inf, 2: math.inf}
    api._last_position_speed_feedback_axis = None
    events: list[tuple] = []
    runtime_step = api.motion_runtime.step

    def step(dt: float, *, now: float):
        setpoints = runtime_step(dt, now=now)
        events.append(("step", now, time.monotonic(), tuple(setpoints)))
        return setpoints

    def write(_bus, setpoints, *_args) -> set[int]:
        events.append(("write", time.monotonic(), tuple(setpoints)))
        if sum(event[0] == "write" for event in events) == 6:
            api._motion_control_stop.set()
        return {setpoint.node_id for setpoint in setpoints}

    api.motion_runtime.step = step
    api._write_position_setpoints = write
    loop = threading.Thread(target=api._motion_control_loop, daemon=True)
    loop.start()
    loop.join(timeout=5)
    assert not loop.is_alive()

    # Tick 1 has nothing prepared, so it plans for now and writes at once.
    assert [event[0] for event in events[:2]] == ["step", "write"]
    assert events[1][2] == events[0][3]
    # Every later tick opens with the write of the setpoints planned at the
    # end of the previous tick, for that tick's scheduled deadline.
    for index in range(2, len(events) - 1, 2):
        planned, written = events[index], events[index + 1]
        assert planned[0] == "step" and written[0] == "write"
        assert written[2] == planned[3]
        assert written[1] >= planned[1] - 0.001
    # Planned deadlines lie on the update grid (a loaded host may skip slots).
    period = api.motion_runtime.update_period_seconds
    deadlines = [event[1] for event in events if event[0] == "step"][1:]
    for earlier, later in zip(deadlines, deadlines[1:]):
        slots = (later - earlier) / period
        assert slots >= 1 - 1e-6
    assert any(event[1] > event[2] for event in events if event[0] == "step")


@pytest.mark.parametrize(("rate_hz", "needed"), [(500, 120), (100, 40)])
def test_paced_loop_plans_ahead_on_an_exact_grid_and_records_wire_receipts(rate_hz: int, needed: int) -> None:
    pacer = LoopPacer()
    api = _paced_api(pacer)
    api.motion_runtime.set_update_rate(rate_hz)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    _run_loop_until(api, lambda: sum(len(batch) for _at, batch in pacer.schedules) >= needed)

    period_ns = round(api.motion_runtime.update_period_seconds * 1e9)
    horizon_ns = round(F5_PACER_PLAN_AHEAD_SECONDS * 1e9)
    for submitted_at, frames in pacer.schedules:
        # Never planned into the past, never beyond the horizon.
        assert max(frame.deadline_ns for frame in frames) <= submitted_at + horizon_ns
    for node_id in (1, 2):
        deadlines = [frame.deadline_ns for _at, frames in pacer.schedules for frame in frames if frame.node_id == node_id]
        gaps = [later - earlier for earlier, later in zip(deadlines, deadlines[1:])]
        # One frame per grid slot; a loaded host may skip whole slots only.
        assert gaps and all(gap > 0 and gap % period_ns == 0 for gap in gaps)
        trace = api.motion_runtime.trace_snapshot(node_id, limit=2048)["samples"]
        assert trace and all(sample["write_timing_source"] == "can_tx_receipt" for sample in trace)
        assert [sample["write_status"] for sample in trace] == ["success"] * len(trace)
    axis = api.motion_runtime.snapshot()["axes"]["1"]
    assert axis["scheduled_tick_count"] >= needed // 2


def test_paced_loop_holds_endpoint_readback_until_the_last_frame_left(monkeypatch) -> None:
    pacer = LoopPacer()
    pacer.hold = True
    api = _paced_api(pacer)
    holds: list[object] = []
    captures: list[int] = []
    api._write_position_setpoint = lambda _bus, setpoint: holds.append(setpoint) or True
    api.runtime_identity = {"process_instance_id": TEST_CONTROL_OWNER_ID}

    def capture(_runtime, _bus, node_id, **_kwargs):
        with pacer.lock:
            captures.append(len(pacer.pending))
        api._motion_control_stop.set()
        raise state_motion_loop.CanTimeout("stop the test loop")

    monkeypatch.setattr(state_motion_loop, "capture_motion_feedback_cycle", capture)
    api.motion_runtime.set_waypoints([{1: 0.5, 2: 0.5}], requested_duration_seconds=0.2)
    loop = threading.Thread(target=api._motion_control_loop, daemon=True)
    loop.start()
    try:
        deadline = time.monotonic() + 5
        while api.motion_runtime.has_trajectory_in_progress() and time.monotonic() < deadline:
            time.sleep(0.002)
        assert not api.motion_runtime.has_trajectory_in_progress()
        time.sleep(0.15)
        # The planner finished, but its last frames are still queued for the drive.
        assert pacer.pending and holds == [] and captures == []
        pacer.hold = False
        loop.join(timeout=5)
    finally:
        api._motion_control_stop.set()
        loop.join(timeout=5)
    assert not loop.is_alive()
    assert captures and set(captures) == {0}
    assert holds == []


def test_paced_loop_fences_queued_frames_when_motor_power_drops() -> None:
    pacer = LoopPacer()
    pacer.hold = True
    api = _paced_api(pacer)
    events: list[tuple[str, str]] = []
    api._record_event = lambda event, **kwargs: events.append((event, kwargs["reason"]))
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    loop = threading.Thread(target=api._motion_control_loop, daemon=True)
    loop.start()
    try:
        deadline = time.monotonic() + 5
        while not pacer.pending and time.monotonic() < deadline:
            time.sleep(0.002)
        assert pacer.pending
        api._motion_motor_power_state = lambda **_kwargs: (False, "GPIO17 motor power became unavailable")
        while pacer.fences != [None] and time.monotonic() < deadline:
            time.sleep(0.002)
        time.sleep(0.1)
    finally:
        api._motion_control_stop.set()
        loop.join(timeout=5)
    assert not loop.is_alive()
    assert pacer.fences == [None] and pacer.pending == []
    assert {api.motion_runtime.state_for_axis(node_id) for node_id in (1, 2)} == {"fault"}
    assert events == [
        ("planned_position_fault", "motor_power_unavailable_during_motion"),
        ("planned_path_ended", "motor_power_unavailable_during_motion"),
    ]
    assert not api._f5_stream.has_inflight()
    # The next stream anchors afresh instead of "catching up" since the cut.
    assert api._f5_stream._next_deadline_ns is None


def test_paced_loop_fails_streaming_axes_and_stops_them_when_the_pacer_fails() -> None:
    pacer = LoopPacer()
    api = _paced_api(pacer)
    stops: list[int] = []
    failures: list[str] = []
    events: list[str] = []
    bus = SimpleNamespace(send_speed=lambda node_id, **_kwargs: stops.append(node_id))
    api.bus_session = lambda: nullcontext(bus)
    api._mark_can_failure = failures.append
    api._record_event = lambda event, **kwargs: events.append(kwargs["reason"])
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    pacer.fail_schedule = F5PacerError(32, "F5 pacer control write failed")
    _run_loop_until(api, lambda: sorted(stops) == [1, 2])
    assert {api.motion_runtime.state_for_axis(node_id) for node_id in (1, 2)} == {"fault"}
    assert failures and "F5PacerError" in failures[0]
    assert "can_position_update_failed" in events


def test_pacer_start_honours_the_kill_switch_and_records_its_scheduling(monkeypatch) -> None:
    api = bare_api()
    events: list[tuple[str, dict]] = []
    api._record_event = lambda event, **kwargs: events.append((event, kwargs["details"]))
    read_fd, write_fd = os.pipe()
    bus = SimpleNamespace(fileno=lambda: write_fd)
    try:
        monkeypatch.setenv(state_constants.F5_PACER_ENV, "0")
        assert api._start_f5_pacer(bus) is None
        monkeypatch.delenv(state_constants.F5_PACER_ENV)
        pacer = api._start_f5_pacer(bus)
        assert pacer is not None
        try:
            assert pacer.status()["state"] == "running"
        finally:
            pacer.close()
    finally:
        os.close(read_fd)
        os.close(write_fd)
    assert [event for event, _details in events] == ["f5_pacer_started"]
    details = events[0][1]
    assert details["pid"] == pacer.pid and details["plan_ahead_ms"] == F5_PACER_PLAN_AHEAD_SECONDS * 1000
    assert details["sched_policy"] in {"SCHED_FIFO", "SCHED_OTHER"}
