from __future__ import annotations

import math
import time
import json
import copy

import pytest

from gimbalctl.motion_duration_study_runtime import (
    MotionDurationStudyRuntime,
    _validate_route,
)


def test_route_requires_finite_pan_tilt_coordinates_and_pan_bound() -> None:
    assert _validate_route([{1: -30, 2: 20}, {1: 30, 2: 40}]) == [
        {1: -30.0, 2: 20.0},
        {1: 30.0, 2: 40.0},
    ]
    for route in (
        [],
        [{1: 0, 2: 0}],
        [{1: 61, 2: 5}],
        [{1: math.inf, 2: 5}],
        [{1: 1, 2: 2, 3: 3}],
        [{1: True, 2: 5}],
    ):
        with pytest.raises(ValueError):
            _validate_route(route)


def test_group_acceptance_separates_safe_motion_from_timing_quality() -> None:
    good_trace = {
        "measured_update_rate_hz": 100.0,
        "p95_interval_seconds": 0.0105,
        "late_interval_fraction": 0.0,
        "read_errors": 0,
    }
    good_runtime = {
        "due_ticks": 100,
        "missed_deadlines": 0,
        "deadline_miss_fraction": 0.0,
        "f5_write_errors": 0,
    }
    good_endpoint = {
        "tracking_error_degrees": 0.1,
        "tracking_speed_degrees_per_second": 0.1,
        "stationary_feedback_samples": 3,
    }
    moves = [
        {"traces": {"position_axis_1": good_trace, "position_axis_2": good_trace}, "runtime_timing": {"1": good_runtime, "2": good_runtime}, "endpoint": {"axes": {"1": good_endpoint, "2": good_endpoint}}},
        {"traces": {"position_axis_1": good_trace, "position_axis_2": good_trace}, "runtime_timing": {"1": good_runtime, "2": good_runtime}, "endpoint": {"axes": {"1": good_endpoint, "2": good_endpoint}}},
    ]
    accepted, reason, timing = MotionDurationStudyRuntime._group_acceptance(moves, 100)
    assert accepted is True
    assert reason is None
    assert timing["1"]["measured_update_rate_hz"] == 100.0

    bad_moves = [
        {"traces": {"position_axis_1": good_trace, "speed_axis_2": {"read_errors": 0}, "encoder_axis_2": {"read_errors": 0}, "position_axis_2": {
            "measured_update_rate_hz": 80.0,
            "p95_interval_seconds": 0.020,
            "late_interval_fraction": 0.05,
            "read_errors": 0,
        }}, "runtime_timing": {"1": good_runtime, "2": good_runtime}, "endpoint": {"axes": {"1": good_endpoint, "2": good_endpoint}}}
    ]
    accepted, reason, timing = MotionDurationStudyRuntime._group_acceptance(bad_moves, 100)
    assert accepted is True
    assert reason is None
    assert timing["timing_criteria_met"] is False
    assert "axis 2 update timing did not meet the fixed rate criteria" in timing["quality_warnings"]


def test_group_acceptance_stops_on_endpoint_or_f5_command_failure() -> None:
    trace = {
        "samples": 10,
        "measured_update_rate_hz": 100.0,
        "p95_interval_seconds": 0.0105,
        "late_interval_fraction": 0.0,
        "read_errors": 0,
        "sequence_gaps": 0,
        "dropped_total": 0,
    }
    runtime = {"deadline_miss_fraction": 0.0, "f5_write_errors": 0}
    endpoint = {
        "tracking_error_degrees": 0.1,
        "tracking_speed_degrees_per_second": 0.1,
        "stationary_feedback_samples": 3,
    }
    move = {
        "traces": {"position_axis_1": trace},
        "runtime_timing": {"1": runtime},
        "endpoint": {"axes": {"1": endpoint}},
    }
    endpoint_failure = {**move, "endpoint": {"axes": {"1": {**endpoint, "tracking_error_degrees": 1.0}}}}
    accepted, reason, _ = MotionDurationStudyRuntime._group_acceptance([endpoint_failure], 100, active_axes=(1,))
    assert accepted is False
    assert "Encoder settle" in reason

    write_failure = {**move, "runtime_timing": {"1": {**runtime, "f5_write_errors": 1}}}
    accepted, reason, _ = MotionDurationStudyRuntime._group_acceptance([write_failure], 100, active_axes=(1,))
    assert accepted is False
    assert "F5 position-command write" in reason


def test_group_acceptance_ignores_stationary_axis_feedback() -> None:
    move = {
        "traces": {"position_axis_1": {
            "measured_update_rate_hz": 100.0,
            "p95_interval_seconds": 0.0105,
            "late_interval_fraction": 0.0,
            "read_errors": 0,
        }},
        "runtime_timing": {"1": {
            "due_ticks": 100,
            "missed_deadlines": 0,
            "deadline_miss_fraction": 0.0,
            "f5_write_errors": 0,
        }},
        "endpoint": {"axes": {"1": {
            "tracking_error_degrees": 0.1,
            "tracking_speed_degrees_per_second": 0.1,
            "stationary_feedback_samples": 3,
        }}},
    }
    accepted, reason, timing = MotionDurationStudyRuntime._group_acceptance(
        [move], 100, active_axes=(1,)
    )
    assert accepted is True
    assert reason is None
    assert timing["2"]["active"] is False


def test_trace_measurement_excludes_non_increasing_monotonic_samples(tmp_path) -> None:
    runtime = object.__new__(MotionDurationStudyRuntime)
    runtime._session_utc_epoch_anchor = 1_000.0
    runtime._session_monotonic_anchor = 0.0
    runtime.command_trace = lambda axis, after, limit: {
        "latest_sequence": 3,
        "dropped_samples": 0,
        "samples": [
            {"sequence": 1, "monotonic": 1.0},
            {"sequence": 2, "monotonic": 1.01},
            {"sequence": 3, "monotonic": 1.01},
        ] if axis == 1 else [],
    }
    runtime.speed_trace = lambda axis, after, limit: {"latest_sequence": 0, "samples": []}
    runtime.encoder_trace = lambda axis, after, limit: {"latest_sequence": 0, "samples": []}
    cursors = {(axis, kind): 0 for axis in (1, 2) for kind in ("position", "speed", "encoder")}
    metadata = runtime._save_traces(tmp_path, cursors, 100)
    assert metadata["position_axis_1"]["measured_update_rate_hz"] == pytest.approx(100.0)
    assert metadata["position_axis_2"]["measured_update_rate_hz"] is None


def test_update_rate_metric_excludes_post_motion_hold_samples(tmp_path) -> None:
    runtime = object.__new__(MotionDurationStudyRuntime)
    runtime._session_utc_epoch_anchor = 1_000.0
    runtime._session_monotonic_anchor = 0.0

    def command_trace(axis: int, _after: int, _limit: int) -> dict[str, object]:
        samples = [
            {"sequence": 1, "monotonic": 1.00, "hold": False},
            {"sequence": 2, "monotonic": 1.01, "hold": False},
            {"sequence": 3, "monotonic": 3.00, "hold": True},
            {"sequence": 4, "monotonic": 3.01, "hold": True},
        ] if axis == 1 else []
        return {"latest_sequence": len(samples), "dropped_samples": 0, "samples": samples}

    runtime.command_trace = command_trace
    runtime.speed_trace = lambda _axis, _after, _limit: {"latest_sequence": 0, "samples": []}
    runtime.encoder_trace = lambda _axis, _after, _limit: {"latest_sequence": 0, "samples": []}
    cursors = {(axis, kind): 0 for axis in (1, 2) for kind in ("position", "speed", "encoder")}
    metadata = runtime._save_traces(tmp_path, cursors, 100)
    position = metadata["position_axis_1"]
    assert position["samples"] == 4
    assert position["motion_samples"] == 2
    assert position["hold_samples"] == 2
    assert position["measured_update_rate_hz"] == pytest.approx(100.0)


def test_session_qualifies_rates_then_compresses_and_releases_torque(tmp_path) -> None:
    axes = {
        str(axis): {
            "state": "settled",
            "reference_captured": False,
            "can_enabled": False,
            "reference_coordinate_counts": 1000 * axis,
            "position_range_degrees": {"minimum": -60.0, "maximum": 60.0},
            "max_velocity_degrees_per_second": 15.0,
            "max_acceleration_degrees_per_second_squared": 20.0,
            "max_jerk_degrees_per_second_cubed": 80.0,
            "gear_reduction_ratio_motor_rev_per_platform_rev": 4.0,
            "motor_subdivision": 16,
            "f5_speed_limit_rpm": 25,
            "tracking_error_degrees": 0.0,
            "tracking_speed_degrees_per_second": 0.0,
            "stationary_feedback_samples": 3,
            "due_tick_count": 0,
            "missed_deadline_count": 0,
            "f5_write_error_count": 0,
        }
        for axis in (1, 2)
    }
    path = {"state": "complete"}
    sequence = {1: 0, 2: 0}
    histories = {1: [], 2: []}
    encoder_sequence = {1: 0, 2: 0}
    encoder_histories = {1: [], 2: []}
    state = {"rate": 100, "duration": 0.0}
    monitor_state = {"checks": 0, "moves": 0}
    setpoints: list[tuple[int, bool]] = []

    def set_can(_session: str, axis: int, enabled: bool) -> dict[str, object]:
        axes[str(axis)]["can_enabled"] = enabled
        setpoints.append((axis, enabled))
        return {"status": "ok", "enabled": enabled}

    def capture(_session: str, axis: int) -> dict[str, object]:
        axes[str(axis)]["reference_captured"] = True
        return {"status": "ok"}

    def release(_session: str) -> dict[str, object]:
        for item in axes.values():
            item["reference_captured"] = False
        return {"released": True}

    def move(_session: str, waypoints, duration: float) -> dict[str, object]:
        assert monitor_state["checks"] > monitor_state["moves"]
        monitor_state["moves"] += 1
        state["duration"] = duration
        if duration * state["rate"] < 5:
            return {"status": "blocked", "reason": "requested duration would provide fewer than 5 position updates per segment"}
        now = time.monotonic()
        for axis in (1, 2):
            for index in range(6):
                sequence[axis] += 1
                histories[axis].append({"sequence": sequence[axis], "monotonic": now + index / state["rate"]})
                encoder_sequence[axis] += 1
                encoder_histories[axis].append({
                    "sequence": encoder_sequence[axis],
                    "monotonic": now + index / state["rate"],
                    "sample_kind": "motion_encoder",
                    "tracking_error_degrees": 0.0,
                })
            axes[str(axis)]["due_tick_count"] += 100
        return {"status": "accepted", "path": {"duration_seconds": duration}}

    def trace(axis: int, after: int, limit: int) -> dict[str, object]:
        samples = [sample for sample in histories[axis] if sample["sequence"] > after][:limit]
        return {
            "latest_sequence": sequence[axis],
            "first_available_sequence": histories[axis][0]["sequence"] if histories[axis] else None,
            "dropped_samples": 0,
            "samples": samples,
        }

    def encoder_trace(axis: int, after: int, limit: int) -> dict[str, object]:
        samples = [sample for sample in encoder_histories[axis] if sample["sequence"] > after][:limit]
        return {
            "latest_sequence": encoder_sequence[axis],
            "first_available_sequence": encoder_histories[axis][0]["sequence"] if encoder_histories[axis] else None,
            "dropped_samples": 0,
            "samples": samples,
        }

    def motion_snapshot() -> dict[str, object]:
        motion_axes = copy.deepcopy(axes)
        for item in motion_axes.values():
            item.pop("can_enabled", None)
        return {"coordinated_path": copy.deepcopy(path), "axes": motion_axes}

    runtime = MotionDurationStudyRuntime(
        experiment_root=tmp_path,
        preflight=lambda: {"ready": True},
        monitor=lambda _session: (monitor_state.update(checks=monitor_state["checks"] + 1) or {"ready": True}),
        set_active=lambda _session: None,
        capture_reference=capture,
        set_can_enabled=set_can,
        set_velocity_caps=lambda _session, caps: [
            axes[str(axis)].update(max_velocity_degrees_per_second=caps[axis])
            for axis in caps
        ] and {"status": "ok"},
        set_update_rate=lambda _session, rate: (state.update(rate=rate) or {"status": "ok"}),
        move_waypoints=move,
        stop_motion=lambda _session: {"status": "stopped"},
        emergency_stop=lambda _session: {"all_axes_stopped": True},
        release_references=release,
        motion_snapshot=motion_snapshot,
        command_trace=trace,
        speed_trace=lambda _axis, _after, _limit: {"latest_sequence": 0, "samples": []},
        encoder_trace=encoder_trace,
        runtime_identity=lambda: {"release_id": "test"},
    )

    started = runtime.start([{1: 5.0, 2: 5.0}])
    assert started["state"] == "preflight"
    assert runtime._thread is not None
    runtime._thread.join(timeout=5)
    result = runtime.snapshot()
    assert result["state"] == "complete", result
    assert result["selected_update_rate_hz"] == 500
    assert all(not axes[str(axis)]["can_enabled"] for axis in (1, 2))
    assert all(not axes[str(axis)]["reference_captured"] for axis in (1, 2))
    assert setpoints.count((1, False)) > 0 and setpoints.count((2, False)) > 0
    session_dir = next(tmp_path.glob("motion-duration-*"))
    summary = json.loads((session_dir / "summary.json").read_text())
    assert summary["confirmed_repetitions"] == 3
    assert (session_dir / "manifest.json").is_file()
