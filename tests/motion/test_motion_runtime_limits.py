"""Tests for axis limits, reference handling, and feedforward behavior."""

from __future__ import annotations

import pytest
from gimbalctl.motion.runtime import PAN_F5_SPEED_COMMAND_SCALE, PlannedMotionRuntime
from gimbalctl.motion.runtime_model import POSITION_F5_ACCELERATION
from motion.motion_runtime_support import _referenced_runtime


def test_axis_limits_have_no_ceiling_except_the_drivers_3000_rpm_f5_field() -> None:
    runtime = _referenced_runtime()
    result = runtime.set_axis_limits(1, max_acceleration_dps2=50.0, max_jerk_dps3=400.0)
    assert (result["max_velocity_dps"], result["max_acceleration_dps2"], result["max_jerk_dps3"]) == (15.0, 50.0, 400.0)
    assert result["previous_max_acceleration_dps2"] == 20.0
    axis = runtime.snapshot()["axes"]["1"]
    assert axis["max_acceleration_degrees_per_second_squared"] == 50.0 and axis["max_jerk_degrees_per_second_cubed"] == 400.0
    assert runtime.snapshot()["axes"]["2"]["max_acceleration_degrees_per_second_squared"] == 20.0
    huge = runtime.set_axis_limits(2, max_acceleration_dps2=1_000_000.0, max_jerk_dps3=50_000_000.0)
    assert (huge["max_acceleration_dps2"], huge["max_jerk_dps3"]) == (1_000_000.0, 50_000_000.0)
    fast = runtime.set_axis_limits(1, max_velocity_dps=961.0)
    assert fast["f5_speed_limit_rpm"] == 932
    for field, value in (("max_jerk_dps3", 0.0), ("max_acceleration_dps2", -1.0), ("max_velocity_dps", float("inf")), ("max_jerk_dps3", float("nan"))):
        with pytest.raises(ValueError, match="finite positive"):
            runtime.set_axis_limits(1, **{field: value})
    with pytest.raises(ValueError, match="3000 rpm"):
        runtime.set_axis_limits(1, max_velocity_dps=4000.0)
    with pytest.raises(ValueError, match="f5_speed_command_scale"):
        runtime.set_axis_limits(1, f5_speed_command_scale=1.5)
    runtime.release_reference(1, now=0.1)
    assert runtime.snapshot()["axes"]["1"]["max_acceleration_degrees_per_second_squared"] == 20.0, "release restores the defaults"


def test_axis_limits_require_a_reference_and_an_idle_axis() -> None:
    runtime = PlannedMotionRuntime()
    with pytest.raises(ValueError, match="capture the position reference"):
        runtime.set_axis_limits(1, max_velocity_dps=30.0)
    runtime = _referenced_runtime()
    runtime.set_waypoints([{1: 5.0, 2: 10.0}])
    with pytest.raises(ValueError, match="idle and settled"):
        runtime.set_axis_limits(1, max_velocity_dps=30.0)


def test_limits_overview_reports_current_defaults_ceilings_and_f5_granularity() -> None:
    runtime = _referenced_runtime()
    runtime.set_axis_limits(2, max_velocity_dps=30.0)
    overview = runtime.limits_overview()["axes"]
    pan, tilt = overview["1"], overview["2"]
    assert pan["editable"] and tilt["editable"]
    assert tilt["current"]["max_velocity_dps"] == 30.0 and tilt["defaults"]["max_velocity_dps"] == 15.0
    assert pan["ceilings"]["max_acceleration_dps2"] is None and pan["ceilings"]["max_jerk_dps3"] is None
    assert pan["ceilings"]["max_velocity_dps"] == pytest.approx(3000 * 6 / 6 / PAN_F5_SPEED_COMMAND_SCALE)
    # one F5 rpm step is 6 / ratio platform degrees per second: 1 for Pan (6:1), 1.5 for Tilt (4:1)
    assert (pan["f5"]["one_rpm_step_platform_dps"], tilt["f5"]["one_rpm_step_platform_dps"]) == (1.0, 1.5)
    assert pan["f5"]["speed_field_rpm"] == 14 and pan["f5"]["effective_platform_dps"] == 14.0
    assert pan["f5"]["driver_max_motor_rpm"] == 3000
    assert PlannedMotionRuntime().limits_overview()["axes"]["1"]["editable"] is False


def test_t_ref_preview_is_the_planner_curve_without_touching_runtime_state() -> None:
    from gimbalctl.motion.operator_path import preview_operator_t_ref_path

    runtime = _referenced_runtime()
    before = runtime.snapshot()
    preview = preview_operator_t_ref_path(runtime.snapshot(), [{1: 30.0, 2: 60.0}], t_ref_seconds=60.0, update_rate_hz=100, points=200)
    assert preview["status"] == "ok" and len(preview["time"]) == 200
    assert preview["time"][0] == 0.0 and preview["time"][-1] == pytest.approx(preview["duration_seconds"], abs=1e-5)
    pan, tilt = preview["axes"]["1"], preview["axes"]["2"]
    assert (pan["position"][0], pan["position"][-1]) == (0.0, 30.0) and tilt["position"][-1] == pytest.approx(60.0, abs=1e-5)
    assert pan["velocity"][0] == 0.0 and pan["velocity"][-1] == 0.0, "rest to rest"
    assert max(pan["velocity"]) <= pan["limits"]["max_velocity_dps"] * 1.002 + 1e-6, "a feasible T_ref respects the cap"
    assert preview["below_minimum"] is False and runtime.snapshot() == before

    fast = preview_operator_t_ref_path(runtime.snapshot(), [{1: 30.0, 2: 60.0}], t_ref_seconds=0.5, update_rate_hz=100)
    assert fast["below_minimum"] is True
    assert fast["axes"]["2"]["peaks"]["velocity_degrees_per_second"] > 15.0, "an infeasible T_ref is shown, not hidden"


def test_t_ref_preview_blocks_without_references_and_rejects_bad_arguments() -> None:
    from gimbalctl.motion.operator_path import preview_operator_t_ref_path

    blocked = preview_operator_t_ref_path(PlannedMotionRuntime().snapshot(), [{1: 5.0, 2: 5.0}], t_ref_seconds=3.0, update_rate_hz=100)
    assert blocked["status"] == "blocked" and "reference" in blocked["reason"]
    runtime = _referenced_runtime()
    assert preview_operator_t_ref_path(runtime.snapshot(), [{1: 0.0, 2: 0.0}], t_ref_seconds=3.0, update_rate_hz=100)["status"] == "already_at_target"
    with pytest.raises(ValueError, match="update_rate_hz"):
        preview_operator_t_ref_path(runtime.snapshot(), [{1: 5.0, 2: 5.0}], t_ref_seconds=3.0, update_rate_hz=250)
    with pytest.raises(ValueError, match="points"):
        preview_operator_t_ref_path(runtime.snapshot(), [{1: 5.0, 2: 5.0}], t_ref_seconds=3.0, update_rate_hz=100, points=1)


def test_t_ref_preview_ignores_stale_settled_feedback_that_blocks_a_real_start() -> None:
    from gimbalctl.motion.operator_path import plan_operator_t_ref_path, preview_operator_t_ref_path

    snapshot = _referenced_runtime().snapshot()
    snapshot = {**snapshot, "axes": {key: {**axis, "state": "settled", "planned_position_degrees": 0.0, "feedback_age_seconds": 90.0} for key, axis in snapshot["axes"].items()}}
    waypoints = [{1: 30.0, 2: 60.0}]
    assert plan_operator_t_ref_path(snapshot, waypoints, t_ref_seconds=5.0).status == "blocked"
    assert preview_operator_t_ref_path(snapshot, waypoints, t_ref_seconds=5.0, update_rate_hz=100)["status"] == "ok"


def test_coordinated_path_streams_velocity_feedforward_f5_frames() -> None:
    from gimbalctl.motion.f5_feedforward import stream_lead_seconds

    runtime = PlannedMotionRuntime(update_rate_hz=500)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=10_000,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    assert runtime.set_waypoints([{1: 40.0, 2: 0.0}], now=0.0)["status"] == "accepted"

    now = 0.0
    frames = []
    for _ in range(20_000):
        now += runtime.update_period_seconds
        frames.extend(runtime.step(runtime.update_period_seconds, now=now))
        if runtime.state_for_axis(1) == "settling":
            break

    assert frames and all(frame.acceleration == POSITION_F5_ACCELERATION == 0 for frame in frames)
    peak = max(frames, key=lambda frame: abs(frame.velocity_dps))
    planned_motor_rpm = abs(peak.velocity_dps) * 6.0 / 360.0 * 60.0
    # The speed field is the planned velocity, not the axis cap.
    assert peak.speed_limit_rpm == pytest.approx(planned_motor_rpm, rel=0.05, abs=2)
    # Each target leads the current reference by the feedforward lead time.
    lead_counts = peak.velocity_dps * stream_lead_seconds(500) * 6.0 / 360.0 * 16384
    current_counts = 10_000 + peak.position_deg * 6.0 / 360.0 * 16384
    assert abs(peak.target_coordinate_counts - current_counts) == pytest.approx(abs(lead_counts), rel=0.05)
    final = frames[-1]
    assert final.target_coordinate_counts == round(10_000 + 40.0 * 6.0 / 360.0 * 16384)


def test_pan_targets_wrap_freely_past_a_full_turn_like_tilt() -> None:
    runtime = PlannedMotionRuntime()
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id, coordinate_counts=0, speed_rpm=0, minimum_angle_deg=None, maximum_angle_deg=None, now=0.0
        )
    # 450 degrees on Pan is one and a quarter turns of continuous rotation.
    result = runtime.set_target(1, 450.0, now=0.0)
    assert result["state"] == "moving" and result["mode"] == "planned_position"
    # The only bound left is the signed 24-bit F5 coordinate range (about 85 platform turns each way).
    span = runtime.snapshot()["axes"]["1"]["position_range_degrees"]
    assert span["minimum"] < -30_000 and span["maximum"] > 30_000
