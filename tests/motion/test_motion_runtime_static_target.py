"""Tests for static target admission, retargeting, and continuity."""

from __future__ import annotations

import pytest
from gimbalctl.motion.runtime import PlannedMotionRuntime
from motion.motion_runtime_support import _assert_retarget_preserves_current_kinematics


def test_coordinated_static_target_is_latest_wins_with_continuity_and_limits() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=200)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=10_000,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )

    runtime.set_waypoints([{1: 30.0, 2: 25.0}], now=0.0)
    now = 0.0
    old_setpoint = None
    for _ in range(120):
        now += runtime.update_period_seconds
        setpoints = runtime.step(runtime.update_period_seconds, now=now)
        if setpoints:
            old_setpoint = setpoints[0]
    assert old_setpoint is not None
    before_first_retarget = runtime.snapshot(now=now)

    first_target = [{1: -10.0, 2: 35.0}]
    replaced = runtime.set_waypoints(first_target, now=now)
    assert replaced["status"] == "accepted"
    assert replaced["path"]["supersedes_active_path"] is True
    assert replaced["path"]["superseded_target"] == {"1": 30.0, "2": 25.0}
    assert not runtime.is_current(old_setpoint)
    _assert_retarget_preserves_current_kinematics(
        before_first_retarget, replaced["motion"]
    )

    for _ in range(10):
        now += runtime.update_period_seconds
        runtime.step(runtime.update_period_seconds, now=now)
    before_second_retarget = runtime.snapshot(now=now)
    latest_target = [{1: 12.0, 2: -15.0}]
    latest = runtime.set_waypoints(latest_target, now=now)
    assert latest["path"]["superseded_target"] == {"1": -10.0, "2": 35.0}
    assert latest["path"]["waypoints"] == [{1: 12.0, 2: -15.0}]
    _assert_retarget_preserves_current_kinematics(
        before_second_retarget, latest["motion"]
    )

    axis_limits = latest["motion"]["axes"]
    for node_id, peaks in latest["path"]["planned_peaks_by_axis"].items():
        limits = axis_limits[node_id]
        assert peaks["velocity_degrees_per_second"] <= (
            limits["max_velocity_degrees_per_second"] * 1.001
        )
        assert peaks["acceleration_degrees_per_second_squared"] <= (
            limits["max_acceleration_degrees_per_second_squared"] * 1.001
        )
        assert peaks["jerk_degrees_per_second_cubed"] <= (
            limits["max_jerk_degrees_per_second_cubed"] * 1.001
        )
    final_setpoints = {}
    for _ in range(20_000):
        now += runtime.update_period_seconds
        for point in runtime.step(runtime.update_period_seconds, now=now):
            final_setpoints[point.node_id] = point
        if runtime.snapshot(now=now)["coordinated_path"]["state"] == "awaiting_encoder_settle":
            break
    assert set(final_setpoints) == {1, 2}
    assert final_setpoints[1].position_deg == pytest.approx(12.0)
    assert final_setpoints[2].position_deg == pytest.approx(-15.0)
    assert runtime.snapshot(now=now)["coordinated_path"]["state"] == "awaiting_encoder_settle"


def test_active_latest_wins_rejects_queued_routes_duration_and_soft_limit_failure_atomically() -> None:
    runtime = PlannedMotionRuntime()
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    runtime.set_waypoints([{1: 20.0, 2: 10.0}], now=0.0)
    for index in range(20):
        runtime.step(0.01, now=(index + 1) * 0.01)
    active_path = runtime.snapshot(now=0.2)["coordinated_path"]

    with pytest.raises(ValueError, match="one static Pan/Tilt target"):
        runtime.set_waypoints([{1: 10.0, 2: 5.0}, {1: 0.0, 2: 0.0}], now=0.2)
    with pytest.raises(ValueError, match="absolute requested duration"):
        runtime.set_waypoints(
            [{1: 10.0, 2: 5.0}], requested_duration_seconds=1.0, now=0.2
        )
    with pytest.raises(ValueError, match="outside the configured soft limits"):
        runtime.set_waypoints([{1: 61.0, 2: 5.0}], now=0.2)

    assert runtime.snapshot(now=0.2)["coordinated_path"] == active_path
    assert active_path["waypoints"] == [{1: 20.0, 2: 10.0}]


def test_active_retarget_can_be_cancelled_as_one_coordinated_stop() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=200)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    runtime.set_waypoints([{1: 25.0, 2: 18.0}], now=0.0)
    now = 0.0
    for _ in range(100):
        now += runtime.update_period_seconds
        runtime.step(runtime.update_period_seconds, now=now)
    runtime.set_waypoints([{1: -20.0, 2: -10.0}], now=now)
    for _ in range(10):
        now += runtime.update_period_seconds
        runtime.step(runtime.update_period_seconds, now=now)

    stopped = runtime.request_stop(1, now=now)
    assert stopped["coordinated_stop"] is True
    assert {runtime.state_for_axis(axis) for axis in (1, 2)} == {"stopping"}
    assert runtime.snapshot(now=now)["coordinated_path"]["state"] == "stopping"


def test_cancelled_waypoint_path_stays_nonterminal_until_both_axes_settle() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=200)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    runtime.set_waypoints([{1: 40.0, 2: 30.0}])
    now = 0.0
    for _ in range(20):
        now += runtime.update_period_seconds
        runtime.step(runtime.update_period_seconds, now=now)

    runtime.request_stop(1, now=now)
    assert runtime.snapshot()["coordinated_path"]["state"] == "stopping"
    final_setpoints = {}
    for _ in range(20_000):
        now += runtime.update_period_seconds
        for setpoint in runtime.step(runtime.update_period_seconds, now=now):
            final_setpoints[setpoint.node_id] = setpoint
        if all(runtime.state_for_axis(axis) == "settling" for axis in (1, 2)):
            break
    assert set(final_setpoints) == {1, 2}
    assert runtime.snapshot()["coordinated_path"]["state"] == "awaiting_encoder_settle"

    for index in range(4):
        for node_id in (1, 2):
            runtime.update_feedback(
                node_id,
                coordinate_counts=final_setpoints[node_id].target_coordinate_counts,
                speed_rpm=0,
                now=now + 0.1 * (index + 1),
            )
    assert runtime.snapshot()["coordinated_path"]["state"] == "cancelled"


def test_speed_handoff_uses_measured_motor_direction_and_planned_stop() -> None:
    runtime = PlannedMotionRuntime()
    state = runtime.capture_reference(
        2,
        coordinate_counts=0,
        speed_rpm=4,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=2.0,
    )

    assert state["state"] == "stopping"
    assert state["planned_velocity_degrees_per_second"] is None
    assert runtime.has_active_motion(2)
    stop = runtime.request_stop(2, now=2.1)
    assert stop["state"] == "stopping"


def test_target_outside_captured_range_is_rejected() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-10,
        maximum_angle_deg=20,
        now=1.0,
    )
    with pytest.raises(ValueError, match="outside the configured soft limits"):
        runtime.set_target(1, 21.0, now=1.1)


def test_speed_trace_preserves_read_errors_without_counting_them_as_motion() -> None:
    runtime = PlannedMotionRuntime()
    runtime.record_speed_readback_error(
        1,
        error="CanTimeout: no response",
        now=1.0,
        request_started_at=0.9,
    )
    runtime.record_speed_readback(
        1,
        speed_rpm=-4,
        now=1.1,
        request_started_at=1.05,
    )

    trace = runtime.speed_trace_snapshot(1)

    assert trace["latest_sequence"] == 2
    assert trace["samples"][0]["status"] == "read_error"
    assert trace["samples"][0]["velocity_degrees_per_second"] is None
    assert trace["samples"][0]["request_round_trip_seconds"] == pytest.approx(0.1)
    assert trace["samples"][1]["status"] == "ok"
    assert trace["samples"][1]["request_round_trip_seconds"] == pytest.approx(0.05)
    assert trace["samples"][1]["velocity_degrees_per_second"] == pytest.approx(4.0)
    assert tuple(trace["samples"][1]) == (
        "sequence",
        "monotonic",
        "status",
        "speed_rpm",
        "request_started_monotonic",
        "request_round_trip_seconds",
        "velocity_degrees_per_second",
    )
    assert runtime.snapshot()["axes"]["1"]["observed_peak_velocity_degrees_per_second"] == pytest.approx(4.0)


def test_trace_lifecycle_preserves_deactivate_and_capture_reset_semantics() -> None:
    runtime = PlannedMotionRuntime()
    runtime.record_speed_readback_error(
        1,
        error="CanTimeout: no speed response",
        now=1.0,
    )
    runtime.record_speed_readback(1, speed_rpm=-4, now=1.1)
    runtime.record_motion_encoder_readback_error(
        1,
        error="CanTimeout: no encoder response",
        now=1.1,
    )

    runtime.deactivate_all()

    speed = runtime.speed_trace_snapshot(1)
    encoder = runtime.encoder_trace_snapshot(1)
    assert speed["first_available_sequence"] is None
    assert speed["latest_sequence"] == 2
    assert speed["dropped_samples"] == 0
    assert speed["samples"] == []
    assert encoder["latest_sequence"] == 1
    assert encoder["samples"][0]["status"] == "read_error"
    assert runtime.snapshot(now=1.2)["axes"]["1"][
        "observed_peak_velocity_degrees_per_second"
    ] == 0.0

    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=2.0,
    )
    speed = runtime.speed_trace_snapshot(1)
    encoder = runtime.encoder_trace_snapshot(1)
    assert speed["latest_sequence"] == speed["dropped_samples"] == 0
    assert speed["first_available_sequence"] is None
    assert encoder["latest_sequence"] == encoder["dropped_samples"] == 0
    assert encoder["first_available_sequence"] is None
