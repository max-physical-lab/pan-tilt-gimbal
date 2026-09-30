from __future__ import annotations

import pytest

from gimbalctl.motion_runtime import (
    POSITION_TRACKING_TOLERANCE_DEGREES,
    POSITION_UPDATE_PERIOD_SECONDS,
    POSITION_UPDATE_RATE_HZ,
    PlannedMotionRuntime,
)


def test_position_control_uses_can_verified_update_target() -> None:
    assert POSITION_UPDATE_RATE_HZ == 100
    assert POSITION_UPDATE_PERIOD_SECONDS == pytest.approx(0.01)


def test_capture_uses_axis_specific_scales_and_bounded_relative_limits() -> None:
    runtime = PlannedMotionRuntime()

    pan = runtime.capture_reference(
        1,
        coordinate_counts=100_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=45,
        now=1.0,
    )
    tilt = runtime.capture_reference(
        2,
        coordinate_counts=200_000,
        speed_rpm=0,
        minimum_angle_deg=-180,
        maximum_angle_deg=360,
        now=1.0,
    )

    assert pan["mode"] == "planned_position"
    assert pan["position_range_degrees"] == {"minimum": -30.0, "maximum": 45.0}
    assert pan["gear_reduction_ratio_motor_rev_per_platform_rev"] == 6.0
    assert tilt["position_range_degrees"] == {"minimum": -180.0, "maximum": 360.0}
    assert tilt["gear_reduction_ratio_motor_rev_per_platform_rev"] == 4.0


def test_tilt_without_requested_limits_uses_full_signed_f5_range() -> None:
    runtime = PlannedMotionRuntime()
    captured_counts = 125_000

    tilt = runtime.capture_reference(
        2,
        coordinate_counts=captured_counts,
        speed_rpm=0,
        now=1.0,
    )

    limits = tilt["position_range_degrees"]
    assert limits["minimum"] < -40_000
    assert limits["maximum"] > 40_000
    assert tilt["gear_reduction_ratio_motor_rev_per_platform_rev"] == 4.0
    assert -(1 << 23) < runtime._axes[2].profile.target_coordinate(captured_counts, limits["minimum"]) < (1 << 23)
    assert -(1 << 23) < runtime._axes[2].profile.target_coordinate(captured_counts, limits["maximum"]) < (1 << 23)


def test_capture_rejects_ranges_outside_envelope_or_f5_coordinate() -> None:
    runtime = PlannedMotionRuntime()
    with pytest.raises(ValueError, match="configured axis envelope"):
        runtime.capture_reference(
            1,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-91,
            maximum_angle_deg=45,
            now=1.0,
        )

    with pytest.raises(ValueError, match="signed 24-bit F5"):
        runtime.capture_reference(
            2,
            coordinate_counts=(1 << 23) - 100,
            speed_rpm=0,
            minimum_angle_deg=-1,
            maximum_angle_deg=1,
            now=1.0,
        )


def test_target_path_is_jerk_limited_and_requires_encoder_confirmation() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        2,
        coordinate_counts=123_456,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(2, 10.0, now=0.0)

    final_setpoint = None
    now = 0.0
    for _ in range(5000):
        now += 0.005
        setpoints = runtime.step(0.005, now=now)
        if setpoints:
            final_setpoint = setpoints[-1]
        if runtime.state_for_axis(2) == "settling":
            break

    assert final_setpoint is not None
    assert final_setpoint.target_coordinate_counts == 123_456 + round(10 * 16384 * 4 / 360)
    assert runtime.state_for_axis(2) == "settling"
    assert runtime.has_active_motion(2)
    assert runtime.hold_setpoint(2) == final_setpoint

    for index in range(3):
        state = runtime.update_feedback(
            2,
            coordinate_counts=final_setpoint.target_coordinate_counts,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
        )
    assert state["state"] == "settled"
    assert state["tracking_error_degrees"] == 0.0
    assert not runtime.has_active_motion(2)

    released = runtime.release_reference(2, now=now + 0.4)
    assert released["released"] is True
    assert released["mode"] == "speed"


def test_short_pan_s_curve_after_long_move_reaches_encoder_settling() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=100_000,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    def complete_move(target_deg: float, now: float) -> float:
        runtime.set_target(1, target_deg, now=now)
        setpoint = None
        for index in range(5_000):
            now += POSITION_UPDATE_PERIOD_SECONDS
            setpoints = runtime.step(POSITION_UPDATE_PERIOD_SECONDS, now=now)
            if setpoints:
                setpoint = setpoints[-1]
            if runtime.state_for_axis(1) == "settling":
                break
        assert runtime.state_for_axis(1) == "settling"
        assert setpoint is not None
        for index in range(3):
            state = runtime.update_feedback(
                1,
                coordinate_counts=setpoint.target_coordinate_counts,
                speed_rpm=0,
                now=now + 0.1 * (index + 1),
            )
        assert state["state"] == "settled"
        return now + 0.3

    now = complete_move(30.8, 0.0)
    now = complete_move(39.2, now)

    assert runtime.state_for_axis(1) == "settled"


def test_encoder_feedback_window_waits_until_all_axis_trajectories_finish() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )
    runtime.capture_reference(2, coordinate_counts=0, speed_rpm=0, now=0.0)
    runtime.set_target(1, 1.0, now=0.0)
    runtime.set_target(2, 20.0, now=0.0)

    pan_waiting_for_feedback = False
    now = 0.0
    for _ in range(2_000):
        now += 0.01
        runtime.step(0.01, now=now)
        states = runtime.snapshot(now=now)["axes"]
        if states["1"]["state"] == "settling" and states["2"]["state"] == "moving":
            pan_waiting_for_feedback = True
            assert runtime.has_trajectory_in_progress()
        if not runtime.has_trajectory_in_progress():
            break

    assert pan_waiting_for_feedback
    assert states["1"]["state"] == "settling"
    assert states["2"]["state"] == "settling"
    assert not runtime.has_trajectory_in_progress()


@pytest.mark.parametrize(
    ("encoder_residual_counts", "expected_state"),
    [(46, "settled"), (55, "settling")],
)
def test_settling_tolerance_accepts_only_bounded_static_encoder_residual(
    encoder_residual_counts: int,
    expected_state: str,
) -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=30,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )
    runtime.set_target(1, -4.5, now=0.0)

    now = 0.0
    for _ in range(2_000):
        now += 0.01
        runtime.step(0.01, now=now)
        if runtime.state_for_axis(1) == "settling":
            break
    assert runtime.state_for_axis(1) == "settling"
    target_counts = runtime.hold_setpoint(1).target_coordinate_counts

    for index in range(3):
        state = runtime.update_feedback(
            1,
            coordinate_counts=target_counts + encoder_residual_counts,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
        )

    expected_error = -encoder_residual_counts / runtime._axes[1].profile.position_counts_per_platform_degree
    assert POSITION_TRACKING_TOLERANCE_DEGREES == 0.20
    assert state["tracking_error_degrees"] == pytest.approx(expected_error)
    assert state["state"] == expected_state


def test_f5_trace_preserves_command_timing_and_detects_cursor_gaps() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=100_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=1.0,
    )
    runtime.set_target(1, 10.0, now=1.0)
    setpoint = runtime.step(0.005, now=1.005)[0]
    runtime.mark_sent(setpoint, sent_at=1.005)

    trace = runtime.trace_snapshot(1, after_sequence=0, limit=10)
    assert trace["latest_sequence"] == 1
    assert trace["dropped_samples"] == 0
    assert trace["samples"] == [
        {
            "sequence": 1,
            "monotonic": 1.005,
            "generation": setpoint.generation,
            "target_coordinate_counts": setpoint.target_coordinate_counts,
            "speed_limit_rpm": setpoint.speed_limit_rpm,
            "acceleration": setpoint.acceleration,
            "position_degrees": round(setpoint.position_deg, 6),
            "velocity_degrees_per_second": round(setpoint.velocity_dps, 6),
            "mode": "angle",
        }
    ]
    assert runtime.trace_snapshot(1, after_sequence=1)["samples"] == []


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
