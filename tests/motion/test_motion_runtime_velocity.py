"""Tests for velocity/speed control, rate limits, and F5 scaling."""

from __future__ import annotations

import pytest
from gimbalctl.motion.runtime import (
    MAX_CONFIGURABLE_POSITION_SPEED_DPS,
    PAN_F5_SPEED_COMMAND_SCALE,
    PlannedMotionRuntime,
    TILT_F5_SPEED_COMMAND_SCALE,
)
from gimbalctl.motion.runtime_model import (
    POSITION_UPDATE_PERIOD_SECONDS,
    POSITION_UPDATE_RATE_HZ,
    _positive_limit_from_environment,
)


def test_position_control_uses_can_verified_update_target() -> None:
    assert POSITION_UPDATE_RATE_HZ == 100
    assert POSITION_UPDATE_PERIOD_SECONDS == pytest.approx(0.01)


def test_environment_velocity_caps_share_the_api_960_degree_per_second_ceiling(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv("GIMBAL_PAN_MAX_VELOCITY_DPS", "960")
    assert _positive_limit_from_environment(
        "GIMBAL_PAN_MAX_VELOCITY_DPS",
        15.0,
        maximum=MAX_CONFIGURABLE_POSITION_SPEED_DPS,
    ) == MAX_CONFIGURABLE_POSITION_SPEED_DPS

    monkeypatch.setenv("GIMBAL_PAN_MAX_VELOCITY_DPS", "1000")
    with pytest.raises(ValueError, match="must not exceed 960"):
        _positive_limit_from_environment(
            "GIMBAL_PAN_MAX_VELOCITY_DPS",
            15.0,
            maximum=MAX_CONFIGURABLE_POSITION_SPEED_DPS,
        )


def test_position_update_rate_is_selectable_only_while_idle() -> None:
    runtime = PlannedMotionRuntime()
    assert runtime.snapshot()["requested_update_rate_hz"] == 100
    changed = runtime.set_update_rate(500)
    assert changed["requested_update_rate_hz"] == 500
    assert runtime.update_period_seconds == pytest.approx(0.002)
    for rate in (300, 400):
        changed = runtime.set_update_rate(rate)
        assert changed["requested_update_rate_hz"] == rate
        assert runtime.update_period_seconds == pytest.approx(1.0 / rate)
    for unsupported in (250, 1000, 3750):
        with pytest.raises(ValueError, match="one of 100, 200, 300, 400, 500"):
            runtime.set_update_rate(unsupported)

    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-30,
            maximum_angle_deg=30,
            now=0.0,
        )
    runtime.set_waypoints([{1: 5.0, 2: 10.0}])
    with pytest.raises(ValueError, match="both axes are idle"):
        runtime.set_update_rate(100)


def test_velocity_cap_changes_per_axis_and_release_restores_configured_baseline() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    updated = runtime.set_velocity_cap(1, 120.0)
    assert updated["previous_max_velocity_dps"] == 15.0
    assert updated["max_velocity_dps"] == 120.0
    assert runtime.snapshot()["axes"]["1"]["max_velocity_degrees_per_second"] == 120.0
    assert runtime.snapshot()["axes"]["1"]["f5_speed_limit_rpm"] == 116
    assert runtime.snapshot()["axes"]["1"]["f5_speed_command_scale"] == PAN_F5_SPEED_COMMAND_SCALE
    assert runtime.snapshot()["axes"]["2"]["max_velocity_degrees_per_second"] == 15.0
    assert runtime.snapshot()["axes"]["2"]["motor_subdivision"] == 16
    assert runtime.snapshot()["axes"]["2"]["f5_speed_limit_rpm"] == 9
    assert runtime.snapshot()["axes"]["2"]["f5_speed_command_scale"] == TILT_F5_SPEED_COMMAND_SCALE

    released = runtime.release_reference(1, now=0.1)
    assert released["released"] is True
    assert runtime.snapshot()["axes"]["1"]["max_velocity_degrees_per_second"] == 15.0
    assert runtime.snapshot()["axes"]["1"]["f5_speed_command_scale"] == PAN_F5_SPEED_COMMAND_SCALE


@pytest.mark.parametrize(
    ("node_id", "gear_ratio", "motor_subdivision", "speed_scale"),
    [
        (1, 6.0, 16, PAN_F5_SPEED_COMMAND_SCALE),
        (2, 4.0, 12, TILT_F5_SPEED_COMMAND_SCALE),
    ],
)
def test_f5_integer_speed_limit_accounts_for_drive_subdivision(
    node_id: int,
    gear_ratio: float,
    motor_subdivision: int,
    speed_scale: float,
) -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        node_id,
        coordinate_counts=0,
        speed_rpm=0,
        motor_subdivision=motor_subdivision,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    for cap_dps in (15.0, 30.0, 60.0, 120.0, 240.0, 480.0, 960.0, 17.6):
        result = runtime.set_velocity_cap(node_id, cap_dps)
        speed_command_value = result["f5_speed_command_value"]
        platform_limit_dps = speed_command_value * 16 / motor_subdivision * 6.0 / gear_ratio
        expected_command_value = int(
            cap_dps * gear_ratio * motor_subdivision / 96.0 * speed_scale + 1e-9
        )

        assert result["motor_subdivision"] == motor_subdivision
        assert result["f5_speed_command_scale"] == speed_scale
        assert speed_command_value == expected_command_value
        assert result["f5_speed_limit_rpm"] == speed_command_value
        assert platform_limit_dps <= cap_dps * speed_scale + 1e-9
        if node_id == 1 and cap_dps == 15.0:
            assert speed_command_value == 14
            assert platform_limit_dps == 14.0
        if node_id == 2 and cap_dps == 15.0:
            assert speed_command_value == 7
            assert platform_limit_dps == 14.0
        if node_id == 2 and cap_dps == 30.0:
            assert speed_command_value == expected_command_value == 14
            assert platform_limit_dps == 28.0


def test_tilt_30_dps_cap_maps_to_exact_drive_speed_field() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        2,
        coordinate_counts=0,
        speed_rpm=0,
        motor_subdivision=16,
        minimum_angle_deg=-180,
        maximum_angle_deg=180,
        now=0.0,
    )

    result = runtime.set_velocity_cap(2, 30.0, f5_speed_command_scale=1.0)

    assert result["f5_speed_command_scale"] == 1.0
    assert result["f5_speed_limit_rpm"] == 20
    assert result["f5_effective_speed_limit_degrees_per_second"] == 30.0


def test_pan_30_dps_cap_maps_to_exact_drive_speed_field() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        motor_subdivision=16,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    result = runtime.set_velocity_cap(1, 30.0, f5_speed_command_scale=1.0)

    assert result["f5_speed_command_scale"] == 1.0
    assert result["f5_speed_limit_rpm"] == 30
    assert result["f5_effective_speed_limit_degrees_per_second"] == 30.0


def test_pan_30_dps_explicit_scale_selects_29_rpm_drive_field() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        motor_subdivision=16,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    result = runtime.set_velocity_cap(1, 30.0, f5_speed_command_scale=0.966667)

    assert result["f5_speed_command_scale"] == 0.966667
    assert result["f5_speed_limit_rpm"] == 29
    assert result["f5_effective_speed_limit_degrees_per_second"] == 29.0


def test_experiment_f5_scale_is_explicit_and_reference_release_restores_panel_default() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    result = runtime.set_velocity_cap(1, 30.0, f5_speed_command_scale=1.0)
    assert result["f5_speed_limit_rpm"] == 30
    assert runtime.snapshot()["axes"]["1"]["f5_speed_command_scale"] == 1.0

    released = runtime.release_reference(1, now=0.1)
    assert released["released"] is True
    assert runtime.snapshot()["axes"]["1"]["f5_speed_command_scale"] == PAN_F5_SPEED_COMMAND_SCALE


def test_velocity_cap_below_drive_speed_resolution_is_rejected_without_mutation() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        2,
        coordinate_counts=0,
        speed_rpm=0,
        motor_subdivision=12,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
    )

    with pytest.raises(ValueError, match="minimum safe F5 speed-field resolution"):
        runtime.set_velocity_cap(2, 1.0)

    assert runtime.snapshot()["axes"]["2"]["max_velocity_degrees_per_second"] == 15.0
