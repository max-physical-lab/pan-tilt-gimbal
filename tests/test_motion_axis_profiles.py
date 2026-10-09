from __future__ import annotations

from dataclasses import FrozenInstanceError
import math

import pytest

from gimbalctl.motion.axis_profiles import (
    EXPERIMENT_F5_SPEED_COMMAND_SCALE,
    F5_SPEED_PARAMETER_BASE_SUBDIVISION,
    MAX_CONFIGURABLE_POSITION_SPEED_DPS,
    PAN_F5_SPEED_COMMAND_SCALE,
    TILT_F5_SPEED_COMMAND_SCALE,
    _f5_speed_limit_rpm,
    build_motion_axis_profiles,
)


def test_default_profiles_are_immutable_and_preserve_axis_configuration() -> None:
    profiles = build_motion_axis_profiles({'GIMBAL_PAN_MAX_VELOCITY_DPS': '15', 'GIMBAL_PAN_MAX_ACCELERATION_DPS2': '20', 'GIMBAL_PAN_MAX_JERK_DPS3': '80', 'GIMBAL_TILT_MAX_VELOCITY_DPS': '15', 'GIMBAL_TILT_MAX_ACCELERATION_DPS2': '20', 'GIMBAL_TILT_MAX_JERK_DPS3': '80'})

    assert tuple(profiles) == (1, 2)
    assert profiles[1].name == "Pan / 水平"
    assert profiles[1].gear_reduction_ratio == 6.0
    assert profiles[1].limits.max_velocity_dps == 15.0
    assert profiles[1].limits.max_acceleration_dps2 == 20.0
    assert profiles[1].limits.max_jerk_dps3 == 80.0
    # Pan shares Tilt's model: no angle bound, only the F5 coordinate range limits it.
    assert profiles[1].limits.minimum_angle_deg is None
    assert profiles[1].limits.maximum_angle_deg is None
    assert profiles[1].f5_speed_command_scale == PAN_F5_SPEED_COMMAND_SCALE == 0.97
    assert profiles[1].position_speed_limit_rpm == 14

    assert profiles[2].name == "Tilt / 垂直"
    assert profiles[2].gear_reduction_ratio == 4.0
    assert profiles[2].limits.max_velocity_dps == 15.0
    assert profiles[2].limits.max_acceleration_dps2 == 20.0
    assert profiles[2].limits.max_jerk_dps3 == 80.0
    assert profiles[2].limits.minimum_angle_deg is None
    assert profiles[2].limits.maximum_angle_deg is None
    assert profiles[2].f5_speed_command_scale == TILT_F5_SPEED_COMMAND_SCALE == 0.97
    assert profiles[2].position_speed_limit_rpm == 9
    assert F5_SPEED_PARAMETER_BASE_SUBDIVISION == 16
    assert EXPERIMENT_F5_SPEED_COMMAND_SCALE == 1.0

    with pytest.raises(TypeError):
        profiles[3] = profiles[1]  # type: ignore[index]
    with pytest.raises(FrozenInstanceError):
        profiles[1].f5_speed_command_scale = 1.0


def test_builder_uses_only_the_explicit_environment_mapping(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("GIMBAL_PAN_MAX_VELOCITY_DPS", "999")
    profiles = build_motion_axis_profiles(
        {
            "GIMBAL_PAN_MAX_VELOCITY_DPS": "960",
            "GIMBAL_PAN_MAX_ACCELERATION_DPS2": "10000",
            "GIMBAL_PAN_MAX_JERK_DPS3": "20000",
            "GIMBAL_PAN_MINIMUM_ANGLE_DEG": "-60.5",
            "GIMBAL_PAN_MAXIMUM_ANGLE_DEG": "61.5",
            "GIMBAL_TILT_MAX_VELOCITY_DPS": "30",
            "GIMBAL_TILT_MINIMUM_ANGLE_DEG": "-360",
            "GIMBAL_TILT_MAXIMUM_ANGLE_DEG": "720",
        }
    )

    assert profiles[1].limits.max_velocity_dps == MAX_CONFIGURABLE_POSITION_SPEED_DPS
    assert profiles[1].limits.max_acceleration_dps2 == 10000.0
    assert profiles[1].limits.max_jerk_dps3 == 20000.0
    assert profiles[1].limits.minimum_angle_deg == -60.5
    assert profiles[1].limits.maximum_angle_deg == 61.5
    assert profiles[2].limits.max_velocity_dps == 30.0
    assert profiles[2].limits.minimum_angle_deg == -360.0
    assert profiles[2].limits.maximum_angle_deg == 720.0


@pytest.mark.parametrize(
    ("name", "value", "message"),
    [
        ("GIMBAL_TILT_MAX_VELOCITY_DPS", "0", "finite positive number"),
        ("GIMBAL_PAN_MAX_ACCELERATION_DPS2", "nan", "finite positive number"),
        ("GIMBAL_TILT_MAX_JERK_DPS3", "bad", "finite positive number"),
        ("GIMBAL_PAN_MINIMUM_ANGLE_DEG", "inf", "finite number"),
    ],
)
def test_builder_rejects_invalid_environment_values(name: str, value: str, message: str) -> None:
    with pytest.raises(ValueError, match=message):
        build_motion_axis_profiles({name: value})


@pytest.mark.parametrize("motor_subdivision", [1, 16, 256])
def test_f5_speed_conversion_accepts_supported_subdivision_values(motor_subdivision: int) -> None:
    assert _f5_speed_limit_rpm(
        960.0,
        1.0,
        motor_subdivision=motor_subdivision,
    ) >= 1


@pytest.mark.parametrize("motor_subdivision", [0, 257, True, 16.0])
def test_f5_speed_conversion_rejects_invalid_subdivision(motor_subdivision: object) -> None:
    with pytest.raises(ValueError, match="motor_subdivision must be an integer from 1 to 256"):
        _f5_speed_limit_rpm(
            60.0,
            1.0,
            motor_subdivision=motor_subdivision,  # type: ignore[arg-type]
        )


@pytest.mark.parametrize("speed_command_scale", [0.0, -0.1, 1.0001, math.inf, math.nan, True, "0.9"])
def test_f5_speed_conversion_rejects_invalid_command_scale(speed_command_scale: object) -> None:
    with pytest.raises(ValueError, match=r"speed_command_scale must be finite and in \(0, 1\]"):
        _f5_speed_limit_rpm(
            60.0,
            1.0,
            speed_command_scale=speed_command_scale,  # type: ignore[arg-type]
        )


def test_f5_speed_conversion_floors_with_epsilon_and_rejects_subunit_field() -> None:
    # 6 dps maps to exactly one speed-field unit at 16 subdivisions; the
    # epsilon preserves that result when binary floating-point is just low.
    assert _f5_speed_limit_rpm(6.0 * (1.0 - 0.5e-9), 1.0) == 1
    assert _f5_speed_limit_rpm(6.006, 1.0) == 1
    assert _f5_speed_limit_rpm(60.0, 1.0, speed_command_scale=0.97) == 9
    assert _f5_speed_limit_rpm(60.0, 1.0, speed_command_scale=1.0) == 10

    with pytest.raises(ValueError, match="below the minimum safe F5 speed-field resolution"):
        _f5_speed_limit_rpm(5.999999, 1.0)


def test_builder_defaults_are_the_permissive_maxima_with_velocity_bound_by_the_driver_rpm() -> None:
    profiles = build_motion_axis_profiles({})

    for profile in profiles.values():
        assert profile.limits.max_acceleration_dps2 == 100_000.0
        assert profile.limits.max_jerk_dps3 == 100_000.0
        rpm = profile.limits.max_velocity_dps * profile.f5_speed_command_scale * profile.gear_reduction_ratio / 6.0
        assert rpm == pytest.approx(3000.0)
