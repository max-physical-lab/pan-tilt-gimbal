from __future__ import annotations

import pytest

from gimbalctl.motion.axis_calibration import (
    AXIS_GEAR_REDUCTION_RATIOS,
    PAN_GEAR_REDUCTION_RATIO,
    TILT_GEAR_REDUCTION_RATIO,
    motor_degrees_to_platform_degrees,
    motor_rpm_to_platform_degrees_per_second,
    platform_scale_payload,
)


def test_each_axis_uses_its_confirmed_gear_ratio() -> None:
    assert dict(AXIS_GEAR_REDUCTION_RATIOS) == {1: 6.0, 2: 4.0}
    assert PAN_GEAR_REDUCTION_RATIO == 6.0
    assert TILT_GEAR_REDUCTION_RATIO == 4.0
    assert platform_scale_payload(1) == {
        "platform_scale_configured": True,
        "gear_reduction_ratio_motor_rev_per_platform_rev": 6.0,
    }
    assert platform_scale_payload(2) == {
        "platform_scale_configured": True,
        "gear_reduction_ratio_motor_rev_per_platform_rev": 4.0,
    }


def test_platform_conversion_uses_the_per_axis_gear_ratio() -> None:
    assert motor_rpm_to_platform_degrees_per_second(1, 60) == pytest.approx(60.0)
    assert motor_degrees_to_platform_degrees(1, 360) == pytest.approx(60.0)
    assert motor_rpm_to_platform_degrees_per_second(2, 60) == pytest.approx(90.0)
    assert motor_degrees_to_platform_degrees(2, 360) == pytest.approx(90.0)


def test_unknown_axis_id_is_not_silently_assigned_a_scale() -> None:
    with pytest.raises(ValueError, match="unknown gimbal axis ID"):
        platform_scale_payload(3)
