from __future__ import annotations

import pytest

from gimbalctl.axis_calibration import (
    AXIS_GEAR_REDUCTION_RATIOS,
    PAN_GEAR_REDUCTION_RATIO,
    motor_degrees_to_platform_degrees,
    motor_rpm_to_platform_degrees_per_second,
    platform_scale_payload,
)


def test_only_the_physically_confirmed_pan_ratio_is_configured() -> None:
    assert dict(AXIS_GEAR_REDUCTION_RATIOS) == {1: 6.0, 2: None}
    assert PAN_GEAR_REDUCTION_RATIO == 6.0
    assert platform_scale_payload(1) == {
        "platform_scale_configured": True,
        "gear_reduction_ratio_motor_rev_per_platform_rev": 6.0,
    }
    assert platform_scale_payload(2) == {
        "platform_scale_configured": False,
        "gear_reduction_ratio_motor_rev_per_platform_rev": None,
    }


def test_platform_conversion_is_explicitly_unavailable_for_uncalibrated_tilt() -> None:
    assert motor_rpm_to_platform_degrees_per_second(1, 60) == pytest.approx(60.0)
    assert motor_degrees_to_platform_degrees(1, 360) == pytest.approx(60.0)
    assert motor_rpm_to_platform_degrees_per_second(2, 60) is None
    assert motor_degrees_to_platform_degrees(2, 360) is None


def test_unknown_axis_id_is_not_silently_assigned_a_scale() -> None:
    with pytest.raises(ValueError, match="unknown gimbal axis ID"):
        platform_scale_payload(3)
