from __future__ import annotations

import math

import pytest

from gimbalctl.motion.speed_units import (
    F6_MAX_SPEED_RPM,
    motor_rpm_to_platform_rad_s,
    platform_rad_s_to_f6,
)


@pytest.mark.parametrize(("axis", "ratio"), [(1, 6.0), (2, 4.0)])
def test_platform_rad_s_converts_to_signed_f6_field_and_back(axis: int, ratio: float) -> None:
    request = 30.0 * 2.0 * math.pi / (60.0 * ratio)
    command = platform_rad_s_to_f6(axis, request)

    assert command.requested_platform_rad_s == pytest.approx(request)
    assert command.motor_rpm == 30
    assert command.speed_field_rpm == 30
    assert command.clockwise is False
    assert command.effective_platform_rad_s == pytest.approx(request)

    reverse = platform_rad_s_to_f6(axis, -request)
    assert reverse.motor_rpm == -30
    assert reverse.clockwise is True
    assert motor_rpm_to_platform_rad_s(axis, reverse.motor_rpm) == pytest.approx(-request)


def test_half_rpm_rounds_away_from_zero_and_sub_half_rpm_is_rejected() -> None:
    half_rpm_rate = math.pi / (60.0 * 6.0)

    assert platform_rad_s_to_f6(1, half_rpm_rate).motor_rpm == 1
    assert platform_rad_s_to_f6(1, -half_rpm_rate).motor_rpm == -1
    with pytest.raises(ValueError, match="below the 1 RPM"):
        platform_rad_s_to_f6(1, half_rpm_rate * 0.99)


def test_exact_zero_is_preserved_and_f6_limit_is_enforced() -> None:
    assert platform_rad_s_to_f6(1, 0.0).motor_rpm == 0
    maximum = motor_rpm_to_platform_rad_s(1, F6_MAX_SPEED_RPM)
    assert platform_rad_s_to_f6(1, maximum).speed_field_rpm == F6_MAX_SPEED_RPM
    with pytest.raises(ValueError, match="F6 speed field"):
        platform_rad_s_to_f6(1, maximum * 1.01)


@pytest.mark.parametrize("value", [True, math.inf, -math.inf, math.nan, "1"])
def test_non_finite_or_non_numeric_requests_are_rejected(value: object) -> None:
    with pytest.raises(ValueError):
        platform_rad_s_to_f6(1, value)  # type: ignore[arg-type]


def test_huge_finite_request_is_rejected_before_quantization() -> None:
    with pytest.raises(ValueError, match="outside the supported numeric range"):
        platform_rad_s_to_f6(1, 1e308)
