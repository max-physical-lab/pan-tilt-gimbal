from __future__ import annotations

import math

import pytest

from gimbalctl.hardware.fan_curves import PowerFanSettings, PowerSmoother, power_duty_percent


def test_defaults_are_inside_their_own_limits() -> None:
    defaults = PowerFanSettings()
    assert PowerFanSettings.parse({}) == defaults
    assert defaults.maximum_duty_percent == 45 and defaults.failsafe_duty_percent == 100
    assert defaults.minimum_duty_percent > 12  # the Nidec fans stall at or below ~12 %


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"start_temperature_c": 40}, "unknown fan setting"),
        ({"full_scale_watts": 8.5}, "at least 1 W above start_watts"),
        ({"full_scale_watts": 1}, "between 2 and 200"),
        ({"start_watts": -1}, "between 0 and 100"),
        ({"start_watts": 0.5, "hysteresis_watts": 1.0}, "must not exceed start_watts"),
        ({"minimum_duty_percent": 12}, "integer from 13 to 90"),
        ({"minimum_duty_percent": 50, "maximum_duty_percent": 45}, "must not exceed maximum"),
        ({"maximum_duty_percent": 45.0}, "integer from 20 to 100"),
        ({"failsafe_duty_percent": 10}, "integer from 20 to 100"),
        ({"attack_seconds": 0.0}, "between 0.2 and 60"),
        ({"release_seconds": math.inf}, "must be finite"),
        ({"full_scale_watts": True}, "must be a number"),
        ({"full_scale_watts": "30"}, "must be a number"),
    ],
)
def test_invalid_settings_are_refused(change: dict, message: str) -> None:
    with pytest.raises(ValueError, match=message):
        PowerFanSettings.parse(change)
    with pytest.raises(ValueError, match="JSON object"):
        PowerFanSettings.parse([])


def test_parse_merges_over_the_base() -> None:
    base = PowerFanSettings.parse({"full_scale_watts": 50, "start_watts": 12})
    updated = PowerFanSettings.parse({"maximum_duty_percent": 60}, base=base)
    assert (updated.full_scale_watts, updated.start_watts, updated.maximum_duty_percent) == (50.0, 12.0, 60)


def test_duty_is_proportional_to_power_between_start_and_full_scale() -> None:
    s = PowerFanSettings(full_scale_watts=30.0, start_watts=8.0, hysteresis_watts=1.0, minimum_duty_percent=15, maximum_duty_percent=45)
    assert power_duty_percent(0.0, s, was_running=False) == 0
    assert power_duty_percent(6.2, s, was_running=True) == 0  # holding torque alone never runs the fans
    assert power_duty_percent(15.0, s, was_running=False) == 22 or power_duty_percent(15.0, s, was_running=False) == 23
    assert power_duty_percent(15.0, s, was_running=False) == round(45 * 15 / 30 + 1e-9)
    assert power_duty_percent(30.0, s, was_running=False) == 45
    assert power_duty_percent(80.0, s, was_running=False) == 45  # capped
    ramp = [power_duty_percent(w, s, was_running=True) for w in range(8, 31)]
    assert ramp == sorted(ramp) and ramp[0] == 15 and ramp[-1] == 45  # monotone, floored while running


def test_hysteresis_keeps_a_running_fan_on_just_below_the_start_power() -> None:
    s = PowerFanSettings(start_watts=8.0, hysteresis_watts=1.0, minimum_duty_percent=15)
    assert power_duty_percent(7.5, s, was_running=True) == 15
    assert power_duty_percent(7.5, s, was_running=False) == 0
    assert power_duty_percent(7.0, s, was_running=True) == 0


def test_smoother_attacks_fast_and_releases_slowly() -> None:
    s = PowerFanSettings(attack_seconds=2.0, release_seconds=40.0)
    smoother = PowerSmoother()
    assert smoother.update(6.0, 0.0, s) == 6.0  # the first sample is taken as is
    rising = smoother.update(30.0, 2.0, s)
    assert rising == pytest.approx(6.0 + 24.0 * (1 - math.exp(-1.0)), rel=1e-6)
    falling = smoother.update(6.0, 4.0, s)
    assert falling > rising - 3.0  # a two-second fall barely moves it
    assert smoother.update(6.0, 4.0, s) == falling  # a repeat in the same instant changes nothing
