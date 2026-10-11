"""Motor-power-to-fan curve for the Nidec pair.

Heat in the motors follows the electrical power they draw, so the fans are driven from the measured
motor power instead of a temperature probe: duty is proportional to power, from ``start_watts`` up to
``full_scale_watts``, capped at ``maximum_duty_percent``. The power is smoothed with a fast attack and
a slow release, which mimics the thermal mass (heat arrives at once, leaves slowly) and keeps the fan
from surging with every move.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

DEFAULT_FULL_SCALE_WATTS = 30.0  # bench: pan+tilt flat out peaked near 29 W; replace with the measured range
DEFAULT_START_WATTS = 8.0  # bench: both motors holding still draw about 6 W
DEFAULT_HYSTERESIS_WATTS = 1.0
DEFAULT_MINIMUM_DUTY_PERCENT = 15  # the Nidec fans stall at or below ~12 %
DEFAULT_MAXIMUM_DUTY_PERCENT = 45
DEFAULT_ATTACK_SECONDS = 3.0
DEFAULT_RELEASE_SECONDS = 30.0
STALL_DUTY_PERCENT = 12


@dataclass(frozen=True)
class PowerFanSettings:
    """User-adjustable power-to-fan curve."""

    full_scale_watts: float = DEFAULT_FULL_SCALE_WATTS
    start_watts: float = DEFAULT_START_WATTS
    hysteresis_watts: float = DEFAULT_HYSTERESIS_WATTS
    minimum_duty_percent: int = DEFAULT_MINIMUM_DUTY_PERCENT
    maximum_duty_percent: int = DEFAULT_MAXIMUM_DUTY_PERCENT
    attack_seconds: float = DEFAULT_ATTACK_SECONDS
    release_seconds: float = DEFAULT_RELEASE_SECONDS
    # Output while Auto cannot read the motor power: a blind fan runs hard rather than risk the motors.
    failsafe_duty_percent: int = 100

    @classmethod
    def parse(cls, raw: object, *, base: PowerFanSettings | None = None) -> PowerFanSettings:
        if not isinstance(raw, dict):
            raise ValueError("settings must be a JSON object")
        unknown = set(raw) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"unknown fan setting(s): {', '.join(sorted(unknown))}")
        merged = asdict(base or cls())
        merged.update(raw)

        full = _number(merged["full_scale_watts"], "full_scale_watts", 2.0, 200.0)
        start = _number(merged["start_watts"], "start_watts", 0.0, 100.0)
        hysteresis = _number(merged["hysteresis_watts"], "hysteresis_watts", 0.1, 10.0)
        attack = _number(merged["attack_seconds"], "attack_seconds", 0.2, 60.0)
        release = _number(merged["release_seconds"], "release_seconds", 1.0, 600.0)
        minimum = _integer(merged["minimum_duty_percent"], "minimum_duty_percent", STALL_DUTY_PERCENT + 1, 90)
        maximum = _integer(merged["maximum_duty_percent"], "maximum_duty_percent", 20, 100)
        failsafe = _integer(merged["failsafe_duty_percent"], "failsafe_duty_percent", 20, 100)
        if start + 1.0 > full:
            raise ValueError("full_scale_watts must be at least 1 W above start_watts")
        if start - hysteresis < 0.0:
            raise ValueError("hysteresis_watts must not exceed start_watts")
        if minimum > maximum:
            raise ValueError("minimum_duty_percent must not exceed maximum_duty_percent")
        return cls(full, start, hysteresis, minimum, maximum, attack, release, failsafe)


def _number(value: object, field: str, low: float, high: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{field} must be a number")
    try:
        converted = float(value)
    except OverflowError as exc:
        raise ValueError(f"{field} must be finite") from exc
    if not math.isfinite(converted):
        raise ValueError(f"{field} must be finite")
    if not low <= converted <= high:
        raise ValueError(f"{field} must be between {low:g} and {high:g}")
    return converted


def _integer(value: object, field: str, low: int, high: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ValueError(f"{field} must be an integer from {low} to {high}")
    return value


def power_duty_percent(watts: float, settings: PowerFanSettings, *, was_running: bool) -> int:
    """Off below ``start - hysteresis``; proportional to power (floored at the minimum run duty) above ``start``."""

    stop = settings.start_watts - settings.hysteresis_watts
    if watts <= stop:
        return 0
    if watts < settings.start_watts:
        return settings.minimum_duty_percent if was_running else 0
    fraction = min(max(watts / settings.full_scale_watts, 0.0), 1.0)
    return max(settings.minimum_duty_percent, math.floor(settings.maximum_duty_percent * fraction + 0.5))


class PowerSmoother:
    """First-order filter with separate rise and fall time constants (fast attack, slow release)."""

    def __init__(self) -> None:
        self.value: float | None = None
        self._at: float | None = None

    def update(self, watts: float, now: float, settings: PowerFanSettings) -> float:
        if self.value is None or self._at is None:
            self.value = watts
        else:
            tau = settings.attack_seconds if watts > self.value else settings.release_seconds
            self.value += (watts - self.value) * (1.0 - math.exp(-max(now - self._at, 0.0) / tau))
        self._at = now
        return self.value
