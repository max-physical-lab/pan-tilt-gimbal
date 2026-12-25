"""What each fan should do: settings, limits and the temperature and motor-power curves."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from pathlib import Path

DEFAULT_TARGET_TEMPERATURE_C = 50.0
DEFAULT_START_TEMPERATURE_C = 42.0
DEFAULT_MINIMUM_DUTY_PERCENT = 45
DEFAULT_HYSTERESIS_C = 2.0
TEMPERATURE_RANGE_C = (-20.0, 150.0)
START_TEMPERATURE_RANGE_C = (30.0, 65.0)
TARGET_TEMPERATURE_RANGE_C = (35.0, 75.0)
HYSTERESIS_RANGE_C = (0.5, 5.0)
THERMAL_ROOT = Path("/sys/class/thermal")
CPU_THERMAL_TYPES = {"cpu-thermal", "cpu_thermal"}
DEFAULT_FULL_SCALE_WATTS = 30.0  # bench: pan+tilt flat out peaked near 29 W; replace with the measured range
DEFAULT_START_WATTS = 8.0  # bench: both motors holding still draw about 6 W
DEFAULT_HYSTERESIS_WATTS = 1.0
DEFAULT_MOTOR_MINIMUM_DUTY_PERCENT = 15  # the Nidec fans stall at or below ~12 %
DEFAULT_MAXIMUM_DUTY_PERCENT = 45
DEFAULT_ATTACK_SECONDS = 3.0
DEFAULT_RELEASE_SECONDS = 30.0
STALL_DUTY_PERCENT = 12


@dataclass(frozen=True)
class FanSettings:
    """User-adjustable temperature-to-fan curve parameters."""

    start_temperature_c: float = DEFAULT_START_TEMPERATURE_C
    target_temperature_c: float = DEFAULT_TARGET_TEMPERATURE_C
    minimum_duty_percent: int = DEFAULT_MINIMUM_DUTY_PERCENT
    hysteresis_c: float = DEFAULT_HYSTERESIS_C
    # Output while Auto cannot decide (no fresh temperature, or no curve): 100 keeps the safe default.
    failsafe_duty_percent: int = 100

    @classmethod
    def parse(cls, raw: object, *, base: FanSettings | None = None) -> FanSettings:
        if not isinstance(raw, dict):
            raise ValueError("settings must be a JSON object")
        unknown = set(raw) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"unknown fan setting(s): {', '.join(sorted(unknown))}")
        previous = base or cls()
        merged = asdict(previous)
        merged.update(raw)

        start = _number(merged["start_temperature_c"], "start_temperature_c")
        target = _number(merged["target_temperature_c"], "target_temperature_c")
        minimum = merged["minimum_duty_percent"]
        hysteresis = _number(merged["hysteresis_c"], "hysteresis_c")
        failsafe = merged["failsafe_duty_percent"]
        if isinstance(failsafe, bool) or not isinstance(failsafe, int) or not 20 <= failsafe <= 100:
            raise ValueError("failsafe_duty_percent must be an integer from 20 to 100")
        if not START_TEMPERATURE_RANGE_C[0] <= start <= START_TEMPERATURE_RANGE_C[1]:
            raise ValueError(
                "start_temperature_c must be between "
                f"{START_TEMPERATURE_RANGE_C[0]:g} and {START_TEMPERATURE_RANGE_C[1]:g}°C"
            )
        if not TARGET_TEMPERATURE_RANGE_C[0] <= target <= TARGET_TEMPERATURE_RANGE_C[1]:
            raise ValueError(
                "target_temperature_c must be between "
                f"{TARGET_TEMPERATURE_RANGE_C[0]:g} and {TARGET_TEMPERATURE_RANGE_C[1]:g}°C"
            )
        if target < start + 2.0:
            raise ValueError("target_temperature_c must be at least 2°C above fan start")
        if isinstance(minimum, bool) or not isinstance(minimum, int) or not 20 <= minimum <= 90:
            raise ValueError("minimum_duty_percent must be an integer from 20 to 90")
        if not HYSTERESIS_RANGE_C[0] <= hysteresis <= HYSTERESIS_RANGE_C[1]:
            raise ValueError(
                f"hysteresis_c must be between {HYSTERESIS_RANGE_C[0]:g} and "
                f"{HYSTERESIS_RANGE_C[1]:g}°C"
            )
        return cls(start, target, minimum, hysteresis, failsafe)


@dataclass(frozen=True)
class PowerFanSettings:
    """User-adjustable power-to-fan curve."""

    full_scale_watts: float = DEFAULT_FULL_SCALE_WATTS
    start_watts: float = DEFAULT_START_WATTS
    hysteresis_watts: float = DEFAULT_HYSTERESIS_WATTS
    minimum_duty_percent: int = DEFAULT_MOTOR_MINIMUM_DUTY_PERCENT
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


def _number(value: object, field: str, low: float = -math.inf, high: float = math.inf) -> float:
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


def find_cpu_temperature_path(root: Path = THERMAL_ROOT) -> Path:
    """Find the named CPU thermal zone instead of assuming zone numbering."""

    try:
        for zone in sorted(root.glob("thermal_zone*")):
            try:
                sensor_type = (zone / "type").read_text(encoding="ascii").strip()
            except OSError:
                continue
            if sensor_type in CPU_THERMAL_TYPES:
                temperature_path = zone / "temp"
                if temperature_path.is_file():
                    return temperature_path
    except OSError as exc:
        raise ValueError(f"cannot inspect Pi CPU thermal sensors: {exc}") from exc
    raise ValueError("Pi CPU thermal sensor was not found")


def read_cpu_temperature(path: Path | None = None) -> float:
    """Read the Pi SoC thermal sensor in degrees Celsius."""

    sensor_path = path if path is not None else find_cpu_temperature_path()
    raw = sensor_path.read_text(encoding="ascii").strip()
    temperature = float(raw) / 1000.0
    if not math.isfinite(temperature) or not -20.0 <= temperature <= 150.0:
        raise ValueError(f"CPU temperature is outside the valid range: {raw!r}")
    return temperature


def auto_duty_percent(
    temperature_c: float,
    settings: FanSettings,
    *,
    was_running: bool,
) -> int:
    """Return an off/start/minimum-to-full linear curve with hysteresis."""

    stop_temperature = settings.start_temperature_c - settings.hysteresis_c
    if temperature_c <= stop_temperature:
        return 0
    if temperature_c < settings.start_temperature_c:
        return settings.minimum_duty_percent if was_running else 0
    if temperature_c >= settings.target_temperature_c:
        return 100
    fraction = (temperature_c - settings.start_temperature_c) / (
        settings.target_temperature_c - settings.start_temperature_c
    )
    interpolated = settings.minimum_duty_percent + fraction * (
        100 - settings.minimum_duty_percent
    )
    return math.floor(interpolated + 0.5)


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
