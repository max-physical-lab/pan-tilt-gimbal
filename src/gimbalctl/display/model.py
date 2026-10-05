"""Typed display values with explicit freshness and calibration state."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import math
from typing import TypeAlias


Scalar: TypeAlias = float | int | bool | str


class DataQuality(StrEnum):
    FRESH = "fresh"
    DEGRADED = "degraded"
    STALE = "stale"
    UNCALIBRATED = "uncalibrated"
    UNAVAILABLE = "unavailable"


@dataclass(frozen=True, slots=True)
class Metric:
    """A value and the evidence needed to decide whether it may be displayed."""

    value: Scalar | None
    unit: str = ""
    quality: DataQuality = DataQuality.UNAVAILABLE
    sampled_monotonic: float | None = None
    source: str = ""
    reason: str | None = None

    @property
    def usable(self) -> bool:
        if self.value is None or self.quality not in {DataQuality.FRESH, DataQuality.DEGRADED}:
            return False
        return not isinstance(self.value, float) or math.isfinite(self.value)

    @classmethod
    def unavailable(cls, *, unit: str = "", source: str = "", reason: str = "no_sample") -> Metric:
        return cls(None, unit, DataQuality.UNAVAILABLE, None, source, reason)


@dataclass(frozen=True, slots=True)
class AxisTelemetry:
    """Read-only motor data; encoder angle is not camera pointing direction."""

    node_id: int
    encoder_angle: Metric
    encoder_absolute: Metric
    encoder_turns: Metric
    speed_rpm: Metric
    holding: Metric


@dataclass(frozen=True, slots=True)
class AttitudeTelemetry:
    roll: Metric
    pitch: Metric
    sample_rate_hz: Metric
    age_seconds: Metric
    dropped_samples: int


@dataclass(frozen=True, slots=True)
class HostTelemetry:
    cpu_percent: Metric
    temperature_c: Metric
    memory_percent: Metric
    load_1m: Metric
    uptime_seconds: Metric


@dataclass(frozen=True, slots=True)
class DisplaySnapshot:
    """Immutable rendering input assembled from independent, read-only sources."""

    sampled_monotonic: float
    clock: str
    motor_power: Metric
    can_state: Metric
    axes: tuple[AxisTelemetry, ...]
    fan_mode: Metric
    fan_output: Metric
    imu: AttitudeTelemetry
    host: HostTelemetry


def finite_number(value: object) -> float | None:
    """Accept only real finite numeric values; booleans are not measurements."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None
