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


def finite_number(value: object) -> float | None:
    """Accept only real finite numeric values; booleans are not measurements."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None
