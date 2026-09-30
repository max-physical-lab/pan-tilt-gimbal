"""Robust per-signal display ranges for compact, auto-scaled charts."""

from __future__ import annotations

from dataclasses import dataclass
import math
from collections.abc import Iterable


@dataclass(frozen=True, slots=True)
class DisplayRange:
    minimum: float
    maximum: float
    actual_minimum: float | None
    actual_maximum: float | None
    clipped_low: bool
    clipped_high: bool
    count: int


def _quantile(sorted_values: list[float], fraction: float) -> float:
    if len(sorted_values) == 1:
        return sorted_values[0]
    position = (len(sorted_values) - 1) * fraction
    low_index = math.floor(position)
    high_index = math.ceil(position)
    weight = position - low_index
    return sorted_values[low_index] * (1 - weight) + sorted_values[high_index] * weight


def robust_display_range(
    values: Iterable[object],
    *,
    minimum_span: float,
    lower_quantile: float = 0.05,
    upper_quantile: float = 0.95,
    padding_fraction: float = 0.08,
    symmetric: bool = False,
) -> DisplayRange:
    """Scale normal variation while reporting, never discarding, real extrema."""
    if not (math.isfinite(minimum_span) and minimum_span > 0):
        raise ValueError("minimum_span must be positive and finite")
    if not (0 <= lower_quantile < upper_quantile <= 1):
        raise ValueError("quantiles must satisfy 0 <= lower < upper <= 1")
    if not (math.isfinite(padding_fraction) and padding_fraction >= 0):
        raise ValueError("padding_fraction must be finite and nonnegative")

    sorted_values = sorted(
        float(value)
        for value in values
        if not isinstance(value, bool)
        and isinstance(value, (int, float))
        and math.isfinite(value)
    )
    if not sorted_values:
        return DisplayRange(-minimum_span / 2, minimum_span / 2, None, None, False, False, 0)

    actual_minimum, actual_maximum = sorted_values[0], sorted_values[-1]
    minimum = _quantile(sorted_values, lower_quantile)
    maximum = _quantile(sorted_values, upper_quantile)
    if symmetric:
        extent = max(abs(minimum), abs(maximum), minimum_span / 2)
        minimum, maximum = -extent, extent
    else:
        span = maximum - minimum
        if span < minimum_span:
            center = (minimum + maximum) / 2
            minimum, maximum = center - minimum_span / 2, center + minimum_span / 2
        padding = (maximum - minimum) * padding_fraction
        minimum -= padding
        maximum += padding

    return DisplayRange(
        minimum,
        maximum,
        actual_minimum,
        actual_maximum,
        actual_minimum < minimum,
        actual_maximum > maximum,
        len(sorted_values),
    )
