"""Pure platform-angle and SERVO42D F5 coordinate conversions.

These helpers describe the drive's coordinate field and count scale only.
Their representable range is not a mechanical safety envelope; callers must
continue to apply the axis' configured soft limits independently.
"""

from __future__ import annotations

import math


F5_COORDINATE_LIMIT_EXCLUSIVE = 1 << 23
F5_COORDINATE_LIMIT_SYMMETRIC = F5_COORDINATE_LIMIT_EXCLUSIVE - 1


def position_counts_per_platform_degree(
    encoder_counts_per_revolution: int,
    gear_reduction_ratio: float,
) -> float:
    """Return encoder counts per platform degree for the supplied axis scale."""

    return encoder_counts_per_revolution * gear_reduction_ratio / 360.0


def platform_degrees_to_f5_coordinate(
    reference_counts: int,
    position_degrees: float,
    *,
    encoder_counts_per_revolution: int,
    gear_reduction_ratio: float,
) -> int:
    """Map a platform-relative angle to an absolute F5 coordinate.

    Keep Python's built-in ``round`` semantics, including ties-to-even, to
    preserve the historical command counts exactly. The reference may be a
    cumulative signed-48-bit encoder value; this function does not truncate or
    validate it against the narrower F5 command field.
    """

    counts_per_degree = position_counts_per_platform_degree(
        encoder_counts_per_revolution,
        gear_reduction_ratio,
    )
    return reference_counts + round(position_degrees * counts_per_degree)


def f5_count_delta_to_platform_degrees(
    count_delta: int,
    *,
    encoder_counts_per_revolution: int,
    gear_reduction_ratio: float,
) -> float:
    """Convert a count delta (not an absolute cumulative coordinate) to degrees."""

    return count_delta / position_counts_per_platform_degree(
        encoder_counts_per_revolution,
        gear_reduction_ratio,
    )


def f5_coordinate_to_platform_degrees(
    coordinate_counts: int,
    reference_counts: int,
    *,
    encoder_counts_per_revolution: int,
    gear_reduction_ratio: float,
) -> float:
    """Convert a cumulative encoder coordinate to degrees from its reference."""

    return f5_count_delta_to_platform_degrees(
        coordinate_counts - reference_counts,
        encoder_counts_per_revolution=encoder_counts_per_revolution,
        gear_reduction_ratio=gear_reduction_ratio,
    )


def is_f5_coordinate_representable(coordinate_counts: int) -> bool:
    """Return whether a coordinate is accepted by the strict F5 24-bit gate."""

    return -F5_COORDINATE_LIMIT_EXCLUSIVE < coordinate_counts < F5_COORDINATE_LIMIT_EXCLUSIVE


def f5_relative_platform_degree_range(
    reference_counts: int,
    *,
    encoder_counts_per_revolution: int,
    gear_reduction_ratio: float,
) -> tuple[float, float] | None:
    """Return whole-degree limits inside the symmetric F5 representable range.

    This computes a command-field envelope only. It says nothing about
    mechanical clearance, cable limits, or other axis safety constraints.
    ``None`` means there is no usable interval containing the reference pose.
    """

    counts_per_degree = position_counts_per_platform_degree(
        encoder_counts_per_revolution,
        gear_reduction_ratio,
    )
    minimum = math.ceil(
        (-F5_COORDINATE_LIMIT_SYMMETRIC - reference_counts) / counts_per_degree
    )
    maximum = math.floor(
        (F5_COORDINATE_LIMIT_SYMMETRIC - reference_counts) / counts_per_degree
    )
    if minimum > 0 or maximum < 0 or minimum >= maximum:
        return None
    return float(minimum), float(maximum)
