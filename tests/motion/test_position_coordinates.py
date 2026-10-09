from __future__ import annotations

from gimbalctl.motion.position_coordinates import (
    F5_COORDINATE_LIMIT_EXCLUSIVE,
    F5_COORDINATE_LIMIT_SYMMETRIC,
    f5_coordinate_to_platform_degrees,
    f5_relative_platform_degree_range,
    is_f5_coordinate_representable,
    platform_degrees_to_f5_coordinate,
    position_counts_per_platform_degree,
)


def test_platform_coordinate_conversion_preserves_builtin_rounding() -> None:
    scale = {
        "encoder_counts_per_revolution": 360,
        "gear_reduction_ratio": 1.0,
    }

    assert position_counts_per_platform_degree(**scale) == 1.0
    assert platform_degrees_to_f5_coordinate(10, 0.5, **scale) == 10
    assert platform_degrees_to_f5_coordinate(10, 1.5, **scale) == 12
    assert platform_degrees_to_f5_coordinate(10, -0.5, **scale) == 10
    assert platform_degrees_to_f5_coordinate(10, -1.5, **scale) == 8


def test_f5_coordinate_conversion_keeps_cumulative_signed_48_bit_reference() -> None:
    reference_counts = (1 << 47) - 1
    scale = {
        "encoder_counts_per_revolution": 360,
        "gear_reduction_ratio": 1.0,
    }

    assert platform_degrees_to_f5_coordinate(reference_counts, 0.0, **scale) == reference_counts
    assert f5_coordinate_to_platform_degrees(
        reference_counts - 360,
        reference_counts,
        **scale,
    ) == -360.0
    assert not is_f5_coordinate_representable(reference_counts)


def test_f5_representability_uses_the_exact_strict_coordinate_range() -> None:
    assert F5_COORDINATE_LIMIT_EXCLUSIVE == 1 << 23
    assert F5_COORDINATE_LIMIT_SYMMETRIC == (1 << 23) - 1
    assert is_f5_coordinate_representable(-F5_COORDINATE_LIMIT_SYMMETRIC)
    assert is_f5_coordinate_representable(F5_COORDINATE_LIMIT_SYMMETRIC)
    assert not is_f5_coordinate_representable(-F5_COORDINATE_LIMIT_EXCLUSIVE)
    assert not is_f5_coordinate_representable(F5_COORDINATE_LIMIT_EXCLUSIVE)


def test_derived_f5_range_is_symmetric_and_only_a_representability_envelope() -> None:
    limits = f5_relative_platform_degree_range(
        0,
        encoder_counts_per_revolution=360,
        gear_reduction_ratio=1.0,
    )

    assert limits == (-float(F5_COORDINATE_LIMIT_SYMMETRIC), float(F5_COORDINATE_LIMIT_SYMMETRIC))
    assert f5_relative_platform_degree_range(
        F5_COORDINATE_LIMIT_EXCLUSIVE,
        encoder_counts_per_revolution=360,
        gear_reduction_ratio=1.0,
    ) is None
