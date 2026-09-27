from fractions import Fraction
from math import cos, pi, radians

import pytest

from herringbone_gear_generator.generator import (
    build_pair,
    candidate_tooth_counts,
    make_candidate_specs,
    make_spec,
    parse_ratio,
)


def test_ratio_parsing() -> None:
    assert parse_ratio("1:6") == Fraction(1, 6)
    assert parse_ratio("1/6") == Fraction(1, 6)
    assert parse_ratio("6") == Fraction(1, 6)


def test_correct_helical_module_formula_for_28_to_168() -> None:
    spec = make_spec(97.25, parse_ratio("1:6"), input_teeth=28)
    expected_transverse = 2 * 97.25 / (28 + 168)
    assert spec.transverse_module == pytest.approx(expected_transverse)
    assert spec.normal_module == pytest.approx(expected_transverse * cos(radians(30)))
    assert spec.pitch_diameter_input + spec.pitch_diameter_output == pytest.approx(194.5)
    assert spec.output_phase_rad == pytest.approx(pi / 168)


def test_candidate_pairs_are_sorted_by_transverse_module() -> None:
    pairs = candidate_tooth_counts(Fraction(1, 6), min_teeth=12, max_teeth=200)
    assert pairs[0] == (33, 198)
    assert pairs[-1] == (12, 72)
    specs = make_candidate_specs(97.25, Fraction(1, 6), count=5)
    assert [spec.transverse_module for spec in specs] == sorted(
        spec.transverse_module for spec in specs
    )
    assert len(make_candidate_specs(97.25, Fraction(1, 6), count=1)) == 1


def test_corrected_pair_has_no_tooth_interference() -> None:
    spec = make_spec(97.25, parse_ratio("1:6"), input_teeth=28)
    input_shape, output_shape, pair_shape, undercut, interference = build_pair(spec)
    assert input_shape.is_valid
    assert output_shape.is_valid
    assert pair_shape.is_valid
    assert len(pair_shape.solids()) == 2
    assert interference <= 0.01
    assert undercut is True
