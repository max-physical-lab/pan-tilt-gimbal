from __future__ import annotations

import math

import pytest

from gimbalctl.pointing_geometry import (
    PanTiltPointing,
    great_circle_distance_radians,
    path_duration_from_reference,
    pointing_path_length_radians,
)


def test_great_circle_distance_uses_pan_azimuth_and_tilt_elevation() -> None:
    equator = PanTiltPointing(pan_degrees=0, tilt_degrees=0)
    quarter_turn_pan = PanTiltPointing(pan_degrees=90, tilt_degrees=0)
    quarter_turn_tilt = PanTiltPointing(pan_degrees=0, tilt_degrees=90)
    same_elevation_diagonal = PanTiltPointing(pan_degrees=90, tilt_degrees=45)

    assert great_circle_distance_radians(equator, quarter_turn_pan) == pytest.approx(math.pi / 2)
    assert great_circle_distance_radians(equator, quarter_turn_tilt) == pytest.approx(math.pi / 2)
    assert great_circle_distance_radians(
        PanTiltPointing(pan_degrees=0, tilt_degrees=45), same_elevation_diagonal
    ) == pytest.approx(math.pi / 3)


def test_pan_wrap_poles_and_equivalent_elevation_representations() -> None:
    assert great_circle_distance_radians(
        PanTiltPointing(pan_degrees=179, tilt_degrees=0),
        PanTiltPointing(pan_degrees=-179, tilt_degrees=0),
    ) == pytest.approx(math.radians(2))
    assert great_circle_distance_radians(
        PanTiltPointing(pan_degrees=0, tilt_degrees=90),
        PanTiltPointing(pan_degrees=173, tilt_degrees=90),
    ) == 0.0
    assert great_circle_distance_radians(
        PanTiltPointing(pan_degrees=20, tilt_degrees=100),
        PanTiltPointing(pan_degrees=200, tilt_degrees=80),
    ) == 0.0
    assert great_circle_distance_radians(
        PanTiltPointing(pan_degrees=0, tilt_degrees=0),
        PanTiltPointing(pan_degrees=360, tilt_degrees=0),
    ) == 0.0


def test_great_circle_distance_is_symmetric_and_bounded_by_half_circle() -> None:
    first = PanTiltPointing(pan_degrees=12.5, tilt_degrees=-33)
    second = PanTiltPointing(pan_degrees=151, tilt_degrees=44)
    distance = great_circle_distance_radians(first, second)

    assert distance == pytest.approx(great_circle_distance_radians(second, first))
    assert 0.0 <= distance <= math.pi
    assert great_circle_distance_radians(first, first) == 0.0


def test_path_length_sums_segment_distances_and_single_point_is_zero() -> None:
    points = (
        PanTiltPointing(pan_degrees=0, tilt_degrees=0),
        PanTiltPointing(pan_degrees=90, tilt_degrees=0),
        PanTiltPointing(pan_degrees=90, tilt_degrees=90),
    )

    assert pointing_path_length_radians(points) == pytest.approx(math.pi)
    assert pointing_path_length_radians((points[0],)) == 0.0


@pytest.mark.parametrize(
    ("distance", "expected"),
    [
        (0.0, 0.0),
        (math.pi / 2, 5.0),
        (math.pi, 10.0),
        (2 * math.pi, 20.0),
    ],
)
def test_path_duration_scales_linearly_from_pi_radian_t_ref(distance: float, expected: float) -> None:
    assert path_duration_from_reference(distance, reference_time_seconds=10.0) == pytest.approx(expected)


@pytest.mark.parametrize(
    ("pan", "tilt"),
    [
        (math.nan, 0.0),
        (0.0, math.inf),
        (-math.inf, 0.0),
        (True, 0.0),
        (0.0, "45"),
        (10**10000, 0.0),
    ],
    ids=["pan-nan", "tilt-infinity", "pan-negative-infinity", "boolean", "string", "integer-overflow"],
)
def test_pointing_coordinates_require_finite_real_numbers(pan: object, tilt: object) -> None:
    with pytest.raises(ValueError):
        PanTiltPointing(pan_degrees=pan, tilt_degrees=tilt)  # type: ignore[arg-type]


@pytest.mark.parametrize("points", [(), [], (PanTiltPointing(0, 0), object())])
def test_path_requires_non_empty_sequence_of_pointing_values(points: object) -> None:
    with pytest.raises(ValueError):
        pointing_path_length_radians(points)  # type: ignore[arg-type]


@pytest.mark.parametrize(
    ("distance", "reference"),
    [
        (-0.01, 1.0),
        (math.nan, 1.0),
        (math.inf, 1.0),
        (0.0, 0.0),
        (0.0, -1.0),
        (0.0, math.nan),
        (0.0, math.inf),
    ],
)
def test_t_ref_conversion_rejects_invalid_distance_or_reference(distance: float, reference: float) -> None:
    with pytest.raises(ValueError):
        path_duration_from_reference(distance, reference_time_seconds=reference)


def test_t_ref_conversion_rejects_non_finite_result() -> None:
    with pytest.raises(ValueError, match="scaled path duration"):
        path_duration_from_reference(1e308, reference_time_seconds=1e308)


def test_t_ref_conversion_rejects_positive_duration_below_float_precision() -> None:
    with pytest.raises(ValueError, match="below representable precision"):
        path_duration_from_reference(1e-300, reference_time_seconds=1e-300)
