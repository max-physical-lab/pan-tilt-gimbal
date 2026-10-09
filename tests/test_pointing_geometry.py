from __future__ import annotations

import math

import pytest

from gimbalctl.motion.coordinated_planner import CoordinatedWaypointPlanner
from gimbalctl.motion.value_types import AxisLimits
from gimbalctl.motion.pointing_geometry import (
    PanTiltPointing,
    great_circle_distance_radians,
    normalized_pan_tilt_curve_length_radians,
    path_duration_from_reference,
    pan_tilt_coordinate_path_length_radians,
    pointing_path_length_radians,
)


def _planner_path_length_oracle(
    planner: CoordinatedWaypointPlanner,
    *,
    pan_axis: int,
    tilt_axis: int,
    samples_per_segment: int = 4096,
) -> float:
    """Independent dense Simpson integration over planner time samples."""

    segment_lengths: list[float] = []
    segment_start = 0.0
    for duration in planner.segment_durations:
        step = duration / samples_per_segment
        speeds = []
        for index in range(samples_per_segment + 1):
            sample = planner.sample(segment_start + step * index)
            tilt = math.radians(sample[tilt_axis][0])
            pan_rate = math.radians(sample[pan_axis][1])
            tilt_rate = math.radians(sample[tilt_axis][1])
            speeds.append(math.hypot(tilt_rate, math.cos(tilt) * pan_rate))
        weighted = math.fsum(
            (1 if index in (0, samples_per_segment) else 4 if index % 2 else 2) * speed
            for index, speed in enumerate(speeds)
        )
        segment_lengths.append(weighted * step / 3)
        segment_start += duration
    return math.fsum(segment_lengths)


def _path_length_from_planner(planner: CoordinatedWaypointPlanner) -> float:
    return normalized_pan_tilt_curve_length_radians(
        planner,
        pan_axis=1,
        tilt_axis=2,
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


def test_coordinate_path_length_measures_linear_pan_or_tilt_motion() -> None:
    assert pan_tilt_coordinate_path_length_radians(
        (PanTiltPointing(0, 0), PanTiltPointing(90, 0))
    ) == pytest.approx(math.pi / 2)
    assert pan_tilt_coordinate_path_length_radians(
        (PanTiltPointing(0, 0), PanTiltPointing(0, 90))
    ) == pytest.approx(math.pi / 2)


def test_mixed_coordinate_motion_is_not_the_endpoint_great_circle() -> None:
    start = PanTiltPointing(0, 0)
    end = PanTiltPointing(90, 90)

    coordinate_length = pan_tilt_coordinate_path_length_radians((start, end))
    endpoint_distance = great_circle_distance_radians(start, end)

    assert endpoint_distance == pytest.approx(math.pi / 2)
    assert coordinate_length > endpoint_distance
    assert coordinate_length < math.sqrt(2) * math.pi / 2


@pytest.mark.parametrize(
    ("start", "end", "expected"),
    [
        (PanTiltPointing(0, 0), PanTiltPointing(360, 0), 2 * math.pi),
        (PanTiltPointing(0, 0), PanTiltPointing(720, 0), 4 * math.pi),
        (PanTiltPointing(0, 0), PanTiltPointing(0, 360), 2 * math.pi),
        (PanTiltPointing(0, 0), PanTiltPointing(0, 720), 4 * math.pi),
        (PanTiltPointing(360, 0), PanTiltPointing(0, 0), 2 * math.pi),
        (PanTiltPointing(720, 0), PanTiltPointing(0, 0), 4 * math.pi),
        (PanTiltPointing(0, 0), PanTiltPointing(0, -90), math.pi / 2),
    ],
    ids=[
        "pan-one-turn",
        "pan-two-turns",
        "tilt-one-turn",
        "tilt-two-turns",
        "negative-pan",
        "negative-two-turns",
        "negative-tilt",
    ],
)
def test_coordinate_path_preserves_unwrapped_axis_travel(
    start: PanTiltPointing,
    end: PanTiltPointing,
    expected: float,
) -> None:
    assert pan_tilt_coordinate_path_length_radians((start, end)) == pytest.approx(expected)


def test_coordinate_path_preserves_wrap_equivalent_pan_motor_travel() -> None:
    points = (PanTiltPointing(-179, 0), PanTiltPointing(181, 0))

    assert great_circle_distance_radians(*points) == 0.0
    assert pan_tilt_coordinate_path_length_radians(points) == pytest.approx(2 * math.pi)


def test_coordinate_pan_motion_at_a_pole_has_zero_spherical_arc() -> None:
    points = (PanTiltPointing(0, 90), PanTiltPointing(720, 90))

    assert pan_tilt_coordinate_path_length_radians(points) == 0.0


def test_coordinate_path_sums_piecewise_linear_segments_and_zero_motion() -> None:
    start = PanTiltPointing(12.5, -20)
    middle = PanTiltPointing(80, 25)
    end = PanTiltPointing(200, -35)

    assert pan_tilt_coordinate_path_length_radians((start, middle, end)) == pytest.approx(
        pan_tilt_coordinate_path_length_radians((start, middle))
        + pan_tilt_coordinate_path_length_radians((middle, end))
    )
    assert pan_tilt_coordinate_path_length_radians((start, start)) == 0.0
    assert pan_tilt_coordinate_path_length_radians((start,)) == 0.0


def test_coordinate_path_length_scales_t_ref_by_pi_radians() -> None:
    path = (PanTiltPointing(0, 0), PanTiltPointing(180, 0))
    path_length = pan_tilt_coordinate_path_length_radians(path)

    assert path_duration_from_reference(path_length, reference_time_seconds=2.5) == pytest.approx(2.5)


def test_planner_curve_geometry_matches_independent_dense_sampling_oracle() -> None:
    limits = {
        1: AxisLimits(90.0, 240.0, 1800.0, -400.0, 400.0),
        2: AxisLimits(35.0, 160.0, 1200.0, -250.0, 250.0),
    }
    route = ({1: 80.0, 2: 30.0}, {1: 130.0, 2: 100.0}, {1: 190.0, 2: 120.0})
    planner = CoordinatedWaypointPlanner(
        limits,
        {1: 0.0, 2: 0.0},
        route,
        requested_duration_seconds=9.0,
    )

    measured = _path_length_from_planner(planner)
    independent_oracle = _planner_path_length_oracle(
        planner,
        pan_axis=1,
        tilt_axis=2,
    )
    waypoint_polyline = pan_tilt_coordinate_path_length_radians(
        tuple(PanTiltPointing(point[1], point[2]) for point in ({1: 0.0, 2: 0.0}, *route))
    )

    assert measured == pytest.approx(independent_oracle, rel=1e-9, abs=1e-10)
    assert abs(measured - waypoint_polyline) > 1e-3
    t_ref = 4.5
    assert path_duration_from_reference(
        measured,
        reference_time_seconds=t_ref,
    ) == pytest.approx(t_ref * independent_oracle / math.pi, rel=1e-9)


def test_planner_curve_length_preserves_multi_turn_motion() -> None:
    limits = {
        1: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -720.0, 720.0),
        2: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -360.0, 360.0),
    }
    planner = CoordinatedWaypointPlanner(
        limits,
        {1: 0.0, 2: 0.0},
        [{1: 720.0, 2: 0.0}],
        requested_duration_seconds=2.0,
    )

    assert _path_length_from_planner(planner) == pytest.approx(4 * math.pi, rel=1e-10)


def test_planner_curve_length_matches_coordinate_oracle_for_mixed_multi_turn_motion() -> None:
    start = PanTiltPointing(13.0, -22.0)
    end = PanTiltPointing(733.0, 428.0)
    planner = CoordinatedWaypointPlanner(
        {
            1: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -800.0, 800.0),
            2: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -500.0, 500.0),
        },
        {1: start.pan_degrees, 2: start.tilt_degrees},
        [{1: end.pan_degrees, 2: end.tilt_degrees}],
        requested_duration_seconds=4.0,
    )

    expected = pan_tilt_coordinate_path_length_radians((start, end))
    assert _path_length_from_planner(planner) == pytest.approx(expected, rel=1e-9)


@pytest.mark.parametrize(
    ("start", "end", "expected"),
    [
        (
            PanTiltPointing(10.0, 35.0),
            PanTiltPointing(730.0, 35.0),
            math.radians(720.0) * math.cos(math.radians(35.0)),
        ),
        (
            PanTiltPointing(20.0, -35.0),
            PanTiltPointing(20.0, 685.0),
            math.radians(720.0),
        ),
        (
            PanTiltPointing(-15.0, math.nextafter(90.0, 0.0)),
            PanTiltPointing(165.0, math.nextafter(90.0, 0.0)),
            math.radians(180.0)
            * math.cos(math.radians(math.nextafter(90.0, 0.0))),
        ),
    ],
    ids=["fixed-tilt-pan-two-turns", "pure-tilt-two-turns", "near-pole-pan"],
)
def test_planner_curve_length_matches_analytic_single_axis_paths(
    start: PanTiltPointing,
    end: PanTiltPointing,
    expected: float,
) -> None:
    planner = CoordinatedWaypointPlanner(
        {
            1: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -800.0, 800.0),
            2: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -800.0, 800.0),
        },
        {1: start.pan_degrees, 2: start.tilt_degrees},
        [{1: end.pan_degrees, 2: end.tilt_degrees}],
    )

    actual = _path_length_from_planner(planner)
    if expected < 1e-12:
        assert expected > 0.0
        assert actual > 0.0
        assert actual == pytest.approx(expected, rel=1e-6, abs=0.0)
    else:
        assert actual == pytest.approx(expected, rel=1e-9)


def test_exact_pole_pan_motion_has_exactly_zero_spherical_curve_length() -> None:
    planner = CoordinatedWaypointPlanner(
        {
            1: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -800.0, 800.0),
            2: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -180.0, 180.0),
        },
        {1: 0.0, 2: 90.0},
        [{1: 720.0, 2: 90.0}],
    )

    assert _path_length_from_planner(planner) == 0.0


def test_curve_length_rejects_arbitrary_sampler_that_could_alias_quadrature() -> None:
    def high_frequency_sampler(progress: float) -> dict[int, tuple[float, float]]:
        return {
            1: (math.sin(20_000 * math.pi * progress), 20_000 * math.pi),
            2: (0.0, 0.0),
        }

    with pytest.raises(ValueError, match="CoordinatedWaypointPlanner"):
        normalized_pan_tilt_curve_length_radians(
            high_frequency_sampler,  # type: ignore[arg-type]
            pan_axis=1,
            tilt_axis=2,
        )


def test_normalized_planner_samples_keep_the_same_shape_across_durations() -> None:
    limits = {
        1: AxisLimits(90.0, 240.0, 1800.0, -400.0, 400.0),
        2: AxisLimits(35.0, 160.0, 1200.0, -250.0, 250.0),
    }
    route = [{1: 80.0, 2: 30.0}, {1: 130.0, 2: 100.0}, {1: 190.0, 2: 120.0}]
    shorter = CoordinatedWaypointPlanner(
        limits, {1: 0.0, 2: 0.0}, route, requested_duration_seconds=4.0
    )
    longer = CoordinatedWaypointPlanner(
        limits, {1: 0.0, 2: 0.0}, route, requested_duration_seconds=9.0
    )

    assert shorter.normalized_segment_boundaries == pytest.approx(
        longer.normalized_segment_boundaries
    )
    for axis in (1, 2):
        assert shorter.sample_normalized(0.37)[axis] == pytest.approx(
            longer.sample_normalized(0.37)[axis]
        )


@pytest.mark.parametrize("progress", [math.nan, math.inf, -0.01, 1.01, True, "0.5"])
def test_planner_normalized_sample_rejects_invalid_progress(progress: object) -> None:
    planner = CoordinatedWaypointPlanner(
        {
            1: AxisLimits(10.0, 20.0, 80.0),
            2: AxisLimits(10.0, 20.0, 80.0),
        },
        {1: 0.0, 2: 0.0},
        [{1: 1.0, 2: 1.0}],
    )

    with pytest.raises(ValueError, match="normalized progress"):
        planner.sample_normalized(progress)  # type: ignore[arg-type]


def test_coordinate_path_is_stable_near_pole_and_over_many_tilt_turns() -> None:
    near_pole = PanTiltPointing(0, math.nextafter(90.0, 0.0))
    pan_motion = PanTiltPointing(1, near_pole.tilt_degrees)
    expected_near_pole = math.radians(1) * math.sin(math.radians(90 - near_pole.tilt_degrees))
    many_turns = (PanTiltPointing(0, 0), PanTiltPointing(0, 360_000_000))

    assert pan_tilt_coordinate_path_length_radians((near_pole, pan_motion)) == pytest.approx(
        expected_near_pole, rel=1e-12
    )
    assert pan_tilt_coordinate_path_length_radians(many_turns) == pytest.approx(
        math.radians(360_000_000), rel=1e-12
    )


@pytest.mark.parametrize(
    "points",
    [
        (),
        (PanTiltPointing(0, 0), object()),
        (PanTiltPointing(-1e308, 0), PanTiltPointing(1e308, 0)),
    ],
    ids=["empty", "invalid-waypoint", "overflowing-coordinate-delta"],
)
def test_coordinate_path_rejects_invalid_or_unrepresentable_inputs(points: object) -> None:
    with pytest.raises(ValueError):
        pan_tilt_coordinate_path_length_radians(points)  # type: ignore[arg-type]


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
