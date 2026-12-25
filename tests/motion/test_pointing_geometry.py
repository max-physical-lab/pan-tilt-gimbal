from __future__ import annotations

import math

import pytest

from gimbalctl.motion.coordinated_planner import CoordinatedWaypointPlanner
from gimbalctl.motion.value_types import AxisLimits
from gimbalctl.motion.pointing_geometry import (
    normalized_pan_tilt_curve_length_radians,
    path_duration_from_reference,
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

    assert measured == pytest.approx(independent_oracle, rel=1e-9, abs=1e-10)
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


def test_planner_curve_length_matches_the_dense_oracle_for_mixed_multi_turn_motion() -> None:
    planner = CoordinatedWaypointPlanner(
        {
            1: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -800.0, 800.0),
            2: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -500.0, 500.0),
        },
        {1: 13.0, 2: -22.0},
        [{1: 733.0, 2: 428.0}],
        requested_duration_seconds=4.0,
    )

    expected = _planner_path_length_oracle(planner, pan_axis=1, tilt_axis=2)
    assert _path_length_from_planner(planner) == pytest.approx(expected, rel=1e-9)


@pytest.mark.parametrize(
    ("start", "end", "expected"),
    [
        (
            (10.0, 35.0),
            (730.0, 35.0),
            math.radians(720.0) * math.cos(math.radians(35.0)),
        ),
        (
            (20.0, -35.0),
            (20.0, 685.0),
            math.radians(720.0),
        ),
        (
            (-15.0, math.nextafter(90.0, 0.0)),
            (165.0, math.nextafter(90.0, 0.0)),
            math.radians(180.0)
            * math.cos(math.radians(math.nextafter(90.0, 0.0))),
        ),
    ],
    ids=["fixed-tilt-pan-two-turns", "pure-tilt-two-turns", "near-pole-pan"],
)
def test_planner_curve_length_matches_analytic_single_axis_paths(
    start: tuple[float, float],
    end: tuple[float, float],
    expected: float,
) -> None:
    planner = CoordinatedWaypointPlanner(
        {
            1: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -800.0, 800.0),
            2: AxisLimits(1000.0, 100_000.0, 10_000_000.0, -800.0, 800.0),
        },
        {1: start[0], 2: start[1]},
        [{1: end[0], 2: end[1]}],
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
