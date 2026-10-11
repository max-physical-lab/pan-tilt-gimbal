from __future__ import annotations

import pytest

from benchmark.curves import POINTS, curve_suite, figure_eight, parallel, random_walk, standard_curves
from benchmark.planning import MAX_WAYPOINTS
from benchmark.port import BenchmarkError
from benchmark.safety import PROFILES
from benchmark.sphere import Origin

GENTLE = PROFILES["gentle"]


def test_every_standard_curve_fits_the_sphere_the_envelope_and_the_planner() -> None:
    for curve in standard_curves():
        poses = curve.poses()
        assert 2 <= len(poses) <= MAX_WAYPOINTS and POINTS < MAX_WAYPOINTS
        for pose in poses:
            GENTLE.check_pose(*pose)
        assert all(0.0 <= theta <= 180.0 for theta, _ in curve.points)


def test_curves_are_given_in_spherical_coordinates_and_mapped_through_the_origin() -> None:
    (pan0, tilt0), *_, (pan1, tilt1) = parallel().poses()
    assert (pan0, tilt0, pan1, tilt1) == (-150.0, 0.0, 150.0, 0.0)  # theta 90 is the horizon, phi the azimuth
    assert figure_eight().poses()[0] == (0.0, 0.0) == figure_eight().poses()[-1]  # a closed loop through the start direction
    tilted = parallel().poses(Origin(polar_deg=60.0))  # an origin looking 30 degrees up sees the horizon 30 degrees below it
    assert {tilt for _, tilt in tilted} == {-30.0}


def test_a_curve_that_crosses_the_pan_window_seam_is_refused_not_unwound() -> None:
    with pytest.raises(BenchmarkError, match="seam"):
        parallel().poses(Origin(azimuth_deg=90.0))  # the seam (phi 270) now lies inside the curve


def test_the_random_walk_is_reproducible_and_seed_dependent() -> None:
    assert random_walk(3).points == random_walk(3).points != random_walk(4).points


def test_unknown_suites_are_named() -> None:
    assert [c.name for c in curve_suite("quick")] == ["figure_eight", "zigzag"]
    with pytest.raises(BenchmarkError, match="unknown tracking suite"):
        curve_suite("nope")
