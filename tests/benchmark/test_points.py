from __future__ import annotations

import math

import pytest

from benchmark.points import MAX_POINTS, MIN_STEP_DEG, random_points
from benchmark.port import BenchmarkError
from benchmark.sphere import PAN_WINDOW_DEG, TILT_WINDOW_DEG, Origin, to_sphere


def test_same_seed_same_points_and_a_different_seed_differs() -> None:
    assert random_points(10, 7) == random_points(10, 7)
    assert random_points(10, 7) != random_points(10, 8)


def test_points_are_valid_directions_inside_the_actuator_windows() -> None:
    for point in random_points(MAX_POINTS, 3):
        assert 0.0 <= point.theta_deg <= 180.0 and 0.0 <= point.phi_deg <= 360.0
        assert PAN_WINDOW_DEG[0] <= point.pan_deg < PAN_WINDOW_DEG[1] and TILT_WINDOW_DEG[0] <= point.tilt_deg <= TILT_WINDOW_DEG[1]
        theta, phi = to_sphere(point.pan_deg, point.tilt_deg)
        assert theta == pytest.approx(point.theta_deg, abs=1e-3) and (phi - point.phi_deg + 180.0) % 360.0 - 180.0 == pytest.approx(0.0, abs=1e-3)


def test_consecutive_points_are_never_closer_than_the_encoder_can_resolve() -> None:
    for seed in range(20):
        here = (0.0, 0.0)  # the first leg starts at the captured pose
        for point in random_points(MAX_POINTS, seed):
            assert math.hypot(point.pan_deg - here[0], point.tilt_deg - here[1]) >= MIN_STEP_DEG
            here = (point.pan_deg, point.tilt_deg)


def test_directions_are_uniform_over_the_sphere_not_over_theta() -> None:
    cosines = [math.cos(math.radians(p.theta_deg)) for seed in range(60) for p in random_points(MAX_POINTS, seed)]
    assert abs(sum(cosines) / len(cosines)) < 0.05  # uniform in theta would put the mean well off zero only for the poles; this checks the balance
    near_poles = sum(abs(c) > 0.9 for c in cosines) / len(cosines)
    assert near_poles == pytest.approx(0.10, abs=0.03)  # area above 0.9 is 10% of the sphere; uniform theta would give ~29%


@pytest.mark.parametrize("count", [0, -1, MAX_POINTS + 1])
def test_the_point_count_must_fit_one_runtime_path(count: int) -> None:
    with pytest.raises(BenchmarkError, match="points must be"):
        random_points(count, 1)


def test_an_origin_that_cannot_reach_the_poles_is_refused_up_front() -> None:
    with pytest.raises(BenchmarkError, match="cannot reach the whole sphere"):
        random_points(MAX_POINTS, 1, Origin(polar_deg=45.0))
