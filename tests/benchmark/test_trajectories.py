from __future__ import annotations

import math

import numpy as np
import pytest

from benchmark import trajectories as tj

LIMITS = tj.Limits((300.0, 300.0), (3000.0, 3000.0), (60000.0, 60000.0))


def _check_derivatives(reference: tj.Reference, rate: float = 20000.0) -> None:
    state = reference.sample(rate)
    dt = 1.0 / rate
    for lower, higher in (("pos", "vel"), ("vel", "acc"), ("acc", "jerk")):
        numeric = np.gradient(getattr(state, lower), dt, axis=0, edge_order=2)
        analytic = getattr(state, higher)
        scale = max(1.0, float(np.max(np.abs(analytic))))
        assert np.max(np.abs(numeric - analytic)[3:-3]) < 2e-3 * scale, (reference.name, lower, higher)


@pytest.mark.parametrize(
    "reference",
    [
        tj.lissajous(20.0, 10.0, 0.7, 1.1, 6.0),
        tj.chirp(0, 5.0, 0.3, 5.0, 8.0),
        tj.smooth_random(7, 3.0, 4.0, 6.0),
        tj.constant_rate_rotation(1, 90.0, 2.0),
        tj.rest_to_rest_tour([(30.0, -10.0), (-60.0, 20.0)], LIMITS),
    ],
    ids=lambda r: r.name,
)
def test_analytic_derivatives_match_the_position(reference: tj.Reference) -> None:
    _check_derivatives(reference)


def test_continuous_references_start_and_end_at_rest() -> None:
    for reference in (tj.lissajous(20.0, 10.0, 0.7, 1.1, 6.0), tj.chirp(0, 5.0, 0.3, 5.0, 8.0), tj.smooth_random(7, 3.0, 4.0, 6.0)):
        state = reference(np.array([0.0, reference.duration]))
        for field in (state.vel, state.acc, state.jerk):
            assert np.allclose(field, 0.0, atol=1e-6), reference.name


def test_constant_rate_rotation_covers_the_requested_turns_and_cruises_at_rate() -> None:
    reference = tj.constant_rate_rotation(0, 120.0, -2.5)
    end = reference(np.array([reference.duration]))
    assert end.pos[0, 0] == pytest.approx(-900.0, abs=1e-6)
    middle = reference(np.array([reference.duration / 2]))
    assert middle.vel[0, 0] == pytest.approx(-120.0)
    assert end.pos[0, 1] == 0.0


def test_rest_to_rest_tour_reaches_every_target_within_the_limits() -> None:
    points = [(180.0, 0.0), (180.0, 90.0), (-90.0, 45.0)]
    reference = tj.rest_to_rest_tour(points, LIMITS, dwell_s=0.4)
    for t0, t1, _, goal in reference.meta["legs"]:
        state = reference(np.array([t1 + 0.1]))
        assert np.allclose(state.pos[0], goal) and np.allclose(state.vel[0], 0.0)
    found = tj.peaks(reference)
    for axis in range(2):
        assert found["velocity_dps"][axis] <= LIMITS.velocity_dps[axis] * 1.001
        assert found["acceleration_dps2"][axis] <= LIMITS.acceleration_dps2[axis] * 1.001
        assert found["jerk_dps3"][axis] <= LIMITS.jerk_dps3[axis] * 1.001


def test_min_jerk_duration_is_set_by_the_binding_limit() -> None:
    velocity_bound = tj.Limits((100.0, 100.0), (1e9, 1e9), (1e12, 1e12))
    assert tj.min_jerk_duration((100.0, 0.0), velocity_bound) == pytest.approx(tj.MIN_JERK_VELOCITY)
    jerk_bound = tj.Limits((1e9, 1e9), (1e9, 1e9), (60.0, 60.0))
    assert tj.min_jerk_duration((8.0, 0.0), jerk_bound) == pytest.approx((tj.MIN_JERK_JERK * 8.0 / 60.0) ** (1 / 3))
    assert tj.min_jerk_duration((0.0, 0.0), velocity_bound) == 0.0


def test_time_scaling_follows_the_derivative_laws_and_fit_respects_limits() -> None:
    base = tj.lissajous(40.0, 20.0, 1.5, 2.0, 6.0)
    slow = tj.time_scaled(base, 2.0)
    a, b = tj.peaks(base), tj.peaks(slow)
    assert b["velocity_dps"][0] == pytest.approx(a["velocity_dps"][0] / 2, rel=1e-3)
    assert b["jerk_dps3"][0] == pytest.approx(a["jerk_dps3"][0] / 8, rel=1e-3)
    fitted = tj.fit_to_limits(base, tj.Limits((50.0, 50.0), (200.0, 200.0), (2000.0, 2000.0)), margin=0.9)
    found = tj.peaks(fitted)
    assert max(found["velocity_dps"]) <= 50.0 * 0.9 * 1.001
    assert max(found["acceleration_dps2"]) <= 200.0 * 0.9 * 1.001
    assert max(found["jerk_dps3"]) <= 2000.0 * 0.9 * 1.001
    assert math.isclose(tj.fit_to_limits(tj.lissajous(1.0, 1.0, 0.1, 0.1, 4.0), LIMITS).duration, 4.0)


def test_smooth_random_is_reproducible_and_seed_dependent() -> None:
    a = tj.smooth_random(3, 2.0, 3.0, 5.0).sample(100)
    assert np.array_equal(a.pos, tj.smooth_random(3, 2.0, 3.0, 5.0).sample(100).pos)
    assert not np.array_equal(a.pos, tj.smooth_random(4, 2.0, 3.0, 5.0).sample(100).pos)


def test_every_generated_reference_can_be_rebuilt_from_its_json_spec() -> None:
    import json

    originals = [
        tj.lissajous(20.0, 10.0, 0.7, 1.1, 6.0),
        tj.chirp(1, 5.0, 0.3, 5.0, 8.0),
        tj.smooth_random(7, 3.0, 4.0, 6.0),
        tj.constant_rate_rotation(0, -90.0, 1.0),
        tj.time_scaled(tj.lissajous(20.0, 10.0, 0.7, 1.1, 6.0), 1.7),
    ]
    for original in originals:
        rebuilt = tj.from_spec(json.loads(json.dumps(original.meta["spec"])))
        grid = np.linspace(0.0, original.duration, 200)
        assert rebuilt.duration == pytest.approx(original.duration)
        assert np.allclose(rebuilt(grid).pos, original(grid).pos), original.name
    with pytest.raises(ValueError):
        tj.from_spec({"kind": "nope"})
