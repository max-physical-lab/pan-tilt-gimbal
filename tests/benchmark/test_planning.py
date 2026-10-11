from __future__ import annotations

import math

import numpy as np
import pytest

from benchmark.planning import MAX_WAYPOINTS, plan_path, planned_reference
from benchmark.port import BenchmarkError
from benchmark.safety import PROFILES

GENTLE = PROFILES["gentle"]
ROUTE = [(10.0, 4.0), (25.0, -6.0), (40.0, 8.0), (30.0, 20.0)]


def test_a_plan_keeps_every_peak_within_the_envelope_margin_and_slowdown_stretches_it() -> None:
    fast, slow = plan_path(GENTLE, (0.0, 0.0), ROUTE), plan_path(GENTLE, (0.0, 0.0), ROUTE, slowdown=2.0)
    assert fast.duration_s == pytest.approx(fast.fastest_s) and slow.duration_s == pytest.approx(2.0 * fast.fastest_s)
    for node in (1, 2):
        for found, ceiling in zip(fast.peaks[node], (60.0, 300.0, 3000.0)):
            assert found <= ceiling * GENTLE.margin * 1.003
        assert slow.peaks[node][0] == pytest.approx(fast.peaks[node][0] / 2.0, rel=1e-3)  # velocity goes as 1/k, acceleration 1/k^2, jerk 1/k^3
        assert slow.peaks[node][2] == pytest.approx(fast.peaks[node][2] / 8.0, rel=1e-3)
    assert fast.t_ref_s > 0 and fast.spec()["kind"] == "planned_path"


def test_the_reference_is_the_plan_itself_with_exact_derivatives() -> None:
    plan = plan_path(GENTLE, (0.0, 0.0), ROUTE, slowdown=1.5)
    reference = plan.reference()
    assert reference.duration == pytest.approx(plan.duration_s) and reference.meta["planned"]
    state = reference.sample(500.0)
    assert np.allclose(state.pos[0], (0.0, 0.0)) and np.allclose(state.pos[-1], ROUTE[-1], atol=1e-3)
    assert np.allclose(state.vel[[0, -1]], 0.0, atol=1e-3)  # starts and ends at rest
    for waypoint in ROUTE:  # the path passes through every waypoint
        assert np.min(np.hypot(*(state.pos - waypoint).T)) < 0.05
    assert np.allclose(np.abs(state.vel).max(axis=0), [plan.peaks[1][0], plan.peaks[2][0]], rtol=0.01)
    rebuilt = planned_reference(plan.spec())
    assert np.array_equal(rebuilt.sample(100.0).pos, reference.sample(100.0).pos)


def test_the_t_ref_sent_to_the_api_gives_the_planned_duration() -> None:
    plan = plan_path(GENTLE, (0.0, 0.0), ROUTE, slowdown=1.3)
    from gimbalctl.motion.pointing_geometry import normalized_pan_tilt_curve_length_radians, path_duration_from_reference

    length = normalized_pan_tilt_curve_length_radians(plan.planner(), pan_axis=1, tilt_axis=2)
    assert path_duration_from_reference(length, reference_time_seconds=plan.t_ref_s) == pytest.approx(plan.duration_s)


def test_paths_the_runtime_would_refuse_are_refused_before_any_motion() -> None:
    with pytest.raises(BenchmarkError, match="slowdown"):
        plan_path(GENTLE, (0.0, 0.0), ROUTE, slowdown=0.9)
    with pytest.raises(BenchmarkError, match="waypoints"):
        plan_path(GENTLE, (0.0, 0.0), [(float(k), 0.0) for k in range(1, MAX_WAYPOINTS + 2)])
    with pytest.raises(BenchmarkError, match="duplicates"):
        plan_path(GENTLE, (0.0, 0.0), [(5.0, 0.0), (5.0, 0.0)])
    with pytest.raises(BenchmarkError, match="soft limits"):
        plan_path(GENTLE, (0.0, 0.0), [(5.0, 0.0), (200.0, 0.0)])
    assert math.isfinite(plan_path(GENTLE, (0.0, 0.0), [(5.0, 0.0)]).t_ref_s)
