from __future__ import annotations

import pytest

from benchmark.plan import plan_path
from benchmark.points import random_points
from benchmark.port import AXES, BenchmarkError
from benchmark.sim import SimGimbal


def _captured_sim() -> SimGimbal:
    sim = SimGimbal()
    for node in AXES:
        sim.capture_reference(node)
    return sim


def _waypoints(count: int = 5, seed: int = 2):
    return [(p.pan_deg, p.tilt_deg) for p in random_points(count, seed)]


def test_the_duration_is_the_runtimes_t_ref_scale_and_nothing_else() -> None:
    snapshot, waypoints = _captured_sim().motion_snapshot(), _waypoints()
    short, long = plan_path(snapshot, waypoints, 4.0, 200), plan_path(snapshot, waypoints, 8.0, 200)
    assert long["duration_seconds"] == pytest.approx(2.0 * short["duration_seconds"], rel=1e-9)
    assert short["time_scaling"]["path_length_radians"] == pytest.approx(long["time_scaling"]["path_length_radians"])
    assert short["duration_seconds"] == pytest.approx(4.0 * short["time_scaling"]["path_length_radians"] / 3.141592653589793, rel=1e-9)


def test_the_plan_carries_the_trajectory_and_when_each_waypoint_is_reached() -> None:
    plan = plan_path(_captured_sim().motion_snapshot(), _waypoints(), 5.0, 200)
    assert len(plan["time"]) == len(plan["axes"]["1"]["position"]) == len(plan["axes"]["2"]["velocity"]) == 1000
    assert plan["waypoint_times_s"][0] == 0.0 and plan["waypoint_times_s"][-1] == pytest.approx(plan["duration_seconds"], abs=1e-4) and len(plan["waypoint_times_s"]) == 6
    assert plan["axes"]["1"]["velocity"][0] == 0.0 and plan["axes"]["1"]["velocity"][-1] == 0.0  # rest to rest


def test_planning_before_the_reference_is_captured_is_refused() -> None:
    with pytest.raises(BenchmarkError, match="capture a position reference"):
        plan_path(SimGimbal().motion_snapshot(), _waypoints(), 5.0, 200)
