from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from benchmark import trajectories as tj
from benchmark.port import BenchmarkError, PathPlan, PowerReading
from benchmark.safety import PROFILES, Guard, full_rotation, preflight, require_preflight, t_ref_for_envelope, teardown
from benchmark.sim import SimGimbal

GENTLE = PROFILES["gentle"]


def test_profiles_are_ordered_by_aggression() -> None:
    gentle, normal, hard = (PROFILES[n] for n in ("gentle", "normal", "hard"))
    for a, b in ((gentle, normal), (normal, hard)):
        assert a.limits.velocity_dps[0] < b.limits.velocity_dps[0] and a.limits.jerk_dps3[0] < b.limits.jerk_dps3[0]


def test_poses_outside_the_envelope_are_refused() -> None:
    GENTLE.check_pose(179.0, -89.0)
    GENTLE.check_pose(-180.0, 90.0)  # the whole sphere (one Pan turn, pole to pole Tilt) is inside
    for pose in ((181.0, 0.0), (0.0, 91.0), (-181.0, 0.0), (0.0, -90.5)):
        with pytest.raises(BenchmarkError, match="outside the 'gentle' envelope"):
            GENTLE.check_pose(*pose)
    assert full_rotation(GENTLE).contains(-359.0, 10.0) and not GENTLE.contains(-359.0, 10.0)


def test_planned_peaks_above_the_margin_are_refused() -> None:
    inside = PathPlan(1.0, None, {1: (50.0, 250.0, 2500.0), 2: (1.0, 1.0, 1.0)})
    GENTLE.check_peaks(inside)
    for index, name in enumerate(("velocity", "acceleration", "jerk")):
        peaks = [50.0, 250.0, 2500.0]
        peaks[index] *= 1.2
        with pytest.raises(BenchmarkError, match=name):
            GENTLE.check_peaks(PathPlan(1.0, None, {1: tuple(peaks)}))


def test_references_are_checked_for_range_and_derivatives() -> None:
    GENTLE.check_reference(tj.fit_to_limits(tj.lissajous(150.0, 80.0, 0.1, 0.15, 30.0), GENTLE.limits))
    with pytest.raises(BenchmarkError, match="range"):
        GENTLE.check_reference(tj.lissajous(200.0, 5.0, 0.05, 0.05, 20.0))
    with pytest.raises(BenchmarkError, match="exceeds"):
        GENTLE.check_reference(tj.chirp(0, 10.0, 0.5, 5.0, 10.0))


def test_t_ref_for_envelope_lands_exactly_on_the_margin() -> None:
    sim = SimGimbal()
    for node in (1, 2):
        sim.capture_reference(node)
    unit = sim.preview(150.0, 60.0, 5.0, 200)
    t_ref = t_ref_for_envelope(unit, GENTLE, 5.0)
    plan = sim.preview(150.0, 60.0, t_ref, 200)
    GENTLE.check_peaks(plan)
    ratios = []
    for found, ceilings in zip(plan.peaks[1], (60.0, 300.0, 3000.0)):
        ratios.append(found / ceilings)
    assert max(ratios) == pytest.approx(GENTLE.margin, rel=0.01)  # as fast as the envelope allows, no faster


def test_preflight_names_every_problem() -> None:
    off = SimGimbal(powered=False)
    problems = preflight(off)
    assert any("motor power" in p for p in problems) and any("readiness" in p for p in problems) and any("axis 1" in p for p in problems)
    with pytest.raises(BenchmarkError, match="preflight failed"):
        require_preflight(off)
    assert preflight(SimGimbal()) == []


def test_guard_trips_on_power_saturation_and_faults() -> None:
    sim = SimGimbal()
    guard = Guard(sim, dataclasses.replace(GENTLE, max_total_power_w=10.0))
    assert guard.check(PowerReading(0.0, {1: 3.0, 2: 3.0})) is None
    assert "above the 10 W guard" in guard.check(PowerReading(0.0, {1: 6.0, 2: 6.0}))
    assert guard.check(PowerReading(0.0, {1: 1.0}, saturated=True)) == "motor shunt saturated"


def test_teardown_stops_motion_then_releases_and_silences_the_encoder() -> None:
    sim = SimGimbal()
    for node in (1, 2):
        sim.set_encoder_auto_return(node, 4)
        sim.capture_reference(node)
        sim.set_limits(node, 60.0, 300.0, 3000.0)
    sim.start_path([(30.0, 10.0)], 10.0, 200)
    sim.sleep(0.5)
    assert sim.path_state() == "running"
    report = teardown(sim)
    assert all(line.endswith("ok") for line in report), report
    assert sim.path_state() != "running" and not any(sim._ref.values()) and sim._auto_return == {1: 0, 2: 0}
    assert np.all(np.isfinite(sim._pose))


def test_teardown_retries_a_release_the_api_refuses_while_the_axis_settles() -> None:
    class Settling(SimGimbal):
        refusals = 4

        def release(self, node: int) -> None:
            if self.refusals > 0:
                self.refusals -= 1
                raise BenchmarkError("HTTP 409: axis is settling")
            super().release(node)

    sim = Settling()
    for node in (1, 2):
        sim.capture_reference(node)
    report = teardown(sim)
    assert report[1] == "release axis 1: ok" and report[2] == "release axis 2: ok", report
