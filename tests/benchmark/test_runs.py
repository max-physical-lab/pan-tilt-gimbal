from __future__ import annotations

import dataclasses
import json
import math

import pytest

from benchmark import trajectories as tj
from benchmark.curves import Curve, curve_suite
from benchmark.discrete import Suite, check_suite, run_discrete, standard_suite
from benchmark.port import BenchmarkError
from benchmark.recorder import verify_manifest
from benchmark.report import analyse, compare, format_comparison, format_report
from benchmark.runner import Aborted
from benchmark.safety import PROFILES
from benchmark.session import load
from benchmark.sim import SimGimbal
from benchmark.retarget import retarget_suite, run_retarget
from benchmark.tracking import run_tracking

GENTLE = PROFILES["gentle"]
SHORT = tj.fit_to_limits(tj.lissajous(25.0, 8.0, 0.2, 0.3, 8.0), GENTLE.limits, margin=0.85)
SLOW = tj.lissajous(5.0, 2.0, 0.1, 0.15, 8.0)  # moves less than MAX_RESTART_DEG between carrots, so a restart is not a lunge


def _discrete(tmp_path, **sim):
    suite = Suite("mini", [(80.0, 10.0), (94.0, 340.0), (98.0, 30.0), (90.0, 0.0), (78.0, 45.0)], {"kind": "standard", "envelope": "gentle"})
    return load(run_discrete(SimGimbal(**sim), tmp_path, suite=suite, envelope=GENTLE))


def test_discrete_run_is_sealed_clean_and_every_move_arrives(tmp_path) -> None:
    run = _discrete(tmp_path)
    assert run.meta["outcome"] == "completed" and run.warnings == [] and verify_manifest(run.dir) == []
    report = analyse(run)
    assert report.summary["moves"] == 5 and report.summary["arrived_fraction"] == 1.0
    assert 0.85 < report.summary["time_efficiency_median"] < 1.4  # the planner delivers the speed the envelope asked for
    assert report.summary["overshoot_deg_median"] < 0.1
    assert all(m.plan_hp8_mdeg < 3.0 and abs(m.plan_lag_ms - 30.0) < 25.0 for m in report.moves)  # scored against the planner's trajectory: the sim's drive lag only
    assert report.power is not None and report.power.suggested_fan_full_scale_w >= report.power.peak_w
    for planned in run.marks("move_planned"):  # nothing was ever requested above the envelope margin
        for node, (v, a, j) in planned["peaks"].items():
            assert v <= 60.0 * 0.9 * 1.01 and a <= 300.0 * 0.9 * 1.01 and j <= 3000.0 * 0.9 * 1.01
    text = format_report(report)
    assert "NOT ARRIVED" not in text and "fan full-scale" in text


def test_zero_baseline_removes_the_encoders_arbitrary_frame(tmp_path) -> None:
    run = _discrete(tmp_path)
    t, x = run.enc[1]  # the raw counts carry a large arbitrary offset; the run's own rest pose is the zero
    assert abs(float(x[:5].mean())) < 0.01  # the opening rows, before the first departure, define the zero
    assert float(x[-1]) == pytest.approx(45.0, abs=0.02)  # the suite's last target: phi 45 is Pan +45
    assert run.cmd[1][1][-1] == pytest.approx(45.0, abs=1e-3)
    assert float(run.enc[2][1][-1]) == pytest.approx(12.0, abs=0.02)  # theta 78 is 12 degrees above the horizontal start


def test_out_of_envelope_target_is_refused_before_anything_moves(tmp_path) -> None:
    sim = SimGimbal()
    bad = Suite("bad", [(80.0, 10.0), (200.0, 0.0)], {"kind": "standard", "envelope": "gentle"})
    with pytest.raises(BenchmarkError, match="outside"):
        run_discrete(sim, tmp_path, suite=bad, envelope=GENTLE)
    assert list(tmp_path.iterdir()) == [] and not any(sim._ref.values())
    with pytest.raises(BenchmarkError):
        check_suite(bad, GENTLE)


def test_power_guard_aborts_stops_the_gimbal_and_still_seals_the_evidence(tmp_path) -> None:
    sim = SimGimbal()
    tight = dataclasses.replace(GENTLE, max_total_power_w=5.0)  # the sim idles at 6 W
    with pytest.raises(Aborted, match="power"):
        run_discrete(sim, tmp_path, suite=standard_suite(tight), envelope=tight)
    (directory,) = list(tmp_path.iterdir())
    meta = json.loads((directory / "run.json").read_text())
    assert meta["outcome"] == "aborted" and "guard" in meta["reason"]
    assert verify_manifest(directory) == [] and not any(sim._ref.values()) and sim._auto_return == {1: 0, 2: 0}
    assert any(json.loads(line)["label"] == "abort" for line in (directory / "events.jsonl").read_text().splitlines())


def test_retarget_run_measures_lag_and_reacts_to_ripple(tmp_path) -> None:
    fast = {"carrot_hz": 20.0, "lead_s": 0.1}  # short lead: the follower trails the reference, which is what the lag metric is for
    clean = analyse(load(run_retarget(SimGimbal(), tmp_path, references=[SHORT], envelope=GENTLE, **fast)))
    rough = analyse(load(run_retarget(SimGimbal(ripple_deg=0.01), tmp_path, references=[SHORT], envelope=GENTLE, **fast)))
    assert clean.summary["tracks"] == 1 and 0.0 < clean.summary["lag_ms_median"] < 300.0
    assert clean.summary["raw_rms_mdeg_median"] > clean.summary["rms_mdeg_median"]  # un-aligned error includes the latency
    assert rough.summary["hp8_rms_mdeg_median"] > 3.0 * clean.summary["hp8_rms_mdeg_median"]
    assert 5.0 < rough.summary["hp8_rms_mdeg_median"] < 9.0  # 10 mdeg amplitude sine -> 7.07 mdeg rms


def test_slow_carrots_that_let_the_path_end_are_restarted_and_counted(tmp_path) -> None:
    run = load(run_retarget(SimGimbal(), tmp_path, references=[SLOW], envelope=GENTLE, carrot_hz=1.5))
    assert run.meta["outcome"] == "completed" and len(run.marks("path_restart")) > 0


def test_compare_flags_a_rougher_candidate_only_when_the_difference_is_real(tmp_path) -> None:
    a = analyse(_discrete(tmp_path / "a"))
    b = analyse(_discrete(tmp_path / "b", ripple_deg=0.01))
    same = analyse(_discrete(tmp_path / "c"))
    rougher = compare(a, b)["settle_rms_mdeg"]
    assert rougher is not None and rougher.significant and rougher.median_difference > 3.0
    assert analyse(_discrete(tmp_path / "d", ripple_deg=0.01)).summary["plan_hp8_mdeg_median"] > 3.0 * analyse(_discrete(tmp_path / "e")).summary["plan_hp8_mdeg_median"]
    assert "B ROUGHER" in format_comparison(compare(a, b))
    unchanged = compare(a, same)["settle_rms_mdeg"]
    assert unchanged is not None and not unchanged.significant
    with pytest.raises(BenchmarkError, match="cannot compare"):
        compare(a, analyse(load(run_retarget(SimGimbal(), tmp_path / "t", references=[SHORT], envelope=GENTLE))))


def test_retarget_suites_fit_their_envelopes() -> None:
    for name in ("reversing", "sweep"):
        for env in (PROFILES["gentle"], PROFILES["normal"]):
            for ref in retarget_suite(name, env):
                env.check_reference(ref)
                assert math.isfinite(ref.duration)
    with pytest.raises(BenchmarkError, match="unknown retarget suite"):
        retarget_suite("nope", GENTLE)


def test_a_stuck_settle_names_the_drive_frame_offset(tmp_path) -> None:
    class Stuck(SimGimbal):  # the path never finishes settling and the runtime reports a steady Pan tracking error
        stuck = False

        def start_path(self, *args, **kwargs):
            plan = super().start_path(*args, **kwargs)
            self.stuck = True
            return plan

        def path_state(self):
            return "awaiting_encoder_settle" if self.stuck else super().path_state()

        def status(self):
            return super().status() | {"motion_control": {"axes": {"1": {"tracking_error_degrees": -4.9}, "2": {"tracking_error_degrees": 0.02}}}}

    suite = Suite("one", [(90.0, 10.0)], {"kind": "standard", "envelope": "gentle"})
    with pytest.raises(Aborted, match=r"axis 1 -4.90 deg.*cycle the motor supply"):
        run_discrete(Stuck(), tmp_path, suite=suite, envelope=GENTLE)


def test_setup_is_repeated_when_a_can_request_drops_an_enable_ack(tmp_path) -> None:
    class Flaky(SimGimbal):  # the first setup loses axis 2's ack, as an unanswered CAN request does on the real drive
        lost = 1

        def set_limits(self, node, *args):
            super().set_limits(node, *args)
            if node == 2 and self.lost:
                self.lost -= 1
                self._enabled[2] = False

    suite = Suite("one", [(88.0, 10.0)], {"kind": "standard", "envelope": "gentle"})
    run = load(run_discrete(Flaky(), tmp_path, suite=suite, envelope=GENTLE))
    assert run.meta["outcome"] == "completed" and [e["attempt"] for e in run.marks("setup_retry")] == [1]
    stubborn = Flaky()
    stubborn.lost = 5
    with pytest.raises(BenchmarkError, match="dropped an axis's enable ack|lost its enable ack"):
        run_discrete(stubborn, tmp_path / "again", suite=suite, envelope=GENTLE)


def test_refused_carrots_are_counted_and_do_not_end_the_run(tmp_path) -> None:
    class Strict(SimGimbal):  # the planner cannot always replan from a state that sits on a limit
        calls = 0

        def retarget(self, pan, tilt):
            self.calls += 1
            if self.calls % 4 == 0:
                raise BenchmarkError("/api/motion/position/path failed: HTTP 400: could not find a shared-time retarget within configured limits")
            super().retarget(pan, tilt)

    run = load(run_retarget(Strict(), tmp_path, references=[SLOW], envelope=GENTLE))
    report = analyse(run)
    assert run.meta["outcome"] == "completed" and len(run.marks("carrot_refused")) > 3
    assert report.summary["carrots_refused"] == len(run.marks("carrot_refused")) and any("refused or restarted" in w for w in report.warnings)


def test_default_carrots_follow_one_way_sweeps_without_restarts_at_the_measured_retarget_latency(tmp_path) -> None:
    sweeps = retarget_suite("sweep", GENTLE)
    run = load(run_retarget(SimGimbal(retarget_latency_s=0.35), tmp_path, references=[sweeps[1], sweeps[2]], envelope=GENTLE))
    assert run.meta["outcome"] == "completed" and not run.marks("path_restart")
    assert len(run.marks("carrot_refused")) <= 0.15 * len(run.marks("carrot"))  # a replan from a state at the limits may have no solution: the next carrot retries
    assert analyse(run).summary["retarget_latency_s_median"] == pytest.approx(0.35, abs=0.01)


def test_a_reference_that_ran_away_during_a_restart_aborts_instead_of_lunging(tmp_path) -> None:
    class Ending(SimGimbal):  # every retarget finds the path already over
        def retarget(self, pan, tilt):
            raise BenchmarkError("sim: latest-wins requires a running coordinated path")

    fast = tj.fit_to_limits(tj.lissajous(40.0, 8.0, 0.4, 0.3, 8.0), GENTLE.limits, margin=0.85)
    with pytest.raises(Aborted, match="lunge"):
        run_retarget(Ending(), tmp_path, references=[fast], envelope=GENTLE)


# -- tracking: curves flown as one runtime-planned path ------------------------------------------------------------------
LOOP = Curve("loop", ((90.0, 0.0), (80.0, 20.0), (90.0, 40.0), (100.0, 20.0), (90.0, 0.0), (80.0, -20.0), (90.0, -40.0), (100.0, -20.0), (90.0, 0.0)), {"name": "loop"})
DIAGONAL = Curve("diagonal", ((70.0, -30.0), (80.0, -10.0), (90.0, 10.0), (100.0, 30.0)), {"name": "diagonal"})


def _flown(tmp_path, **sim):
    return load(run_tracking(SimGimbal(**sim), tmp_path, curves=[LOOP, DIAGONAL], envelope=GENTLE, slowdown=1.5))


def test_a_tracking_run_flies_each_curve_as_one_path_and_scores_it_against_the_plan(tmp_path) -> None:
    run = _flown(tmp_path)
    assert run.meta["outcome"] == "completed" and run.meta["tracks"] == 2 and verify_manifest(run.dir) == []
    assert [m["name"] for m in run.marks("track_arm")] == ["loop", "diagonal"]
    for arm, start in zip(run.marks("track_arm"), run.marks("track_start")):
        assert start["runtime_duration_s"] == pytest.approx(arm["planned_duration_s"], rel=1e-6)  # the runtime planned what we planned
    report = analyse(run)
    assert report.summary["tracks"] == 2 and 5.0 < report.summary["lag_ms_median"] < 60.0  # the sim's 30 ms drive lag, nothing else
    assert report.summary["hp8_rms_mdeg_median"] < 3.0 and report.summary["rms_mdeg_median"] < 100.0
    assert "loop" in format_report(report) and report.summary["carrots"] == 0


def test_the_gimbal_is_left_alone_while_a_curve_flies(tmp_path) -> None:
    class Counting(SimGimbal):
        starts = retargets = 0

        def start_path(self, *args, **kwargs):
            self.starts += 1
            return super().start_path(*args, **kwargs)

        def retarget(self, pan, tilt):
            self.retargets += 1
            super().retarget(pan, tilt)

    sim = Counting()
    run_tracking(sim, tmp_path, curves=[LOOP], envelope=GENTLE, slowdown=1.5)
    assert sim.retargets == 0 and sim.starts == 1  # the loop starts and ends at home: one request for the whole flight


def test_tracking_roughness_in_the_drive_shows_up_and_compares_as_rougher(tmp_path) -> None:
    clean, rough = analyse(_flown(tmp_path / "a")), analyse(_flown(tmp_path / "b", ripple_deg=0.01))
    assert rough.summary["hp8_rms_mdeg_median"] > 3.0 * clean.summary["hp8_rms_mdeg_median"]
    verdict = compare(clean, rough)["hp8_rms_mdeg"]
    assert verdict is not None and verdict.significant and verdict.median_difference > 0


def test_a_runtime_that_plans_something_else_stops_the_run_before_trusting_its_plan(tmp_path) -> None:
    class Disagreeing(SimGimbal):
        def start_path(self, waypoints, t_ref_s, rate_hz):
            plan = super().start_path(waypoints, t_ref_s, rate_hz)
            return dataclasses.replace(plan, duration_s=plan.duration_s * 1.2) if len(waypoints) > 1 else plan

    sim = Disagreeing()
    with pytest.raises(Aborted, match="offline plan"):
        run_tracking(sim, tmp_path, curves=[LOOP], envelope=GENTLE)
    assert not any(sim._ref.values()) and sim.path_state() is None


def test_a_curve_outside_the_envelope_is_refused_before_anything_moves(tmp_path) -> None:
    sim = SimGimbal()
    too_high = Curve("too_high", ((90.0, 0.0), (-10.0, 0.0)), {"name": "too_high"})  # theta below 0 is not a direction
    with pytest.raises(BenchmarkError):
        run_tracking(sim, tmp_path, curves=[too_high], envelope=GENTLE)
    narrow = dataclasses.replace(GENTLE, name="narrow", pan_range_deg=(-50.0, 50.0))
    with pytest.raises(BenchmarkError, match="outside"):
        run_tracking(sim, tmp_path, curves=[curve_suite("quick")[1]], envelope=narrow)
    assert list(tmp_path.iterdir()) == [] and not any(sim._ref.values())
