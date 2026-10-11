"""Benchmark 2 - continuous tracking: the gimbal follows an algorithm-generated (Pan, Tilt) trajectory.

The control API plans to stationary poses, so a time-parameterised reference is followed by streaming a
"carrot": every ``1/carrot_hz`` seconds the runner retargets to ``R(t + lead)``. The planner replans from the
current kinematic state each time (position, velocity and acceleration continuous), so what is measured is
the whole chain - carrot policy, planner and drive. Improving any of them moves the score.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from benchmark.discrete import MIN_HOP_DEG, plan_hop
from benchmark.port import BenchmarkError, GimbalPort
from benchmark.runner import DEFAULT_ENCODER_PERIOD_MS, Aborted, session, settle
from benchmark.safety import Envelope, full_rotation
from benchmark.trajectories import Reference, chirp, constant_rate_rotation, fit_to_limits, lissajous, smooth_random

NO_SOLUTION_REASON = "shared-time retarget"  # the planner found no trajectory from the current state within its limits
NO_PATH_REASON = "running coordinated path"  # the API's refusal of a retarget when the previous carrot's path has already ended
DEFAULT_CARROT_HZ = 4.0  # a retarget costs the runtime ~150 ms of planning, so 4 Hz is about what it can absorb
DEFAULT_LEAD_S = 0.5  # far enough ahead that the path to a carrot outlives the next retarget
HOME = (0.0, 0.0)
TRACK_MARGIN = 0.5  # references use at most this fraction of the limits: the planner needs headroom to replan from a moving state
PAN_AMPLITUDE_DEG = 60.0
TILT_AMPLITUDE_DEG = 30.0
MAX_RESTART_DEG = 6.0  # a path that ended between carrots is restarted only if the reference has not run away from where it stopped (a ramp moves ~5 deg per carrot)


def tracking_suite(name: str, envelope: Envelope, seed: int = 1) -> list[Reference]:
    """Named reference sets, each slowed just enough to stay inside ``envelope`` (never faster than the drive allows)."""
    pan = min(PAN_AMPLITUDE_DEG, 0.8 * min(abs(envelope.pan_range_deg[0]), abs(envelope.pan_range_deg[1])))
    tilt = min(TILT_AMPLITUDE_DEG, 0.8 * min(abs(envelope.tilt_range_deg[0]), abs(envelope.tilt_range_deg[1])))
    margin = envelope.margin * TRACK_MARGIN
    raw: list[Reference]
    if name == "standard":
        raw = [
            lissajous(pan, tilt, 0.10, 0.15, 30.0),
            chirp(0, min(pan, 15.0), 0.2, 2.0, 30.0),
            chirp(1, min(tilt, 8.0), 0.2, 2.0, 30.0),
            _random_within(seed, pan, tilt),
        ]
    elif name == "rotation":
        raw = [constant_rate_rotation(0, 90.0, 1.0), constant_rate_rotation(1, 45.0, 1.0)]
    else:
        raise BenchmarkError(f"unknown tracking suite {name!r}")
    return [fit_to_limits(ref, envelope.limits, margin=margin) for ref in raw]


def _random_within(seed: int, pan_amp: float, tilt_amp: float) -> Reference:
    """Band-limited random motion scaled so its excursions just fit the (Pan, Tilt) amplitudes (peaks are ~3x rms)."""
    unit = smooth_random(seed, 1.0, 1.5, 30.0)
    peak = np.abs(unit.sample(50.0).pos).max(axis=0)
    return smooth_random(seed, float(min(pan_amp / peak[0], tilt_amp / peak[1])), 1.5, 30.0)


def suite_envelope(name: str, envelope: Envelope) -> Envelope:
    """The rotation suite turns Pan (and Tilt) through full revolutions; widen only the ranges that need it."""
    if name != "rotation":
        return envelope
    widened = full_rotation(envelope)
    return Envelope(widened.name, widened.limits, widened.pan_range_deg, (-360.0, 360.0), widened.max_total_power_w, widened.margin)


def _go_home(port: GimbalPort, recorder, guard, envelope: Envelope, here: tuple[float, float], rate_hz: int) -> None:
    if math.hypot(here[0] - HOME[0], here[1] - HOME[1]) < MIN_HOP_DEG:
        return
    t_ref = plan_hop(port, envelope, HOME, rate_hz)
    recorder.mark("home_start", start=here, t_ref_s=t_ref)
    plan = port.start_path([HOME], t_ref, rate_hz)
    if recorder.wait(plan.duration_s, guard=guard):
        raise Aborted("guard fired while homing")
    settle(port, recorder, guard)
    recorder.mark("home_end")


def _initial_target(reference: Reference) -> tuple[float, float]:
    """A pose a little way along the reference, so a path exists for the first retarget to replace."""
    pose = reference(min(reference.duration, 1.0)).pos[0]
    pan, tilt = float(pose[0]), float(pose[1])
    if math.hypot(pan, tilt) < MIN_HOP_DEG:
        pan += MIN_HOP_DEG
    return pan, tilt


def _send(
    port: GimbalPort, recorder, envelope: Envelope, pose: tuple[float, float], last: tuple[float, float], *, index: int, tau: float, rate_hz: int,
) -> tuple[float, float]:
    """Retarget the active path to ``pose``; returns the pose the gimbal is now heading for (``last`` if the carrot was refused).

    If the previous carrot was reached and its path ended, a new path is started - but only when the reference has not run
    away from where the gimbal stopped: a restart is a full stop and start, and lunging tens of degrees to catch up is the
    kind of motion this benchmark must never provoke, so a larger gap ends the run instead.
    """
    try:
        port.retarget(*pose)
    except BenchmarkError as exc:
        if NO_SOLUTION_REASON in str(exc):
            recorder.mark("carrot_refused", index=index, tau=tau)  # counted; the previous target stays in force and the next carrot tries again
            return last
        if NO_PATH_REASON not in str(exc):
            raise
        gap = math.hypot(pose[0] - last[0], pose[1] - last[1])
        recorder.mark("path_restart", index=index, tau=tau, gap_deg=gap)  # counted: it is a defect of the follower, not of the plant
        if gap > MAX_RESTART_DEG:
            raise Aborted(f"the path ended between carrots and the reference moved {gap:.1f} deg meanwhile; refusing to lunge after it") from exc
        port.start_path([pose], plan_hop(port, envelope, pose, rate_hz), rate_hz)
    return pose


def follow(
    port: GimbalPort, recorder, guard, envelope: Envelope, reference: Reference, *, index: int, rate_hz: int, carrot_hz: float, lead_s: float,
) -> None:
    envelope.check_reference(reference)
    target = _initial_target(reference)
    envelope.check_pose(*target)
    t_ref = plan_hop(port, envelope, target, rate_hz)
    recorder.mark("track_arm", index=index, spec=reference.meta.get("spec"), carrot_hz=carrot_hz, lead_s=lead_s, duration_s=reference.duration)
    port.start_path([target], t_ref, rate_hz)
    last = target
    t0 = port.clock()
    recorder.mark("track_start", index=index, t0=t0)
    period = 1.0 / carrot_hz
    count = 1
    while True:
        due = t0 + count * period
        wait = due - port.clock()
        if wait > 0:
            reason = recorder.wait(wait, guard=guard)
            if reason:
                raise Aborted(reason)
        tau = port.clock() - t0
        if tau >= reference.duration:
            break
        pose = reference(min(tau + lead_s, reference.duration)).pos[0]
        envelope.check_pose(float(pose[0]), float(pose[1]))
        last = _send(port, recorder, envelope, (float(pose[0]), float(pose[1])), last, index=index, tau=tau, rate_hz=rate_hz)
        recorder.mark("carrot", index=index, tau=tau, pan=float(pose[0]), tilt=float(pose[1]))
        count = max(count + 1, math.ceil((port.clock() - t0) / period))  # never queue a burst of late carrots
    final = reference(reference.duration).pos[0]
    _send(port, recorder, envelope, (float(final[0]), float(final[1])), last, index=index, tau=port.clock() - t0, rate_hz=rate_hz)
    recorder.mark("track_end", index=index, tau=port.clock() - t0)
    settle(port, recorder, guard)


def run_tracking(
    port: GimbalPort, root: Path, *, references: list[Reference], envelope: Envelope, rate_hz: int = 200,
    carrot_hz: float = DEFAULT_CARROT_HZ, lead_s: float = DEFAULT_LEAD_S, suite_name: str = "custom",
    encoder_period_ms: int = DEFAULT_ENCODER_PERIOD_MS,
) -> Path:
    for reference in references:
        envelope.check_reference(reference)
    meta = {
        "suite": suite_name, "references": [ref.meta.get("spec") for ref in references], "rate_hz": rate_hz,
        "carrot_hz": carrot_hz, "lead_s": lead_s,
    }
    with session(port, root, kind="tracking", envelope=envelope, meta=meta, encoder_period_ms=encoder_period_ms) as (recorder, guard):
        here = HOME
        for index, reference in enumerate(references):
            _go_home(port, recorder, guard, envelope, here, rate_hz)
            follow(port, recorder, guard, envelope, reference, index=index, rate_hz=rate_hz, carrot_hz=carrot_hz, lead_s=lead_s)
            end = reference(reference.duration).pos[0]
            here = (float(end[0]), float(end[1]))
        _go_home(port, recorder, guard, envelope, here, rate_hz)
        recorder.update_meta(tracks=len(references))
        return recorder.dir
