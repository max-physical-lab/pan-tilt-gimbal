"""Benchmark 1 - discrete targets: point at each spherical direction (theta, phi) quickly and smoothly, rest to rest.

Targets are ISO spherical coordinates (sphere.py): theta the polar angle 0..180 degrees from +z, phi the azimuth
0..360 degrees from +x. Each is converted to Pan/Tilt relative to the captured pose, and every hop is one planned
path whose T_ref is chosen from the planner's own preview so that its peak velocity/acceleration/jerk use exactly
the envelope margin: the run asks for the *fastest* move the envelope allows, and the score is how clean and how
close to the ideal minimum-jerk time it actually is.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from benchmark.port import BenchmarkError, GimbalPort
from benchmark.runner import DEFAULT_ENCODER_PERIOD_MS, Aborted, session, settle
from benchmark.safety import Envelope, t_ref_for_envelope
from benchmark.sphere import Origin, to_actuator

UNIT_T_REF_S = 5.0  # preview duration used only to measure the peaks of a geometry
MIN_HOP_DEG = 0.5

# (theta, phi) in degrees, from the nominal start pose (90, 0). Small corrections, mid-range hops, then the extremes of
# both ranges: zenith (0) and nadir (180) for theta, and phi across the whole circle including its Pan-window seam.
STANDARD_TARGETS: list[tuple[float, float]] = [
    (90.0, 5.0), (95.0, 5.0), (90.0, 50.0), (60.0, 50.0), (120.0, 310.0), (90.0, 180.0), (45.0, 90.0),
    (0.0, 90.0), (180.0, 270.0), (90.0, 359.0), (0.0, 180.0), (180.0, 350.0), (90.0, 0.0),
]


@dataclass(frozen=True)
class Suite:
    name: str
    targets: list[tuple[float, float]]  # spherical (theta, phi), degrees, in visiting order
    spec: dict[str, Any]


def standard_suite(envelope: Envelope) -> Suite:
    return Suite("standard", list(STANDARD_TARGETS), {"kind": "standard", "envelope": envelope.name})


def random_suite(envelope: Envelope, seed: int, count: int = 16, min_hop_deg: float = 3.0) -> Suite:
    """Directions uniform over the sphere's *area* (cos theta uniform, not theta, or the poles would be oversampled)."""
    rng = random.Random(seed)
    targets: list[tuple[float, float]] = []
    here = to_actuator(*STANDARD_TARGETS[-1])
    while len(targets) < count:
        theta = math.degrees(math.acos(rng.uniform(-1.0, 1.0)))
        phi = rng.uniform(0.0, 360.0)
        pose = to_actuator(theta, phi)
        if math.hypot(pose[0] - here[0], pose[1] - here[1]) >= min_hop_deg:
            here = pose
            targets.append((round(theta, 3), round(phi, 3)))
    return Suite(f"random-{seed}", targets, {"kind": "random", "seed": seed, "count": count, "min_hop_deg": min_hop_deg, "envelope": envelope.name})


def suite_from_spec(spec: dict[str, Any], envelope: Envelope) -> Suite:
    if spec["kind"] == "standard":
        return standard_suite(envelope)
    if spec["kind"] == "random":
        return random_suite(envelope, spec["seed"], spec["count"], spec["min_hop_deg"])
    raise BenchmarkError(f"unknown suite kind {spec['kind']!r}")


def actuator_poses(suite: Suite, origin: Origin = Origin()) -> list[tuple[float, float]]:
    """The suite's (Pan, Tilt) targets relative to the captured pose."""
    return [to_actuator(theta, phi, origin) for theta, phi in suite.targets]


def check_suite(suite: Suite, envelope: Envelope, origin: Origin = Origin()) -> None:
    for pose in actuator_poses(suite, origin):
        envelope.check_pose(*pose)


def plan_hop(port: GimbalPort, envelope: Envelope, target: tuple[float, float], rate_hz: int) -> float:
    """T_ref (seconds) for a hop from the current pose to ``target`` (Pan, Tilt) at the envelope margin, verified on the preview."""
    unit = port.preview(target[0], target[1], UNIT_T_REF_S, rate_hz)
    t_ref = t_ref_for_envelope(unit, envelope, UNIT_T_REF_S)
    envelope.check_peaks(port.preview(target[0], target[1], t_ref, rate_hz))
    return t_ref


def run_discrete(
    port: GimbalPort, root: Path, *, suite: Suite, envelope: Envelope, rate_hz: int = 200, repeats: int = 1,
    encoder_period_ms: int = DEFAULT_ENCODER_PERIOD_MS, origin: Origin = Origin(),
) -> Path:
    """Execute the suite on the gimbal. The caller has already decided to move hardware (see the CLI's --execute)."""
    check_suite(suite, envelope, origin)
    poses = actuator_poses(suite, origin)
    meta = {
        "suite": suite.spec, "targets_sphere_deg": suite.targets, "targets_pan_tilt_deg": poses,
        "origin": {"polar_deg": origin.polar_deg, "azimuth_deg": origin.azimuth_deg}, "rate_hz": rate_hz, "repeats": repeats,
    }
    here = (0.0, 0.0)
    with session(port, root, kind="discrete", envelope=envelope, meta=meta, encoder_period_ms=encoder_period_ms) as (recorder, guard):
        index = 0
        for repeat in range(repeats):
            for sphere, target in zip(suite.targets, poses):
                if math.hypot(target[0] - here[0], target[1] - here[1]) < MIN_HOP_DEG:
                    continue  # too small to resolve against the encoder; an identical pose is not a move
                t_ref = plan_hop(port, envelope, target, rate_hz)
                recorder.mark("move_start", index=index, repeat=repeat, start=here, target=target, target_sphere=sphere, t_ref_s=t_ref)
                plan = port.start_path([target], t_ref, rate_hz)
                recorder.mark("move_planned", index=index, planned_duration_s=plan.duration_s, peaks={str(k): v for k, v in plan.peaks.items()})
                reason = recorder.wait(plan.duration_s, guard=guard)
                if reason:
                    raise Aborted(reason)
                settle(port, recorder, guard)
                recorder.mark("move_end", index=index)
                here = target
                index += 1
        recorder.update_meta(moves=index)
        return recorder.dir
