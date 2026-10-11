"""Benchmark 1 - discrete targets: reach each (theta, phi) pose quickly and smoothly, rest to rest.

Every hop is one planned path whose T_ref is chosen from the planner's own preview so that its peak
velocity/acceleration/jerk use exactly the envelope margin: the run asks for the *fastest* move the envelope
allows, and the score is how clean and how close to the ideal minimum-jerk time it actually is.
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

UNIT_T_REF_S = 5.0  # preview duration used only to measure the peaks of a geometry
MIN_HOP_DEG = 0.5

# Fractions of the envelope half-range, covering small corrections up to a full-range sweep and both axes at once.
STANDARD_FRACTIONS = [
    (0.05, 0.0), (0.0, 0.05), (0.25, 0.0), (0.0, 0.25), (-0.25, -0.25), (0.5, 0.5), (-0.5, 0.5),
    (0.9, 0.0), (-0.9, 0.0), (0.0, 0.9), (0.0, -0.9), (0.9, 0.9), (-0.9, -0.9), (0.0, 0.0),
]


@dataclass(frozen=True)
class Suite:
    name: str
    targets: list[tuple[float, float]]  # absolute poses (theta, phi), degrees, in visiting order
    spec: dict[str, Any]


def standard_suite(envelope: Envelope) -> Suite:
    theta_half = min(abs(envelope.theta_range_deg[0]), abs(envelope.theta_range_deg[1]))
    phi_half = min(abs(envelope.phi_range_deg[0]), abs(envelope.phi_range_deg[1]))
    targets = [(round(a * theta_half, 3), round(b * phi_half, 3)) for a, b in STANDARD_FRACTIONS]
    return Suite("standard", targets, {"kind": "standard", "envelope": envelope.name})


def random_suite(envelope: Envelope, seed: int, count: int = 16, min_hop_deg: float = 3.0) -> Suite:
    rng = random.Random(seed)
    targets: list[tuple[float, float]] = []
    here = (0.0, 0.0)
    while len(targets) < count:
        theta = rng.uniform(*envelope.theta_range_deg) * 0.9
        phi = rng.uniform(*envelope.phi_range_deg) * 0.9
        if math.hypot(theta - here[0], phi - here[1]) >= min_hop_deg:
            here = (round(theta, 3), round(phi, 3))
            targets.append(here)
    return Suite(f"random-{seed}", targets, {"kind": "random", "seed": seed, "count": count, "min_hop_deg": min_hop_deg, "envelope": envelope.name})


def suite_from_spec(spec: dict[str, Any], envelope: Envelope) -> Suite:
    if spec["kind"] == "standard":
        return standard_suite(envelope)
    if spec["kind"] == "random":
        return random_suite(envelope, spec["seed"], spec["count"], spec["min_hop_deg"])
    raise BenchmarkError(f"unknown suite kind {spec['kind']!r}")


def check_suite(suite: Suite, envelope: Envelope) -> None:
    for theta, phi in suite.targets:
        envelope.check_pose(theta, phi)


def plan_hop(port: GimbalPort, envelope: Envelope, target: tuple[float, float], rate_hz: int) -> float:
    """T_ref (seconds) for a hop from the current pose to ``target`` at the envelope margin, verified on the preview."""
    unit = port.preview(target[0], target[1], UNIT_T_REF_S, rate_hz)
    t_ref = t_ref_for_envelope(unit, envelope, UNIT_T_REF_S)
    envelope.check_peaks(port.preview(target[0], target[1], t_ref, rate_hz))
    return t_ref


def run_discrete(
    port: GimbalPort, root: Path, *, suite: Suite, envelope: Envelope, rate_hz: int = 200, repeats: int = 1,
    encoder_period_ms: int = DEFAULT_ENCODER_PERIOD_MS,
) -> Path:
    """Execute the suite on the gimbal. The caller has already decided to move hardware (see the CLI's --execute)."""
    check_suite(suite, envelope)
    meta = {"suite": suite.spec, "targets": suite.targets, "rate_hz": rate_hz, "repeats": repeats}
    here = (0.0, 0.0)
    with session(port, root, kind="discrete", envelope=envelope, meta=meta, encoder_period_ms=encoder_period_ms) as (recorder, guard):
        index = 0
        for repeat in range(repeats):
            for target in suite.targets:
                if math.hypot(target[0] - here[0], target[1] - here[1]) < MIN_HOP_DEG:
                    continue  # too small to resolve against the encoder; an identical pose is not a move
                t_ref = plan_hop(port, envelope, target, rate_hz)
                recorder.mark("move_start", index=index, repeat=repeat, start=here, target=target, t_ref_s=t_ref)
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
