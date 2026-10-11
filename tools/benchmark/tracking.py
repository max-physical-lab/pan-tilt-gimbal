"""Benchmark 2 - continuous tracking: the gimbal flies a curve over the sphere without stopping, and is scored on how well.

A curve (curves.py) is handed to the runtime as ONE path - up to 64 waypoints that the runtime's planner joins into a
trajectory continuous in position, velocity, acceleration and jerk - and then left alone: no request is made while it
flies, so what is measured is the mechanism (planner output, F5 streaming, drive, structure) and nothing the client
adds. The reference each flight is scored against is that very plan, rebuilt offline with the runtime's own planner
(planning.py): the encoders' deviation from it is the tracking error, and its exact derivatives make the roughness
metrics honest. Every flight is planned and checked against the envelope before the first request is sent.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from benchmark.curves import Curve
from benchmark.planning import PlannedPath, plan_path
from benchmark.port import BenchmarkError, GimbalPort
from benchmark.runner import DEFAULT_ENCODER_PERIOD_MS, HOME, Aborted, hop, session, settle
from benchmark.safety import Envelope
from benchmark.sphere import Origin

DEFAULT_SLOWDOWN = 1.0  # as fast as the envelope margin allows, like the discrete hops; raise it for a gentler first look
PLAN_TOLERANCE = 0.01  # the runtime's plan may differ from ours by this fraction of its duration before the run is stopped


@dataclass(frozen=True)
class Flight:
    """One curve, planned: where it starts, the path to fly, and where it leaves the gimbal."""

    curve: Curve
    start: tuple[float, float]
    plan: PlannedPath

    @property
    def end(self) -> tuple[float, float]:
        return self.plan.waypoints[-1]


def plan_flights(envelope: Envelope, curves: list[Curve], origin: Origin = Origin(), slowdown: float = DEFAULT_SLOWDOWN) -> list[Flight]:
    """Plan and check everything a run will ask for; raises before any motion if something is out of bounds."""
    flights = []
    for curve in curves:
        poses = curve.poses(origin)
        if len(poses) < 2:
            raise BenchmarkError(f"curve '{curve.name}' has fewer than two distinct waypoints")
        for pose in poses:
            envelope.check_pose(*pose)
        flights.append(Flight(curve, poses[0], plan_path(envelope, poses[0], poses[1:], slowdown=slowdown)))
    return flights


def fly(
    port: GimbalPort, recorder, guard, envelope: Envelope, flight: Flight, *, index: int, here: tuple[float, float], rate_hz: int,
) -> None:
    hop(port, recorder, guard, envelope, here, flight.start, rate_hz, "approach")
    plan = flight.plan
    recorder.mark("track_arm", index=index, name=flight.curve.name, spec=plan.spec(), t_ref_s=plan.t_ref_s, planned_duration_s=plan.duration_s)
    started = port.start_path(list(plan.waypoints), plan.t_ref_s, rate_hz)
    recorder.mark("track_start", index=index, runtime_duration_s=started.duration_s)
    if abs(started.duration_s - plan.duration_s) > PLAN_TOLERANCE * plan.duration_s:
        raise Aborted(
            f"the runtime planned {started.duration_s:.2f} s for '{flight.curve.name}', the offline plan {plan.duration_s:.2f} s: "
            "its limits or planner differ from what this run configured, so the plan cannot serve as the reference"
        )
    reason = recorder.wait(started.duration_s, guard=guard)  # the path is the runtime's alone from here: no requests while it flies
    if reason:
        raise Aborted(reason)
    recorder.mark("track_end", index=index)
    settle(port, recorder, guard)


def run_tracking(
    port: GimbalPort, root: Path, *, curves: list[Curve], envelope: Envelope, origin: Origin = Origin(), rate_hz: int = 200,
    slowdown: float = DEFAULT_SLOWDOWN, suite_name: str = "custom", encoder_period_ms: int = DEFAULT_ENCODER_PERIOD_MS,
) -> Path:
    """Execute the flights. The caller has already decided to move hardware (see the CLI's --execute)."""
    flights = plan_flights(envelope, curves, origin, slowdown)
    meta = {
        "suite": suite_name, "slowdown": slowdown, "rate_hz": rate_hz, "origin": {"polar_deg": origin.polar_deg, "azimuth_deg": origin.azimuth_deg},
        "curves": [f.curve.spec for f in flights], "planned_durations_s": [f.plan.duration_s for f in flights],
    }
    with session(port, root, kind="tracking", envelope=envelope, meta=meta, encoder_period_ms=encoder_period_ms) as (recorder, guard):
        here = HOME
        for index, flight in enumerate(flights):
            fly(port, recorder, guard, envelope, flight, index=index, here=here, rate_hz=rate_hz)
            here = flight.end
        hop(port, recorder, guard, envelope, here, HOME, rate_hz, "home")
        recorder.update_meta(tracks=len(flights))
        return recorder.dir
