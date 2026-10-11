"""Offline plan of one multi-waypoint path, made by the control runtime's own planner.

The runtime follows a curve by planning a single coordinated path through up to 64 waypoints (seventh-order
polynomials, position/velocity/acceleration/jerk continuous at every waypoint) and streaming it with no further
requests. That is the exact trajectory the gimbal is asked to follow, so it is also the reference a tracking run
is scored against: the benchmark imports the very planner the runtime runs, plans the same path from the same
limits and waypoints, and compares what the encoders did with what that plan said (position and its derivatives
are exact; nothing is differentiated numerically, and no time is lost to HTTP in the loop).

``T_ref`` (the only duration the API accepts) maps to a duration as ``T_ref * L / pi`` with ``L`` the length of the
planner's curve on the unit sphere, so the runner picks the duration it wants and sends the matching ``T_ref``.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from functools import lru_cache
from typing import Any

import numpy as np
from gimbalctl.motion.coordinated_planner import CoordinatedWaypointPlanner
from gimbalctl.motion.pointing_geometry import normalized_pan_tilt_curve_length_radians
from gimbalctl.motion.value_types import AxisLimits

from benchmark.port import AXES, BenchmarkError, PathPlan
from benchmark.safety import Envelope
from benchmark.trajectories import Reference

MAX_WAYPOINTS = CoordinatedWaypointPlanner.MAX_DESTINATIONS
Pose = tuple[float, float]


def _limits(spec: list[list[float]]) -> dict[int, AxisLimits]:
    return {node: AxisLimits(*row) for node, row in zip(AXES, spec)}


def planner_limit_rows(envelope: Envelope) -> list[list[float]]:
    """Per axis: the velocity/acceleration/jerk limits a run configures on the runtime, then the envelope's angle range."""
    ranges = (envelope.pan_range_deg, envelope.tilt_range_deg)
    return [[*envelope.planner_limits(node), *ranges[node - 1]] for node in AXES]


@lru_cache(maxsize=16)
def _planner(start: Pose, waypoints: tuple[Pose, ...], limits: tuple[tuple[float, ...], ...], duration_s: float | None) -> CoordinatedWaypointPlanner:
    return CoordinatedWaypointPlanner(
        _limits([list(row) for row in limits]), dict(zip(AXES, start)), [dict(zip(AXES, pose)) for pose in waypoints],
        requested_duration_seconds=duration_s,
    )


@dataclass(frozen=True)
class PlannedPath:
    start: Pose  # where the path begins (the pose the gimbal holds); not itself a waypoint
    waypoints: tuple[Pose, ...]
    limits: tuple[tuple[float, ...], ...]
    duration_s: float
    fastest_s: float  # the shortest duration that keeps every peak within the configured limits
    t_ref_s: float  # what the API is asked for to get ``duration_s``
    peaks: dict[int, tuple[float, float, float]]

    def spec(self) -> dict[str, Any]:
        return {
            "kind": "planned_path", "start": list(self.start), "waypoints": [list(w) for w in self.waypoints],
            "limits": [list(row) for row in self.limits], "duration_s": self.duration_s,
        }

    def planner(self) -> CoordinatedWaypointPlanner:
        return _planner(self.start, self.waypoints, self.limits, self.duration_s)

    def reference(self) -> Reference:
        return planned_reference(self.spec())

    def as_plan(self) -> PathPlan:
        return PathPlan(self.duration_s, self.fastest_s, self.peaks)


def plan_path(envelope: Envelope, start: Pose, waypoints: list[Pose], *, slowdown: float = 1.0) -> PlannedPath:
    """Plan ``waypoints`` from ``start`` at ``slowdown`` times the duration the envelope margin allows (>= 1).

    Raises ``BenchmarkError`` for anything the runtime would refuse (too many or duplicate waypoints, an angle
    outside the envelope), before any motion is requested.
    """
    if slowdown < 1.0:
        raise BenchmarkError(f"slowdown {slowdown:g} would exceed the envelope margin; it must be at least 1")
    if not 1 <= len(waypoints) <= MAX_WAYPOINTS:
        raise BenchmarkError(f"a path needs 1..{MAX_WAYPOINTS} waypoints, got {len(waypoints)}")
    limits = tuple(tuple(row) for row in planner_limit_rows(envelope))
    start, route = (float(start[0]), float(start[1])), tuple((float(p), float(t)) for p, t in waypoints)
    try:
        fastest = _planner(start, route, limits, None)  # with no duration requested the planner picks the shortest one its limits allow
        duration = fastest.duration_seconds * slowdown
        planned = _planner(start, route, limits, duration)
        length = normalized_pan_tilt_curve_length_radians(planned, pan_axis=1, tilt_axis=2)
    except ValueError as exc:
        raise BenchmarkError(f"the planner refuses this path: {exc}") from exc
    return PlannedPath(
        start, route, limits, duration, fastest.duration_seconds, duration * math.pi / length,
        {node: tuple(peaks) for node, peaks in planned.planned_peaks.items()},
    )


TABLE_RATE_HZ = 2000.0  # a linear interpolation between table rows is off by at most a*dt^2/8 = 0.01 mdeg at the gentle limits


@lru_cache(maxsize=16)
def _table(spec_json: str) -> tuple[np.ndarray, np.ndarray]:
    """The planner's trajectory sampled once on a uniform grid: (times, (4, n, 2) position/velocity/acceleration/jerk)."""
    spec = json.loads(spec_json)
    planner = _planner(
        (float(spec["start"][0]), float(spec["start"][1])), tuple((float(p), float(t)) for p, t in spec["waypoints"]),
        tuple(tuple(row) for row in spec["limits"]), float(spec["duration_s"]),
    )
    times = np.arange(0.0, planner.duration_seconds + 0.5 / TABLE_RATE_HZ, 1.0 / TABLE_RATE_HZ)
    table = np.zeros((4, times.size, 2))
    for index, moment in enumerate(times):
        sample = planner.sample(float(moment))
        for axis, node in enumerate(AXES):
            table[:, index, axis] = sample[node]
    return times, table


def planned_reference(spec: dict[str, Any]) -> Reference:
    """The exact trajectory of a recorded path, rebuilt from its spec (the planner is deterministic)."""
    times, table = _table(json.dumps(spec, sort_keys=True))

    def evaluate(t: np.ndarray) -> np.ndarray:  # held at the ends, like every reference
        return np.stack([[np.interp(t, times, table[order, :, axis]) for axis in range(2)] for order in range(4)]).transpose(0, 2, 1)

    return Reference("planned_path", float(spec["duration_s"]), evaluate, {"spec": spec, "planned": True})
