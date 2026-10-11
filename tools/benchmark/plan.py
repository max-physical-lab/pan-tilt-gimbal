"""The plan a run asks for, computed by the control runtime's own planner (no planning logic lives in the benchmark).

``preview_operator_t_ref_path`` is the code behind the runtime's target-position mode: the same septic coordinated
planner, the same T_ref scaling (duration = T_ref * curve length / pi on the unit sphere). The benchmark only passes
it the captured snapshot, the waypoints and T_ref.
"""

from __future__ import annotations

from typing import Any

from gimbalctl.motion.operator_path import planner_segment_duration_fractions, preview_operator_t_ref_path

from benchmark.port import BenchmarkError

PLAN_SAMPLES = 1000  # the shared preview's cap


def plan_path(snapshot: dict[str, Any], waypoints: list[tuple[float, float]], t_ref_s: float, rate_hz: int) -> dict[str, Any]:
    """The runtime's plan for ``waypoints`` from the captured pose: duration, curve and per-axis position/velocity/acceleration/jerk."""
    maps = [{1: pan, 2: tilt} for pan, tilt in waypoints]
    try:
        plan = preview_operator_t_ref_path(snapshot, maps, t_ref_seconds=t_ref_s, update_rate_hz=rate_hz, points=PLAN_SAMPLES)
        fractions = planner_segment_duration_fractions(snapshot, maps) if plan.get("status") == "ok" else ()
    except ValueError as exc:
        raise BenchmarkError(f"the planner refuses this path: {exc}") from exc
    if plan.get("status") != "ok":
        raise BenchmarkError(f"the planner cannot plan this path: {plan.get('reason') or plan.get('status')}")
    elapsed, knots = 0.0, [0.0]
    for fraction in fractions:
        elapsed += fraction * plan["duration_seconds"]
        knots.append(round(elapsed, 6))
    plan["waypoint_times_s"] = knots  # when the plan passes each waypoint (knots[0] is the start)
    return plan
