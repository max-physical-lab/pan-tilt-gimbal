"""Pure admission and construction of coordinated Pan/Tilt path plans.

The returned plan is committed by ``PositionController``. This module does not
own axis lifecycle state, locks, generations, feedback, or CAN writes.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

from gimbalctl.motion.axis_position_state import AxisPositionState
from gimbalctl.motion.coordinated_retarget import CoordinatedRetargetPlanner
from gimbalctl.motion.coordinated_planner import CoordinatedWaypointPlanner
from gimbalctl.motion.value_types import AxisLimits


PathPlanner = CoordinatedWaypointPlanner | CoordinatedRetargetPlanner
KinematicSample = tuple[float, float, float, float]


@dataclass(frozen=True, slots=True)
class CoordinatedPathPlan:
    """Validated planner output awaiting a controller lifecycle transition."""

    planner: PathPlanner
    selected_axes: tuple[int, ...]
    moving_axes: tuple[int, ...]
    initial_samples: Mapping[int, KinematicSample]
    targets: Mapping[int, float]
    summary: dict[str, Any]


def plan_coordinated_waypoints(
    axes: Mapping[int, AxisPositionState],
    destinations: Sequence[Mapping[int, float]],
    *,
    update_rate_hz: int,
    requested_duration_seconds: float | None = None,
    minimum_samples_per_segment: int = 5,
) -> CoordinatedPathPlan:
    """Build a route after validating references, idle state, rate, and F5 range."""

    selected_axes = tuple(sorted(axes))
    start_positions: dict[int, float] = {}
    limits_by_axis: dict[int, AxisLimits] = {}
    for node_id in selected_axes:
        state = axes[node_id]
        if state.reference_coordinate_counts is None or state.planner is None:
            raise ValueError("capture position references for both axes before planning a route")
        if state.state not in {"ready", "settled"}:
            raise ValueError(f"axis {node_id} is not idle and settled")
        assert state.limits is not None
        limits_by_axis[node_id] = state.limits
        start_positions[node_id] = (
            state.last_reference.position_deg
            if state.last_reference is not None
            else state.planner.position_deg
        )

    planner = CoordinatedWaypointPlanner(
        limits_by_axis,
        start_positions,
        destinations,
        requested_duration_seconds=requested_duration_seconds,
    )
    if requested_duration_seconds is not None:
        minimum_segment_duration = minimum_samples_per_segment / update_rate_hz
        if any(duration < minimum_segment_duration for duration in planner.segment_durations):
            raise ValueError(
                "requested duration would provide fewer than "
                f"{minimum_samples_per_segment} position updates per segment"
            )
    for node_id in selected_axes:
        state = axes[node_id]
        assert state.reference_coordinate_counts is not None
        for point in planner.points:
            target_counts = state.profile.target_coordinate(
                state.reference_coordinate_counts,
                point[node_id],
            )
            if not state.profile.coordinate_is_representable(target_counts):
                raise ValueError(
                    f"waypoint for axis {node_id} exceeds the signed 24-bit F5 coordinate range"
                )

    moving_axes = tuple(
        node_id
        for node_id in selected_axes
        if any(
            abs(point[node_id] - start_positions[node_id]) > 1e-12
            for point in planner.points
        )
    )
    return CoordinatedPathPlan(
        planner=planner,
        selected_axes=selected_axes,
        moving_axes=moving_axes,
        initial_samples=planner.sample(0.0),
        targets=dict(planner.points[-1]),
        summary=planner.snapshot(),
    )


def plan_latest_wins_retarget(
    axes: Mapping[int, AxisPositionState],
    path_axes: tuple[int, ...],
    planner: PathPlanner | None,
    elapsed_seconds: float,
    destinations: Sequence[Mapping[int, float]],
    *,
    requested_duration_seconds: float | None = None,
) -> CoordinatedPathPlan:
    """Build one C3-continuous replacement from the active path sample."""

    if planner is None:
        raise ValueError("a coordinated path is waiting for feedback or stopping")
    if requested_duration_seconds is not None:
        raise ValueError(
            "active path retarget does not accept an absolute requested duration; "
            "the new target is planned from the current kinematic state"
        )
    if not isinstance(destinations, Sequence) or isinstance(destinations, (str, bytes)):
        raise ValueError("destinations must be a sequence of waypoint maps")
    if len(destinations) != 1:
        raise ValueError("active path latest-wins accepts one static Pan/Tilt target")
    selected_axes = tuple(sorted(axes))
    if path_axes != selected_axes or any(
        axes[axis].state not in {"moving", "settled"}
        for axis in selected_axes
    ):
        raise ValueError("active path latest-wins requires both axes in a running coordinated path")
    destination = destinations[0]
    if not isinstance(destination, Mapping) or set(destination) != set(selected_axes):
        raise ValueError("latest-wins target must contain exactly Pan and Tilt")

    start_sample = planner.sample(elapsed_seconds)
    limits_by_axis: dict[int, AxisLimits] = {}
    start_by_axis: dict[int, KinematicSample] = {}
    for node_id in selected_axes:
        state = axes[node_id]
        if state.reference_coordinate_counts is None or state.limits is None:
            raise ValueError("capture position references for both axes before retargeting")
        limits_by_axis[node_id] = state.limits
        start_by_axis[node_id] = start_sample[node_id]
    retarget = CoordinatedRetargetPlanner(
        limits_by_axis,
        start_by_axis,
        destination,
    )
    for node_id in selected_axes:
        state = axes[node_id]
        assert state.reference_coordinate_counts is not None
        target_counts = state.profile.target_coordinate(
            state.reference_coordinate_counts,
            retarget.destination_by_axis[node_id],
        )
        if not state.profile.coordinate_is_representable(target_counts):
            raise ValueError(
                f"latest-wins target for axis {node_id} exceeds the signed 24-bit F5 coordinate range"
            )

    start_positions = {axis: start_sample[axis][0] for axis in selected_axes}
    moving_axes = tuple(
        axis
        for axis in selected_axes
        if any(abs(value) > 1e-12 for value in start_sample[axis][1:])
        or abs(retarget.destination_by_axis[axis] - start_positions[axis]) > 1e-12
    )
    summary = retarget.snapshot()
    summary["supersedes_active_path"] = True
    summary["superseded_target"] = {
        str(axis): planner.points[-1][axis] for axis in selected_axes
    }
    return CoordinatedPathPlan(
        planner=retarget,
        selected_axes=selected_axes,
        moving_axes=moving_axes,
        initial_samples=retarget.sample(0.0),
        targets=dict(retarget.destination_by_axis),
        summary=summary,
    )
