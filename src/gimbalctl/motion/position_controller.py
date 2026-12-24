"""Coordinated dual-axis path lifecycle for planned-position motion.

The runtime owns the shared lock, per-axis state objects, feedback, and F5
command construction. This controller owns only the mutable coordinated-path
state and transitions; each operation receives the runtime's existing axis
objects and must be called while the runtime lock is held.
"""

from __future__ import annotations

from bisect import bisect_right
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any
from uuid import uuid4

from gimbalctl.motion.axis_position_state import AxisPositionState
from gimbalctl.motion.coordinated_path_planning import (
    CoordinatedPathPlan,
    PathPlanner,
    plan_coordinated_waypoints,
    plan_latest_wins_retarget,
)
from gimbalctl.motion.value_types import MotionMode, MotionReference, PathEnd, refuse_expired
from gimbalctl.motion.position_feedback import (
    POSITION_SETTLE_VELOCITY_EPSILON_DPS,
    POSITION_TRACKING_REQUIRED_SAMPLES,
)


POSITION_SETTLE_ACCELERATION_EPSILON_DPS2 = 0.05
POSITION_SETTLE_JERK_EPSILON_DPS3 = 0.5
POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS = 0.5
MIN_REQUESTED_PATH_SAMPLES_PER_SEGMENT = 5
PATH_STATE_BY_OUTCOME = {"reached": "complete", "stopped": "cancelled", "faulted": "fault", "power_off": "power_off"}


@dataclass(frozen=True, slots=True)
class CoordinatedPathTick:
    """One sampled path tick, ready for runtime setpoint conversion.

    Progress is normalized over planner elapsed time. Segment indices are
    zero-based waypoint spans: an exact interior knot belongs to the following
    span, while the terminal endpoint belongs to the final span.
    """

    path_axes: tuple[int, ...]
    moving_axes: tuple[int, ...]
    references: Mapping[int, MotionReference]
    lead_positions: Mapping[int, float]
    targets: Mapping[int, float]
    duration_seconds: float
    remaining_seconds: float
    finished: bool
    path_id: str
    normalized_progress: float
    segment_index: int
    segment_count: int


def reference_is_settled(reference: MotionReference) -> bool:
    """Return whether a planner reference has reached its stationary endpoint."""

    return (
        reference.trajectory_remaining_seconds <= 1e-9
        and abs(reference.velocity_dps) <= POSITION_SETTLE_VELOCITY_EPSILON_DPS
        and abs(reference.acceleration_dps2) <= POSITION_SETTLE_ACCELERATION_EPSILON_DPS2
        and abs(reference.jerk_dps3) <= POSITION_SETTLE_JERK_EPSILON_DPS3
    )


def stationary_settle_can_be_released(state: AxisPositionState, now: float) -> bool:
    """Check fresh, low-speed feedback before releasing a held endpoint."""

    reference = state.last_reference
    return (
        state.state == "settling"
        and state.reference_coordinate_counts is not None
        and state.stationary_feedback_samples >= POSITION_TRACKING_REQUIRED_SAMPLES
        and state.last_feedback_at > 0.0
        and 0.0 <= now - state.last_feedback_at <= POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS
        and state.tracking_speed_dps is not None
        and abs(state.tracking_speed_dps) <= POSITION_SETTLE_VELOCITY_EPSILON_DPS
        and reference is not None
        and reference_is_settled(reference)
    )


class PositionController:
    """Own one synchronized Pan/Tilt waypoint route and its terminal state.

    Axis objects are supplied by the runtime, so there is one mutable copy of
    each axis state and no second lock. The caller serializes all methods using
    the runtime's existing lock.
    """

    def __init__(self) -> None:
        self._waypoint_planner: PathPlanner | None = None
        self._coordinated_path_axes: tuple[int, ...] | None = None
        self._coordinated_path_moving_axes: tuple[int, ...] | None = None
        self._waypoint_elapsed_seconds = 0.0
        self._waypoint_summary: dict[str, Any] | None = None
        self._waypoint_terminal_state = "complete"
        self._path_id: str | None = None
        self._segment_boundary_times: tuple[float, ...] = ()
        self._path_started_at: float | None = None  # None: the last path already has its end
        self._stop_requested = False
        self._stop_requested_by: str | None = None
        self.path_ends: list[PathEnd] = []  # decided, not yet collected by the runtime

    @property
    def owns_path(self) -> bool:
        return self._coordinated_path_axes is not None

    @property
    def has_planner(self) -> bool:
        return self._waypoint_planner is not None

    def owns_axis(self, node_id: int) -> bool:
        return node_id in (self._coordinated_path_axes or ())

    def _end_path(
        self, axes: Mapping[int, AxisPositionState], outcome: str, reason: str,
        *, now: float, ended_by: str | None = None, error: str | None = None,
    ) -> None:
        """Decide how the running path ended; a path that has its end keeps it."""

        if self._path_started_at is None:
            return
        assert self._path_id is not None and self._coordinated_path_axes is not None
        positions = {node_id: axes[node_id].still_position_deg for node_id in self._coordinated_path_axes}
        self.path_ends.append(PathEnd(
            path_id=self._path_id,
            axes=self._coordinated_path_axes,
            outcome=outcome,
            reason=reason,
            ended_by=ended_by,
            error=error,
            final_encoder_position_deg={node_id: round(at, 6) for node_id, at in positions.items() if at is not None},
            elapsed_seconds=round(max(0.0, now - self._path_started_at), 6),
        ))
        self._path_started_at = None
        self._waypoint_terminal_state = PATH_STATE_BY_OUTCOME[outcome]

    def end_if_faulted(self, axes: Mapping[int, AxisPositionState], *, now: float) -> None:
        """One axis failing by itself ends the path, even while the other axis still moves."""

        for node_id in self._coordinated_path_axes or ():
            if axes[node_id].state == "fault":
                self._end_path(axes, "faulted", "axis_faulted", now=now, error=axes[node_id].write_error)

    def start(
        self,
        axes: Mapping[int, AxisPositionState],
        destinations: Sequence[Mapping[int, float]],
        *,
        update_rate_hz: int,
        requested_duration_seconds: float | None = None,
        now: float,
        start_by: float | None = None,
    ) -> dict[str, Any]:
        """Validate and commit a route from the current settled Pan/Tilt pose."""

        if self.owns_path:
            raise ValueError("a coordinated path already owns both planned-position axes")
        plan = plan_coordinated_waypoints(
            axes,
            destinations,
            update_rate_hz=update_rate_hz,
            requested_duration_seconds=requested_duration_seconds,
            minimum_samples_per_segment=MIN_REQUESTED_PATH_SAMPLES_PER_SEGMENT,
        )
        refuse_expired(start_by)  # planning takes seconds for a long path
        self._commit_plan(axes, plan, kind="coordinated_waypoint_path", now=now)
        summary = dict(plan.summary)
        summary["path_id"] = self._path_id
        return summary

    def _commit_plan(
        self,
        axes: Mapping[int, AxisPositionState],
        plan: CoordinatedPathPlan,
        *,
        kind: str,
        now: float,
    ) -> None:
        """Atomically install a validated plan and initialize both axis states."""

        self._waypoint_planner = plan.planner
        self._waypoint_elapsed_seconds = 0.0
        self._waypoint_summary = dict(plan.summary)
        self._path_id = uuid4().hex
        self._path_started_at = now
        self._stop_requested = False
        segment_durations = getattr(plan.planner, "segment_durations", ())
        boundary_times: list[float] = []
        elapsed = 0.0
        for duration in segment_durations:
            elapsed += duration
            boundary_times.append(elapsed)
        self._segment_boundary_times = tuple(boundary_times)
        self._waypoint_summary["path_id"] = self._path_id
        self._coordinated_path_axes = plan.selected_axes
        self._coordinated_path_moving_axes = plan.moving_axes
        for node_id in plan.selected_axes:
            state = axes[node_id]
            assert state.limits is not None
            planned_profile = {
                "duration_seconds": plan.planner.duration_seconds,
                "planned_peak_velocity_dps": plan.planner.planned_peaks[node_id][0],
                "planned_peak_acceleration_dps2": plan.planner.planned_peaks[node_id][1],
                "planned_peak_jerk_dps3": plan.planner.planned_peaks[node_id][2],
                "velocity_cap_reached": (
                    plan.planner.planned_peaks[node_id][0]
                    >= 0.9 * state.limits.max_velocity_dps
                ),
                "kind": kind,
            }
            state.begin_coordinated_path(
                path_id=self._path_id,
                target_deg=plan.targets[node_id],
                moving=node_id in plan.moving_axes,
                planned_profile=planned_profile,
                first_sample=plan.initial_samples[node_id],
                duration_seconds=plan.planner.duration_seconds,
            )

    def retarget_latest_pose(
        self,
        axes: Mapping[int, AxisPositionState],
        destination: Mapping[int, float],
        *,
        now: float,
        requested_by: str | None,
        start_by: float | None = None,
    ) -> dict[str, Any]:
        """Replace the active coupled path from its current kinematic state."""

        if self._coordinated_path_axes is None or self._waypoint_planner is None:
            return {
                "status": "blocked",
                "reason": "latest-wins requires a running coordinated path",
            }
        return self.replace_active_path(
            axes, [destination], requested_duration_seconds=None, now=now, requested_by=requested_by, start_by=start_by
        )

    def replace_active_path(
        self,
        axes: Mapping[int, AxisPositionState],
        destinations: Sequence[Mapping[int, float]],
        *,
        requested_duration_seconds: float | None,
        now: float,
        requested_by: str | None,
        start_by: float | None = None,
    ) -> dict[str, Any]:
        """Apply the existing latest-wins policy to one active static target."""

        plan = plan_latest_wins_retarget(
            axes,
            self._coordinated_path_axes or (),
            self._waypoint_planner,
            self._waypoint_elapsed_seconds,
            destinations,
            requested_duration_seconds=requested_duration_seconds,
        )
        refuse_expired(start_by)
        self._end_path(axes, "stopped", "superseded_by_new_path", now=now, ended_by=requested_by)
        self._commit_plan(axes, plan, kind="coordinated_latest_wins_retarget", now=now)
        summary = dict(plan.summary)
        summary["path_id"] = self._path_id
        return {"status": "accepted", "path": summary}

    def request_stop_if_coordinated(
        self,
        node_id: int,
        axes: Mapping[int, AxisPositionState],
        *,
        now: float,
        requested_by: str | None,
    ) -> tuple[int, ...] | None:
        """Invalidate and smoothly stop both axes if this node belongs to a path."""

        path_axes = self._coordinated_path_axes
        if path_axes is None or node_id not in path_axes:
            return None
        moving_axes = self._coordinated_path_moving_axes or ()
        correction_restarted_after_cancel = any(
            axes[path_axis].state == "moving" for path_axis in path_axes
        )
        if self._stop_requested and not correction_restarted_after_cancel:
            return path_axes
        for path_axis in path_axes:
            state = axes[path_axis]
            if state.state in {"moving", "stopping"}:
                state.invalidate_command()
                if state.limits is None:
                    state.fail(
                        "coordinated path stop has no configured axis limits",
                        invalidate_generation=False,
                    )
                    continue
                if self._waypoint_planner is not None and path_axis in moving_axes:
                    reference = state.last_reference
                    if reference is None:
                        state.fail(
                            "coordinated path stop has no current path reference",
                            invalidate_generation=False,
                        )
                        continue
                    initial_state = (
                        reference.position_deg,
                        reference.velocity_dps,
                        reference.acceleration_dps2,
                        reference.jerk_dps3,
                    )
                elif state.planner is not None:
                    initial_state = (
                        state.planner.position_deg,
                        state.planner.velocity_dps,
                        state.planner.acceleration_dps2,
                        state.planner.jerk_dps3,
                    )
                else:
                    state.fail(
                        "coordinated path stop cannot reconstruct the current reference",
                        invalidate_generation=False,
                    )
                    continue
                state.start_stop_planner(initial_state=initial_state, now=now)
            elif state.state == "fault":
                state.invalidate_command()
            else:
                position = (
                    state.last_reference.position_deg
                    if state.last_reference is not None
                    else state.target_deg or 0.0
                )
                state.invalidate_coordinated_cancel(position)
        self._waypoint_planner = None
        self._waypoint_elapsed_seconds = 0.0
        self._stop_requested = True
        self._stop_requested_by = requested_by
        self.end_if_faulted(axes, now=now)
        return path_axes

    def advance(
        self,
        dt_seconds: float,
        axes: Mapping[int, AxisPositionState],
        *,
        lead_seconds: float = 0.0,
    ) -> CoordinatedPathTick | None:
        """Advance the active shared curve and update each moving axis reference.

        ``lead_positions`` samples the same curve ``lead_seconds`` ahead (held
        at the endpoint) for feedforward F5 targets; it does not advance time.
        """

        planner = self._waypoint_planner
        if planner is None:
            return None
        if self._path_id is None:
            raise RuntimeError("active coordinated path is missing its identity")
        self._waypoint_elapsed_seconds = min(
            planner.duration_seconds,
            self._waypoint_elapsed_seconds + dt_seconds,
        )
        samples = planner.sample(self._waypoint_elapsed_seconds)
        lead_samples = (
            samples
            if lead_seconds <= 0.0
            else planner.sample(
                min(planner.duration_seconds, self._waypoint_elapsed_seconds + lead_seconds)
            )
        )
        remaining = max(0.0, planner.duration_seconds - self._waypoint_elapsed_seconds)
        normalized_progress = min(
            1.0,
            max(0.0, self._waypoint_elapsed_seconds / planner.duration_seconds),
        )
        segment_count = max(1, len(self._segment_boundary_times))
        segment_index = min(
            segment_count - 1,
            bisect_right(self._segment_boundary_times, self._waypoint_elapsed_seconds),
        )
        references: dict[int, MotionReference] = {}
        targets = dict(planner.points[-1])
        for node_id in self._coordinated_path_moving_axes or ():
            state = axes[node_id]
            values = samples[node_id]
            reference = MotionReference(
                position_deg=values[0],
                velocity_dps=values[1],
                acceleration_dps2=values[2],
                jerk_dps3=values[3],
                active_mode=MotionMode.ANGLE,
                target=targets[node_id],
                intent_sequence=state.intent_sequence,
                intent_age_seconds=0.0,
                stale_transition=False,
                trajectory_duration_seconds=planner.duration_seconds,
                trajectory_remaining_seconds=remaining,
            )
            state.accept_path_reference(reference)
            references[node_id] = reference
        for node_id in self._coordinated_path_axes or ():
            values = samples[node_id]
            if node_id not in references:
                state = axes[node_id]
                references[node_id] = MotionReference(
                    position_deg=values[0],
                    velocity_dps=values[1],
                    acceleration_dps2=values[2],
                    jerk_dps3=values[3],
                    active_mode=MotionMode.ANGLE,
                    target=targets[node_id],
                    intent_sequence=state.intent_sequence,
                    intent_age_seconds=0.0,
                    stale_transition=False,
                    trajectory_duration_seconds=planner.duration_seconds,
                    trajectory_remaining_seconds=remaining,
                )
        return CoordinatedPathTick(
            path_axes=self._coordinated_path_axes or (),
            moving_axes=self._coordinated_path_moving_axes or (),
            references=references,
            lead_positions={
                node_id: lead_samples[node_id][0] for node_id in references
            },
            targets=targets,
            duration_seconds=planner.duration_seconds,
            remaining_seconds=remaining,
            finished=remaining <= 1e-9,
            path_id=self._path_id,
            normalized_progress=normalized_progress,
            segment_index=segment_index,
            segment_count=segment_count,
        )

    def finish_tick(
        self,
        tick: CoordinatedPathTick,
        axes: Mapping[int, AxisPositionState],
        *,
        setpoint_axes: set[int],
    ) -> None:
        """Commit endpoint state after the runtime validates and builds setpoints."""

        if not tick.finished:
            return
        for node_id in tick.moving_axes:
            if node_id not in setpoint_axes:
                continue
            reference = tick.references[node_id]
            axes[node_id].finish_coordinated_path(
                reference=reference,
                target_deg=reference.position_deg,
            )
        moving_axes = set(tick.moving_axes)
        for node_id in tick.path_axes:
            if node_id in moving_axes:
                continue
            state = axes[node_id]
            reference = tick.references[node_id]
            state.accept_path_reference(reference)
            state.finish_coordinated_path(
                reference=reference,
                target_deg=tick.targets[node_id],
            )
        self._waypoint_planner = None

    def release_barrier_satisfied(
        self,
        axes: Mapping[int, AxisPositionState],
        *,
        now: float,
    ) -> bool:
        """Require every path axis to have fresh settled feedback before release."""

        return all(
            axes[path_axis].state in {"ready", "settled"}
            or stationary_settle_can_be_released(axes[path_axis], now)
            for path_axis in (self._coordinated_path_axes or ())
        )

    def advance_feedback_settle_barrier(
        self,
        axes: Mapping[int, AxisPositionState],
        *,
        now: float,
    ) -> None:
        """Complete shared path ownership after every axis has stable feedback."""

        path_axes = self._coordinated_path_axes
        if path_axes is None or not all(
            axes[path_axis].tracking_samples >= POSITION_TRACKING_REQUIRED_SAMPLES
            and axes[path_axis].stationary_feedback_samples
            >= POSITION_TRACKING_REQUIRED_SAMPLES
            for path_axis in path_axes
        ):
            return
        for path_axis in path_axes:
            axes[path_axis].mark_coordinated_settled()
        if self._stop_requested:
            self._end_path(axes, "stopped", "stop_requested", now=now, ended_by=self._stop_requested_by)
        else:
            self._end_path(axes, "reached", "endpoint_confirmed_by_encoder", now=now)
        self._coordinated_path_axes = None
        self._coordinated_path_moving_axes = None

    def on_axis_released(
        self,
        node_id: int,
        axes: Mapping[int, AxisPositionState],
        *,
        now: float,
        requested_by: str | None,
    ) -> None:
        """Drop a released axis from path ownership after the shared settle barrier."""

        path_axes = self._coordinated_path_axes
        if path_axes is None or node_id not in path_axes:
            return
        # At rest, but the endpoint was never confirmed: that is a stop, not an arrival.
        self._end_path(axes, "stopped", "released_before_endpoint_was_confirmed", now=now, ended_by=requested_by)
        remaining = tuple(axis for axis in path_axes if axis != node_id)
        self._coordinated_path_axes = remaining or None
        if not remaining:
            self._coordinated_path_moving_axes = None
            self._waypoint_planner = None
            self._waypoint_elapsed_seconds = 0.0

    def fail(
        self,
        node_id: int,
        axes: Mapping[int, AxisPositionState],
        error: str,
        *,
        outcome: str,
        reason: str,
        now: float,
    ) -> str | None:
        """Clear path generation and fault its owned axes as one operation; returns the path this belongs to."""

        path_id = self._path_id if self.owns_axis(node_id) else None
        if path_id is not None:
            self._end_path(axes, outcome, reason, now=now, error=error)
        affected = (
            self._coordinated_path_axes
            if self._coordinated_path_axes is not None
            and node_id in self._coordinated_path_axes
            else (node_id,)
        )
        self._waypoint_planner = None
        self._waypoint_elapsed_seconds = 0.0
        for affected_axis in affected:
            axes[affected_axis].fail(error)
        return path_id

    def deactivate(self, axes: Mapping[int, AxisPositionState], *, now: float, ended_by: str | None) -> None:
        """Drop the route because the motor power goes off; the summary keeps how the path ended."""

        self._end_path(axes, "power_off", "motor_power_off", now=now, ended_by=ended_by)
        self._waypoint_planner = None
        self._coordinated_path_axes = None
        self._coordinated_path_moving_axes = None
        self._path_id = None
        self._segment_boundary_times = ()

    def forget_ended_path(self) -> None:
        """Stop reporting the last path: a new reference starts a new coordinate frame."""
        self._waypoint_summary = None

    def snapshot(self, axis_snapshots: Mapping[str, Mapping[str, Any]]) -> dict[str, Any] | None:
        """Build the path-status portion of the runtime's existing snapshot."""

        summary = None if self._waypoint_summary is None else dict(self._waypoint_summary)
        if summary is None:
            return None
        path_axes = self._coordinated_path_axes or ()
        path_stopping = any(
            axis_snapshots[str(axis)]["state"] == "stopping"
            for axis in path_axes
        )
        path_faulted = any(
            axis_snapshots[str(axis)]["state"] == "fault"
            for axis in path_axes
        )
        path_state = (
            self._waypoint_terminal_state
            if path_faulted or not path_axes
            else "running"
            if self._waypoint_planner is not None
            else "stopping"
            if path_stopping
            else "awaiting_encoder_settle"
        )
        summary.update(
            {
                "state": path_state,
                "elapsed_seconds": round(self._waypoint_elapsed_seconds, 6),
            }
        )
        return summary
