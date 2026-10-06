"""Operator-specific scaling from settled captured-reference poses to T_ref."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any, Literal, Protocol

from .coordinated_planner import CoordinatedWaypointPlanner
from .motion_types import AxisLimits
from .motion_runtime import (
    POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS,
    SUPPORTED_POSITION_UPDATE_RATES_HZ,
)
from .pointing_geometry import (
    normalized_pan_tilt_curve_length_radians,
    path_duration_from_reference,
)


@dataclass(frozen=True, slots=True)
class OperatorTRefPathScale:
    """Pure result used by the API adapter before it acquires motion ownership."""

    status: Literal["ready", "already_at_target", "blocked"]
    path_length_radians: float | None
    t_ref_seconds: float
    requested_duration_seconds: float | None
    reason: str | None = None

    def diagnostics(
        self,
        *,
        update_rate_hz: int,
        planner_minimum_duration_seconds: float | None = None,
    ) -> dict[str, Any]:
        if self.status == "already_at_target":
            planner_minimum = 0.0
            below_minimum: bool | None = False
        elif (
            self.status != "ready"
            or planner_minimum_duration_seconds is None
        ):
            planner_minimum = None
            below_minimum = None
        else:
            planner_minimum = planner_minimum_duration_seconds
            below_minimum = self.requested_duration_seconds < planner_minimum
        return {
            "metric": "normalized_coordinated_planner_curve_length_radians",
            "coordinate_model": "coordinated_waypoint_planner_seventh_order_unwrapped_pan_tilt",
            "path_length_radians": self.path_length_radians,
            "t_ref_seconds": self.t_ref_seconds,
            "requested_duration_seconds": self.requested_duration_seconds,
            "planner_minimum_duration_seconds_from_configured_limits": planner_minimum,
            "requested_duration_below_planner_minimum": below_minimum,
            "update_rate_hz": update_rate_hz,
            "duration_is_requested_scale_not_an_achieved_or_safe_time": True,
        }


@dataclass(frozen=True, slots=True)
class PlannerPathMetrics:
    minimum_duration_seconds: float
    curve_length_radians: float
    segment_duration_fractions: tuple[float, ...]


class CoordinatedMotionRuntimePort(Protocol):
    """Small runtime surface owned by the existing motion controller."""

    def snapshot(self) -> dict[str, Any]: ...

    def set_update_rate(self, update_rate_hz: int) -> dict[str, Any]: ...

    def set_waypoints(
        self,
        destinations: Sequence[Mapping[int, float]],
        *,
        requested_duration_seconds: float | None = None,
    ) -> dict[str, Any]: ...


def _captured_start_and_limits(
    motion_snapshot: Mapping[str, Any],
    t_ref: float,
    *,
    require_fresh_feedback: bool = True,
) -> tuple[dict[int, float], dict[int, AxisLimits]] | OperatorTRefPathScale:
    """Start coordinates and limits of both settled referenced axes, or the blocking reason.

    A read-only preview passes ``require_fresh_feedback=False``: it only draws the plan from the
    held pose, so an old encoder read must not hide it.
    """

    axes = motion_snapshot.get("axes")
    if not isinstance(axes, Mapping):
        return _blocked_scale(t_ref, "position-control axis state is unavailable")

    start_coordinates: dict[int, float] = {}
    limits_by_axis: dict[int, AxisLimits] = {}
    for node_id in (1, 2):
        axis_state = axes.get(str(node_id))
        if not isinstance(axis_state, Mapping):
            return _blocked_scale(t_ref, f"position reference for axis {node_id} is unavailable")
        if axis_state.get("reference_captured") is not True:
            return _blocked_scale(t_ref, f"capture a position reference for axis {node_id} first")
        state = axis_state.get("state")
        if state not in {"ready", "settled"}:
            return _blocked_scale(
                t_ref,
                "T_ref scaling requires both axes idle and settled; "
                "active targets cannot be retimed through this adapter",
            )

        if state == "ready":
            # Capturing 0x31 defines the software coordinate origin and is a
            # synchronous fresh encoder read.
            start_coordinates[node_id] = 0.0
        else:
            feedback_age = _finite_snapshot_number(axis_state.get("feedback_age_seconds"))
            if require_fresh_feedback and (
                feedback_age is None
                or feedback_age > POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS
            ):
                return _blocked_scale(
                    t_ref,
                    f"axis {node_id} settled encoder feedback is stale or unavailable",
                )
            position = _finite_snapshot_number(axis_state.get("planned_position_degrees"))
            if position is None:
                return _blocked_scale(
                    t_ref,
                    f"axis {node_id} settled software reference pose is unavailable",
                )
            start_coordinates[node_id] = position

        axis_limits = _snapshot_axis_limits(axis_state)
        if axis_limits is None:
            return _blocked_scale(
                t_ref,
                f"configured planner limits for axis {node_id} are unavailable",
            )
        limits_by_axis[node_id] = axis_limits

    return start_coordinates, limits_by_axis


def plan_operator_t_ref_path(
    motion_snapshot: Mapping[str, Any],
    waypoints: Sequence[Mapping[int, float]],
    *,
    t_ref_seconds: float,
    require_fresh_feedback: bool = True,
) -> OperatorTRefPathScale:
    """Derive a requested path duration from settled software coordinates.

    This function does not change runtime or hardware state. Hardware safety,
    control ownership, and update-rate selection stay in the API/control
    adapter; the coordinated motion runtime remains responsible for validating
    ranges and constructing the actual profile.
    """

    if (
        isinstance(t_ref_seconds, bool)
        or not isinstance(t_ref_seconds, (int, float))
    ):
        raise ValueError("t_ref_seconds must be a finite positive number")
    try:
        t_ref = float(t_ref_seconds)
    except OverflowError as exc:
        raise ValueError("t_ref_seconds must be a finite positive number") from exc
    if not math.isfinite(t_ref) or t_ref <= 0.0:
        raise ValueError("t_ref_seconds must be a finite positive number")

    captured = _captured_start_and_limits(
        motion_snapshot, t_ref, require_fresh_feedback=require_fresh_feedback
    )
    if isinstance(captured, OperatorTRefPathScale):
        return captured
    start_coordinates, limits_by_axis = captured

    motor_coordinates_change = any(
        waypoint[node_id] != start_coordinates[node_id]
        for waypoint in waypoints
        for node_id in (1, 2)
    )
    if not motor_coordinates_change:
        return OperatorTRefPathScale(
            status="already_at_target",
            path_length_radians=0.0,
            t_ref_seconds=t_ref,
            requested_duration_seconds=0.0,
        )

    try:
        planner = CoordinatedWaypointPlanner(
            limits_by_axis,
            start_coordinates,
            waypoints,
        )
        path_length = normalized_pan_tilt_curve_length_radians(
            planner,
            pan_axis=1,
            tilt_axis=2,
        )
    except (KeyError, TypeError) as exc:
        raise ValueError("waypoints must contain Pan and Tilt coordinates") from exc

    if path_length == 0.0:
        return _blocked_scale(
            t_ref,
            "unit_sphere_metric_cannot_parameterize_zero_length_planner_curve",
            path_length_radians=path_length,
        )

    duration = path_duration_from_reference(path_length, reference_time_seconds=t_ref)
    return OperatorTRefPathScale(
        status="ready",
        path_length_radians=path_length,
        t_ref_seconds=t_ref,
        requested_duration_seconds=duration,
    )


def minimum_planner_duration_seconds(
    motion_snapshot: Mapping[str, Any],
    waypoints: Sequence[Mapping[int, float]],
) -> float:
    """Return the configured-limit minimum for a captured-origin route.

    This is a pure read of the current planner configuration. It constructs
    the same coordinated polynomial planner used for motion, but does not
    acquire motion ownership or send commands.
    """

    axes = motion_snapshot.get("axes")
    if not isinstance(axes, Mapping):
        raise ValueError("position-control axis configuration is unavailable")
    limits_by_axis: dict[int, AxisLimits] = {}
    for node_id in (1, 2):
        axis_state = axes.get(str(node_id))
        if not isinstance(axis_state, Mapping):
            raise ValueError(f"configured limits for axis {node_id} are unavailable")
        limits = _snapshot_axis_limits(axis_state)
        if limits is None:
            raise ValueError(f"configured limits for axis {node_id} are invalid")
        limits_by_axis[node_id] = limits
    planner = CoordinatedWaypointPlanner(
        limits_by_axis,
        {1: 0.0, 2: 0.0},
        waypoints,
    )
    return planner.minimum_duration_seconds


def planner_segment_duration_fractions(
    motion_snapshot: Mapping[str, Any],
    waypoints: Sequence[Mapping[int, float]],
) -> tuple[float, ...]:
    """Return time fractions from the exact configured coordinated planner."""
    axes = motion_snapshot.get("axes")
    if not isinstance(axes, Mapping):
        raise ValueError("position-control axis configuration is unavailable")
    limits_by_axis: dict[int, AxisLimits] = {}
    for node_id in (1, 2):
        axis_state = axes.get(str(node_id))
        if not isinstance(axis_state, Mapping):
            raise ValueError(f"configured limits for axis {node_id} are unavailable")
        limits = _snapshot_axis_limits(axis_state)
        if limits is None:
            raise ValueError(f"configured limits for axis {node_id} are invalid")
        limits_by_axis[node_id] = limits
    planner = CoordinatedWaypointPlanner(limits_by_axis, {1: 0.0, 2: 0.0}, waypoints)
    total = planner.duration_seconds
    return tuple(duration / total for duration in planner.segment_durations)


def planner_path_metrics(
    motion_snapshot: Mapping[str, Any],
    waypoints: Sequence[Mapping[int, float]],
) -> PlannerPathMetrics:
    """Calculate duration, curve scale, and segment timing from one planner."""
    axes = motion_snapshot.get("axes")
    if not isinstance(axes, Mapping):
        raise ValueError("position-control axis configuration is unavailable")
    limits_by_axis: dict[int, AxisLimits] = {}
    for node_id in (1, 2):
        axis_state = axes.get(str(node_id))
        if not isinstance(axis_state, Mapping):
            raise ValueError(f"configured limits for axis {node_id} are unavailable")
        limits = _snapshot_axis_limits(axis_state)
        if limits is None:
            raise ValueError(f"configured limits for axis {node_id} are invalid")
        limits_by_axis[node_id] = limits
    planner = CoordinatedWaypointPlanner(limits_by_axis, {1: 0.0, 2: 0.0}, waypoints)
    total_duration = planner.duration_seconds
    return PlannerPathMetrics(
        planner.minimum_duration_seconds,
        normalized_pan_tilt_curve_length_radians(planner, pan_axis=1, tilt_axis=2),
        tuple(duration / total_duration for duration in planner.segment_durations),
    )


def start_operator_t_ref_path(
    runtime: CoordinatedMotionRuntimePort,
    waypoints: Sequence[Mapping[int, float]],
    *,
    t_ref_seconds: float,
    update_rate_hz: int,
) -> dict[str, Any]:
    """Apply a T_ref scale through the narrow coordinated-motion runtime port."""

    if (
        isinstance(update_rate_hz, bool)
        or not isinstance(update_rate_hz, int)
        or update_rate_hz not in SUPPORTED_POSITION_UPDATE_RATES_HZ
    ):
        raise ValueError("update_rate_hz is not supported by the position runtime")

    motion = runtime.snapshot()
    scale = plan_operator_t_ref_path(
        motion,
        waypoints,
        t_ref_seconds=t_ref_seconds,
    )
    if scale.status == "blocked":
        result: dict[str, Any] = {"status": "blocked", "reason": scale.reason}
        if scale.path_length_radians is not None:
            result["time_scaling"] = scale.diagnostics(update_rate_hz=update_rate_hz)
        return result

    if scale.status == "already_at_target":
        try:
            update_result = runtime.set_update_rate(update_rate_hz)
        except ValueError as exc:
            return {"status": "blocked", "reason": str(exc)}
        path = {
            "state": "already_at_target",
            "duration_seconds": 0.0,
            "waypoint_count": len(waypoints),
            "time_scaling": scale.diagnostics(update_rate_hz=update_rate_hz),
        }
        return {
            "status": "already_at_target",
            "path": path,
            "requested_update_rate_hz": update_result["requested_update_rate_hz"],
        }

    requested_duration = scale.requested_duration_seconds
    if requested_duration is None:
        raise RuntimeError("T_ref path scale omitted its requested duration")
    previous_update_rate_hz = motion.get("requested_update_rate_hz")
    try:
        update_result = runtime.set_update_rate(update_rate_hz)
    except ValueError as exc:
        return {"status": "blocked", "reason": str(exc)}
    try:
        result = runtime.set_waypoints(
            waypoints,
            requested_duration_seconds=requested_duration,
        )
    except ValueError as exc:
        if (
            isinstance(previous_update_rate_hz, int)
            and not isinstance(previous_update_rate_hz, bool)
            and previous_update_rate_hz != update_rate_hz
        ):
            runtime.set_update_rate(previous_update_rate_hz)
        if "fewer than 5 position updates per segment" in str(exc):
            diagnostics = scale.diagnostics(update_rate_hz=update_rate_hz)
            diagnostics["minimum_duration_for_five_position_updates_seconds"] = (
                5.0 / update_rate_hz
            )
            return {
                "status": "blocked",
                "reason": str(exc),
                "time_scaling": diagnostics,
            }
        raise

    path = result.get("path")
    if not isinstance(path, dict):
        raise RuntimeError("coordinated planner did not return path diagnostics")
    # The planner snapshot is a static plan summary. Mark the accepted API
    # response as active so operator clients can immediately lock controls,
    # before their next status poll observes the runtime state.
    path["state"] = "running"
    planner_minimum = path.get("minimum_duration_seconds_from_configured_limits")
    if (
        isinstance(planner_minimum, bool)
        or not isinstance(planner_minimum, (int, float))
        or not math.isfinite(float(planner_minimum))
    ):
        raise RuntimeError("coordinated planner omitted its configured-limit minimum")
    path["time_scaling"] = scale.diagnostics(
        update_rate_hz=update_rate_hz,
        planner_minimum_duration_seconds=float(planner_minimum),
    )
    result["requested_update_rate_hz"] = update_result["requested_update_rate_hz"]
    return result


def _blocked_scale(
    t_ref_seconds: float,
    reason: str,
    *,
    path_length_radians: float | None = None,
) -> OperatorTRefPathScale:
    return OperatorTRefPathScale(
        status="blocked",
        path_length_radians=path_length_radians,
        t_ref_seconds=t_ref_seconds,
        requested_duration_seconds=None,
        reason=reason,
    )


def _finite_snapshot_number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError:
        return None
    return number if math.isfinite(number) else None


def _snapshot_axis_limits(axis_state: Mapping[str, Any]) -> AxisLimits | None:
    velocity = _finite_snapshot_number(axis_state.get("max_velocity_degrees_per_second"))
    acceleration = _finite_snapshot_number(
        axis_state.get("max_acceleration_degrees_per_second_squared")
    )
    jerk = _finite_snapshot_number(axis_state.get("max_jerk_degrees_per_second_cubed"))
    angle_range = axis_state.get("position_range_degrees")
    if (
        velocity is None
        or acceleration is None
        or jerk is None
        or not isinstance(angle_range, Mapping)
    ):
        return None
    raw_minimum, raw_maximum = angle_range.get("minimum"), angle_range.get("maximum")
    minimum = _finite_snapshot_number(raw_minimum)
    maximum = _finite_snapshot_number(raw_maximum)
    # An axis whose reference is not yet captured (Tilt) has no software range;
    # duration planning only needs its velocity/acceleration/jerk envelope.
    if (raw_minimum is None) != (raw_maximum is None) or (
        raw_minimum is not None and (minimum is None or maximum is None)
    ):
        return None
    try:
        return AxisLimits(
            max_velocity_dps=velocity,
            max_acceleration_dps2=acceleration,
            max_jerk_dps3=jerk,
            minimum_angle_deg=minimum,
            maximum_angle_deg=maximum,
        )
    except ValueError:
        return None


PREVIEW_MAX_POINTS = 1000


def _rounded(values: Sequence[float]) -> list[float]:
    return [round(value, 6) for value in values]


def preview_operator_t_ref_path(
    motion_snapshot: Mapping[str, Any],
    waypoints: Sequence[Mapping[int, float]],
    *,
    t_ref_seconds: float,
    update_rate_hz: int,
    points: int = 400,
) -> dict[str, Any]:
    """Plan the T_ref path exactly as it would run, without changing any state.

    The result is the planner's own position, velocity, acceleration and jerk for both axes on a
    uniform time grid, plus the limits and F5 granularity the drive will actually apply.
    """

    if isinstance(update_rate_hz, bool) or not isinstance(update_rate_hz, int) or update_rate_hz not in SUPPORTED_POSITION_UPDATE_RATES_HZ:
        raise ValueError("update_rate_hz is not supported by the position runtime")
    if isinstance(points, bool) or not isinstance(points, int) or not 2 <= points <= PREVIEW_MAX_POINTS:
        raise ValueError(f"points must be an integer from 2 to {PREVIEW_MAX_POINTS}")
    scale = plan_operator_t_ref_path(
        motion_snapshot, waypoints, t_ref_seconds=t_ref_seconds, require_fresh_feedback=False
    )
    if scale.status == "blocked":
        return {"status": "blocked", "reason": scale.reason}
    if scale.status == "already_at_target":
        return {"status": "already_at_target", "reason": "the target equals the current pose"}
    captured = _captured_start_and_limits(motion_snapshot, scale.t_ref_seconds, require_fresh_feedback=False)
    assert not isinstance(captured, OperatorTRefPathScale)
    start, limits = captured
    planner = CoordinatedWaypointPlanner(
        limits, start, waypoints, requested_duration_seconds=scale.requested_duration_seconds
    )
    duration = planner.duration_seconds
    times = [duration * index / (points - 1) for index in range(points)]
    samples = [planner.sample(moment) for moment in times]
    snapshot = planner.snapshot()
    axes: dict[str, Any] = {}
    for node_id in planner.axes:
        state = motion_snapshot["axes"][str(node_id)]
        axes[str(node_id)] = {
            "start": start[node_id],
            "target": planner.points[-1][node_id],
            "position": _rounded([row[node_id][0] for row in samples]),
            "velocity": _rounded([row[node_id][1] for row in samples]),
            "acceleration": _rounded([row[node_id][2] for row in samples]),
            "jerk": _rounded([row[node_id][3] for row in samples]),
            "limits": {
                "max_velocity_dps": limits[node_id].max_velocity_dps,
                "max_acceleration_dps2": limits[node_id].max_acceleration_dps2,
                "max_jerk_dps3": limits[node_id].max_jerk_dps3,
            },
            "f5_effective_velocity_dps": state.get("f5_effective_speed_limit_degrees_per_second"),
            "f5_speed_limit_rpm": state.get("f5_speed_limit_rpm"),
            "peaks": snapshot["planned_peaks_by_axis"][str(node_id)],
        }
    return {
        "status": "ok",
        "update_rate_hz": update_rate_hz,
        "duration_seconds": duration,
        "requested_duration_seconds": scale.requested_duration_seconds,
        "minimum_duration_seconds": planner.minimum_duration_seconds,
        "below_minimum": scale.requested_duration_seconds < planner.minimum_duration_seconds,
        "time_scaling": scale.diagnostics(
            update_rate_hz=update_rate_hz,
            planner_minimum_duration_seconds=planner.minimum_duration_seconds,
        ),
        "time": _rounded(times),
        "axes": axes,
    }
