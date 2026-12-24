"""Admission and orchestration for operator position-control requests.

The API remains the composition root and owns the control locks, power state,
CAN-enabled cache, leases, and event journal. This service coordinates those
narrow ports into position requests; trajectory math and F5 transmission stay
in their existing owners.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any, Protocol

from gimbalctl.motion.operator_path import preview_operator_t_ref_path, start_operator_t_ref_path
from control_runtime.encoder_poll_grid import poll_every_slots
from control_runtime.speed_lease_registry import SpeedLeaseRegistry


class MotionRuntimePort(Protocol):
    def set_target(self, node_id: int, target_degrees: float, *, start_by: float | None = None) -> dict[str, Any]: ...

    def set_waypoints(
        self,
        waypoints: list[dict[int, float]],
        *,
        requested_duration_seconds: float | None = None,
        allow_retarget: bool = True,
        requested_by: str | None = None,
        start_by: float | None = None,
    ) -> dict[str, Any]: ...

    def retarget_latest_pose(
        self, pose: Mapping[int, float], *, requested_by: str | None = None, start_by: float | None = None
    ) -> dict[str, Any]: ...

    def snapshot(self) -> dict[str, Any]: ...

    def set_update_rate(self, update_rate_hz: int) -> dict[str, Any]: ...

    def request_stop(self, node_id: int, *, requested_by: str | None = None) -> dict[str, Any]: ...

    def release_reference(self, node_id: int, *, requested_by: str | None = None) -> dict[str, Any]: ...

    def set_axis_limits(self, node_id: int, **limits: float) -> dict[str, Any]: ...

    def limits_overview(self) -> dict[str, Any]: ...


class LockPort(Protocol):
    def __enter__(self) -> LockPort: ...

    def __exit__(self, exc_type: Any, exc_value: Any, traceback: Any) -> None: ...


@dataclass(frozen=True)
class PositionControlServicePorts:
    """Explicit ports for position admission; no ApiState object is passed."""

    motion_runtime: MotionRuntimePort
    motor_command_gate: LockPort
    position_setpoint_gate: LockPort
    experiment_gate: LockPort
    power_is_on: Callable[[], bool]
    power_off_in_progress: Callable[[], bool]
    can_enabled_snapshot: Callable[[], Mapping[int, bool | None]]
    experiment_owner: Callable[[], tuple[str | None, str | None]]
    speed_lease_registry: SpeedLeaseRegistry
    record_event: Callable[..., Any]
    record_path_ends: Callable[[], None]
    request_status_refresh: Callable[[], None]
    get_t_ref_diagnostics: Callable[[], dict[str, Any] | None]
    set_t_ref_diagnostics: Callable[[dict[str, Any] | None], None]
    refresh_settled_feedback: Callable[[], None]
    axes: tuple[int, ...]
    # Poll the encoders on every n-th F5 slot of the path just accepted (None: from the 20 ms timer); runs under the setpoint gate.
    set_slot_polling: Callable[[int | None], None]


class PositionControlService:
    """Own operator-facing position request admission and orchestration."""

    def __init__(self, ports: PositionControlServicePorts) -> None:
        self._ports = ports

    def set_planned_position_target(
        self, node_id: int, target_degrees: float, *, start_by: float | None = None
    ) -> dict[str, Any]:
        ports = self._ports
        _validate_axis(node_id, ports.axes)
        with ports.motor_command_gate:
            if ports.power_off_in_progress():
                return {
                    "status": "blocked",
                    "node_id": node_id,
                    "reason": "motor_power_off_transition_in_progress",
                }
            if not ports.power_is_on():
                return {"status": "blocked", "node_id": node_id, "reason": "motor_power_gpio17_is_off"}
            if ports.can_enabled_snapshot().get(node_id) is not True:
                return {
                    "status": "blocked",
                    "node_id": node_id,
                    "reason": "CAN enable is not confirmed",
                }
            with ports.position_setpoint_gate:
                result = ports.motion_runtime.set_target(node_id, target_degrees, start_by=start_by)
            ports.record_event(
                "planned_position_target_accepted",
                source="operator_panel",
                reason="jerk_limited_absolute_target_accepted",
                details={"node_id": node_id, **result},
            )
            return {"status": "accepted", "motion": result}

    def set_planned_waypoints(
        self,
        waypoints: list[dict[int, float]],
        *,
        require_active_retarget: bool = False,
        start_by: float | None = None,
    ) -> dict[str, Any]:
        """Start a synchronized, endpoint-stopped path through Pan/Tilt targets."""

        ports = self._ports
        with ports.motor_command_gate:
            if ports.power_off_in_progress():
                return {"status": "blocked", "reason": "motor_power_off_transition_in_progress"}
            with ports.experiment_gate:
                owner_id, _owner_mode = ports.experiment_owner()
                if owner_id is not None:
                    return {"status": "blocked", "reason": "a CAN experiment owns the control channel"}
            if not ports.power_is_on():
                return {"status": "blocked", "reason": "motor_power_gpio17_is_off"}
            enabled = ports.can_enabled_snapshot()
            if any(enabled.get(axis) is not True for axis in ports.axes):
                return {"status": "blocked", "reason": "CAN enable must be confirmed for both axes"}
            with ports.position_setpoint_gate:
                if require_active_retarget:
                    if len(waypoints) != 1:
                        raise ValueError(
                            "latest-wins requires one static Pan/Tilt target and no absolute duration"
                        )
                    result = ports.motion_runtime.retarget_latest_pose(
                        waypoints[0], requested_by="operator_panel", start_by=start_by
                    )
                else:
                    result = ports.motion_runtime.set_waypoints(
                        waypoints, allow_retarget=True, requested_by="operator_panel", start_by=start_by
                    )
                if result.get("status") == "accepted":
                    ports.set_t_ref_diagnostics(None)
                if result.get("status") == "blocked":
                    return result
            ports.speed_lease_registry.supersede_many_with_zero(ports.axes)
            self._record_path_start(
                "coordinated_latest_wins_pose_retarget_accepted"
                if require_active_retarget
                else "coordinated_jerk_limited_path_accepted",
                result,
            )
        ports.request_status_refresh()
        return result

    def _record_path_start(self, reason: str, result: Mapping[str, Any]) -> None:
        """Write the start row under the motor gate: every end row is written under it too, so none comes first."""

        self._ports.record_path_ends()  # the path this one replaced, before the loop has to write it in mid-motion
        self._ports.record_event(
            "planned_waypoint_path_accepted",
            source="operator_panel",
            reason=reason,
            details=result.get("path", {}),
        )

    def set_latest_planned_pose(
        self, waypoints: list[dict[int, float]], *, start_by: float | None = None
    ) -> dict[str, Any]:
        """Replace the active coupled pose target without applying a time scale."""

        if len(waypoints) != 1:
            raise ValueError("retarget_latest requires exactly one coupled Pan/Tilt pose")
        result = self.set_planned_waypoints(waypoints, require_active_retarget=True, start_by=start_by)
        if result.get("status") == "accepted":
            result = {
                **result,
                "control": {
                    "mode": "latest_wins_static_pose",
                    "time_policy": "shortest_feasible_under_configured_velocity_acceleration_and_jerk_limits",
                    "t_ref_applied": False,
                    "requested_duration_applied": False,
                },
            }
        return result

    def motion_path_status_snapshot(self) -> dict[str, Any]:
        motion = self._ports.motion_runtime.snapshot()
        coordinated_path = motion["coordinated_path"]
        time_scaling_path = self._ports.get_t_ref_diagnostics()
        if isinstance(time_scaling_path, dict) and time_scaling_path.get("state") == "already_at_target":
            coordinated_path = dict(time_scaling_path)
        elif isinstance(coordinated_path, dict) and isinstance(time_scaling_path, dict):
            coordinated_path = dict(coordinated_path)
            coordinated_path["time_scaling"] = dict(time_scaling_path.get("time_scaling", {}))
        return {
            "status": "ok",
            "capabilities": {
                "t_ref_path_scaling": True,
                "latest_pose_retarget": True,
                "t_ref_active_retargeting": False,
            },
            "path": coordinated_path,
            "motion": motion,
        }

    def set_planned_t_ref_path(
        self,
        waypoints: list[dict[int, float]],
        *,
        t_ref_seconds: float,
        update_rate_hz: int,
        experiment_session_id: str | None = None,
        encoder_poll_hz: int | None = None,
        start_by: float | None = None,
    ) -> dict[str, Any]:
        ports = self._ports
        poll_every = None if encoder_poll_hz is None else poll_every_slots(encoder_poll_hz, update_rate_hz)
        with ports.motor_command_gate:
            if ports.power_off_in_progress():
                return {"status": "blocked", "reason": "motor_power_off_transition_in_progress"}
            with ports.experiment_gate:
                owner_id, _ = ports.experiment_owner()
                if owner_id is not None and owner_id != experiment_session_id:
                    return {"status": "blocked", "reason": "a CAN experiment owns the control channel"}
            if not ports.power_is_on():
                return {"status": "blocked", "reason": "motor_power_gpio17_is_off"}
            enabled = ports.can_enabled_snapshot()
            if any(enabled.get(axis) is not True for axis in ports.axes):
                return {"status": "blocked", "reason": "CAN enable must be confirmed for both axes"}
            ports.refresh_settled_feedback()
            with ports.position_setpoint_gate:
                result = start_operator_t_ref_path(
                    ports.motion_runtime,
                    waypoints,
                    t_ref_seconds=t_ref_seconds,
                    update_rate_hz=update_rate_hz,
                    start_by=start_by,
                )
                if result.get("status") == "accepted":
                    # Also clears the previous path's polling when this one asks for none.
                    ports.set_slot_polling(poll_every)
            if result.get("status") == "blocked":
                if "active targets cannot be retimed" in str(result.get("reason", "")):
                    result = {
                        **result,
                        "error": "active_t_ref_target_not_supported",
                        "message": (
                            "T_ref only scales a path started from idle. This request did not "
                            "replace the moving target. To replace it, send action=retarget_latest "
                            "with one Pan/Tilt pose; that action uses the shortest feasible profile "
                            "under the configured limits and does not apply T_ref."
                        ),
                        "available_action": "retarget_latest",
                    }
                return result
            # Echoed so that a client can tell a runtime that polls on the grid from one that ignores the field.
            result = {**result, "encoder_poll_hz": encoder_poll_hz}
            path = result.get("path")
            if isinstance(path, dict):
                ports.set_t_ref_diagnostics(dict(path))
            if result.get("status") == "already_at_target":
                ports.record_event(
                    "planned_waypoint_path_already_at_target",
                    source="operator_panel",
                    reason="t_ref_scaled_coupled_path_has_no_motor_coordinate_motion",
                    details=path if isinstance(path, dict) else {},
                )
                ports.request_status_refresh()
                return result
            ports.speed_lease_registry.supersede_many_with_zero(ports.axes)
            self._record_path_start("captured_reference_t_ref_scaled_path_accepted", result)
        ports.request_status_refresh()
        return result

    def set_planned_position_update_rate(self, update_rate_hz: int) -> dict[str, Any]:
        ports = self._ports
        with ports.motor_command_gate:
            with ports.experiment_gate:
                owner_id, _ = ports.experiment_owner()
                if owner_id is not None:
                    return {"status": "blocked", "reason": "a CAN experiment owns the control channel"}
            try:
                with ports.position_setpoint_gate:
                    result = ports.motion_runtime.set_update_rate(update_rate_hz)
            except ValueError as exc:
                return {"status": "blocked", "reason": str(exc)}
        ports.record_event(
            "planned_position_update_rate_changed",
            source="operator_panel",
            reason="idle_update_rate_selected_for_measurement",
            details=result,
        )
        ports.request_status_refresh()
        return {"status": "ok", **result}

    def stop_planned_position(self, node_id: int, *, source: str = "operator_panel") -> dict[str, Any]:
        ports = self._ports
        _validate_axis(node_id, ports.axes)
        with ports.position_setpoint_gate:
            result = ports.motion_runtime.request_stop(node_id, requested_by=source)
        ports.record_event(
            "planned_position_stop_requested",
            source=source,
            reason="jerk_limited_stop_requested",
            details={"node_id": node_id, "path_id": None, **result},
        )
        return {"status": "stopping", "motion": result}

    def release_position_reference(self, node_id: int, *, source: str = "operator_panel") -> dict[str, Any]:
        ports = self._ports
        _validate_axis(node_id, ports.axes)
        with ports.position_setpoint_gate:
            result = ports.motion_runtime.release_reference(node_id, requested_by=source)
        refused = result.get("released") is False
        ports.record_event(
            "planned_position_release_refused" if refused else "planned_position_reference_released",
            source=source,
            reason="axis_not_settled" if refused else "returned_axis_to_speed_control_mode",
            details={"node_id": node_id, **result},
        )
        return {"status": "ok", "motion": result}


    def motion_limits_snapshot(self) -> dict[str, Any]:
        return {"status": "ok", **self._ports.motion_runtime.limits_overview()}

    def set_motion_limits(self, node_id: int, limits: Mapping[str, float]) -> dict[str, Any]:
        """Change one idle, referenced axis's planner limits; they last until its reference is released."""

        ports = self._ports
        _validate_axis(node_id, ports.axes)
        with ports.position_setpoint_gate:
            try:
                result = ports.motion_runtime.set_axis_limits(node_id, **limits)
            except ValueError as exc:
                return {"status": "blocked", "node_id": node_id, "reason": str(exc)}
        ports.record_event(
            "planned_position_limits_changed",
            source="operator_panel",
            reason="idle_axis_limits_selected_from_panel",
            details=result,
        )
        ports.request_status_refresh()
        return {"status": "ok", **result}

    def preview_t_ref_path(
        self,
        waypoints: list[dict[int, float]],
        *,
        t_ref_seconds: float,
        update_rate_hz: int,
        points: int,
    ) -> dict[str, Any]:
        """The planner's own curves for a T_ref path; read-only, never touches motion state."""

        return preview_operator_t_ref_path(
            self._ports.motion_runtime.snapshot(),
            waypoints,
            t_ref_seconds=t_ref_seconds,
            update_rate_hz=update_rate_hz,
            points=points,
        )


def _validate_axis(node_id: int, axes: tuple[int, ...]) -> None:
    if node_id not in axes:
        raise ValueError(f"unsupported motor node {node_id}")
