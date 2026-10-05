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

from gimbalctl.operator_motion_path import start_operator_t_ref_path


class MotionRuntimePort(Protocol):
    def set_target(self, node_id: int, target_degrees: float) -> dict[str, Any]: ...

    def set_waypoints(
        self,
        waypoints: list[dict[int, float]],
        *,
        requested_duration_seconds: float | None = None,
        allow_retarget: bool = True,
    ) -> dict[str, Any]: ...

    def retarget_latest_pose(self, pose: Mapping[int, float]) -> dict[str, Any]: ...

    def snapshot(self) -> dict[str, Any]: ...

    def set_update_rate(self, update_rate_hz: int) -> dict[str, Any]: ...

    def request_stop(self, node_id: int) -> dict[str, Any]: ...

    def release_reference(self, node_id: int) -> dict[str, Any]: ...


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
    assert_experiment_owner: Callable[[str], None]
    claim_speed: Callable[[int], None]
    set_speed_lease: Callable[[int, int], None]
    record_event: Callable[..., Any]
    request_status_refresh: Callable[[], None]
    get_t_ref_diagnostics: Callable[[], dict[str, Any] | None]
    set_t_ref_diagnostics: Callable[[dict[str, Any] | None], None]
    axes: tuple[int, ...]


class PositionControlService:
    """Own operator-facing position request admission and orchestration."""

    def __init__(self, ports: PositionControlServicePorts) -> None:
        self._ports = ports

    def set_planned_position_target(self, node_id: int, target_degrees: float) -> dict[str, Any]:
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
                result = ports.motion_runtime.set_target(node_id, target_degrees)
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
        experiment_session_id: str | None = None,
        requested_duration_seconds: float | None = None,
        require_active_retarget: bool = False,
    ) -> dict[str, Any]:
        """Start a synchronized, endpoint-stopped path through Pan/Tilt targets."""

        ports = self._ports
        with ports.motor_command_gate:
            if ports.power_off_in_progress():
                return {"status": "blocked", "reason": "motor_power_off_transition_in_progress"}
            with ports.experiment_gate:
                owner_id, owner_mode = ports.experiment_owner()
                owner_matches = (
                    experiment_session_id is not None
                    and owner_id == experiment_session_id
                    and owner_mode in {"motion_speed_ladder", "motion_duration_study"}
                )
                if requested_duration_seconds is not None and not owner_matches:
                    return {
                        "status": "blocked",
                        "reason": "requested duration is only available to the active research session",
                    }
                if owner_id is not None and not owner_matches:
                    return {"status": "blocked", "reason": "a CAN experiment owns the control channel"}
            if experiment_session_id is not None:
                ports.assert_experiment_owner(experiment_session_id)
            if not ports.power_is_on():
                return {"status": "blocked", "reason": "motor_power_gpio17_is_off"}
            enabled = ports.can_enabled_snapshot()
            if any(enabled.get(axis) is not True for axis in ports.axes):
                return {"status": "blocked", "reason": "CAN enable must be confirmed for both axes"}
            with ports.position_setpoint_gate:
                if require_active_retarget:
                    if requested_duration_seconds is not None or len(waypoints) != 1:
                        raise ValueError(
                            "latest-wins requires one static Pan/Tilt target and no absolute duration"
                        )
                    result = ports.motion_runtime.retarget_latest_pose(waypoints[0])
                else:
                    result = ports.motion_runtime.set_waypoints(
                        waypoints,
                        requested_duration_seconds=requested_duration_seconds,
                        allow_retarget=experiment_session_id is None,
                    )
                if result.get("status") == "accepted":
                    ports.set_t_ref_diagnostics(None)
                if result.get("status") == "blocked":
                    return result
            for axis in ports.axes:
                ports.claim_speed(axis)
                ports.set_speed_lease(axis, 0)
        ports.record_event(
            "planned_waypoint_path_accepted",
            source="operator_panel",
            reason=(
                "coordinated_latest_wins_pose_retarget_accepted"
                if require_active_retarget
                else "coordinated_jerk_limited_path_accepted"
            ),
            details=result.get("path", {}),
        )
        ports.request_status_refresh()
        return result

    def set_latest_planned_pose(self, waypoints: list[dict[int, float]]) -> dict[str, Any]:
        """Replace the active coupled pose target without applying a time scale."""

        if len(waypoints) != 1:
            raise ValueError("retarget_latest requires exactly one coupled Pan/Tilt pose")
        result = self.set_planned_waypoints(waypoints, require_active_retarget=True)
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
    ) -> dict[str, Any]:
        ports = self._ports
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
            with ports.position_setpoint_gate:
                result = start_operator_t_ref_path(
                    ports.motion_runtime,
                    waypoints,
                    t_ref_seconds=t_ref_seconds,
                    update_rate_hz=update_rate_hz,
                )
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
            for axis in ports.axes:
                ports.claim_speed(axis)
                ports.set_speed_lease(axis, 0)
        ports.record_event(
            "planned_waypoint_path_accepted",
            source="operator_panel",
            reason="captured_reference_t_ref_scaled_path_accepted",
            details=result.get("path", {}),
        )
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

    def stop_planned_position(self, node_id: int) -> dict[str, Any]:
        ports = self._ports
        _validate_axis(node_id, ports.axes)
        with ports.position_setpoint_gate:
            result = ports.motion_runtime.request_stop(node_id)
        ports.record_event(
            "planned_position_stop_requested",
            source="operator_panel",
            reason="jerk_limited_stop_requested",
            details={"node_id": node_id, **result},
        )
        return {"status": "stopping", "motion": result}

    def release_position_reference(self, node_id: int) -> dict[str, Any]:
        ports = self._ports
        _validate_axis(node_id, ports.axes)
        with ports.position_setpoint_gate:
            result = ports.motion_runtime.release_reference(node_id)
        ports.record_event(
            "planned_position_reference_released",
            source="operator_panel",
            reason="returned_axis_to_speed_control_mode",
            details={"node_id": node_id, **result},
        )
        return {"status": "ok", "motion": result}


def _validate_axis(node_id: int, axes: tuple[int, ...]) -> None:
    if node_id not in axes:
        raise ValueError(f"unsupported motor node {node_id}")
