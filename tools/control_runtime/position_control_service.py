"""Admission and orchestration for operator position-control requests.

The API remains the composition root and owns the control locks, power state,
CAN-enabled cache, leases, and event journal. This service coordinates those
narrow ports into position requests; trajectory math and F5 transmission stay
in their existing owners.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from http import HTTPStatus
from threading import Lock
from typing import Any, Protocol
from uuid import uuid4

from gimbalctl.motion.operator_path import preview_operator_t_ref_path, start_operator_t_ref_path
from gimbalctl.motion.value_types import CommandRefused, MotionJob
from control_runtime.control_event_journal import JobJournal
from control_runtime.encoder_poll_grid import poll_every_slots
from control_runtime.speed_lease_registry import SpeedLeaseRegistry


class MotionRuntimePort(Protocol):
    def set_waypoints(
        self,
        waypoints: list[dict[int, float]],
        *,
        requested_duration_seconds: float | None = None,
        job: MotionJob,
        start_by: float | None = None,
    ) -> dict[str, Any]: ...

    def retarget_latest_pose(
        self, pose: Mapping[int, float], *, replaces: str, job: MotionJob, start_by: float | None = None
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
    power_is_on: Callable[[], bool]
    can_enabled_snapshot: Callable[[], Mapping[int, bool | None]]
    speed_lease_registry: SpeedLeaseRegistry
    record_event: Callable[..., Any]
    jobs: JobJournal
    request_status_refresh: Callable[[], None]
    refresh_settled_feedback: Callable[[], None]
    axes: tuple[int, ...]
    # Poll the encoders on every n-th F5 slot of the path just accepted (None: from the 20 ms timer); runs under the setpoint gate.
    set_slot_polling: Callable[[int | None], None]


class PositionControlService:
    """Own operator-facing position request admission and orchestration."""

    def __init__(self, ports: PositionControlServicePorts) -> None:
        self._ports = ports
        self._newest: MotionJob | None = None
        self._newest_lock = Lock()

    def run_job(
        self,
        target: Sequence[Mapping[int, float]],
        command: Callable[[MotionJob], tuple[HTTPStatus, dict[str, Any]]],
        *,
        by: Mapping[str, Any],
        replaces: str | None = None,
        **asked: Any,
    ) -> tuple[HTTPStatus, dict[str, Any]]:
        """Save a path's intent, then run ``command(job)``; the job is refused unless the command starts it.

        Call it holding no gate: a Stop must not wait for the disk."""

        job = MotionJob(uuid4().hex, by)
        # A job that replaces a path which is not running will be refused, so nothing has to give way to it.
        if replaces is None or replaces == self._running_path_id():
            self.overtake("a newer command", job)
        reason = None
        try:
            self._ports.jobs.intent(job, target, asked)
            status, reply = command(job)
            reason = reply.get("reason") or reply.get("message") or reply.get("status")
            return status, {**reply, "job": job.id}
        except Exception as error:
            reason = str(error)
            if isinstance(error, CommandRefused):
                error.job = job.id
            raise
        finally:
            if not job.started:
                self._ports.jobs.refused(job, str(reason))

    def _running_path_id(self) -> str | None:
        path = self._ports.motion_runtime.snapshot()["coordinated_path"]
        return path["path_id"] if path and path["state"] == "running" else None

    def overtake(self, what: str, newest: MotionJob | None = None) -> None:
        """What just came in wins over the job before it, if that one has not started yet."""

        with self._newest_lock:
            if self._newest is not None:
                self._newest.overtaken_by = what
            self._newest = newest

    def set_planned_waypoints(
        self,
        waypoints: list[dict[int, float]],
        *,
        job: MotionJob,
        replaces: str | None = None,
        start_by: float | None = None,
    ) -> dict[str, Any]:
        """Start a path through Pan/Tilt targets, or with ``replaces`` retarget the running path of that job."""

        ports = self._ports
        with ports.motor_command_gate:
            if not ports.power_is_on():
                return {"status": "blocked", "reason": "motor_power_gpio17_is_off"}
            enabled = ports.can_enabled_snapshot()
            if any(enabled.get(axis) is not True for axis in ports.axes):
                return {"status": "blocked", "reason": "CAN enable must be confirmed for both axes"}
            with ports.position_setpoint_gate:
                if replaces is None:
                    result = ports.motion_runtime.set_waypoints(
                        waypoints, job=job, start_by=start_by
                    )
                else:
                    result = ports.motion_runtime.retarget_latest_pose(
                        waypoints[0], replaces=replaces, job=job, start_by=start_by
                    )
                if result.get("status") == "blocked":
                    return result
            ports.speed_lease_registry.supersede_many_with_zero(ports.axes)
        ports.request_status_refresh()
        return result

    def set_latest_planned_pose(
        self, waypoints: list[dict[int, float]], *, replaces: str, job: MotionJob, start_by: float | None = None
    ) -> dict[str, Any]:
        """Replace the active coupled pose target without applying a time scale."""

        if len(waypoints) != 1:
            raise ValueError("retarget_latest requires exactly one coupled Pan/Tilt pose")
        result = self.set_planned_waypoints(waypoints, job=job, replaces=replaces, start_by=start_by)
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
        return {
            "status": "ok",
            "capabilities": {
                "t_ref_path_scaling": True,
                "latest_pose_retarget": True,
                "t_ref_active_retargeting": False,
            },
            "path": motion["coordinated_path"],
            "motion": motion,
        }

    def set_planned_t_ref_path(
        self,
        waypoints: list[dict[int, float]],
        *,
        t_ref_seconds: float,
        update_rate_hz: int,
        job: MotionJob,
        encoder_poll_hz: int | None = None,
        start_by: float | None = None,
    ) -> dict[str, Any]:
        ports = self._ports
        poll_every = None if encoder_poll_hz is None else poll_every_slots(encoder_poll_hz, update_rate_hz)
        with ports.motor_command_gate:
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
                    job=job,
                    start_by=start_by,
                )
                if result.get("status") == "accepted":
                    # Also clears the previous path's polling when this one asks for none.
                    ports.set_slot_polling(poll_every)
            if result.get("status") == "blocked":
                retimed = "active targets cannot be retimed" in str(result.get("reason", ""))
                path = ports.motion_runtime.snapshot()["coordinated_path"] if retimed else None
                if path and path["state"] == "running":
                    result = {
                        **result,
                        "error": "active_t_ref_target_not_supported",
                        "message": (
                            "T_ref only scales a path started from idle. This request did not "
                            "replace the moving target. To replace it, send action=retarget_latest "
                            f"with replaces={path['path_id']} and one Pan/Tilt pose; that action uses the "
                            "shortest feasible profile under the configured limits and does not apply T_ref."
                        ),
                        "available_action": "retarget_latest",
                        "replaces": path["path_id"],
                    }
                return result
            # Echoed so that a client can tell a runtime that polls on the grid from one that ignores the field.
            result = {**result, "encoder_poll_hz": encoder_poll_hz}
            if result.get("status") != "already_at_target":
                ports.speed_lease_registry.supersede_many_with_zero(ports.axes)
        ports.request_status_refresh()
        return result

    def stop_planned_position(self, node_id: int) -> dict[str, Any]:
        ports = self._ports
        _validate_axis(node_id, ports.axes)
        self.overtake("a Stop")
        with ports.position_setpoint_gate:
            result = ports.motion_runtime.request_stop(node_id, requested_by="operator_panel")
        ports.record_event(
            "planned_position_stop_requested",
            source="operator_panel",
            reason="jerk_limited_stop_requested",
            details={"node_id": node_id, "path_id": None, **result},
        )
        return {"status": "stopping", "motion": result}

    def release_position_reference(self, node_id: int) -> dict[str, Any]:
        ports = self._ports
        _validate_axis(node_id, ports.axes)
        with ports.position_setpoint_gate:
            result = ports.motion_runtime.release_reference(node_id, requested_by="operator_panel")
        refused = result.get("released") is False
        ports.record_event(
            "planned_position_release_refused" if refused else "planned_position_reference_released",
            source="operator_panel",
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
