"""Phase 1 study adapter over shared owner primitives and study-only planning."""

from __future__ import annotations

from typing import Any

from gimbalctl.can.owner_control import CanOwnerBinding, JsonMapping
from gimbalctl.motion.operator_path import (
    PlannerPathMetrics,
    planner_path_metrics,
)
from control_runtime.monolithic_can_owner_adapter import MonolithicCanOwnerAdapter


class Phase1StudyApiAdapter(MonolithicCanOwnerAdapter):
    """Study-specific composition; does not depend on candidate operations."""

    def __init__(self, api_state: Any) -> None:
        super().__init__(api_state, lease_mode="phase1_study")

    def reserve_study(self, session_id: str) -> None:
        self.reserve_workflow(session_id)

    def abandon_study_reservation(self, session_id: str) -> None:
        self.abandon_workflow_reservation(session_id)

    def pin_study_owner(self, session_id: str) -> CanOwnerBinding:
        return super().pin_owner(session_id)

    def planner_path_metrics(self, waypoints: list[dict[int, float]]) -> PlannerPathMetrics:
        return planner_path_metrics(self._api.motion_runtime.snapshot(), waypoints)

    def release_study_lease_if_safe(self, session_id: str, *, cleanup_confirmed: bool) -> bool:
        return self.release_workflow_lease_if_safe(session_id, cleanup_confirmed=cleanup_confirmed)

    def motor_power_is_off(self) -> bool:
        return not self._api.motor_power.read().logical_on

    def release_study_lease_after_power_cut(self, session_id: str) -> bool:
        return self.release_workflow_lease_after_power_cut(session_id)

    def set_update_rate(self, update_rate_hz: int) -> JsonMapping:
        with self._api._position_setpoint_gate:
            return {"status": "ok", **self._api.motion_runtime.set_update_rate(update_rate_hz)}

    def reference_generation(self, axis: int) -> int:
        return self._api.motion_runtime.reference_generation(axis)

    def set_waypoints(self, waypoints: list[dict[int, float]], *, t_ref_seconds: float,
                      update_rate_hz: int, session_id: str) -> JsonMapping:
        api = self._api
        with api._motor_command_gate:
            with api._experiment_lock:
                if api._experiment_session_id != session_id or api._experiment_motion_mode != "phase1_study":
                    raise RuntimeError("study lease changed before motion start")
            pinned = self._pinned_owner
            if (pinned is None or api.current_can_owner() is not pinned
                    or not self.owner_is_current(str(pinned.instance_id))):
                raise RuntimeError("CAN owner changed before motion start")
            with api._position_setpoint_gate:
                api.motion_runtime.set_update_rate(update_rate_hz)
                return api.set_planned_t_ref_path(
                    waypoints,
                    t_ref_seconds=t_ref_seconds,
                    update_rate_hz=update_rate_hz,
                    experiment_session_id=session_id,
                )
