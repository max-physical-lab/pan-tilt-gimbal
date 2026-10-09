"""Thin candidate workflow adapter over the shared monolithic CAN owner."""

from __future__ import annotations

from typing import Any

from gimbalctl.can.owner_control import CanOwnerBinding, JsonMapping
from gimbalctl.phase1.candidate.control import CandidateOwnerBinding
from control_runtime.monolithic_can_owner_adapter import MonolithicCanOwnerAdapter


class Phase1CandidateApiAdapter(MonolithicCanOwnerAdapter):
    """Preserve the candidate API while sharing only owner-level primitives."""

    def __init__(self, api_state: Any) -> None:
        super().__init__(api_state, lease_mode="phase1_candidate")

    def reserve_candidate(self, session_id: str) -> None:
        self.reserve_workflow(session_id)

    def abandon_candidate_reservation(self, session_id: str) -> None:
        self.abandon_workflow_reservation(session_id)

    def pin_owner(self, session_id: str) -> CandidateOwnerBinding:
        binding: CanOwnerBinding = super().pin_owner(session_id)
        return CandidateOwnerBinding(binding.instance_id, binding.encoder_sources_by_axis)

    def axis_state(self, axis: int) -> str:
        return str(self._api.motion_runtime.state_for_axis(axis))

    def start_path(
        self,
        session_id: str,
        owner_instance_id: str,
        waypoints: list[dict[int, float]],
        *,
        t_ref_seconds: float,
        update_rate_hz: int,
    ) -> JsonMapping:
        api = self._api
        with api._motor_command_gate:
            with api._experiment_lock:
                if (api._experiment_session_id != session_id
                        or api._experiment_motion_mode != "phase1_candidate"):
                    raise RuntimeError("candidate lease changed before motion start")
            if not self.owner_is_current(owner_instance_id):
                raise RuntimeError("CAN owner changed before motion start")
            with api._position_setpoint_gate:
                api.motion_runtime.set_update_rate(update_rate_hz)
                return api.set_planned_t_ref_path(
                    waypoints,
                    t_ref_seconds=t_ref_seconds,
                    update_rate_hz=update_rate_hz,
                    experiment_session_id=session_id,
                )

    def release_candidate_lease_if_safe(self, session_id: str, *, cleanup_confirmed: bool) -> bool:
        return self.release_workflow_lease_if_safe(session_id, cleanup_confirmed=cleanup_confirmed)
