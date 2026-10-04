"""Composition adapter from Phase 1 study control to the monolithic API owner."""

from __future__ import annotations

from phase1_candidate_api_adapter import Phase1CandidateApiAdapter
from gimbalctl.operator_motion_path import minimum_planner_duration_seconds


class Phase1StudyApiAdapter(Phase1CandidateApiAdapter):
    """Reuse the existing owner's narrow candidate primitives under a study lease.

    The inherited adapter is the sole place allowed to inspect legacy ApiState
    coordination locks. Overriding the lease mode keeps study and candidate
    sessions mutually exclusive without opening another CAN transport.
    """

    _MODE = "phase1_study"

    def reserve_study(self, session_id: str) -> None:
        self.reserve_candidate(session_id)

    def abandon_study_reservation(self, session_id: str) -> None:
        self.abandon_candidate_reservation(session_id)

    def pin_study_owner(self, session_id: str):
        return self.pin_owner(session_id)

    def planner_minimum_duration_seconds(self, waypoints: list[dict[int, float]]) -> float:
        return minimum_planner_duration_seconds(self._api.motion_runtime.snapshot(), waypoints)

    def release_study_lease_if_safe(self, session_id: str, *, cleanup_confirmed: bool) -> bool:
        return self.release_candidate_lease_if_safe(session_id, cleanup_confirmed=cleanup_confirmed)

    def set_update_rate(self, update_rate_hz: int) -> dict[str, object]:
        with self._api._position_setpoint_gate:
            return {"status": "ok", **self._api.motion_runtime.set_update_rate(update_rate_hz)}

    def reference_generation(self, axis: int) -> int:
        return self._api.motion_runtime.reference_generation(axis)

    def set_waypoints(self, waypoints: list[dict[int, float]], *, t_ref_seconds: float,
                      update_rate_hz: int, session_id: str) -> dict[str, object]:
        api = self._api
        with api._motor_command_gate:
            with api._experiment_lock:
                if api._experiment_session_id != session_id or api._experiment_motion_mode != self._MODE:
                    raise RuntimeError("study lease changed before motion start")
            with api._position_setpoint_gate:
                api.motion_runtime.set_update_rate(update_rate_hz)
                return api.set_planned_t_ref_path(
                    waypoints,
                    t_ref_seconds=t_ref_seconds,
                    update_rate_hz=update_rate_hz,
                    experiment_session_id=session_id,
                )
