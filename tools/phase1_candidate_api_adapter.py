"""Adapt the legacy monolithic ApiState to the Phase 1 candidate port.

This is the sole candidate-specific boundary allowed to inspect ApiState's
private coordination state. It never creates, opens, or replaces the CAN owner.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import Any

from gimbalctl.phase1_candidate_control import CandidateOwnerBinding, JsonMapping
from gimbalctl.phase1_study_encoder_capture import EncoderSampleWindowSource


class Phase1CandidateApiAdapter:
    """Expose only the existing owner's candidate operations and observations."""

    _MODE = "phase1_candidate"

    def __init__(self, api_state: Any) -> None:
        self._api = api_state
        self._pinned_owner: Any | None = None

    def reserve_candidate(self, session_id: str) -> None:
        api = self._api
        with api._motor_command_gate, api._experiment_lock:
            if api._experiment_session_id is not None:
                raise RuntimeError("another experiment owns the control channel")
            if getattr(api, "_stationary_encoder_capture_reserved", False):
                raise RuntimeError("stationary encoder capture owns CAN polling")
            owner = getattr(api, "_can_owner", None)
            if owner is None or not owner.running:
                raise RuntimeError("the existing monolithic CAN owner is unavailable")
            if not api.motor_power.read().logical_on:
                raise RuntimeError("motor power GPIO17 must already be on")
            if api.motion_runtime.has_active_motion() or api._active_speed_nodes():
                raise RuntimeError("motion or speed lease is active")
            if any(api.motion_runtime.has_reference(axis) for axis in (1, 2)):
                raise RuntimeError("release planned-position references before starting a candidate")
            with api._speed_generation_lock:
                enabled = dict(api._can_enabled_cache)
            if any(enabled.get(axis) is not True for axis in (1, 2)):
                raise RuntimeError("both drives must be confirmed enabled before candidate admission")
            api._set_motion_study_active(session_id, self._MODE)

    def abandon_candidate_reservation(self, session_id: str) -> None:
        api = self._api
        with api._motor_command_gate, api._experiment_lock:
            if api._experiment_session_id != session_id:
                return
            api._set_motion_study_active(None, self._MODE)

    def pin_owner(self, session_id: str) -> CandidateOwnerBinding:
        api = self._api
        with api._motor_command_gate, api._experiment_lock:
            if api._experiment_session_id != session_id or api._experiment_motion_mode != self._MODE:
                raise RuntimeError("candidate lost its atomically acquired experiment lease")
            if getattr(api, "_stationary_encoder_capture_reserved", False):
                raise RuntimeError("stationary encoder capture already owns CAN polling")
            owner = api._can_owner
            if owner is None or not owner.running:
                raise RuntimeError("the existing monolithic CAN owner is not running")
            if not api.motor_power.read().logical_on:
                raise RuntimeError("motor power GPIO17 must already be on")
            if api.motion_runtime.has_active_motion() or api._active_speed_nodes():
                raise RuntimeError("motion or speed lease is already active")
            if any(api.motion_runtime.has_reference(axis) for axis in (1, 2)):
                raise RuntimeError("both axes must be in speed mode before acquiring fresh references")
            with api._speed_generation_lock:
                enabled = dict(api._can_enabled_cache)
            if any(enabled.get(axis) is not True for axis in (1, 2)):
                raise RuntimeError("both CAN drives must already be confirmed enabled")
            axes = owner.encoder_feedback.metrics().axes
            sources: dict[int, str] = {}
            for axis in (1, 2):
                metrics = axes[axis]
                if metrics.auto_return_uncertain or metrics.auto_return_state not in {"disabled", "enabled"}:
                    raise RuntimeError(f"axis {axis} encoder source is not authoritatively configured")
                sources[axis] = "auto_return" if metrics.auto_return_state == "enabled" else "poll"
            self._pinned_owner = owner
            return CandidateOwnerBinding(str(owner.instance_id), sources)

    def owner_is_current(self, owner_instance_id: str) -> bool:
        owner = getattr(self._api, "_can_owner", None)
        return (
            owner is not None
            and owner is self._pinned_owner
            and owner.running
            and str(owner.instance_id) == owner_instance_id
        )

    def encoder_feedback_source(self, owner_instance_id: str) -> EncoderSampleWindowSource | None:
        owner = getattr(self._api, "_can_owner", None)
        if (
            owner is None
            or owner is not self._pinned_owner
            or not owner.running
            or str(owner.instance_id) != owner_instance_id
        ):
            return None
        return owner.encoder_feedback

    def encoder_samples_since_sequences(
        self, owner_instance_id: str, after_sequence_by_axis: Mapping[int, int]
    ) -> Sequence[Any]:
        source = self.encoder_feedback_source(owner_instance_id)
        if source is None:
            raise RuntimeError("monolithic CAN owner changed during candidate capture")
        return source.samples_since_sequences(dict(after_sequence_by_axis))

    def capture_position_reference(
        self,
        axis: int,
        *,
        minimum_angle_deg: float | None,
        maximum_angle_deg: float | None,
    ) -> JsonMapping:
        return self._api.capture_position_reference(
            axis,
            minimum_angle_deg=minimum_angle_deg,
            maximum_angle_deg=maximum_angle_deg,
        )

    def motion_snapshot(self) -> JsonMapping:
        return self._api.motion_runtime.snapshot()

    def has_active_motion(self) -> bool:
        return bool(self._api.motion_runtime.has_active_motion())

    def has_reference(self, axis: int) -> bool:
        return bool(self._api.motion_runtime.has_reference(axis))

    def axis_state(self, axis: int) -> str:
        return str(self._api.motion_runtime.state_for_axis(axis))

    def set_update_rate(self, update_rate_hz: int) -> None:
        with self._api._motor_command_gate, self._api._position_setpoint_gate:
            self._api.motion_runtime.set_update_rate(update_rate_hz)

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
                if (
                    api._experiment_session_id != session_id
                    or api._experiment_motion_mode != self._MODE
                ):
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

    def request_stop(self, axis: int) -> JsonMapping:
        return self._api.stop_planned_position(axis)

    def release_position_reference(self, axis: int) -> JsonMapping:
        return self._api.release_position_reference(axis)

    def set_can_enabled(self, axis: int, enabled: bool) -> JsonMapping:
        return self._api.set_can_enable(axis, enabled)

    def can_enable_confirmed(self, axis: int, enabled: bool) -> bool:
        with self._api._speed_generation_lock:
            return self._api._can_enabled_cache.get(axis) is enabled

    def release_candidate_lease_if_safe(
        self, session_id: str, *, cleanup_confirmed: bool
    ) -> bool:
        api = self._api
        if not cleanup_confirmed or api.motion_runtime.has_active_motion():
            return False
        if any(api.motion_runtime.has_reference(axis) for axis in (1, 2)):
            return False
        with api._speed_generation_lock:
            disabled = all(api._can_enabled_cache.get(axis) is False for axis in (1, 2))
        if not disabled:
            return False
        with api._motor_command_gate, api._experiment_lock:
            if api._experiment_session_id != session_id or api._experiment_motion_mode != self._MODE:
                return False
            api._experiment_session_id = None
            api._experiment_motion_mode = None
            with api._speed_generation_lock:
                for axis in (1, 2):
                    api._speed_lease_until[axis] = 0.0
                    api._speed_lease_speed[axis] = 0
                    api._speed_last_command_at[axis] = 0.0
                    api._motion_sample_until[axis] = 0.0
            api._control_priority.clear()
            self._pinned_owner = None
            return True

    def runtime_identity(self) -> JsonMapping | None:
        identity = getattr(self._api, "runtime_identity", None)
        return dict(identity) if isinstance(identity, Mapping) else None

    def f5_trace(self, axis: int, *, after_sequence: int = 0, limit: int | None = None) -> JsonMapping:
        return self._api.motion_runtime.trace_snapshot(axis, after_sequence=after_sequence, limit=limit)

    def encoder_trace(
        self, axis: int, *, after_sequence: int = 0, limit: int | None = None
    ) -> JsonMapping:
        return self._api.motion_runtime.encoder_trace_snapshot(
            axis, after_sequence=after_sequence, limit=limit
        )

    def speed_trace(self, axis: int, *, after_sequence: int = 0, limit: int | None = None) -> JsonMapping:
        return self._api.motion_runtime.speed_trace_snapshot(axis, after_sequence=after_sequence, limit=limit)

    def feedback_cycles(
        self, axis: int, *, after_read_cycle_id: int = 0, limit: int | None = None
    ) -> JsonMapping:
        return self._api.motion_runtime.feedback_cycle_snapshot(
            axis, after_read_cycle_id=after_read_cycle_id, limit=limit
        )
