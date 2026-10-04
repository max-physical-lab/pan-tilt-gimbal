"""Confirm torque release and release the experiment lease only when safe."""

from __future__ import annotations

from typing import Any


class Phase1CandidateCleanup:
    """Own the final hardware readbacks that make a candidate lease releasable."""

    def __init__(self, state: Any, session_id: str) -> None:
        self.state = state
        self.session_id = session_id

    def release_references_and_disable(self) -> None:
        for node_id in (1, 2):
            if self.state.motion_runtime.has_reference(node_id):
                released = self.state.release_position_reference(node_id)
                if released.get("status") != "ok":
                    raise RuntimeError(f"axis {node_id} position reference release failed: {released}")
            if self.state.motion_runtime.has_reference(node_id):
                raise RuntimeError(f"axis {node_id} position reference remains active after release")
        for node_id in (1, 2):
            result = self.state.set_can_enable(node_id, False)
            if result.get("status") != "ok" or result.get("enabled") is not False:
                raise RuntimeError(f"axis {node_id} torque release was not confirmed: {result}")
            with self.state._speed_generation_lock:
                cache_disabled = self.state._can_enabled_cache.get(node_id) is False
            if not cache_disabled:
                raise RuntimeError(f"axis {node_id} CAN disable readback cache is not confirmed false")

    def release_lease_if_safe(self, *, cleanup_confirmed: bool) -> bool:
        state = self.state
        if not cleanup_confirmed or state.motion_runtime.has_active_motion():
            return False
        if any(state.motion_runtime.has_reference(node_id) for node_id in (1, 2)):
            return False
        with state._speed_generation_lock:
            disabled = all(state._can_enabled_cache.get(node_id) is False for node_id in (1, 2))
        if not disabled:
            return False
        with state._motor_command_gate, state._experiment_lock:
            if state._experiment_session_id != self.session_id:
                return False
            state._experiment_session_id = None
            state._experiment_motion_mode = None
            with state._speed_generation_lock:
                for node_id in (1, 2):
                    state._speed_lease_until[node_id] = 0.0
                    state._speed_lease_speed[node_id] = 0
                    state._speed_last_command_at[node_id] = 0.0
                    state._motion_sample_until[node_id] = 0.0
            state._control_priority.clear()
            return True
