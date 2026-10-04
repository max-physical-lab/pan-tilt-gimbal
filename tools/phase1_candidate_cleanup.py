"""Confirm torque release and release the experiment lease only when safe."""

from __future__ import annotations

from gimbalctl.phase1_candidate_control import Phase1CandidateControlPort


class Phase1CandidateCleanup:
    """Own the final hardware readbacks that make a candidate lease releasable."""

    def __init__(self, control: Phase1CandidateControlPort, session_id: str) -> None:
        self.control = control
        self.session_id = session_id

    def release_references_and_disable(self) -> None:
        for node_id in (1, 2):
            if self.control.has_reference(node_id):
                released = self.control.release_position_reference(node_id)
                if released.get("status") != "ok":
                    raise RuntimeError(f"axis {node_id} position reference release failed: {released}")
            if self.control.has_reference(node_id):
                raise RuntimeError(f"axis {node_id} position reference remains active after release")
        for node_id in (1, 2):
            result = self.control.set_can_enabled(node_id, False)
            if result.get("status") != "ok" or result.get("enabled") is not False:
                raise RuntimeError(f"axis {node_id} torque release was not confirmed: {result}")
            if not self.control.can_enable_confirmed(node_id, False):
                raise RuntimeError(f"axis {node_id} CAN disable readback cache is not confirmed false")

    def release_lease_if_safe(self, *, cleanup_confirmed: bool) -> bool:
        return self.control.release_candidate_lease_if_safe(
            self.session_id,
            cleanup_confirmed=cleanup_confirmed,
        )
