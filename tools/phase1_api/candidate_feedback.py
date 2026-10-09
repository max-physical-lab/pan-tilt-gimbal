"""Read and validate motion receipts and post-motion feedback for one candidate."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable
from typing import TYPE_CHECKING

from gimbalctl.phase1.candidate.control import Phase1CandidateControlPort

if TYPE_CHECKING:
    from phase1_api.candidate_evidence import Phase1CandidateEvidence


class Phase1CandidateFeedback:
    """Own feedback-side waits and receipt-derived evidence boundaries."""

    def __init__(self, control: Phase1CandidateControlPort, axis: int) -> None:
        self.control = control
        self.axis = axis

    def check_owner(self, owner_instance_id: str) -> None:
        if not owner_instance_id or not self.control.owner_is_current(owner_instance_id):
            raise RuntimeError("monolithic CAN owner identity changed during candidate")

    def wait_for_f5_generation(
        self,
        *,
        owner_instance_id: str,
        evidence: Phase1CandidateEvidence,
        path_id: str | None,
        cancelled: threading.Event,
    ) -> int:
        if evidence is None or evidence.cursors is None:
            raise RuntimeError("candidate evidence cursors are unavailable")
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self.check_owner(owner_instance_id)
            evidence.assert_healthy()
            rows = self.control.f5_trace(
                self.axis,
                after_sequence=evidence.cursors.f5_sequence,
                limit=8,
            )["samples"]
            generations = [
                row.get("generation") for row in rows
                if row.get("path_id") == path_id
                and isinstance(row.get("generation"), int)
                and not isinstance(row.get("generation"), bool)
            ]
            if generations:
                return int(generations[-1])
            if cancelled.is_set():
                raise RuntimeError("candidate cancelled before its first F5 receipt")
            time.sleep(0.01)
        raise RuntimeError("planner path has no F5 receipt generation")

    def wait_for_path_id(self, owner_instance_id: str) -> str:
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            self.check_owner(owner_instance_id)
            path = self.control.motion_snapshot().get("coordinated_path")
            if isinstance(path, dict) and path.get("path_id"):
                return str(path["path_id"])
            time.sleep(0.01)
        raise RuntimeError("planner did not publish a path identity")

    def wait_motion(
        self,
        *,
        owner_instance_id: str,
        path_id: str | None,
        evidence: Phase1CandidateEvidence,
        cancelled: threading.Event,
        cancellation_requested: Callable[[], bool],
        request_stop: Callable[[], str],
        wait_until_settled: Callable[..., None],
        t_ref_seconds: float,
    ) -> str | None:
        deadline = time.monotonic() + max(30.0, float(t_ref_seconds) * 4.0)
        while time.monotonic() < deadline:
            self.check_owner(owner_instance_id)
            if cancelled.is_set() or cancellation_requested():
                request_stop()
                wait_until_settled(deadline=time.monotonic() + 30.0)
                return (
                    "cancelled_after_controlled_stop"
                    if cancelled.is_set()
                    else "stop_retry_after_rejected_cancel"
                )
            snapshot = self.control.motion_snapshot()
            axis = snapshot["axes"][str(self.axis)]
            if axis.get("state") == "fault":
                request_stop()
                wait_until_settled(deadline=time.monotonic() + 30.0)
                return f"motion_fault: {axis.get('write_error') or 'axis fault'}"
            evidence.assert_healthy()
            if not self.control.has_active_motion():
                if axis.get("state") != "settled":
                    return f"motion_ended_without_settled_state: {axis.get('state')}"
                if not axis.get("position_accuracy_within_tolerance"):
                    return "endpoint_encoder_accuracy_not_confirmed"
                return None
            time.sleep(0.01)
        request_stop()
        wait_until_settled(deadline=time.monotonic() + 30.0)
        return "candidate_motion_timeout"

    def wait_until_settled(self, *, owner_instance_id: str, deadline: float) -> None:
        while time.monotonic() < deadline:
            self.check_owner(owner_instance_id)
            if not self.control.has_active_motion():
                state = self.control.axis_state(self.axis)
                if state in {"settled", "ready"}:
                    return
                if state == "fault":
                    raise RuntimeError("motion runtime faulted before stop completion")
            time.sleep(0.01)
        raise RuntimeError("planner stop was accepted but did not reach settled state")

    def wait_for_settle_cycles(
        self,
        *,
        owner_instance_id: str,
        evidence: Phase1CandidateEvidence,
        cancelled: threading.Event,
    ) -> None:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            self.check_owner(owner_instance_id)
            if cancelled.is_set():
                raise RuntimeError("cancelled while collecting post-motion settle cycles")
            evidence.assert_healthy()
            cycles = self.control.feedback_cycles(self.axis)
            recent = [
                row for row in cycles["cycles"]
                if int(row.get("read_cycle_id", 0)) > evidence.cursors.cycle_id
                and row.get("status") == "complete"
                and row.get("encoder_received_monotonic_ns") is not None
                and row.get("speed_received_monotonic_ns") is not None
            ]
            if len(recent) >= 3:
                return
            time.sleep(0.02)
        raise RuntimeError("fresh post-motion 0x31/0x32 paired settle cycles were not observed")

    def last_moving_f5_time(self, path_id: str | None) -> float:
        if path_id is None:
            raise RuntimeError("candidate has no accepted path identity")
        rows = self.control.f5_trace(self.axis, limit=2048)["samples"]
        times = [
            float(row.get("write_completed_monotonic_seconds") or row.get("attempt_completed_monotonic_seconds"))
            for row in rows
            if row.get("path_id") == path_id
            and row.get("write_status") == "success"
            and row.get("hold") is not True
            and float(row.get("velocity_degrees_per_second", 0.0)) != 0.0
            and (
                row.get("write_completed_monotonic_seconds") is not None
                or row.get("attempt_completed_monotonic_seconds") is not None
            )
        ]
        if not times:
            raise RuntimeError("candidate has no successful moving F5 receipts")
        return max(times)

    def settle_time_bounds(self, evidence: Phase1CandidateEvidence) -> tuple[float, float]:
        if evidence is None or evidence.cursors is None:
            raise RuntimeError("candidate evidence cursors are unavailable")
        cycles = self.control.feedback_cycles(
            self.axis,
            after_read_cycle_id=evidence.cursors.cycle_id,
            limit=8192,
        )["cycles"]
        times = [
            int(row["cycle_started_monotonic_ns"]) / 1_000_000_000
            for row in cycles
            if row.get("status") == "complete" and row.get("cycle_started_monotonic_ns") is not None
        ]
        if len(times) < 3:
            raise RuntimeError("paired settle cycle timestamps are incomplete")
        return min(times[-3:]), max(times[-3:])
