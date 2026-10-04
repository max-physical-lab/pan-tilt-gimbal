"""Read and validate motion receipts and post-motion feedback for one candidate."""

from __future__ import annotations

import threading
import time
from typing import Any, Callable


class Phase1CandidateFeedback:
    """Own feedback-side waits and receipt-derived evidence boundaries."""

    def __init__(self, state: Any, axis: int) -> None:
        self.state = state
        self.axis = axis

    def check_owner(self, owner: Any | None) -> None:
        if owner is None or getattr(self.state, "_can_owner", None) is not owner:
            raise RuntimeError("monolithic CAN owner identity changed during candidate")
        if not owner.running:
            raise RuntimeError("monolithic CAN owner stopped during candidate")

    def wait_for_f5_generation(
        self,
        *,
        owner: Any,
        evidence: Any,
        path_id: str | None,
        cancelled: threading.Event,
    ) -> int:
        if evidence is None or evidence.cursors is None:
            raise RuntimeError("candidate evidence cursors are unavailable")
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self.check_owner(owner)
            evidence.assert_healthy()
            rows = self.state.motion_runtime.trace_snapshot(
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

    def wait_for_path_id(self, owner: Any) -> str:
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            self.check_owner(owner)
            path = self.state.motion_runtime.snapshot().get("coordinated_path")
            if isinstance(path, dict) and path.get("path_id"):
                return str(path["path_id"])
            time.sleep(0.01)
        raise RuntimeError("planner did not publish a path identity")

    def wait_motion(
        self,
        *,
        owner: Any,
        path_id: str | None,
        evidence: Any,
        cancelled: threading.Event,
        cancellation_requested: Callable[[], bool],
        request_stop: Callable[[], str],
        wait_until_settled: Callable[..., None],
        t_ref_seconds: float,
    ) -> str | None:
        deadline = time.monotonic() + max(30.0, float(t_ref_seconds) * 4.0)
        while time.monotonic() < deadline:
            self.check_owner(owner)
            if cancelled.is_set() or cancellation_requested():
                request_stop()
                wait_until_settled(deadline=time.monotonic() + 30.0)
                return (
                    "cancelled_after_controlled_stop"
                    if cancelled.is_set()
                    else "stop_retry_after_rejected_cancel"
                )
            snapshot = self.state.motion_runtime.snapshot()
            axis = snapshot["axes"][str(self.axis)]
            if axis.get("state") == "fault":
                request_stop()
                wait_until_settled(deadline=time.monotonic() + 30.0)
                return f"motion_fault: {axis.get('write_error') or 'axis fault'}"
            evidence.assert_healthy()
            if not self.state.motion_runtime.has_active_motion():
                if axis.get("state") != "settled":
                    return f"motion_ended_without_settled_state: {axis.get('state')}"
                if not axis.get("position_accuracy_within_tolerance"):
                    return "endpoint_encoder_accuracy_not_confirmed"
                return None
            time.sleep(0.01)
        request_stop()
        wait_until_settled(deadline=time.monotonic() + 30.0)
        return "candidate_motion_timeout"

    def wait_until_settled(self, *, owner: Any, deadline: float) -> None:
        while time.monotonic() < deadline:
            self.check_owner(owner)
            if not self.state.motion_runtime.has_active_motion():
                state = self.state.motion_runtime.state_for_axis(self.axis)
                if state in {"settled", "ready"}:
                    return
                if state == "fault":
                    raise RuntimeError("motion runtime faulted before stop completion")
            time.sleep(0.01)
        raise RuntimeError("planner stop was accepted but did not reach settled state")

    def wait_for_settle_cycles(
        self,
        *,
        owner: Any,
        evidence: Any,
        cancelled: threading.Event,
    ) -> None:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            self.check_owner(owner)
            if cancelled.is_set():
                raise RuntimeError("cancelled while collecting post-motion settle cycles")
            evidence.assert_healthy()
            cycles = self.state.motion_runtime.feedback_cycle_snapshot(self.axis)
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
        rows = self.state.motion_runtime.trace_snapshot(self.axis, limit=2048)["samples"]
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

    def settle_time_bounds(self, evidence: Any) -> tuple[float, float]:
        if evidence is None or evidence.cursors is None:
            raise RuntimeError("candidate evidence cursors are unavailable")
        cycles = self.state.motion_runtime.feedback_cycle_snapshot(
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
