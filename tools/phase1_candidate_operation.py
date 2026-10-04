"""Execute one leased Phase 1 candidate through the existing CAN owner."""

from __future__ import annotations

from dataclasses import asdict
from pathlib import Path
import threading
import time
from typing import Any

from gimbalctl.phase1_candidate_session import Phase1CandidateRequest

from phase1_candidate_evidence import Phase1CandidateEvidence


class Phase1CandidateOperation:
    """Own preflight, motion stop/settle, evidence and torque-release cleanup."""

    def __init__(self, state: Any, session_id: str, request: Phase1CandidateRequest, archive_root: Path) -> None:
        self.state = state
        self.session_id = session_id
        self.request = request
        self.archive_root = Path(archive_root)
        self.axis = request.axis
        self.owner: Any | None = None
        self.evidence: Phase1CandidateEvidence | None = None
        self._lock = threading.RLock()
        self._motion_started = False
        self._motion_admission_pending = False
        self._cancel_intent = False
        self._cancel_accepted = False
        self._cancelled_event: threading.Event | None = None
        self._finalizing = False
        self._stop_accepted = False
        self._cleanup_confirmed = False
        self._result: dict[str, object] | None = None
        self._motion_start: float | None = None
        self._path_id: str | None = None
        self._reference_generation: int | None = None
        self.encoder_source = ""
        self.encoder_sources_by_axis: dict[int, str] = {}
        self.reference_snapshots: dict[int, dict[str, Any]] = {}
        self._path_diagnostics: dict[str, Any] | None = None
        self.session_metadata: dict[str, object] = {}

    def run(self, cancelled: threading.Event) -> dict[str, object]:
        with self._lock:
            self._cancelled_event = cancelled
            if self._cancel_accepted:
                cancelled.set()
        reason: str | None = None
        try:
            self._pin_owner()
            self._prepare_evidence()
            self._capture_references()
            self._update_run_metadata()
            if cancelled.is_set() or self._cancellation_requested():
                reason = "cancelled_before_motion"
            else:
                self._start_motion(cancelled)
                reason = self._wait_motion(cancelled)
            if reason is None:
                self._wait_for_settle_cycles(cancelled)
        except Exception as error:  # Evidence and hardware faults become partial sessions.
            reason = f"{type(error).__name__}: {error}"
        finally:
            cleanup_error = self._controlled_cleanup(cancelled=cancelled)
        with self._lock:
            if reason is None and self._cancel_accepted:
                reason = "cancelled_after_controlled_stop"
            # Once archive finalization begins, a later cancel cannot revise
            # the already selected terminal outcome.
            self._finalizing = True
        if self.evidence is None:
            result = {"status": "failed", "reason": reason or "capture_setup_failed", "archive_sealed": False}
        elif reason is not None or cleanup_error is not None:
            message = "; ".join(value for value in (reason, cleanup_error) if value)
            try:
                result = self.evidence.fail_and_seal(
                    message or "candidate_failed",
                    cleanup_confirmed=self._cleanup_confirmed,
                    session_outcome=(
                        "cancelled"
                        if self._cancel_accepted and self._cleanup_confirmed
                        else "failed"
                    ),
                    cancel_requested=self._cancel_accepted or self._cancel_intent,
                )
            except Exception as error:
                result = {
                    "status": "failed",
                    "reason": f"{message}; archive_failure={type(error).__name__}: {error}",
                    "archive_directory": str(self.archive_root / "phase1-candidates" / self.session_id),
                    "archive_sealed": False,
                    "archive_complete": False,
                }
        else:
            try:
                assert self._motion_start is not None and self._path_id is not None
                assert self._reference_generation is not None
                moving_end = self._last_moving_f5_time()
                settle_bounds = self._settle_time_bounds()
                result = self.evidence.build_and_archive(
                    moving_start=self._motion_start,
                    moving_end=moving_end,
                    settle_start=settle_bounds[0],
                    settle_end=settle_bounds[1],
                    path_id=self._path_id,
                    reference_generation=self._reference_generation,
                    runtime_settled=True,
                )
            except Exception as error:
                try:
                    result = self.evidence.fail_and_seal(
                        f"evidence_build_or_archive_failed: {type(error).__name__}: {error}",
                        cleanup_confirmed=self._cleanup_confirmed,
                        cancel_requested=self._cancel_accepted or self._cancel_intent,
                    )
                except Exception as seal_error:
                    result = {
                        "status": "failed",
                        "reason": f"archive build/seal failed: {type(error).__name__}: {error}; "
                        f"{type(seal_error).__name__}: {seal_error}",
                        "archive_directory": str(self.archive_root / "phase1-candidates" / self.session_id),
                        "archive_sealed": False,
                        "archive_complete": False,
                    }
        if self._cleanup_confirmed:
            lease_released = self._release_lease_if_safe()
            result = {**result, "control_cleanup_confirmed": True}
            if not lease_released:
                result["control_lease_retained"] = True
            if (
                self._cancel_accepted
                and lease_released
                and result.get("archive_sealed") is True
                and result.get("session_outcome") == "cancelled"
            ):
                result["status"] = "cancelled"
            elif self._cancel_accepted:
                result["status"] = "failed"
                result["recovery_required"] = not lease_released or result.get("archive_sealed") is not True
                result["control_lease_retained"] = not lease_released
        else:
            result = {
                **result,
                "control_cleanup_confirmed": False,
                "control_lease_retained": True,
                "recovery_required": True,
                "session_outcome": "cleanup_unconfirmed",
            }
        self._result = result
        return result

    def cancel(self) -> str:
        """Request the planner's jerk-limited stop; completion is awaited by run()."""
        with self._lock:
            if self._finalizing:
                return "too_late_finalizing"
            self._cancel_intent = True
            if not self._motion_started:
                self._accept_cancel_request()
                return "cancelled_before_motion"
            if not self.state.motion_runtime.has_active_motion():
                self._accept_cancel_request()
                return "motion_already_settled"
            if self._stop_accepted:
                self._accept_cancel_request()
                return "stop_accepted"
            response = self.state.stop_planned_position(self.axis)
            if response.get("status") != "stopping":
                raise RuntimeError(f"planned stop was not accepted: {response}")
            self._stop_accepted = True
            self._accept_cancel_request()
            return "stop_accepted"

    def _accept_cancel_request(self) -> None:
        self._cancel_accepted = True
        if self._cancelled_event is not None:
            self._cancelled_event.set()

    def _pin_owner(self) -> None:
        state = self.state
        with state._motor_command_gate, state._experiment_lock:
            if state._experiment_session_id != self.session_id:
                raise RuntimeError("candidate lost its atomically acquired experiment lease")
            if getattr(state, "_stationary_encoder_capture_reserved", False):
                raise RuntimeError("stationary encoder capture already owns CAN polling")
            owner = getattr(state, "_can_owner", None)
            if owner is None or not owner.running:
                raise RuntimeError("the existing monolithic CAN owner is not running")
            if not state.motor_power.read().logical_on:
                raise RuntimeError("motor power GPIO17 must already be on")
            if state.motion_runtime.has_active_motion() or state._active_speed_nodes():
                raise RuntimeError("motion or speed lease is already active")
            if any(state.motion_runtime.has_reference(node_id) for node_id in (1, 2)):
                raise RuntimeError("both axes must be in speed mode before acquiring fresh references")
            with state._speed_generation_lock:
                enabled = dict(state._can_enabled_cache)
            if any(enabled.get(node_id) is not True for node_id in (1, 2)):
                raise RuntimeError("both CAN drives must already be confirmed enabled")
            feedback_axes = owner.encoder_feedback.metrics().axes
            encoder_sources: dict[int, str] = {}
            for axis in (1, 2):
                feedback_metrics = feedback_axes[axis]
                if feedback_metrics.auto_return_uncertain or feedback_metrics.auto_return_state not in {"disabled", "enabled"}:
                    raise RuntimeError(f"axis {axis} encoder source is not authoritatively configured")
                encoder_sources[axis] = "auto_return" if feedback_metrics.auto_return_state == "enabled" else "poll"
            self.owner = owner
            self.encoder_sources_by_axis = encoder_sources
            self.encoder_source = encoder_sources[self.axis]

    def _capture_references(self) -> None:
        for node_id in (1, 2):
            bounds = (-60.0, 60.0) if node_id == 1 else (None, None)
            result = self.state.capture_position_reference(
                node_id,
                minimum_angle_deg=bounds[0],
                maximum_angle_deg=bounds[1],
            )
            if isinstance(result, dict):
                self.reference_snapshots[node_id] = dict(result)
                self._update_run_metadata()
            if not isinstance(result, dict) or result.get("status") != "ok":
                raise RuntimeError(f"fresh axis {node_id} reference failed: {result}")
        configuration = self.state.motion_runtime.snapshot()
        self.session_metadata["motion_configuration_before_path"] = configuration
        if self.evidence is not None:
            self.evidence.update_session_metadata(self.session_metadata)

    def _update_run_metadata(self) -> None:
        identity = getattr(self.state, "runtime_identity", None)
        self.session_metadata.update(
            {
                "candidate_request": asdict(self.request),
                "signed_target_degrees": float(self.request.target_degrees),
                "requested_t_ref_seconds": float(self.request.t_ref_seconds),
                "requested_update_rate_hz": int(self.request.update_rate_hz),
                "axis_encoder_sources": {str(axis): source for axis, source in self.encoder_sources_by_axis.items()},
                "owner_instance_id": getattr(self.owner, "instance_id", None),
                "fresh_position_references": {
                    str(axis): dict(snapshot)
                    for axis, snapshot in self.reference_snapshots.items()
                },
                "runtime_identity": dict(identity) if isinstance(identity, dict) else None,
            }
        )
        if self.evidence is not None:
            self.evidence.update_session_metadata(self.session_metadata)

    def _prepare_evidence(self) -> None:
        if self.owner is None:
            raise RuntimeError("CAN owner was not pinned")
        self._update_run_metadata()
        evidence = Phase1CandidateEvidence(
            self.state,
            self.request,
            session_id=self.session_id,
            archive_root=self.archive_root,
            owner=self.owner,
            encoder_source=self.encoder_source,
            encoder_sources_by_axis=self.encoder_sources_by_axis,
            session_metadata=self.session_metadata,
        )
        self.evidence = evidence
        evidence.start()
        self._check_owner()

    def _start_motion(self, cancelled: threading.Event) -> None:
        state = self.state
        with self._lock:
            if cancelled.is_set() or self._cancel_intent:
                raise RuntimeError("candidate cancelled before motion admission")
            with state._motor_command_gate:
                if cancelled.is_set() or self._cancel_intent:
                    raise RuntimeError("candidate cancelled before motion admission")
                if state._experiment_session_id != self.session_id:
                    raise RuntimeError("candidate lease changed before motion start")
                if getattr(state, "_can_owner", None) is not self.owner:
                    raise RuntimeError("CAN owner changed before motion start")
                with state._position_setpoint_gate:
                    state.motion_runtime.set_update_rate(self.request.update_rate_hz)
                self._motion_start = time.monotonic()
                target = {1: 0.0, 2: 0.0}
                target[self.axis] = float(self.request.target_degrees)
                self._motion_admission_pending = True
                try:
                    result = state.set_planned_t_ref_path(
                        [target],
                        t_ref_seconds=float(self.request.t_ref_seconds),
                        update_rate_hz=self.request.update_rate_hz,
                        experiment_session_id=self.session_id,
                    )
                except Exception:
                    self._reconcile_motion_admission()
                    raise
                status = result.get("status") if isinstance(result, dict) else None
                path = result.get("path") if isinstance(result, dict) else None
                if status == "accepted":
                    # API admission is the linearization point. Keep the
                    # operation marked active before any path/evidence parsing
                    # can fail, so cleanup can always stop it.
                    self._motion_started = True
                    self._motion_admission_pending = False
                    self._path_id = path.get("path_id") if isinstance(path, dict) else None
                    if not self._path_id:
                        self._reconcile_motion_admission()
                    if not self._path_id:
                        raise RuntimeError("planner accepted motion without a verifiable path identity")
                    self._path_diagnostics = dict(path) if isinstance(path, dict) else None
                    self.session_metadata["accepted_path"] = dict(path) if isinstance(path, dict) else None
                    self.session_metadata["path_definition_relative_degrees"] = {
                        "pan": float(target[1]),
                        "tilt": float(target[2]),
                    }
                    self.session_metadata["derived_planned_duration_seconds"] = (
                        path.get("duration_seconds") if isinstance(path, dict) else None
                    )
                    if self.evidence is not None:
                        self.evidence.update_session_metadata(self.session_metadata)
                elif status == "already_at_target":
                    self._motion_admission_pending = False
                    raise RuntimeError("fresh reference produced no movement")
                else:
                    self._reconcile_motion_admission()
                    raise RuntimeError(f"planner did not confirm path admission: {result}")
        if not self._path_id:
            self._path_id = self._wait_for_path_id()
        assert self.evidence is not None and self.evidence.cursors is not None
        self._reference_generation = self._wait_for_f5_generation(cancelled)

    def _wait_for_f5_generation(self, cancelled: threading.Event) -> int:
        assert self.evidence is not None and self.evidence.cursors is not None
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self._check_owner()
            self.evidence.assert_healthy()
            rows = self.state.motion_runtime.trace_snapshot(
                self.axis,
                after_sequence=self.evidence.cursors.f5_sequence,
                limit=8,
            )["samples"]
            generations = [
                row.get("generation") for row in rows
                if row.get("path_id") == self._path_id
                and isinstance(row.get("generation"), int)
                and not isinstance(row.get("generation"), bool)
            ]
            if generations:
                return int(generations[-1])
            if cancelled.is_set():
                raise RuntimeError("candidate cancelled before its first F5 receipt")
            time.sleep(0.01)
        raise RuntimeError("planner path has no F5 receipt generation")

    def _wait_for_path_id(self) -> str:
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            self._check_owner()
            path = self.state.motion_runtime.snapshot().get("coordinated_path")
            if isinstance(path, dict) and path.get("path_id"):
                return str(path["path_id"])
            time.sleep(0.01)
        raise RuntimeError("planner did not publish a path identity")

    def _wait_motion(self, cancelled: threading.Event) -> str | None:
        deadline = time.monotonic() + max(30.0, float(self.request.t_ref_seconds) * 4.0)
        while time.monotonic() < deadline:
            self._check_owner()
            if cancelled.is_set() or self._cancellation_requested():
                self.cancel()
                self._wait_until_settled(deadline=time.monotonic() + 30.0)
                return (
                    "cancelled_after_controlled_stop"
                    if cancelled.is_set()
                    else "stop_retry_after_rejected_cancel"
                )
            snapshot = self.state.motion_runtime.snapshot()
            axis = snapshot["axes"][str(self.axis)]
            if axis.get("state") == "fault":
                self.cancel()
                self._wait_until_settled(deadline=time.monotonic() + 30.0)
                return f"motion_fault: {axis.get('write_error') or 'axis fault'}"
            self.evidence.assert_healthy()
            if not self.state.motion_runtime.has_active_motion():
                if axis.get("state") != "settled":
                    return f"motion_ended_without_settled_state: {axis.get('state')}"
                if not axis.get("position_accuracy_within_tolerance"):
                    return "endpoint_encoder_accuracy_not_confirmed"
                return None
            time.sleep(0.01)
        self.cancel()
        self._wait_until_settled(deadline=time.monotonic() + 30.0)
        return "candidate_motion_timeout"

    def _wait_until_settled(self, *, deadline: float) -> None:
        while time.monotonic() < deadline:
            self._check_owner()
            if not self.state.motion_runtime.has_active_motion():
                state = self.state.motion_runtime.state_for_axis(self.axis)
                if state in {"settled", "ready"}:
                    return
                if state == "fault":
                    raise RuntimeError("motion runtime faulted before stop completion")
            time.sleep(0.01)
        raise RuntimeError("planner stop was accepted but did not reach settled state")

    def _wait_for_settle_cycles(self, cancelled: threading.Event) -> None:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            self._check_owner()
            if cancelled.is_set():
                raise RuntimeError("cancelled while collecting post-motion settle cycles")
            self.evidence.assert_healthy()
            cycles = self.state.motion_runtime.feedback_cycle_snapshot(self.axis)
            recent = [
                row for row in cycles["cycles"]
                if int(row.get("read_cycle_id", 0)) > self.evidence.cursors.cycle_id
                if row.get("status") == "complete"
                and row.get("encoder_received_monotonic_ns") is not None
                and row.get("speed_received_monotonic_ns") is not None
            ]
            if len(recent) >= 3:
                return
            time.sleep(0.02)
        raise RuntimeError("fresh post-motion 0x31/0x32 paired settle cycles were not observed")

    def _last_moving_f5_time(self) -> float:
        assert self._path_id is not None
        rows = self.state.motion_runtime.trace_snapshot(self.axis, limit=2048)["samples"]
        times = [
            float(row.get("write_completed_monotonic_seconds") or row.get("attempt_completed_monotonic_seconds"))
            for row in rows
            if row.get("path_id") == self._path_id
            and row.get("write_status") == "success"
            and row.get("hold") is not True
            and float(row.get("velocity_degrees_per_second", 0.0)) != 0.0
            and (row.get("write_completed_monotonic_seconds") is not None
                 or row.get("attempt_completed_monotonic_seconds") is not None)
        ]
        if not times:
            raise RuntimeError("candidate has no successful moving F5 receipts")
        return max(times)

    def _settle_time_bounds(self) -> tuple[float, float]:
        assert self.evidence is not None and self.evidence.cursors is not None
        cycles = self.state.motion_runtime.feedback_cycle_snapshot(
            self.axis,
            after_read_cycle_id=self.evidence.cursors.cycle_id,
            limit=8192,
        )["cycles"]
        times = [
            int(row[key]) / 1_000_000_000
            for row in cycles if row.get("status") == "complete"
            for key in ("cycle_started_monotonic_ns",)
            if row.get(key) is not None
        ]
        if len(times) < 3:
            raise RuntimeError("paired settle cycle timestamps are incomplete")
        return min(times[-3:]), max(times[-3:])

    def _check_owner(self) -> None:
        if self.owner is None or getattr(self.state, "_can_owner", None) is not self.owner:
            raise RuntimeError("monolithic CAN owner identity changed during candidate")
        if not self.owner.running:
            raise RuntimeError("monolithic CAN owner stopped during candidate")

    def _cancellation_requested(self) -> bool:
        with self._lock:
            return self._cancel_intent

    def _reconcile_motion_admission(self) -> None:
        snapshot = self.state.motion_runtime.snapshot()
        path = snapshot.get("coordinated_path") if isinstance(snapshot, dict) else None
        path_id = path.get("path_id") if isinstance(path, dict) else None
        if path_id:
            self._path_id = str(path_id)
        axes = snapshot.get("axes") if isinstance(snapshot, dict) else None
        axis = axes.get(str(self.axis)) if isinstance(axes, dict) else None
        axis_state = axis.get("state") if isinstance(axis, dict) else None
        if self.state.motion_runtime.has_active_motion() or axis_state in {
            "moving", "stopping", "settling", "fault"
        }:
            self._motion_started = True
        self._motion_admission_pending = False

    def _controlled_cleanup(self, *, cancelled: threading.Event) -> str | None:
        failure: str | None = None
        try:
            if self._motion_admission_pending:
                try:
                    self._reconcile_motion_admission()
                except Exception as error:
                    failure = f"motion_admission_reconciliation_failed: {type(error).__name__}: {error}"
                if self._motion_admission_pending:
                    failure = failure or "motion_admission_remains_unconfirmed"
            if self._motion_started and not self.state.motion_runtime.has_active_motion():
                settled_state = self.state.motion_runtime.state_for_axis(self.axis)
                if settled_state not in {"settled", "ready"}:
                    failure = failure or f"motion_terminal_state_unconfirmed: {settled_state}"
            if self._motion_started and self.state.motion_runtime.has_active_motion():
                try:
                    self.cancel()
                except Exception as error:
                    failure = failure or f"stop_request_failed: {type(error).__name__}: {error}"
                try:
                    self._wait_until_settled(deadline=time.monotonic() + 30.0)
                except Exception as error:
                    failure = failure or f"stop_completion_unconfirmed: {type(error).__name__}: {error}"
            if failure is None:
                self._release_references_and_disable()
                self._cleanup_confirmed = True
        except Exception as error:
            failure = f"cleanup_failed: {type(error).__name__}: {error}"
        return failure

    def _release_references_and_disable(self) -> None:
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

    def _release_lease_if_safe(self) -> bool:
        if not self._cleanup_confirmed or self.state.motion_runtime.has_active_motion():
            return False
        if any(self.state.motion_runtime.has_reference(node_id) for node_id in (1, 2)):
            return False
        with self.state._speed_generation_lock:
            disabled = all(self.state._can_enabled_cache.get(node_id) is False for node_id in (1, 2))
        if not disabled:
            return False
        state = self.state
        with state._motor_command_gate, state._experiment_lock:
            if state._experiment_session_id == self.session_id:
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
            return False
