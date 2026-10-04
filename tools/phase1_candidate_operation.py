"""Execute one leased Phase 1 candidate through the existing CAN owner."""

from __future__ import annotations

from dataclasses import asdict
from pathlib import Path
import threading
import time
from collections.abc import Mapping

from gimbalctl.phase1_candidate_control import CandidateOwnerBinding, Phase1CandidateControlPort
from gimbalctl.phase1_candidate_session import Phase1CandidateRequest

from phase1_candidate_cleanup import Phase1CandidateCleanup
from phase1_candidate_evidence import Phase1CandidateEvidence
from phase1_candidate_feedback import Phase1CandidateFeedback


class Phase1CandidateOperation:
    """Own preflight, motion stop/settle, evidence and torque-release cleanup."""

    def __init__(
        self,
        control: Phase1CandidateControlPort,
        session_id: str,
        request: Phase1CandidateRequest,
        archive_root: Path,
    ) -> None:
        self.control = control
        self.session_id = session_id
        self.request = request
        self.archive_root = Path(archive_root)
        self.axis = request.axis
        self.feedback = Phase1CandidateFeedback(control, self.axis)
        self.cleanup = Phase1CandidateCleanup(control, session_id)
        self.owner: CandidateOwnerBinding | None = None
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
        self.reference_snapshots: dict[int, dict[str, object]] = {}
        self._path_diagnostics: dict[str, object] | None = None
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
            if not self.control.has_active_motion():
                self._accept_cancel_request()
                return "motion_already_settled"
            if self._stop_accepted:
                self._accept_cancel_request()
                return "stop_accepted"
            response = self.control.request_stop(self.axis)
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
        self.owner = self.control.pin_owner(self.session_id)
        self.encoder_sources_by_axis = dict(self.owner.encoder_sources_by_axis)
        self.encoder_source = self.encoder_sources_by_axis[self.axis]

    def _capture_references(self) -> None:
        for node_id in (1, 2):
            bounds = (-60.0, 60.0) if node_id == 1 else (None, None)
            result = self.control.capture_position_reference(
                node_id,
                minimum_angle_deg=bounds[0],
                maximum_angle_deg=bounds[1],
            )
            if isinstance(result, dict):
                self.reference_snapshots[node_id] = dict(result)
                self._update_run_metadata()
            if not isinstance(result, dict) or result.get("status") != "ok":
                raise RuntimeError(f"fresh axis {node_id} reference failed: {result}")
        configuration = self.control.motion_snapshot()
        self.session_metadata["motion_configuration_before_path"] = dict(configuration)
        if self.evidence is not None:
            self.evidence.update_session_metadata(self.session_metadata)

    def _update_run_metadata(self) -> None:
        identity = self.control.runtime_identity()
        self.session_metadata.update(
            {
                "candidate_request": asdict(self.request),
                "signed_target_degrees": float(self.request.target_degrees),
                "requested_t_ref_seconds": float(self.request.t_ref_seconds),
                "requested_update_rate_hz": int(self.request.update_rate_hz),
                "axis_encoder_sources": {str(axis): source for axis, source in self.encoder_sources_by_axis.items()},
                "owner_instance_id": None if self.owner is None else self.owner.instance_id,
                "fresh_position_references": {
                    str(axis): dict(snapshot)
                    for axis, snapshot in self.reference_snapshots.items()
                },
                "runtime_identity": dict(identity) if identity is not None else None,
            }
        )
        if self.evidence is not None:
            self.evidence.update_session_metadata(self.session_metadata)

    def _prepare_evidence(self) -> None:
        if self.owner is None:
            raise RuntimeError("CAN owner was not pinned")
        self._update_run_metadata()
        evidence = Phase1CandidateEvidence(
            self.control,
            self.request,
            session_id=self.session_id,
            archive_root=self.archive_root,
            owner_instance_id=self.owner.instance_id,
            encoder_source=self.encoder_source,
            encoder_sources_by_axis=self.encoder_sources_by_axis,
            session_metadata=self.session_metadata,
        )
        self.evidence = evidence
        evidence.start()
        self._check_owner()

    def _start_motion(self, cancelled: threading.Event) -> None:
        with self._lock:
            if cancelled.is_set() or self._cancel_intent:
                raise RuntimeError("candidate cancelled before motion admission")
            if cancelled.is_set() or self._cancel_intent:
                raise RuntimeError("candidate cancelled before motion admission")
            if self.owner is None:
                raise RuntimeError("CAN owner is not pinned")
            self._motion_start = time.monotonic()
            target = {1: 0.0, 2: 0.0}
            target[self.axis] = float(self.request.target_degrees)
            self._motion_admission_pending = True
            try:
                result = self.control.start_path(
                    self.session_id,
                    self.owner.instance_id,
                    [target],
                    t_ref_seconds=float(self.request.t_ref_seconds),
                    update_rate_hz=self.request.update_rate_hz,
                )
            except Exception:
                self._reconcile_motion_admission()
                raise
            status = result.get("status")
            raw_path = result.get("path")
            path = raw_path if isinstance(raw_path, Mapping) else None
            if status == "accepted":
                # Admission is the linearization point. Mark the path active
                # before parsing evidence so cleanup can always stop it.
                self._motion_started = True
                self._motion_admission_pending = False
                self._path_id = path.get("path_id") if path else None
                if not self._path_id:
                    self._reconcile_motion_admission()
                if not self._path_id:
                    raise RuntimeError("planner accepted motion without a verifiable path identity")
                self._path_diagnostics = dict(path) if path else None
                self.session_metadata["accepted_path"] = dict(path) if path else None
                self.session_metadata["path_definition_relative_degrees"] = {
                    "pan": float(target[1]),
                    "tilt": float(target[2]),
                }
                self.session_metadata["derived_planned_duration_seconds"] = (
                    path.get("duration_seconds") if path else None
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
        assert self.evidence is not None
        return self.feedback.wait_for_f5_generation(
            owner_instance_id=self.owner.instance_id if self.owner is not None else "",
            evidence=self.evidence,
            path_id=self._path_id,
            cancelled=cancelled,
        )

    def _wait_for_path_id(self) -> str:
        return self.feedback.wait_for_path_id(self.owner.instance_id if self.owner is not None else "")

    def _wait_motion(self, cancelled: threading.Event) -> str | None:
        assert self.evidence is not None
        return self.feedback.wait_motion(
            owner_instance_id=self.owner.instance_id if self.owner is not None else "",
            path_id=self._path_id,
            evidence=self.evidence,
            cancelled=cancelled,
            cancellation_requested=self._cancellation_requested,
            request_stop=self.cancel,
            wait_until_settled=self._wait_until_settled,
            t_ref_seconds=float(self.request.t_ref_seconds),
        )

    def _wait_until_settled(self, *, deadline: float) -> None:
        self.feedback.wait_until_settled(
            owner_instance_id=self.owner.instance_id if self.owner is not None else "",
            deadline=deadline,
        )

    def _wait_for_settle_cycles(self, cancelled: threading.Event) -> None:
        assert self.evidence is not None
        self.feedback.wait_for_settle_cycles(
            owner_instance_id=self.owner.instance_id if self.owner is not None else "",
            evidence=self.evidence,
            cancelled=cancelled,
        )

    def _last_moving_f5_time(self) -> float:
        return self.feedback.last_moving_f5_time(self._path_id)

    def _settle_time_bounds(self) -> tuple[float, float]:
        return self.feedback.settle_time_bounds(self.evidence)

    def _check_owner(self) -> None:
        self.feedback.check_owner(self.owner.instance_id if self.owner is not None else "")

    def _cancellation_requested(self) -> bool:
        with self._lock:
            return self._cancel_intent

    def _reconcile_motion_admission(self) -> None:
        snapshot = self.control.motion_snapshot()
        raw_path = snapshot.get("coordinated_path")
        path = raw_path if isinstance(raw_path, Mapping) else None
        path_id = path.get("path_id") if path else None
        if path_id:
            self._path_id = str(path_id)
        axes = snapshot.get("axes")
        axis_snapshot = axes.get(str(self.axis)) if isinstance(axes, Mapping) else None
        axis_state = axis_snapshot.get("state") if isinstance(axis_snapshot, Mapping) else None
        if self.control.has_active_motion() or axis_state in {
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
            if self._motion_started and not self.control.has_active_motion():
                settled_state = self.control.axis_state(self.axis)
                if settled_state not in {"settled", "ready"}:
                    failure = failure or f"motion_terminal_state_unconfirmed: {settled_state}"
            if self._motion_started and self.control.has_active_motion():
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
        self.cleanup.release_references_and_disable()

    def _release_lease_if_safe(self) -> bool:
        return self.cleanup.release_lease_if_safe(cleanup_confirmed=self._cleanup_confirmed)
