"""Single-session owner and lifecycle composition for Phase 1 study stages."""

from __future__ import annotations

from dataclasses import asdict
from pathlib import Path
import threading
import time
import uuid
import math

from gimbalctl.phase1_study_application import Phase1StudyApplication, Phase1StudySessionSnapshot
from gimbalctl.phase1_study_coordinator_contracts import Phase1StudyPlan, StudyStage
from gimbalctl.phase1_study_control import Phase1StudyControlPort
from gimbalctl.phase1_study_archive import ClockAnchor
from gimbalctl.phase1_study_archive_reader import read_phase1_archive
from gimbalctl.monolithic_can_owner_control import CanOwnerBinding
from gimbalctl.phase1_study_path import Phase1StudyPath

from phase1_rate_trial_port import Phase1RateTrialPort
from phase1_study_candidate_port import Phase1StudyCandidatePort


class Phase1StudyService:
    """Admit one study lease and share its stage, archive, and cancel lifecycle."""

    def __init__(self, control: Phase1StudyControlPort, *, archive_root: Path) -> None:
        self.control = control
        self.archive_root = Path(archive_root)
        self._lock = threading.RLock()
        self._session: Phase1StudyApplication | None = None
        self._binding: CanOwnerBinding | None = None
        self._power_cut_sessions: set[str] = set()
        self._power_cut_events_recorded: set[str] = set()

    def start(
        self,
        path: Phase1StudyPath,
        *,
        stage: StudyStage = StudyStage.RATE_QUALIFICATION_ONLY,
    ) -> dict[str, object]:
        if not isinstance(path, Phase1StudyPath):
            raise TypeError("a validated Phase1StudyPath is required")
        if not isinstance(stage, StudyStage):
            raise TypeError("stage must be a StudyStage")
        if not any(point.pan_degrees for point in path.waypoints) or not any(
            point.tilt_degrees for point in path.waypoints
        ):
            raise ValueError("rate qualification path must exercise both Pan and Tilt")
        with self._lock:
            if self._session is not None and self._session.status().worker_running:
                raise RuntimeError("a Phase 1 study session is already running")
            session_id = f"phase1-rate-{uuid.uuid4().hex}"
            self.control.reserve_study(session_id)
            try:
                binding = self.control.pin_study_owner(session_id)
                source = self.control.encoder_feedback_source(binding.instance_id)
                if source is None:
                    raise RuntimeError("pinned CAN owner has no live Encoder feedback source")
                points = path.round_trip_waypoints
                planner_waypoints = [
                    {1: point.pan_degrees, 2: point.tilt_degrees}
                    for point in points[1:]
                ]
                planner_metrics = self.control.planner_path_metrics(planner_waypoints)
                path_length = planner_metrics.curve_length_radians
                if path_length <= 0:
                    raise ValueError("study route must have nonzero runtime planner curve length")
                planner_minimum = planner_metrics.minimum_duration_seconds
                segment_fractions = planner_metrics.segment_duration_fractions
                if planner_minimum <= 0:
                    raise RuntimeError("configured planner returned a non-positive path minimum")
                if len(segment_fractions) != 2 * len(path.waypoints) or not math.isclose(
                    math.fsum(segment_fractions), 1.0, rel_tol=1e-9, abs_tol=1e-9
                ):
                    raise RuntimeError("configured planner returned invalid segment duration fractions")
                plan = Phase1StudyPlan(
                    planner_minimum,
                    path_length,
                    segment_fractions,
                    path,
                    stage=stage,
                )
                candidate_port = (
                    Phase1StudyCandidatePort(self.control, session_id, binding, path)
                    if stage is StudyStage.RATE_AND_T_REF_SEARCH
                    else None
                )
                application = Phase1StudyApplication(
                    plan=plan,
                    rate_port=Phase1RateTrialPort(self.control, session_id, binding),
                    candidate_port=candidate_port,
                    archive_root=self.archive_root,
                    session_id=session_id,
                    current_feedback=lambda: self.control.encoder_feedback_source(binding.instance_id),
                    cleanup_confirmed=lambda: self._cleanup_session(session_id),
                    # The cancellable trial handle owns the one controlled
                    # stop request; a second application callback here would
                    # issue a duplicate stop against the same path.
                    cancel_active=None,
                    clock_anchor=ClockAnchor.capture(),
                    expected_encoder_source=binding.encoder_sources_by_axis,
                )
            except Exception:
                self.control.abandon_study_reservation(session_id)
                raise
            self._binding = binding
            self._session = application
            snapshot = application.start()
            if snapshot.state.value == "failed" and not snapshot.worker_running:
                if not self._cleanup_session(session_id):
                    raise RuntimeError(
                        "study worker failed to start and controller cleanup is unconfirmed; "
                        "the study lease remains held"
                    )
                with self._lock:
                    self._session = None
                raise RuntimeError(snapshot.error or "study worker failed to start")
            return {"status": "accepted", "session": _snapshot_dict(snapshot)}

    def cancel(self, session_id: str | None = None) -> dict[str, object]:
        with self._lock:
            session = self._session
            if session is None:
                raise RuntimeError("there is no Phase 1 study session")
            if session_id is not None and session_id != session.session_id:
                raise RuntimeError("session_id does not match the active study")
        return {"status": "ok", "session": _snapshot_dict(session.cancel())}

    def prepare_power_off(self, *, timeout_seconds: float) -> dict[str, object] | None:
        """Cancel and join a study without holding the API's CAN command gate."""
        with self._lock:
            session = self._session
            if session is None:
                return None
            session_id = session.session_id
        deadline = time.monotonic() + max(0.0, timeout_seconds)
        cancel_error = None
        if session.status().worker_running:
            cancel_errors: list[str] = []

            def request_cancel() -> None:
                try:
                    session.cancel()
                except Exception as error:
                    cancel_errors.append(f"{type(error).__name__}: {error}")

            cancel_thread = threading.Thread(
                target=request_cancel, name="phase1-power-off-cancel", daemon=True
            )
            cancel_thread.start()
            cancel_thread.join(max(0.0, deadline - time.monotonic()))
            snapshot = session.wait(timeout_seconds=max(0.0, deadline - time.monotonic()))
            if cancel_errors:
                cancel_error = cancel_errors[0]
            elif cancel_thread.is_alive():
                cancel_error = "cancellation callback exceeded the power-off coordination timeout"
        else:
            snapshot = session.status()
        return {
            "session_id": session_id,
            "session": _snapshot_dict(snapshot),
            "cancel_error": cancel_error,
        }

    def confirm_power_cut(
        self,
        session_id: str,
        *,
        timeout_seconds: float = 5.0,
        pre_cut_can_results: object = None,
    ) -> dict[str, object]:
        """Resolve a timed-out trial after GPIO17 readback proves isolation."""
        self._validate_session_id(session_id)
        with self._lock:
            session = self._session
            if session is None or session.session_id != session_id:
                return {"status": "no_active_session", "lease_retained": self._binding is not None}
            if self._binding is None:
                return {"status": "already_released", "lease_retained": False}
            if not self.control.motor_power_is_off():
                raise RuntimeError("cannot resolve study lease without GPIO17-off readback")
            self._power_cut_sessions.add(session_id)
            record_fallback = session_id not in self._power_cut_events_recorded
            self._power_cut_events_recorded.add(session_id)
            if record_fallback:
                try:
                    # Serialize this append against _cleanup_session: once its
                    # fallback lease release succeeds, the app may seal the
                    # archive immediately.
                    normalized_can_results = None
                    if isinstance(pre_cut_can_results, list) and all(
                        isinstance(row, dict) for row in pre_cut_can_results
                    ):
                        normalized_can_results = pre_cut_can_results
                    session.record_power_cut_cleanup_fallback(normalized_can_results)
                except Exception:
                    self._power_cut_events_recorded.discard(session_id)
                    raise
        session.wait(timeout_seconds=timeout_seconds)
        with self._lock:
            terminal = not session.status().worker_running
        if terminal:
            recovered = self._cleanup_session(session_id)
            snapshot = session.status()
            if recovered and snapshot.state.value == "finalization_pending":
                snapshot = session.retry_finalization()
            else:
                snapshot = session.status()
        else:
            recovered = False
            snapshot = session.status()
        return {
            "status": "resolved" if recovered else "pending_worker",
            "session": _snapshot_dict(snapshot),
            "lease_retained": self._binding is not None,
        }

    def recover_cleanup(self, session_id: str) -> dict[str, object]:
        """Retry safe hardware cleanup and any pending archive finalization."""
        with self._lock:
            session = self._session
            if session is None or session.session_id != session_id:
                raise RuntimeError("session_id does not match the retained Phase 1 study")
            if session.status().worker_running:
                raise RuntimeError("wait for the active study worker before cleanup recovery")
            needs_cleanup = self._binding is not None
            # Keep session admission serialized until hardware cleanup and
            # archive retry are both resolved. Otherwise a replacement study
            # could overwrite the retained application while it is sealing.
            recovered = self._cleanup_session(session_id) if needs_cleanup else True
            archive_sealed: bool | None = None
            if recovered:
                snapshot = session.status()
                if snapshot.state.value == "finalization_pending":
                    snapshot = session.retry_finalization()
                if snapshot.state.value == "finalization_pending":
                    archive_sealed = False
                elif snapshot.finalization is not None:
                    archive_sealed = snapshot.finalization.sealed
                else:
                    archive_sealed = snapshot.state.value in {"completed", "cancelled", "failed"}
            retained = self._binding is not None
            complete = recovered and archive_sealed is not False
            return {
                "status": "ok" if complete else "incomplete",
                "cleanup_recovered": recovered,
                "archive_sealed": archive_sealed,
                "lease_retained": retained,
            }

    def snapshot(self) -> dict[str, object]:
        with self._lock:
            session = self._session
            lease_retained = self._binding is not None
        experiment = None if session is None else _snapshot_dict(session.status())
        if experiment is not None:
            experiment["owner_lease_retained"] = lease_retained
            experiment["cleanup_recovery_available"] = (
                not experiment["worker_running"]
                and (lease_retained or experiment["state"] == "finalization_pending")
            )
        return {"status": "ok", "experiment": experiment}

    def owner_close_blocked(self) -> bool:
        """Keep the monolithic owner alive while a study worker or lease remains."""
        with self._lock:
            if self._binding is not None:
                return True
            session = self._session
        return session is not None and session.status().worker_running

    def read_archive(self, session_id: str) -> dict[str, object]:
        self._validate_session_id(session_id)
        directory = self.archive_root / "encoder-evidence" / session_id
        evidence_root = self.archive_root / "encoder-evidence"
        root = evidence_root.resolve()
        if evidence_root.is_symlink() or directory.is_symlink():
            raise ValueError("session archive may not be a symlink")
        if directory.resolve(strict=False).parent != root:
            raise ValueError("session archive path escaped the evidence root")
        diagnostics: list[dict[str, object]] = []
        manifest, _rows, line_counts, malformed, integrity = read_phase1_archive(
            directory, diagnostics, include_rows=False
        )
        if manifest is None:
            raise FileNotFoundError(f"Phase 1 archive is unavailable: {session_id}")
        return {
            "status": "ok",
            "session_id": session_id,
            "manifest": manifest,
            "integrity": integrity,
            "line_counts": line_counts,
            "malformed_counts": malformed,
            "diagnostics": diagnostics,
        }

    def archive_artifact_path(self, session_id: str, name: str) -> Path:
        if name not in {"manifest.json", "events.jsonl", "samples.jsonl", "SHA256SUMS"}:
            raise ValueError("archive artifact name is not supported")
        self._validate_session_id(session_id)
        root = self.archive_root / "encoder-evidence"
        directory = root / session_id
        if root.is_symlink() or directory.is_symlink():
            raise ValueError("session archive and artifacts may not be symlinks")
        resolved_root = root.resolve()
        artifact = directory / name
        if artifact.resolve(strict=False).parent != resolved_root / session_id:
            raise ValueError("session archive artifact path escaped its session directory")
        if artifact.is_symlink() or not artifact.is_file():
            raise FileNotFoundError(f"Phase 1 archive artifact is unavailable: {name}")
        return artifact

    @staticmethod
    def _validate_session_id(session_id: str) -> None:
        if (not isinstance(session_id, str) or not session_id.startswith("phase1-rate-")
                or len(session_id) > 128 or any(char not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-" for char in session_id)):
            raise ValueError("session_id is not a Phase 1 rate-study ID")

    def close(self, *, timeout_seconds: float) -> bool:
        with self._lock:
            session = self._session
            lease_retained = self._binding is not None
        if session is None:
            return not lease_retained
        if not session.status().worker_running:
            return not lease_retained
        try:
            session.cancel()
        finally:
            terminal = session.wait(timeout_seconds=timeout_seconds)
        with self._lock:
            lease_retained = self._binding is not None
        return not terminal.worker_running and not lease_retained

    def _cancel_motion(self) -> None:
        if not self.control.has_active_motion():
            return
        result = self.control.request_stop(1)
        if result.get("status") != "stopping":
            raise RuntimeError(f"study stop was not accepted: {result}")

    def _cleanup_session(self, session_id: str) -> bool:
        with self._lock:
            if self._binding is None:
                return True
            power_cut = session_id in self._power_cut_sessions
            if power_cut and self.control.motor_power_is_off():
                released = self.control.release_study_lease_after_power_cut(session_id)
                if released:
                    self._binding = None
                    self._power_cut_sessions.discard(session_id)
                    self._power_cut_events_recorded.discard(session_id)
                return released
        errors: list[str] = []
        if self.control.has_active_motion():
            try:
                self._cancel_motion()
                deadline = time.monotonic() + 30.0
                while self.control.has_active_motion() and time.monotonic() < deadline:
                    time.sleep(0.01)
                if self.control.has_active_motion():
                    errors.append("planned motion did not settle after controlled stop")
            except Exception as error:
                errors.append(f"stop: {type(error).__name__}: {error}")
            if self.control.has_active_motion():
                return False
        for axis in (1, 2):
            try:
                if self.control.has_reference(axis):
                    released = self.control.release_position_reference(axis)
                    if released.get("status") != "ok" or self.control.has_reference(axis):
                        errors.append(f"axis {axis} position reference did not release")
            except Exception as error:
                errors.append(f"axis {axis} reference: {type(error).__name__}: {error}")
        for axis in (1, 2):
            try:
                result = self.control.set_can_enabled(axis, False)
                if result.get("status") != "ok" or result.get("enabled") is not False:
                    errors.append(f"axis {axis} torque release was not confirmed")
                elif not self.control.can_enable_confirmed(axis, False):
                    errors.append(f"axis {axis} disabled readback was not confirmed")
            except Exception as error:
                errors.append(f"axis {axis} torque release: {type(error).__name__}: {error}")
        if errors:
            return False
        released = self.control.release_study_lease_if_safe(session_id, cleanup_confirmed=True)
        if released:
            with self._lock:
                self._binding = None
        return released


def _snapshot_dict(snapshot: Phase1StudySessionSnapshot) -> dict[str, object]:
    result = asdict(snapshot)
    result["state"] = snapshot.state.value
    result["archive_directory"] = None if snapshot.archive_directory is None else str(snapshot.archive_directory)
    return result
