"""Session lifecycle for the offline Phase 1 study workflow.

This application composes the pure coordinator and evidence session. Hardware
adapters are injected through the existing typed ports; this module owns no
CAN transport, HTTP surface, or controller state.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import StrEnum
from pathlib import Path
import threading
from typing import Callable, Mapping, Sequence

from gimbalctl.phase1.archive.store import ClockAnchor
from gimbalctl.phase1.coordinator import Phase1StudyCoordinator
from gimbalctl.phase1.coordinator_contracts import (
    MotionCandidateRequest,
    Phase1StudyPlan,
    Phase1StudyResult,
    RateTrialPortResult,
    RateTrialRequest,
    StudyOutcome,
    StudyStage,
)
from gimbalctl.phase1.evidence.session import (
    Phase1StudyEvidenceFinalization,
    Phase1StudyEvidenceSession,
    Phase1StudyEvidenceSnapshot,
)
from gimbalctl.phase1.encoder.capture import EncoderSampleWindowSource
from gimbalctl.phase1.session_recorder import Phase1StudySessionRecorder
from gimbalctl.phase1.session_ports import (
    CancellableCandidatePort,
    CancellableRatePort,
    MotionCandidateOperationPort,
    RateTrialOperationPort,
)


class Phase1StudySessionState(StrEnum):
    CREATED = "created"
    RUNNING = "running"
    CANCELLING = "cancelling"
    FINALIZING = "finalizing"
    COMPLETED = "completed"
    CANCELLED = "cancelled"
    FAILED = "failed"
    FINALIZATION_PENDING = "finalization_pending"


@dataclass(frozen=True, slots=True)
class Phase1StudySessionSnapshot:
    session_id: str
    state: Phase1StudySessionState
    started: bool
    cancellation_requested: bool
    worker_running: bool
    archive_directory: Path | None
    rate_trials_started: int
    candidate_runs_started: int
    current_rate_trial: RateTrialRequest | None
    current_candidate: MotionCandidateRequest | None
    result: Phase1StudyResult | None
    error: str | None
    evidence: Phase1StudyEvidenceSnapshot | None
    finalization: Phase1StudyEvidenceFinalization | None


# One finished trial persists its whole raw batch (tens of thousands of F5,
# Encoder, speed and read-cycle rows) while the live capture worker keeps
# appending without backpressure. The queue must hold the batch so the
# non-blocking capture appends are never starved into ArchiveQueueFull.
ARCHIVE_QUEUE_CAPACITY = 32768


class Phase1StudyApplication:
    """Own one asynchronous study session and its append-only evidence archive.

    ``cleanup_confirmed`` is called after the coordinator stops issuing work
    and before capture/archive finalization. A real adapter must make this a
    verified controller cleanup result; offline callers can inject a fake.
    Port adapters admit work through a short start method that returns a
    cancellable handle. Cancellation is linearized with that admission, then
    interrupts the registered handle exactly once while its result wait runs
    outside the dispatch gate.
    """

    def __init__(
        self,
        *,
        plan: Phase1StudyPlan,
        rate_port: RateTrialOperationPort,
        candidate_port: MotionCandidateOperationPort | None = None,
        archive_root: Path,
        session_id: str,
        current_feedback: Callable[[], EncoderSampleWindowSource | None],
        cleanup_confirmed: Callable[[], bool],
        cancel_active: Callable[[], None] | None = None,
        queue_capacity: int = ARCHIVE_QUEUE_CAPACITY,
        clock_anchor: ClockAnchor | None = None,
        expected_encoder_source: Mapping[int, str] | None = None,
    ) -> None:
        self.plan = plan
        if plan.stage is StudyStage.RATE_AND_T_REF_SEARCH and candidate_port is None:
            raise ValueError("rate-and-T_ref application requires a candidate operation port")
        if plan.stage is StudyStage.RATE_QUALIFICATION_ONLY and candidate_port is not None:
            raise ValueError("rate-only application must not receive a candidate operation port")
        self.session_id = session_id
        self._cancel_event = threading.Event()
        self._cancel_callback_done = threading.Event()
        self._cancel_callback_done.set()
        self._dispatch_lock = threading.Lock()
        self._lock = threading.RLock()
        self._cancel_active = cancel_active
        self._cleanup_confirmed = cleanup_confirmed
        self._result: Phase1StudyResult | None = None
        self._error: str | None = None
        self._state = Phase1StudySessionState.CREATED
        self._started = False
        self._thread: threading.Thread | None = None
        self._finalization: Phase1StudyEvidenceFinalization | None = None
        self._rate_trials_started = 0
        self._candidate_runs_started = 0
        self._current_rate_trial: RateTrialRequest | None = None
        self._current_candidate: MotionCandidateRequest | None = None
        self._evidence = Phase1StudyEvidenceSession(
            session_directory=archive_root,
            session_id=session_id,
            current_feedback=current_feedback,
            queue_capacity=queue_capacity,
            clock_anchor=clock_anchor,
            expected_encoder_source=expected_encoder_source,
        )
        self._recorder = Phase1StudySessionRecorder(self._evidence, session_id)
        self._rate_port = CancellableRatePort(
            rate_port,
            self._cancel_event,
            self._dispatch_lock,
            self._ensure_evidence_healthy,
            self._rate_trial_not_dispatched,
            self._rate_trial_started,
            self._rate_trial_finished,
            self._operation_finished,
        )
        self._candidate_port = (
            CancellableCandidatePort(
                candidate_port,
                self._cancel_event,
                self._dispatch_lock,
                self._ensure_evidence_healthy,
                self._candidate_not_dispatched,
                self._candidate_started,
                self._operation_finished,
                self._recorder.candidate_port_finished,
            )
            if candidate_port is not None
            else None
        )
        self._coordinator = Phase1StudyCoordinator(
            plan=plan,
            rate_port=self._rate_port,
            candidate_port=self._candidate_port,
        )

    def start(self) -> Phase1StudySessionSnapshot:
        """Start capture first, then launch exactly one coordinator worker."""

        with self._lock:
            if self._started:
                raise RuntimeError("Phase 1 study session can only start once")
            self._started = True
        try:
            self._evidence.start()
            self._recorder.started(self.plan)
        except Exception as error:
            self._finish_without_worker(error)
            return self.status()
        thread_start_error: Exception | None = None
        with self._lock:
            self._state = Phase1StudySessionState.RUNNING
            worker = threading.Thread(
                target=self._run,
                name=f"phase1-study-{self.session_id}",
                daemon=False,
            )
            self._thread = worker
            try:
                worker.start()
            except Exception as error:
                self._thread = None
                thread_start_error = error
        if thread_start_error is not None:
            self._finish_without_worker(thread_start_error)
        return self.status()

    def cancel(self) -> Phase1StudySessionSnapshot:
        """Cancel once, interrupt the active handle, and share completion state."""

        with self._lock:
            if self._state in {
                Phase1StudySessionState.COMPLETED,
                Phase1StudySessionState.CANCELLED,
                Phase1StudySessionState.FAILED,
                Phase1StudySessionState.FINALIZATION_PENDING,
                Phase1StudySessionState.FINALIZING,
            }:
                return self._snapshot_locked()
            if not self._started:
                raise RuntimeError("Phase 1 study session has not started")
        first_caller = False
        interrupts: tuple[Callable[[], None], ...] = ()
        with self._dispatch_lock:
            with self._lock:
                if self._state in {
                    Phase1StudySessionState.COMPLETED,
                    Phase1StudySessionState.CANCELLED,
                    Phase1StudySessionState.FAILED,
                    Phase1StudySessionState.FINALIZATION_PENDING,
                    Phase1StudySessionState.FINALIZING,
                }:
                    return self._snapshot_locked()
                if not self._cancel_event.is_set():
                    self._cancel_event.set()
                    self._state = Phase1StudySessionState.CANCELLING
                    self._cancel_callback_done.clear()
                    first_caller = True
                    interrupts = tuple(
                        callback
                        for callback in (
                            self._rate_port.cancel_active_locked(),
                            self._candidate_port.cancel_active_locked()
                            if self._candidate_port is not None
                            else None,
                        )
                        if callback is not None
                    )
        if not first_caller:
            self._cancel_callback_done.wait()
            return self.status()

        errors: list[str] = []
        try:
            for interrupt in interrupts:
                try:
                    interrupt()
                except Exception as error:
                    errors.append(f"operation handle: {type(error).__name__}: {error}")
            if self._cancel_active is not None:
                try:
                    self._cancel_active()
                except Exception as error:
                    errors.append(f"adapter callback: {type(error).__name__}: {error}")
        finally:
            if errors:
                with self._lock:
                    self._error = "active operation cancellation failed: " + "; ".join(errors)
            self._cancel_callback_done.set()
        return self.status()

    def status(self) -> Phase1StudySessionSnapshot:
        with self._lock:
            return self._snapshot_locked()

    def wait(self, timeout_seconds: float | None = None) -> Phase1StudySessionSnapshot:
        """Join the study worker for tests and non-HTTP application callers."""

        with self._lock:
            worker = self._thread
        if worker is not None:
            worker.join(timeout_seconds)
        return self.status()

    def retry_finalization(self) -> Phase1StudySessionSnapshot:
        """Retry cleanup confirmation and evidence sealing without rerunning."""

        with self._lock:
            worker = self._thread
            state = self._state
        if worker is not None and worker.is_alive():
            raise RuntimeError("cannot retry evidence finalization while the study worker is running")
        if state is not Phase1StudySessionState.FINALIZATION_PENDING:
            raise RuntimeError("evidence finalization is not pending")
        self._finalize()
        return self.status()

    def record_power_cut_cleanup_fallback(
        self, pre_cut_can_results: Sequence[Mapping[str, object]] | None = None
    ) -> None:
        """Append confirmed GPIO isolation evidence before retrying a pending seal."""
        with self._lock:
            if not self._started or (
                self._finalization is not None and self._finalization.sealed
            ):
                raise RuntimeError("power-cut evidence cannot be appended to a sealed session")
        self._recorder.power_cut_cleanup_fallback(pre_cut_can_results)

    def _run(self) -> None:
        try:
            result = self._coordinator.run()
            if self._cancel_event.is_set():
                self._cancel_callback_done.wait()
            with self._lock:
                if self._error is not None:
                    result = replace(result, outcome=StudyOutcome.FAILED, reason=self._error)
                elif self._cancel_event.is_set() and result.outcome is not StudyOutcome.CANCELLED:
                    result = replace(
                        result,
                        outcome=StudyOutcome.CANCELLED,
                        reason="session cancellation requested before completion was published",
                    )
            self._recorder.assessments(result)
            with self._lock:
                self._result = result
                self._state = Phase1StudySessionState.FINALIZING
            self._recorder.finished(result)
        except Exception as error:
            with self._lock:
                self._error = f"{type(error).__name__}: {error}"
                if self._result is not None:
                    self._result = replace(
                        self._result,
                        outcome=StudyOutcome.FAILED,
                        reason=self._error,
                    )
            try:
                self._recorder.failed(self._error)
            except Exception:
                pass
        self._finalize()

    def _finish_without_worker(self, error: Exception) -> None:
        with self._lock:
            self._error = f"{type(error).__name__}: {error}"
        if self._evidence.archive_directory is None:
            with self._lock:
                self._state = Phase1StudySessionState.FAILED
            return
        try:
            self._recorder.failed(self._error)
        except Exception:
            pass
        self._finalize(fallback_outcome=StudyOutcome.FAILED.value)

    def _finalize(self, *, fallback_outcome: str | None = None) -> None:
        try:
            cleanup_confirmed = bool(self._cleanup_confirmed())
        except Exception as error:
            cleanup_confirmed = False
            with self._lock:
                suffix = f"cleanup confirmation failed: {type(error).__name__}: {error}"
                self._error = "; ".join(filter(None, (self._error, suffix)))
        with self._lock:
            result = self._result
            error = self._error
        outcome = fallback_outcome or (result.outcome.value if result is not None else StudyOutcome.FAILED.value)
        if not cleanup_confirmed:
            with self._lock:
                self._state = Phase1StudySessionState.FINALIZATION_PENDING
            return
        try:
            finalization = self._evidence.finish(
                session_outcome=outcome,
                cleanup_confirmed=True,
            )
        except Exception as finalization_error:
            finalization = None
            with self._lock:
                suffix = f"evidence finalization failed: {type(finalization_error).__name__}: {finalization_error}"
                self._error = "; ".join(filter(None, (self._error, suffix)))
        with self._lock:
            self._finalization = finalization
            if finalization is None or not finalization.sealed:
                self._state = Phase1StudySessionState.FINALIZATION_PENDING
            elif outcome == StudyOutcome.FAILED.value or error is not None:
                self._state = Phase1StudySessionState.FAILED
            elif outcome == StudyOutcome.CANCELLED.value:
                self._state = Phase1StudySessionState.CANCELLED
            else:
                self._state = Phase1StudySessionState.COMPLETED

    def _snapshot_locked(self) -> Phase1StudySessionSnapshot:
        worker = self._thread
        return Phase1StudySessionSnapshot(
            session_id=self.session_id,
            state=self._state,
            started=self._started,
            cancellation_requested=self._cancel_event.is_set(),
            worker_running=worker is not None and worker.is_alive(),
            archive_directory=self._evidence.archive_directory,
            rate_trials_started=self._rate_trials_started,
            candidate_runs_started=self._candidate_runs_started,
            current_rate_trial=self._current_rate_trial,
            current_candidate=self._current_candidate,
            result=self._result,
            error=self._error,
            evidence=self._evidence.snapshot() if self._started else None,
            finalization=self._finalization,
        )

    def _rate_trial_started(self, request: RateTrialRequest) -> None:
        self._recorder.rate_trial_started(request)
        with self._lock:
            self._rate_trials_started += 1
            self._current_rate_trial = request

    def _rate_trial_finished(
        self,
        request: RateTrialRequest,
        result: RateTrialPortResult | None,
        error: str | None,
    ) -> None:
        self._recorder.rate_trial_port_finished(request, result, error)

    def _rate_trial_not_dispatched(self, request: RateTrialRequest, status: str, reason: str) -> None:
        self._recorder.rate_trial_not_dispatched(request, status, reason)

    def _candidate_not_dispatched(self, request: MotionCandidateRequest, status: str, reason: str) -> None:
        self._recorder.candidate_not_dispatched(request, status, reason)

    def _ensure_evidence_healthy(self) -> None:
        self._evidence.assert_healthy()

    def _candidate_started(self, request: MotionCandidateRequest) -> None:
        with self._lock:
            self._candidate_runs_started += 1
            self._current_candidate = request

    def _operation_finished(self) -> None:
        with self._lock:
            self._current_rate_trial = None
            self._current_candidate = None
