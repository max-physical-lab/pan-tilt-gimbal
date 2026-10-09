"""Compose Phase 1 capture and durable archive collaborators."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import threading
from typing import Any, Callable, Mapping

from gimbalctl.phase1.archive.store import ClockAnchor, Phase1StudyArchive
from gimbalctl.phase1.archive.sealing import Phase1StudyArchiveSealer
from gimbalctl.phase1.archive.evidence import archive_phase1_evidence_window
from gimbalctl.phase1.evidence.window import Phase1EvidenceWindowBuild
from gimbalctl.phase1.capture_session import (
    Phase1StudyCaptureError,
    Phase1StudyCaptureSession,
    Phase1StudyCaptureSnapshot,
)
from gimbalctl.phase1.encoder.capture import EncoderCaptureResult, EncoderSampleWindowSource


Phase1StudyEvidenceError = Phase1StudyCaptureError


@dataclass(frozen=True, slots=True)
class Phase1StudyEvidenceSnapshot:
    started: bool
    capture_closed: bool
    archive_finalized: bool
    workers_running: bool
    complete: bool
    accepted_encoder_samples: int
    written_encoder_samples: int | None
    manifest_state: str | None
    reasons: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class Phase1StudyEvidenceFinalization:
    """Evidence seal result; complete requires persisted manifest validation."""

    sealed: bool
    complete: bool
    manifest: Mapping[str, Any] | None
    capture: EncoderCaptureResult | None
    reasons: tuple[str, ...]


class Phase1StudyEvidenceSession:
    """Own one evidence directory and compose capture with archive sealing.

    This component accepts an existing read-only feedback source. It does not
    own a CAN bus or orchestrate motion. Its future study coordinator must
    start it before reference capture/motion and finish it after confirmed
    motion cleanup.
    """

    def __init__(
        self,
        *,
        session_directory: Path,
        session_id: str,
        current_feedback: Callable[[], EncoderSampleWindowSource | None],
        queue_capacity: int = 512,
        capture_close_timeout_seconds: float = 5.0,
        archive_finalize_timeout_seconds: float = 10.0,
        clock_anchor: ClockAnchor | None = None,
        expected_encoder_source: str | Mapping[int, str] | None = None,
    ) -> None:
        if clock_anchor is not None and not isinstance(clock_anchor, ClockAnchor):
            raise TypeError("clock_anchor must be a ClockAnchor or None")
        self.session_directory = Path(session_directory)
        self.session_id = session_id
        self.archive_root = self.session_directory / "encoder-evidence"
        self.current_feedback = current_feedback
        self.queue_capacity = queue_capacity
        self.capture_close_timeout_seconds = capture_close_timeout_seconds
        self.archive_finalize_timeout_seconds = archive_finalize_timeout_seconds
        self._clock_anchor = clock_anchor
        self.expected_encoder_source = expected_encoder_source
        self._lock = threading.RLock()
        self._lifecycle_lock = threading.Lock()
        self._archive: Phase1StudyArchive | None = None
        self._capture_session: Phase1StudyCaptureSession | None = None
        self._sealer: Phase1StudyArchiveSealer | None = None
        self._capture_closed = False
        self._finalization: Phase1StudyEvidenceFinalization | None = None
        self._last_attempt: Phase1StudyEvidenceFinalization | None = None
        self._start_error: str | None = None

    def start(self) -> Phase1StudyEvidenceSnapshot:
        """Create the append-only archive and start capture at current cursors."""

        with self._lifecycle_lock:
            return self._start_locked()

    def _start_locked(self) -> Phase1StudyEvidenceSnapshot:
        with self._lock:
            if self._archive is not None or self._capture_session is not None:
                raise RuntimeError("Phase 1 evidence session can only start once")
            clock_anchor = self._clock_anchor
            if clock_anchor is None:
                clock_anchor = ClockAnchor.capture()
                self._clock_anchor = clock_anchor
            archive = Phase1StudyArchive.create(
                self.archive_root,
                session_id=self.session_id,
                anchor=clock_anchor,
                queue_capacity=self.queue_capacity,
            )
            self._archive = archive
            self._capture_session = Phase1StudyCaptureSession(
                archive=archive,
                current_feedback=self.current_feedback,
                close_timeout_seconds=self.capture_close_timeout_seconds,
                expected_encoder_source=self.expected_encoder_source,
            )
            self._sealer = Phase1StudyArchiveSealer(
                archive,
                session_id=self.session_id,
                finalize_timeout_seconds=self.archive_finalize_timeout_seconds,
            )
            capture_session = self._capture_session
        try:
            capture_session.start()
        except Exception as error:
            with self._lock:
                self._start_error = f"{type(error).__name__}: {error}"
            raise
        return self.snapshot()

    def assert_healthy(self) -> None:
        """Fail a consuming workflow on lost owner identity or capture gaps."""

        with self._lock:
            capture_session = self._capture_session
            start_error = self._start_error
        if start_error is not None:
            raise Phase1StudyCaptureError(f"Encoder evidence capture did not start: {start_error}")
        if capture_session is None:
            raise Phase1StudyCaptureError("Encoder evidence session has not started")
        capture_session.assert_healthy()

    def finish(
        self,
        *,
        session_outcome: str,
        cleanup_confirmed: bool,
        stationary_encoder_capture: bool = False,
        stationary_encoder_capture_required_axes: tuple[int, ...] = (),
        allow_partial_cleanup_failure: bool = False,
        session_metadata: Mapping[str, object] | None = None,
        additional_reasons: tuple[str, ...] = (),
    ) -> Phase1StudyEvidenceFinalization:
        """Close capture then seal the archive; both steps are retryable.

        A capture join timeout raises and leaves the capture/archive workers
        intact. An archive writer timeout returns ``sealed=False`` with a
        reason so the caller can retain its motion lease and retry later.
        """

        if not cleanup_confirmed and not allow_partial_cleanup_failure:
            raise Phase1StudyCaptureError(
                "cannot close or finalize Encoder evidence before motion cleanup is confirmed"
            )
        if not isinstance(session_outcome, str) or not session_outcome:
            raise ValueError("session_outcome must be a non-empty string")
        if not cleanup_confirmed:
            session_outcome = "cleanup_unconfirmed"
        with self._lifecycle_lock:
            with self._lock:
                previous = self._finalization
                archive = self._archive
                capture_session = self._capture_session
                sealer = self._sealer
                start_error = self._start_error
            if previous is not None and previous.sealed:
                return previous
            if archive is None or sealer is None:
                reason = start_error or "Encoder evidence archive was not created"
                return Phase1StudyEvidenceFinalization(
                    sealed=False,
                    complete=False,
                    manifest=None,
                    capture=None,
                    reasons=(reason,),
                )

            capture_result: EncoderCaptureResult | None = None
            capture_reasons: tuple[str, ...] = ()
            if capture_session is None:
                capture_reasons = ("Encoder capture lifecycle was not created",)
            else:
                capture_snapshot = capture_session.snapshot()
                capture_reasons = capture_snapshot.reasons
                capture_reasons = (*capture_reasons, *additional_reasons)
                if not cleanup_confirmed:
                    capture_reasons = (*capture_reasons, "auto-return cleanup was not ACK/readback confirmed")
                if start_error is not None:
                    capture_reasons = (*capture_reasons, f"Encoder capture did not start: {start_error}")
                if capture_snapshot.started:
                    if not capture_snapshot.closed:
                        capture_result = capture_session.close()
                    else:
                        capture_result = capture_snapshot.result
                    with self._lock:
                        self._capture_closed = capture_result is not None and capture_result.closed
                elif not capture_reasons:
                    capture_reasons = ("Encoder capture was never started",)

            seal = sealer.seal(
                session_outcome=session_outcome,
                capture_result=capture_result,
                capture_reasons=capture_reasons,
                stationary_encoder_capture=stationary_encoder_capture,
                stationary_encoder_capture_required_axes=stationary_encoder_capture_required_axes,
                session_metadata=(
                    {**dict(session_metadata or {}), "cleanup_confirmed": cleanup_confirmed}
                    if session_metadata is not None or allow_partial_cleanup_failure
                    else None
                ),
            )
            final_reasons = tuple(dict.fromkeys((*capture_reasons, *seal.reasons)))
            result = Phase1StudyEvidenceFinalization(
                sealed=seal.sealed,
                complete=seal.complete and not final_reasons,
                manifest=seal.manifest,
                capture=capture_result,
                reasons=final_reasons,
            )
            with self._lock:
                self._last_attempt = result
                if result.sealed:
                    self._finalization = result
            return result

    def close_capture(self) -> EncoderCaptureResult:
        """Stop ring draining while keeping the archive open for cleanup events."""

        with self._lifecycle_lock:
            with self._lock:
                capture_session = self._capture_session
            if capture_session is None:
                raise RuntimeError("Encoder evidence capture has not started")
            snapshot = capture_session.snapshot()
            if not snapshot.started:
                raise RuntimeError("Encoder evidence capture did not start")
            if snapshot.closed:
                assert snapshot.result is not None
                return snapshot.result
            result = capture_session.close()
            with self._lock:
                self._capture_closed = result.closed
            return result

    def append_evidence_window(
        self,
        build: Phase1EvidenceWindowBuild,
        *,
        window_id: str,
        archived_at_monotonic_ns: int,
    ) -> tuple[int, ...]:
        """Append normalized source traces before final archive sealing."""
        with self._lifecycle_lock:
            with self._lock:
                archive = self._archive
                finalized = self._finalization is not None
            if archive is None or finalized:
                raise RuntimeError("Phase 1 evidence archive is unavailable or already sealed")
            return archive_phase1_evidence_window(
                archive,
                build,
                window_id=window_id,
                archived_at_monotonic_ns=archived_at_monotonic_ns,
            )

    def append_event(self, name: str, *, monotonic_ns: int, data: dict[str, object]) -> int:
        """Append a study lifecycle or assessment event to this session archive."""

        with self._lock:
            archive = self._archive
        if archive is None:
            raise RuntimeError("Phase 1 evidence archive has not started")
        return archive.append_event(name, monotonic_ns=monotonic_ns, data=data)

    def append_event_with_backpressure(
        self,
        name: str,
        *,
        monotonic_ns: int,
        data: dict[str, object],
        deadline_monotonic: float,
    ) -> int:
        """Append a lifecycle event with bounded writer backpressure."""
        with self._lock:
            archive = self._archive
        if archive is None:
            raise RuntimeError("Phase 1 evidence archive has not started")
        return archive.append_event_with_backpressure(
            name,
            monotonic_ns=monotonic_ns,
            data=data,
            deadline_monotonic=deadline_monotonic,
        )

    def append_sample(self, name: str, *, monotonic_ns: int, data: dict[str, object]) -> int:
        """Append a source sample without exposing the archive writer itself."""

        with self._lock:
            archive = self._archive
        if archive is None:
            raise RuntimeError("Phase 1 evidence archive has not started")
        return archive.append_sample(name, monotonic_ns=monotonic_ns, data=data)

    def append_sample_with_backpressure(
        self,
        name: str,
        *,
        monotonic_ns: int,
        data: dict[str, object],
        deadline_monotonic: float,
    ) -> int:
        """Append a finite evidence batch row with bounded producer backpressure."""
        with self._lock:
            archive = self._archive
        if archive is None:
            raise RuntimeError("Phase 1 evidence archive has not started")
        return archive.append_sample_with_backpressure(
            name,
            monotonic_ns=monotonic_ns,
            data=data,
            deadline_monotonic=deadline_monotonic,
        )

    def snapshot(self) -> Phase1StudyEvidenceSnapshot:
        with self._lock:
            capture_session = self._capture_session
            archive = self._archive
            finalization = self._finalization or self._last_attempt
            capture_closed = self._capture_closed
            start_error = self._start_error
        capture_snapshot = capture_session.snapshot() if capture_session is not None else None
        capture_result = None if capture_snapshot is None else capture_snapshot.result
        manifest = None if finalization is None else finalization.manifest
        records = manifest.get("records") if isinstance(manifest, Mapping) else None
        written_by_kind = records.get("written_by_kind") if isinstance(records, Mapping) else None
        written_samples = written_by_kind.get("sample") if isinstance(written_by_kind, Mapping) else None
        reasons: list[str] = []
        if capture_snapshot is not None:
            reasons.extend(capture_snapshot.reasons)
        if capture_result is not None:
            reasons.extend(capture_result.incomplete_reasons)
            if capture_result.fatal_error is not None:
                reasons.append(capture_result.fatal_error)
        if start_error is not None:
            reasons.append(start_error)
        if finalization is not None:
            reasons.extend(finalization.reasons)
        return Phase1StudyEvidenceSnapshot(
            started=capture_snapshot is not None and capture_snapshot.started,
            capture_closed=capture_closed,
            archive_finalized=finalization is not None and finalization.sealed,
            workers_running=(
                (capture_snapshot is not None and capture_snapshot.worker_running)
                or (archive is not None and archive.writer_running)
            ),
            complete=finalization is not None and finalization.complete,
            accepted_encoder_samples=(0 if capture_result is None else capture_result.samples_accepted_by_archive),
            written_encoder_samples=(written_samples if isinstance(written_samples, int) else None),
            manifest_state=(
                str(manifest.get("state"))
                if isinstance(manifest, Mapping) and manifest.get("state") is not None
                else None
            ),
            reasons=tuple(dict.fromkeys(reasons)),
        )

    @property
    def workers_running(self) -> bool:
        return self.snapshot().workers_running

    @property
    def capture_snapshot(self) -> Phase1StudyCaptureSnapshot | None:
        """Return typed recorder progress without exposing the capture worker."""

        with self._lock:
            capture_session = self._capture_session
        return None if capture_session is None else capture_session.snapshot()

    @property
    def archive_directory(self) -> Path | None:
        """Return this session's evidence directory after archive creation."""

        with self._lock:
            archive = self._archive
        return None if archive is None else archive.directory

    @property
    def clock_anchor(self) -> ClockAnchor | None:
        """Return the shared session anchor, once explicitly supplied or started."""

        with self._lock:
            return self._clock_anchor
