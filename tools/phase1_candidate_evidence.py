"""Orchestrate Phase 1 candidate evidence evaluation and archive sealing."""

from __future__ import annotations

from pathlib import Path
import time
from typing import Any, Mapping

from gimbalctl.phase1_study_archive import ClockAnchor
from gimbalctl.phase1_study_evidence_session import Phase1StudyEvidenceFinalization, Phase1StudyEvidenceSession
from gimbalctl.phase1_study_evidence_window import (
    Phase1EvidenceWindowBuild,
    build_phase1_evidence_window,
)
from gimbalctl.phase1_candidate_control import Phase1CandidateControlPort
from gimbalctl.phase1_candidate_session import Phase1CandidateRequest
from phase1_candidate_window import CandidateEvidenceWindowAssembler
from phase1_candidate_capture import CandidateRingCapture, CandidateRingCursors


class Phase1CandidateEvidence:
    """Coordinate ring capture, evidence evaluation, and archive sealing."""

    def __init__(
        self,
        control: Phase1CandidateControlPort,
        request: Phase1CandidateRequest,
        *,
        session_id: str,
        archive_root: Path,
        owner_instance_id: str,
        encoder_source: str,
        encoder_sources_by_axis: Mapping[int, str],
        session_metadata: Mapping[str, object] | None = None,
    ) -> None:
        self.control = control
        self.request = request
        self.session_id = session_id
        self.axis = int(request.axis)
        self.anchor = ClockAnchor.capture()
        self.anchor_id = f"{session_id}/monotonic-anchor"
        self.expected_encoder_source = encoder_source
        self.expected_encoder_sources = dict(encoder_sources_by_axis)
        self.session_metadata: dict[str, object] = dict(session_metadata or {})
        self.capture = CandidateRingCapture(control, owner_instance_id, self.axis)
        self.window_assembler = CandidateEvidenceWindowAssembler(
            control=control,
            request=request,
            axis=self.axis,
            owner_id=owner_instance_id,
            anchor_id=self.anchor_id,
            expected_encoder_source=encoder_source,
            capture=self.capture,
        )
        self.session = Phase1StudyEvidenceSession(
            session_directory=archive_root / "phase1-candidates",
            session_id=session_id,
            current_feedback=lambda: control.encoder_feedback_source(owner_instance_id),
            expected_encoder_source=self.expected_encoder_sources,
            clock_anchor=self.anchor,
        )
        self.owner_id = owner_instance_id
        self.start_sequences: dict[int, int] = {}

    @property
    def cursors(self) -> CandidateRingCursors | None:
        return self.capture.cursors

    @cursors.setter
    def cursors(self, value: CandidateRingCursors | None) -> None:
        self.capture.cursors = value

    def update_session_metadata(self, metadata: Mapping[str, object]) -> None:
        self.session_metadata.update(dict(metadata))

    def start(self) -> None:
        self.session.start()
        feedback_start = self.session.capture_snapshot
        if feedback_start is None or feedback_start.result is None:
            raise RuntimeError("0x35 capture did not expose its start cursors")
        self.start_sequences = dict(feedback_start.result.start_sequences)
        self.capture.start(feedback_start.result.start_sequences)

    def assert_healthy(self) -> None:
        self.session.assert_healthy()
        if not self.control.owner_is_current(self.owner_id):
            raise RuntimeError("CAN owner instance changed during candidate capture")
        if self.cursors is None:
            raise RuntimeError("candidate evidence capture has no ring cursors")
        self.capture.assert_healthy()

    def drain(self) -> None:
        self.capture.drain()

    def build_and_archive(
        self,
        *,
        moving_start: float,
        moving_end: float,
        settle_start: float,
        settle_end: float,
        path_id: str,
        reference_generation: int,
        runtime_settled: bool,
    ) -> dict[str, object]:
        if self.cursors is None:
            raise RuntimeError("candidate evidence capture was not started")
        self.assert_healthy()
        capture_result = self.session.close_capture()
        if not capture_result.complete:
            raise RuntimeError("0x35 capture is incomplete: " + "; ".join(capture_result.incomplete_reasons))
        build = self._build_and_append_window(
            moving_start=moving_start,
            moving_end=moving_end,
            path_id=path_id,
            reference_generation=reference_generation,
            runtime_settled=runtime_settled,
            start_sequences=capture_result.start_sequences,
            window_suffix="candidate",
        )
        finalization = self.session.finish(
            session_outcome="phase1_single_candidate_completed",
            cleanup_confirmed=True,
            session_metadata={
                **self.session_metadata,
                "session_outcome": "phase1_single_candidate_completed",
                "candidate_session_id": self.session_id,
                "axis": self.axis,
                "path_id": path_id,
                "reference_generation": reference_generation,
                "moving_window_start_monotonic_seconds": moving_start,
                "moving_window_end_monotonic_seconds": moving_end,
                "settle_window_start_monotonic_seconds": settle_start,
                "settle_window_end_monotonic_seconds": settle_end,
                "runtime_settled": runtime_settled,
            },
            additional_reasons=build.integrity_gaps,
        )
        return self._result(build, finalization)

    def fail_and_seal(
        self,
        reason: str,
        *,
        cleanup_confirmed: bool,
        session_outcome: str = "failed",
        cancel_requested: bool = False,
    ) -> dict[str, object]:
        partial_reasons = [reason]
        partial_window_archived = False
        capture_result = None
        try:
            if self.cursors is not None:
                self.drain()
            capture_result = self.session.close_capture()
            if not capture_result.complete:
                partial_reasons.extend(capture_result.incomplete_reasons)
            if self.capture.gap:
                partial_reasons.append(self.capture.gap)
        except Exception as error:
            partial_reasons.append(
                f"partial encoder capture close failed: {type(error).__name__}: {error}"
            )
        try:
            if self.cursors is None:
                raise RuntimeError("candidate ring cursors were unavailable before motion evidence began")
            now = time.monotonic()
            f5_times = [
                value for row in self.capture.f5_rows
                if (value := _row_receipt_time(row)) is not None
            ]
            start = min(f5_times) if f5_times else max(0.0, now - 0.001)
            end = max(f5_times) if f5_times else now
            if end <= start:
                end = start + 0.000001
            path_id = _candidate_path_id(self.capture.f5_rows) or f"partial-{self.session_id}"
            generation = _candidate_reference_generation(self.capture.f5_rows)
            self._build_and_append_window(
                moving_start=start,
                moving_end=end,
                path_id=path_id,
                reference_generation=generation,
                runtime_settled=False,
                start_sequences=(
                    capture_result.start_sequences
                    if capture_result is not None
                    else self.start_sequences
                ),
                window_suffix="partial",
            )
            partial_window_archived = True
        except Exception as error:
            partial_reasons.append(
                f"partial evidence window could not be archived: {type(error).__name__}: {error}"
            )
        recovery_required = not cleanup_confirmed
        archived_outcome = "cleanup_unconfirmed" if recovery_required else session_outcome
        finalization = self.session.finish(
            session_outcome=session_outcome,
            cleanup_confirmed=cleanup_confirmed,
            allow_partial_cleanup_failure=not cleanup_confirmed,
            additional_reasons=tuple(dict.fromkeys(partial_reasons)),
            session_metadata={
                **self.session_metadata,
                "candidate_session_id": self.session_id,
                "owner_instance_id": self.owner_id,
                "session_outcome": archived_outcome,
                "failed": session_outcome != "cancelled",
                "cancel_requested": cancel_requested,
                "candidate_terminal_outcome": "recovery_required" if recovery_required else session_outcome,
                "recovery_required": recovery_required,
            },
        )
        return {
            "status": "failed",
            "reason": reason,
            "session_outcome": archived_outcome,
            "archive_directory": str(self.session.archive_directory),
            "archive_sealed": finalization.sealed,
            "archive_complete": False,
            "archive_reasons": list(finalization.reasons),
            "partial_window_archived": partial_window_archived,
            "partial_capture_reasons": list(dict.fromkeys(partial_reasons)),
        }

    def _build_and_append_window(
        self,
        *,
        moving_start: float,
        moving_end: float,
        path_id: str,
        reference_generation: int,
        runtime_settled: bool,
        start_sequences: Mapping[int, int],
        window_suffix: str,
    ) -> Phase1EvidenceWindowBuild:
        return self.window_assembler.build_and_append(
            append=self.session.append_evidence_window,
            session_id=self.session_id,
            build_window=build_phase1_evidence_window,
            moving_start=moving_start,
            moving_end=moving_end,
            path_id=path_id,
            reference_generation=reference_generation,
            runtime_settled=runtime_settled,
            start_sequences=start_sequences,
            window_suffix=window_suffix,
        )

    def _result(
        self,
        build: Phase1EvidenceWindowBuild,
        finalization: Phase1StudyEvidenceFinalization,
    ) -> dict[str, object]:
        return {
            "status": "complete" if finalization.sealed and finalization.complete else "failed",
            "session_outcome": "phase1_single_candidate_completed",
            "archive_directory": str(self.session.archive_directory),
            "archive_sealed": finalization.sealed,
            "archive_complete": finalization.complete,
            "integrity_gaps": list(build.integrity_gaps),
            "policy": {
                "rate": {
                    "moving_f5_average_rate_hz": build.policy_evidence.rate.moving_f5_average_rate_hz,
                    "encoder_rate_hz": build.policy_evidence.rate.encoder_rate_hz,
                    "encoder_sample_age_p95_seconds": build.policy_evidence.rate.encoder_sample_age_p95_seconds,
                    "maximum_encoder_gap_seconds": build.policy_evidence.rate.maximum_encoder_gap_seconds,
                },
                "motion_verdict": build.policy_evidence.motion.verdict.value,
            },
            "archive_reasons": list(finalization.reasons),
        }

def _row_receipt_time(row: Mapping[str, Any]) -> float | None:
    for key in ("write_completed_monotonic_seconds", "attempt_completed_monotonic_seconds"):
        value = row.get(key)
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            return float(value)
    return None


def _candidate_path_id(rows: list[Mapping[str, Any]]) -> str | None:
    for row in reversed(rows):
        value = row.get("path_id")
        if isinstance(value, str) and value:
            return value
    return None


def _candidate_reference_generation(rows: list[Mapping[str, Any]]) -> int:
    for row in reversed(rows):
        value = row.get("generation")
        if isinstance(value, int) and not isinstance(value, bool) and value >= 0:
            return value
    return 0
