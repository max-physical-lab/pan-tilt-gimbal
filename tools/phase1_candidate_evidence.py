"""Bounded-ring snapshots and Phase 1 archive assembly for one candidate."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import time
from typing import Any, Mapping

from gimbalctl.encoder_feedback import EncoderAxisSampleWindow
from gimbalctl.motion_feedback_cycle import MotionFeedbackCycle, MotionReadbackCycleStatus
from gimbalctl.phase1_study_archive import ClockAnchor
from gimbalctl.phase1_study_evidence_session import Phase1StudyEvidenceFinalization, Phase1StudyEvidenceSession
from gimbalctl.phase1_study_evidence_window import (
    EncoderSampleMetadata,
    F5TraceSnapshot,
    Phase1EvidenceWindowRequest,
    RawEncoderSnapshot,
    SettleCycleSnapshot,
    TraceProvenance,
    build_phase1_evidence_window,
)
from gimbalctl.phase1_study_motion_acceptance import MotionAxis


@dataclass(frozen=True, slots=True)
class CandidateRingCursors:
    f5_sequence: int
    f5_dropped: int
    encoder_sequence: int
    cycle_id: int
    cycle_dropped: int
    encoder_trace_sequence: int
    speed_trace_sequence: int
    encoder_trace_dropped: int
    speed_trace_dropped: int


class Phase1CandidateEvidence:
    """Own evidence capture, immutable ring cursors, window build, and sealing."""

    def __init__(
        self,
        state: Any,
        request: Any,
        *,
        session_id: str,
        archive_root: Path,
        owner: Any,
        encoder_source: str,
        encoder_sources_by_axis: Mapping[int, str],
        session_metadata: Mapping[str, object] | None = None,
    ) -> None:
        self.state = state
        self.request = request
        self.session_id = session_id
        self.owner = owner
        self.axis = int(request.axis)
        self.motion_axis = MotionAxis.PAN if self.axis == 1 else MotionAxis.TILT
        self.anchor = ClockAnchor.capture()
        self.anchor_id = f"{session_id}/monotonic-anchor"
        self.expected_encoder_source = encoder_source
        self.expected_encoder_sources = dict(encoder_sources_by_axis)
        self.session_metadata: dict[str, object] = dict(session_metadata or {})
        self.session = Phase1StudyEvidenceSession(
            session_directory=archive_root / "phase1-candidates",
            session_id=session_id,
            current_feedback=lambda: (
                None
                if getattr(state, "_can_owner", None) is None
                else state._can_owner.encoder_feedback
            ),
            expected_encoder_source=self.expected_encoder_sources,
            clock_anchor=self.anchor,
        )
        self.cursors: CandidateRingCursors | None = None
        self.owner_id = owner.instance_id
        self._f5_after = 0
        self._encoder_trace_after = 0
        self._speed_trace_after = 0
        self._cycle_after = 0
        self._f5_rows: list[Mapping[str, Any]] = []
        self._encoder_trace_rows: list[Mapping[str, Any]] = []
        self._speed_trace_rows: list[Mapping[str, Any]] = []
        self._cycles: list[MotionFeedbackCycle] = []
        self._drain_gap: str | None = None
        self.start_sequences: dict[int, int] = {}

    def update_session_metadata(self, metadata: Mapping[str, object]) -> None:
        self.session_metadata.update(dict(metadata))

    def start(self) -> None:
        self.session.start()
        feedback_start = self.session.capture_snapshot
        if feedback_start is None or feedback_start.result is None:
            raise RuntimeError("0x35 capture did not expose its start cursors")
        self.start_sequences = dict(feedback_start.result.start_sequences)
        axis_window = self._feedback_window(feedback_start.result.start_sequences)
        f5 = self.state.motion_runtime.trace_snapshot(self.axis)
        encoder = self.state.motion_runtime.encoder_trace_snapshot(self.axis)
        speed = self.state.motion_runtime.speed_trace_snapshot(self.axis)
        cycles = self.state.motion_runtime.feedback_cycle_snapshot(self.axis)
        self.cursors = CandidateRingCursors(
            f5_sequence=int(f5["latest_sequence"]),
            f5_dropped=int(f5["dropped_samples"]),
            encoder_sequence=axis_window.latest_sequence,
            cycle_id=int(cycles["latest_read_cycle_id"]),
            cycle_dropped=int(cycles["dropped_cycles"]),
            encoder_trace_sequence=int(encoder["latest_sequence"]),
            speed_trace_sequence=int(speed["latest_sequence"]),
            encoder_trace_dropped=int(encoder["dropped_samples"]),
            speed_trace_dropped=int(speed["dropped_samples"]),
        )
        self._f5_after = self.cursors.f5_sequence
        self._encoder_trace_after = self.cursors.encoder_trace_sequence
        self._speed_trace_after = self.cursors.speed_trace_sequence
        self._cycle_after = self.cursors.cycle_id

    def assert_healthy(self) -> None:
        self.session.assert_healthy()
        if getattr(self.state, "_can_owner", None) is not self.owner:
            raise RuntimeError("CAN owner instance changed during candidate capture")
        if self.cursors is None:
            raise RuntimeError("candidate evidence capture has no ring cursors")
        self.drain()
        if self._drain_gap is not None:
            raise RuntimeError(self._drain_gap)
        current_f5 = self.state.motion_runtime.trace_snapshot(self.axis)
        current_cycles = self.state.motion_runtime.feedback_cycle_snapshot(self.axis)
        current_encoder = self.state.motion_runtime.encoder_trace_snapshot(self.axis)
        current_speed = self.state.motion_runtime.speed_trace_snapshot(self.axis)
        if int(current_f5["dropped_samples"]) > self.cursors.f5_dropped:
            raise RuntimeError("F5 trace ring overflowed during candidate capture")
        if int(current_cycles["dropped_cycles"]) > self.cursors.cycle_dropped:
            raise RuntimeError("paired 0x31/0x32 ring overflowed during candidate capture")
        if int(current_encoder["dropped_samples"]) > self.cursors.encoder_trace_dropped:
            raise RuntimeError("encoder feedback trace ring overflowed during candidate capture")
        if int(current_speed["dropped_samples"]) > self.cursors.speed_trace_dropped:
            raise RuntimeError("speed feedback trace ring overflowed during candidate capture")

    def drain(self) -> None:
        """Copy bounded owner/runtime rings into this candidate before overwrite."""
        if self.cursors is None:
            raise RuntimeError("candidate evidence capture has no ring cursors")
        f5 = self.state.motion_runtime.trace_snapshot(
            self.axis, after_sequence=self._f5_after, limit=2048
        )
        encoder = self.state.motion_runtime.encoder_trace_snapshot(
            self.axis, after_sequence=self._encoder_trace_after, limit=8192
        )
        speed = self.state.motion_runtime.speed_trace_snapshot(
            self.axis, after_sequence=self._speed_trace_after, limit=8192
        )
        cycles = self.state.motion_runtime.feedback_cycle_snapshot(
            self.axis, after_read_cycle_id=self._cycle_after, limit=8192
        )
        gap_reasons: list[str] = []
        for label, snapshot, cursor, key in (
            ("F5", f5, self._f5_after, "samples"),
            ("encoder feedback", encoder, self._encoder_trace_after, "samples"),
            ("speed feedback", speed, self._speed_trace_after, "samples"),
            ("paired feedback", cycles, self._cycle_after, "cycles"),
        ):
            rows = snapshot[key]
            first = snapshot.get("first_available_sequence") if key == "samples" else snapshot.get("first_available_read_cycle_id")
            if rows and first is not None and int(first) > cursor + 1:
                gap_reasons.append(f"{label} bounded ring overwrote unread candidate rows")
            sequence_key = "read_cycle_id" if key == "cycles" else "sequence"
            sequences = [int(row[sequence_key]) for row in rows]
            if sequences and (
                sequences[0] != cursor + 1
                or sequences != list(range(sequences[0], sequences[0] + len(sequences)))
            ):
                gap_reasons.append(f"{label} candidate evidence sequence has a gap")
        self._f5_rows.extend(f5["samples"])
        self._encoder_trace_rows.extend(encoder["samples"])
        self._speed_trace_rows.extend(speed["samples"])
        self._cycles.extend(_cycle_from_dict(row) for row in cycles["cycles"])
        if f5["samples"]:
            self._f5_after = int(f5["latest_sequence"])
        if encoder["samples"]:
            self._encoder_trace_after = int(encoder["latest_sequence"])
        if speed["samples"]:
            self._speed_trace_after = int(speed["latest_sequence"])
        if cycles["cycles"]:
            self._cycle_after = int(cycles["latest_read_cycle_id"])
        if gap_reasons:
            self._drain_gap = "; ".join(dict.fromkeys((*filter(None, (self._drain_gap,)), *gap_reasons)))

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
            if self._drain_gap:
                partial_reasons.append(self._drain_gap)
        except Exception as error:
            partial_reasons.append(
                f"partial encoder capture close failed: {type(error).__name__}: {error}"
            )
        try:
            if self.cursors is None:
                raise RuntimeError("candidate ring cursors were unavailable before motion evidence began")
            now = time.monotonic()
            f5_times = [
                value for row in self._f5_rows
                if (value := _row_receipt_time(row)) is not None
            ]
            start = min(f5_times) if f5_times else max(0.0, now - 0.001)
            end = max(f5_times) if f5_times else now
            if end <= start:
                end = start + 0.000001
            path_id = _candidate_path_id(self._f5_rows) or f"partial-{self.session_id}"
            generation = _candidate_reference_generation(self._f5_rows)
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
    ) -> Any:
        provenance = TraceProvenance(
            owner_start_instance_id=self.owner_id,
            owner_end_instance_id=getattr(getattr(self.state, "_can_owner", None), "instance_id", None),
            owner_pinned_for_window=getattr(self.state, "_can_owner", None) is self.owner,
            monotonic_clock_anchor_id=self.anchor_id,
            path_id=path_id,
            reference_generation=reference_generation,
        )
        evidence_request = Phase1EvidenceWindowRequest(
            axis=self.motion_axis,
            target_rate_hz=int(self.request.update_rate_hz),
            path_id=path_id,
            expected_reference_generation=reference_generation,
            expected_owner_instance_id=self.owner_id,
            expected_encoder_source=self.expected_encoder_source,
            window_start_monotonic_seconds=moving_start,
            window_end_monotonic_seconds=moving_end,
            maximum_absolute_target_offset_degrees=abs(float(self.request.target_degrees)),
            runtime_settled=runtime_settled,
        )
        build = build_phase1_evidence_window(
            evidence_request,
            f5=self._f5_snapshot(provenance),
            raw_encoder=self._raw_encoder_snapshot(provenance, start_sequences),
            settle=self._settle_snapshot(provenance),
        )
        self.session.append_evidence_window(
            build,
            window_id=f"{self.session_id}-{window_suffix}",
            archived_at_monotonic_ns=time.monotonic_ns(),
        )
        return build

    def _result(self, build: Any, finalization: Phase1StudyEvidenceFinalization) -> dict[str, object]:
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

    def _feedback_window(self, cursors: Mapping[int, int]) -> EncoderAxisSampleWindow:
        rows = self.owner.encoder_feedback.samples_since_sequences(dict(cursors))
        return next(window for window in rows if window.axis == self.axis)

    def _f5_snapshot(self, provenance: TraceProvenance) -> F5TraceSnapshot:
        assert self.cursors is not None
        current_dropped = int(self.state.motion_runtime.trace_snapshot(self.axis)["dropped_samples"])
        return F5TraceSnapshot(
            axis=self.motion_axis,
            provenance=provenance,
            after_sequence=self.cursors.f5_sequence,
            first_available_sequence=(
                int(self._f5_rows[0]["sequence"]) if self._f5_rows else self.cursors.f5_sequence + 1
            ),
            latest_sequence=self._f5_after,
            dropped_rows_in_window=max(0, current_dropped - self.cursors.f5_dropped),
            rows=tuple(self._f5_rows),
        )

    def _raw_encoder_snapshot(
        self,
        provenance: TraceProvenance,
        start_sequences: Mapping[int, int],
    ) -> RawEncoderSnapshot:
        windows = self.owner.encoder_feedback.samples_since_sequences(dict(start_sequences))
        sample_window = next(window for window in windows if window.axis == self.axis)
        observed = time.monotonic()
        metadata: dict[int, EncoderSampleMetadata] = {}
        for row in self._encoder_trace_rows:
            sequence = row.get("source_sequence")
            generation = row.get("stream_generation")
            age = row.get("sample_age_seconds")
            if (
                isinstance(sequence, int) and not isinstance(sequence, bool)
                and isinstance(generation, int) and not isinstance(generation, bool)
                and isinstance(age, (int, float)) and not isinstance(age, bool)
            ):
                metadata[sequence] = EncoderSampleMetadata(
                    stream_generation=generation,
                    sample_age_seconds=float(age),
                )
        return RawEncoderSnapshot(
            axis=self.motion_axis,
            provenance=provenance,
            sample_window=sample_window,
            observed_at_monotonic_seconds=observed,
            sample_metadata_by_sequence=metadata,
        )

    def _settle_snapshot(self, provenance: TraceProvenance) -> SettleCycleSnapshot:
        assert self.cursors is not None
        current_dropped = int(self.state.motion_runtime.feedback_cycle_snapshot(self.axis)["dropped_cycles"])
        return SettleCycleSnapshot(
            axis=self.motion_axis,
            provenance=provenance,
            after_read_cycle_id=self.cursors.cycle_id,
            first_available_read_cycle_id=(
                self._cycles[0].read_cycle_id if self._cycles else self.cursors.cycle_id + 1
            ),
            latest_read_cycle_id=self._cycle_after,
            dropped_cycles_in_window=max(0, current_dropped - self.cursors.cycle_dropped),
            cycles=tuple(self._cycles),
            settle_rows=tuple(row for row in self._encoder_trace_rows if row.get("sample_kind") == "settle_feedback"),
            speed_rows=tuple(row for row in self._speed_trace_rows if row.get("sample_kind") == "speed_feedback"),
        )


def _cycle_from_dict(row: Mapping[str, Any]) -> MotionFeedbackCycle:
    return MotionFeedbackCycle(
        node_id=int(row["node_id"]),
        read_cycle_id=int(row["read_cycle_id"]),
        owner_instance_id=str(row["owner_instance_id"]),
        status=MotionReadbackCycleStatus(row["status"]),
        cycle_started_monotonic_ns=int(row["cycle_started_monotonic_ns"]),
        encoder_request_started_monotonic_ns=row.get("encoder_request_started_monotonic_ns"),
        encoder_received_monotonic_ns=row.get("encoder_received_monotonic_ns"),
        coordinate_counts=row.get("coordinate_counts"),
        speed_request_started_monotonic_ns=row.get("speed_request_started_monotonic_ns"),
        speed_received_monotonic_ns=row.get("speed_received_monotonic_ns"),
        speed_rpm=row.get("speed_rpm"),
        error=row.get("error"),
    )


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
