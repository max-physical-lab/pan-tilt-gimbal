"""Evaluate one candidate's captured rows and append its evidence window."""

from __future__ import annotations

from typing import Any, Callable, Mapping
import time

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
from gimbalctl.phase1_candidate_control import Phase1CandidateControlPort
from phase1_candidate_capture import CandidateRingCapture


class CandidateEvidenceWindowAssembler:
    """Map captured owner data into the shared policy model and archive format."""

    def __init__(
        self,
        *,
        control: Phase1CandidateControlPort,
        request: Any,
        axis: int,
        owner_id: str,
        anchor_id: str,
        expected_encoder_source: str,
        capture: CandidateRingCapture,
    ) -> None:
        self.control = control
        self.request = request
        self.axis = axis
        self.motion_axis = MotionAxis.PAN if axis == 1 else MotionAxis.TILT
        self.owner_id = owner_id
        self.anchor_id = anchor_id
        self.expected_encoder_source = expected_encoder_source
        self.capture = capture

    def build_and_append(
        self,
        *,
        append: Callable[..., object],
        session_id: str,
        build_window: Callable[..., Any] = build_phase1_evidence_window,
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
            owner_end_instance_id=(self.owner_id if self.control.owner_is_current(self.owner_id) else None),
            owner_pinned_for_window=self.control.owner_is_current(self.owner_id),
            monotonic_clock_anchor_id=self.anchor_id,
            path_id=path_id,
            reference_generation=reference_generation,
        )
        request = Phase1EvidenceWindowRequest(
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
        build = build_window(
            request,
            f5=self._f5_snapshot(provenance),
            raw_encoder=self._raw_encoder_snapshot(provenance, start_sequences),
            settle=self._settle_snapshot(provenance),
        )
        append(
            build,
            window_id=f"{session_id}-{window_suffix}",
            archived_at_monotonic_ns=time.monotonic_ns(),
        )
        return build

    def _f5_snapshot(self, provenance: TraceProvenance) -> F5TraceSnapshot:
        cursors = self._cursors()
        current_dropped = int(self.control.f5_trace(self.axis)["dropped_samples"])
        rows = self.capture.f5_rows
        return F5TraceSnapshot(
            axis=self.motion_axis,
            provenance=provenance,
            after_sequence=cursors.f5_sequence,
            first_available_sequence=(int(rows[0]["sequence"]) if rows else cursors.f5_sequence + 1),
            latest_sequence=self.capture.f5_after,
            dropped_rows_in_window=max(0, current_dropped - cursors.f5_dropped),
            rows=tuple(rows),
        )

    def _raw_encoder_snapshot(
        self,
        provenance: TraceProvenance,
        start_sequences: Mapping[int, int],
    ) -> RawEncoderSnapshot:
        windows = self.control.encoder_samples_since_sequences(self.owner_id, start_sequences)
        sample_window = next(window for window in windows if window.axis == self.axis)
        metadata: dict[int, EncoderSampleMetadata] = {}
        for row in self.capture.encoder_trace_rows:
            sequence, generation, age = (
                row.get("source_sequence"),
                row.get("stream_generation"),
                row.get("sample_age_seconds"),
            )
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
            observed_at_monotonic_seconds=time.monotonic(),
            sample_metadata_by_sequence=metadata,
        )

    def _settle_snapshot(self, provenance: TraceProvenance) -> SettleCycleSnapshot:
        cursors = self._cursors()
        current_dropped = int(self.control.feedback_cycles(self.axis)["dropped_cycles"])
        cycles = self.capture.cycles
        encoder_rows = self.capture.encoder_trace_rows
        return SettleCycleSnapshot(
            axis=self.motion_axis,
            provenance=provenance,
            after_read_cycle_id=cursors.cycle_id,
            first_available_read_cycle_id=(cycles[0].read_cycle_id if cycles else cursors.cycle_id + 1),
            latest_read_cycle_id=self.capture.cycle_after,
            dropped_cycles_in_window=max(0, current_dropped - cursors.cycle_dropped),
            cycles=tuple(cycles),
            settle_rows=tuple(row for row in encoder_rows if row.get("sample_kind") == "settle_feedback"),
            speed_rows=tuple(row for row in self.capture.speed_trace_rows if row.get("sample_kind") == "speed_feedback"),
        )

    def _cursors(self):
        if self.capture.cursors is None:
            raise RuntimeError("candidate evidence capture has no ring cursors")
        return self.capture.cursors
