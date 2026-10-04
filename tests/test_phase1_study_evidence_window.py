from __future__ import annotations

from dataclasses import replace
from gimbalctl.encoder_feedback import EncoderAxisSampleWindow, EncoderSample
from gimbalctl.gimbal_can import CanFrame
from gimbalctl.motion_feedback_cycle import MotionFeedbackCycle, MotionReadbackCycleStatus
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


def _provenance(**changes: object) -> TraceProvenance:
    return TraceProvenance(
        owner_start_instance_id="owner-1",
        owner_end_instance_id="owner-1",
        owner_pinned_for_window=True,
        monotonic_clock_anchor_id="lyra-boot-7/monotonic",
        path_id="path-1",
        reference_generation=4,
        **changes,
    )


def _request(**changes: object) -> Phase1EvidenceWindowRequest:
    return Phase1EvidenceWindowRequest(
        axis=MotionAxis.PAN,
        target_rate_hz=100,
        path_id="path-1",
        expected_reference_generation=4,
        expected_owner_instance_id="owner-1",
        expected_encoder_source="poll",
        window_start_monotonic_seconds=10.0,
        window_end_monotonic_seconds=10.12,
        maximum_absolute_target_offset_degrees=20.0,
        runtime_settled=True,
        **changes,
    )


def _sources() -> tuple[F5TraceSnapshot, RawEncoderSnapshot, SettleCycleSnapshot]:
    f5 = F5TraceSnapshot(
        axis=MotionAxis.PAN,
        provenance=_provenance(),
        after_sequence=0,
        first_available_sequence=1,
        latest_sequence=13,
        dropped_rows_in_window=0,
        rows=tuple(
            {
                "sequence": index,
                "path_id": "path-1",
                "generation": 4,
                "stale_generation_at_completion": False,
                "hold": False,
                "velocity_degrees_per_second": 5.0,
                "write_status": "success",
                "write_timing_source": "can_tx_receipt",
                "write_completed_monotonic_seconds": 10.0 + (index - 1) * 0.01,
                "attempt_completed_monotonic_seconds": 10.0 + (index - 1) * 0.01,
            }
            for index in range(1, 14)
        ),
    )
    samples = tuple(
        EncoderSample(
            axis=1,
            node_id=1,
            sequence=index,
            raw_counts=1000 + index,
            received_at_utc=1000.0 + index * 0.01,
            received_at_monotonic=10.0 + (index - 1) * 0.012,
            source="poll",
            request_sequence=index,
            period_seconds=0.012,
            raw_frame=CanFrame(1, bytes((0x35,))),
        )
        for index in range(1, 11)
    )
    raw = RawEncoderSnapshot(
        axis=MotionAxis.PAN,
        provenance=_provenance(),
        sample_window=EncoderAxisSampleWindow(
            axis=1,
            node_id=1,
            after_sequence=0,
            oldest_sequence=1,
            latest_sequence=10,
            ring_overwrites=0,
            missing_sequences=0,
            samples=samples,
        ),
        observed_at_monotonic_seconds=10.121,
        sample_metadata_by_sequence={
            index: EncoderSampleMetadata(stream_generation=2, sample_age_seconds=0.001)
            for index in range(1, 11)
        },
    )
    cycles = tuple(
        MotionFeedbackCycle(
            node_id=1,
            read_cycle_id=index,
            owner_instance_id="owner-1",
            status=MotionReadbackCycleStatus.COMPLETE,
            cycle_started_monotonic_ns=int((10.13 + (index - 1) * 0.11) * 1e9),
            encoder_request_started_monotonic_ns=int((10.13 + (index - 1) * 0.11) * 1e9),
            encoder_received_monotonic_ns=int((10.13 + (index - 1) * 0.11 + 0.001) * 1e9),
            coordinate_counts=index * 100,
            speed_request_started_monotonic_ns=int((10.13 + (index - 1) * 0.11 + 0.002) * 1e9),
            speed_received_monotonic_ns=int((10.13 + (index - 1) * 0.11 + 0.003) * 1e9),
            speed_rpm=0,
        )
        for index in (1, 2, 3)
    )
    feedback = tuple(
        {
            "read_cycle_id": index,
            "owner_instance_id": "owner-1",
            "tracking_error_degrees": 0.1,
        }
        for index in (1, 2, 3)
    )
    speed = tuple(
        {
            "read_cycle_id": index,
            "owner_instance_id": "owner-1",
            "velocity_degrees_per_second": 0.1,
        }
        for index in (1, 2, 3)
    )
    settle = SettleCycleSnapshot(
        axis=MotionAxis.PAN,
        provenance=_provenance(),
        after_read_cycle_id=0,
        first_available_read_cycle_id=1,
        latest_read_cycle_id=3,
        dropped_cycles_in_window=0,
        cycles=cycles,
        settle_rows=feedback,
        speed_rows=speed,
    )
    return f5, raw, settle


def test_builds_complete_window_from_receipts_raw_samples_and_paired_cycles() -> None:
    f5, raw, settle = _sources()
    result = build_phase1_evidence_window(_request(), f5=f5, raw_encoder=raw, settle=settle)

    assert result.complete
    assert result.status == "complete"
    assert result.integrity_gaps == ()
    assert result.policy_evidence.rate.moving_f5_average_rate_hz == 100.0
    assert result.policy_evidence.rate.encoder_rate_hz is not None
    assert [row["read_cycle_id"] for row in result.window.settle_rows] == [1, 2, 3]
    assert len(result.policy_evidence.motion.axes[0].endpoint_samples) == 3
    assert max(row["monotonic"] for row in result.window.settle_rows) > _request().window_end_monotonic_seconds
    assert min(row["monotonic"] for row in result.window.settle_rows) > max(
        row["write_completed_monotonic_seconds"] for row in result.window.f5_rows
    )
    first_encoder = result.window.encoder_0x35_rows[0]
    assert first_encoder["raw_frame_data_hex"] == "35"
    assert first_encoder["request_sequence"] == 1
    first_31 = result.window.settle_rows[0]
    first_32 = result.window.speed_rows[0]
    assert first_31["coordinate_counts"] == 100
    assert first_31["received_monotonic_ns"] == 10_131_000_000
    assert first_32["speed_rpm"] == 0
    assert first_32["received_monotonic_ns"] == 10_133_000_000


def test_owner_change_and_unpinned_owner_are_insufficient_provenance() -> None:
    f5, raw, settle = _sources()
    changed = replace(
        f5,
        provenance=replace(
            f5.provenance,
            owner_end_instance_id="owner-2",
            owner_pinned_for_window=False,
        ),
    )
    result = build_phase1_evidence_window(_request(), f5=changed, raw_encoder=raw, settle=settle)

    assert not result.complete
    assert result.status == "insufficient"
    assert "f5_owner_provenance_unproven_or_changed" in result.integrity_gaps


def test_cross_trace_clock_mismatch_and_path_generation_mismatch_are_reported() -> None:
    f5, raw, settle = _sources()
    raw = replace(raw, provenance=replace(raw.provenance, monotonic_clock_anchor_id="other-boot"))
    settle = replace(settle, provenance=replace(settle.provenance, reference_generation=5))
    result = build_phase1_evidence_window(_request(), f5=f5, raw_encoder=raw, settle=settle)

    assert "cross_trace_monotonic_anchor_mismatch" in result.integrity_gaps
    assert "settle_reference_generation_mismatch" in result.integrity_gaps


def test_feedback_cycle_owner_change_is_reported() -> None:
    f5, raw, settle = _sources()
    changed_cycle = replace(settle.cycles[1], owner_instance_id="owner-2")
    settle = replace(settle, cycles=(settle.cycles[0], changed_cycle, settle.cycles[2]))
    result = build_phase1_evidence_window(_request(), f5=f5, raw_encoder=raw, settle=settle)

    assert "feedback_cycle_owner_mismatch" in result.integrity_gaps


def test_settle_cycles_after_moving_window_are_accepted_but_pre_motion_cycles_fail_closed() -> None:
    f5, raw, settle = _sources()
    valid = build_phase1_evidence_window(_request(), f5=f5, raw_encoder=raw, settle=settle)
    assert valid.complete
    assert max(row["monotonic"] for row in valid.window.settle_rows) > _request().window_end_monotonic_seconds

    early_cycles = tuple(
        replace(
            cycle,
            cycle_started_monotonic_ns=int((10.0 + index * 0.01) * 1e9),
            encoder_request_started_monotonic_ns=int((10.0 + index * 0.01) * 1e9),
            encoder_received_monotonic_ns=int((10.0 + index * 0.01 + 0.001) * 1e9),
            speed_request_started_monotonic_ns=int((10.0 + index * 0.01 + 0.002) * 1e9),
            speed_received_monotonic_ns=int((10.0 + index * 0.01 + 0.003) * 1e9),
        )
        for index, cycle in enumerate(settle.cycles)
    )
    invalid = build_phase1_evidence_window(
        _request(), f5=f5, raw_encoder=raw, settle=replace(settle, cycles=early_cycles)
    )
    assert not invalid.complete
    assert "settle_feedback_precedes_last_moving_f5_receipt" in invalid.integrity_gaps


def test_mixed_encoder_stream_generations_are_preserved_for_reducer() -> None:
    f5, raw, settle = _sources()
    metadata = dict(raw.sample_metadata_by_sequence or {})
    metadata[10] = EncoderSampleMetadata(stream_generation=3, sample_age_seconds=0.001)
    raw = replace(raw, sample_metadata_by_sequence=metadata)
    result = build_phase1_evidence_window(_request(), f5=f5, raw_encoder=raw, settle=settle)

    assert "encoder_0x35_stream_generation_mismatch" in result.integrity_gaps


def test_sequence_loss_and_capture_drop_counts_invalidate_window() -> None:
    f5, raw, settle = _sources()
    f5 = replace(f5, dropped_rows_in_window=1)
    raw = replace(
        raw,
        sample_window=replace(raw.sample_window, missing_sequences=1),
    )
    result = build_phase1_evidence_window(_request(), f5=f5, raw_encoder=raw, settle=settle)

    assert "f5_window_rows_dropped" in result.integrity_gaps
    assert "encoder_0x35_software_receive_sequence_loss" in result.integrity_gaps


def test_stale_raw_feedback_and_partial_cycle_do_not_become_complete_evidence() -> None:
    f5, raw, settle = _sources()
    raw = replace(
        raw,
        observed_at_monotonic_seconds=10.5,
        sample_metadata_by_sequence={
            index: EncoderSampleMetadata(stream_generation=2, sample_age_seconds=0.1)
            for index in range(1, 11)
        },
    )
    partial = replace(
        settle.cycles[1],
        status=MotionReadbackCycleStatus.PARTIAL,
        error="speed read timed out",
        speed_rpm=None,
        speed_received_monotonic_ns=None,
    )
    settle = replace(settle, cycles=(settle.cycles[0], partial, settle.cycles[2]))
    result = build_phase1_evidence_window(_request(), f5=f5, raw_encoder=raw, settle=settle)

    assert not result.complete
    assert result.status == "insufficient"
    assert any(gap.startswith("encoder_0x35_stale_sample") for gap in result.integrity_gaps)
    assert result.policy_evidence.motion.axes[0].endpoint_samples == ()


def test_settle_only_input_is_not_promoted_to_moving_window() -> None:
    f5, raw, settle = _sources()
    empty_f5 = replace(f5, rows=(), latest_sequence=0, first_available_sequence=None)
    empty_raw = replace(
        raw,
        sample_window=replace(raw.sample_window, samples=(), latest_sequence=0, oldest_sequence=None),
    )
    result = build_phase1_evidence_window(_request(), f5=empty_f5, raw_encoder=empty_raw, settle=settle)

    assert not result.complete
    assert result.policy_evidence.rate.moving_f5_average_rate_hz is None
    assert result.policy_evidence.rate.encoder_rate_hz is None
    assert "f5_insufficient_moving_tx_receipts" in result.integrity_gaps
    assert "encoder_0x35_candidate_window_empty" in result.integrity_gaps


def test_window_coverage_gaps_are_reported_for_truncated_start_and_end() -> None:
    f5, raw, settle = _sources()
    f5 = replace(
        f5,
        rows=tuple({**row, "write_completed_monotonic_seconds": 10.05 + index * 0.001,
                    "attempt_completed_monotonic_seconds": 10.05 + index * 0.001}
                   for index, row in enumerate(f5.rows)),
    )
    result = build_phase1_evidence_window(_request(), f5=f5, raw_encoder=raw, settle=settle)

    assert "f5_candidate_window_start_uncovered" in result.integrity_gaps


def test_source_mismatch_and_f5_sequence_gap_fail_closed() -> None:
    f5, raw, settle = _sources()
    f5_rows = list(f5.rows)
    f5_rows[1] = {**f5_rows[1], "sequence": 4}
    f5 = replace(f5, rows=tuple(f5_rows))
    raw_samples = list(raw.sample_window.samples)
    raw_samples[2] = replace(raw_samples[2], source="auto_return")
    raw = replace(
        raw,
        sample_window=replace(raw.sample_window, samples=tuple(raw_samples)),
    )

    result = build_phase1_evidence_window(_request(), f5=f5, raw_encoder=raw, settle=settle)

    assert "f5_sequence_gap_or_reorder" in result.integrity_gaps
    assert "encoder_0x35_source_mismatch" in result.integrity_gaps
