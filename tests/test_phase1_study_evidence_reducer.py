from __future__ import annotations

from dataclasses import replace

from gimbalctl.phase1_study_evidence_reducer import (
    Phase1AxisEvidenceWindow,
    reduce_axis_evidence,
)
from gimbalctl.phase1_study_motion_acceptance import (
    MotionOperationalFailure,
    MotionAcceptanceStatus,
    MotionAxis,
    assess_motion_acceptance,
)
from gimbalctl.phase1_study_rate_qualification import (
    assess_rate_qualification,
)


def _window(
    *, encoder_source: str = "auto_return", expected_encoder_source: str = "auto_return"
) -> Phase1AxisEvidenceWindow:
    return Phase1AxisEvidenceWindow(
        axis=MotionAxis.PAN,
        target_rate_hz=100,
        maximum_absolute_target_offset_degrees=30.0,
        owner_instance_id="owner-7",
        expected_owner_instance_id="owner-7",
        path_id="candidate-1",
        expected_encoder_source=expected_encoder_source,
        f5_rows=tuple(
            {
                "sequence": sequence,
                "path_id": "candidate-1",
                "stale_generation_at_completion": False,
                "hold": False,
                "velocity_degrees_per_second": 5.0,
                "write_status": "success",
                "write_timing_source": "can_tx_receipt",
                "write_completed_monotonic_seconds": 2.0 + sequence / 100.0,
            }
            for sequence in range(1, 5)
        ),
        encoder_0x35_rows=tuple(
            {
                "sample_kind": "raw_encoder_0x35_telemetry",
                "status": "ok",
                "planner_feedback": False,
                "position_metrics_available": False,
                "source_sequence": sequence,
                "stream_generation": 3,
                "source": encoder_source,
                "received_at_monotonic_seconds": 10.0 + sequence / 100.0,
                "sample_age_seconds": 0.01,
                "raw_encoder_counts_0x35": sequence * 100,
            }
            for sequence in range(1, 5)
        ),
        settle_rows=tuple(
            {
                "sample_kind": "settle_feedback",
                "status": "ok",
                "read_cycle_id": cycle,
                "is_fresh": True,
                "sample_age_seconds": 0.01,
                "monotonic": 20.0 + (cycle - 10) * 0.101,
                "tracking_error_degrees": 0.1,
            }
            for cycle in (10, 11, 12)
        ),
        speed_rows=tuple(
            {
                "sample_kind": "speed_feedback",
                "status": "ok",
                "read_cycle_id": cycle,
                "velocity_degrees_per_second": 0.1,
            }
            for cycle in (10, 11, 12)
        ),
        runtime_settled=True,
    )


def test_reduces_tx_receipts_independent_0x35_and_cycle_joined_0x31_0x32() -> None:
    result = reduce_axis_evidence(_window())

    assert result.integrity_gaps == ()
    assert result.rate.moving_f5_average_rate_hz == 100.0
    assert result.rate.write_interval_p95_seconds == 0.01
    assert result.rate.encoder_rate_hz == 100.0
    assert result.rate.encoder_sample_age_p95_seconds == 0.01
    assert result.rate.maximum_encoder_gap_seconds == 0.01
    assert len(result.motion.axes[0].endpoint_samples) == 3
    assert result.motion.axes[0].peak_tracking_error_degrees == 0.1
    assert assess_rate_qualification(result.rate).qualified
    assert assess_motion_acceptance(result.motion).status is MotionAcceptanceStatus.PASSED


def test_current_unenriched_31_32_trace_schema_fails_closed_without_guessing_cycles() -> None:
    window = _window()
    current_31 = tuple(
        {
            "sample_kind": "settle_feedback",
            "status": "ok",
            "monotonic": 20.0 + index / 10,
            "tracking_error_degrees": 0.1,
        }
        for index in range(3)
    )
    current_32 = tuple(
        {
            "sample_kind": "speed_feedback",
            "status": "ok",
            "monotonic": 20.0 + index / 10,
            "velocity_degrees_per_second": 0.1,
        }
        for index in range(3)
    )
    result = reduce_axis_evidence(replace(window, settle_rows=current_31, speed_rows=current_32))

    assert "settle_0x31_cycle_freshness_or_error_missing" in result.integrity_gaps
    assert "speed_0x32_kind_cycle_or_velocity_missing" in result.integrity_gaps
    assert result.motion.axes[0].endpoint_samples == ()
    assert result.motion.axes[0].peak_tracking_error_degrees is None
    assert assess_motion_acceptance(result.motion).status is MotionAcceptanceStatus.INSUFFICIENT_FEEDBACK


def test_f5_attempt_envelope_cannot_substitute_for_wire_receipt() -> None:
    window = _window()
    rows = list(window.f5_rows)
    rows[1] = {**rows[1], "write_timing_source": "attempt_envelope", "write_completed_monotonic_seconds": None}
    result = reduce_axis_evidence(replace(window, f5_rows=tuple(rows)))

    assert "f5_moving_success_without_tx_receipt" in result.integrity_gaps
    assert result.rate.moving_f5_average_rate_hz is None
    assert result.rate.write_interval_p95_seconds is None
    assert assess_rate_qualification(result.rate).timing_verdict == "insufficient_data"


def test_f5_write_error_remains_operational_failure() -> None:
    window = _window()
    rows = list(window.f5_rows)
    rows[1] = {
        **rows[1],
        "write_status": "write_error",
        "write_timing_source": "attempt_envelope",
        "write_completed_monotonic_seconds": None,
    }
    result = reduce_axis_evidence(replace(window, f5_rows=tuple(rows)))

    assert result.motion.f5_write_error_count == 1
    assert result.rate.moving_f5_average_rate_hz == 66.666666667
    assessed = assess_motion_acceptance(result.motion)
    assert assessed.status is MotionAcceptanceStatus.FAILED
    assert assessed.operational_failures[0].category is MotionOperationalFailure.F5_WRITE_ERRORS


def test_f5_sequence_gap_invalidates_timing_and_attempt_count() -> None:
    window = _window()
    rows = list(window.f5_rows)
    rows[2] = {**rows[2], "sequence": 5}
    result = reduce_axis_evidence(replace(window, f5_rows=tuple(rows)))

    assert "f5_sequence_gap_or_reorder" in result.integrity_gaps
    assert result.motion.f5_write_error_count is None
    assert result.rate.moving_f5_average_rate_hz is None


def test_0x35_gap_or_stale_sample_invalidates_independent_feedback_metrics() -> None:
    window = _window()
    rows = list(window.encoder_0x35_rows)
    rows[2] = {**rows[2], "source_sequence": 9}
    result = reduce_axis_evidence(replace(window, encoder_0x35_rows=tuple(rows)))

    assert "encoder_0x35_sequence_gap_or_reorder" in result.integrity_gaps
    assert result.rate.encoder_rate_hz is None
    assert result.rate.encoder_sample_age_p95_seconds is None
    assert result.rate.maximum_encoder_gap_seconds is None
    assert assess_rate_qualification(result.rate).feedback_verdict == "insufficient_feedback"


def test_0x35_stale_sample_and_generation_change_fail_closed() -> None:
    window = _window()
    rows = list(window.encoder_0x35_rows)
    rows[1] = {**rows[1], "sample_age_seconds": 0.021}
    rows[2] = {**rows[2], "stream_generation": 4}
    result = reduce_axis_evidence(replace(window, encoder_0x35_rows=tuple(rows)))

    assert "encoder_0x35_stale_sample" in result.integrity_gaps
    assert "encoder_0x35_stream_generation_mismatch" in result.integrity_gaps
    assert result.rate.encoder_rate_hz is None
    assert result.rate.encoder_sample_age_p95_seconds is None


def test_poll_and_auto_return_are_each_accepted_as_separate_windows() -> None:
    poll_result = reduce_axis_evidence(_window(encoder_source="poll", expected_encoder_source="poll"))
    auto_return_result = reduce_axis_evidence(_window(encoder_source="auto_return"))

    assert poll_result.integrity_gaps == ()
    assert auto_return_result.integrity_gaps == ()
    assert poll_result.expected_encoder_source == "poll"
    assert poll_result.observed_encoder_sources == ("poll",)
    assert auto_return_result.expected_encoder_source == "auto_return"
    assert auto_return_result.observed_encoder_sources == ("auto_return",)
    assert poll_result.rate.encoder_rate_hz == auto_return_result.rate.encoder_rate_hz == 100.0


def test_rows_from_unexpected_single_source_fail_closed_and_preserve_provenance() -> None:
    result = reduce_axis_evidence(_window(encoder_source="auto_return", expected_encoder_source="poll"))

    assert "encoder_0x35_source_mismatch" in result.integrity_gaps
    assert result.expected_encoder_source == "poll"
    assert result.observed_encoder_sources == ("auto_return",)
    assert result.rate.encoder_rate_hz is None
    assert result.rate.encoder_sample_age_p95_seconds is None
    assert assess_rate_qualification(result.rate).feedback_verdict == "insufficient_feedback"


def test_unhashable_encoder_source_becomes_integrity_gap_not_type_error() -> None:
    window = _window()
    rows = list(window.encoder_0x35_rows)
    rows[1] = {**rows[1], "source": ["poll"]}
    result = reduce_axis_evidence(replace(window, encoder_0x35_rows=tuple(rows)))

    assert "encoder_0x35_source_missing_or_ambiguous" in result.integrity_gaps
    assert result.rate.encoder_rate_hz is None
    assert result.rate.encoder_sample_age_p95_seconds is None


def test_mixed_poll_and_auto_return_samples_cannot_be_combined() -> None:
    window = _window()
    rows = list(window.encoder_0x35_rows)
    rows[2] = {**rows[2], "source": "poll"}
    result = reduce_axis_evidence(replace(window, encoder_0x35_rows=tuple(rows)))

    assert "encoder_0x35_mixed_sources" in result.integrity_gaps
    assert result.rate.encoder_rate_hz is None
    assert result.rate.encoder_sample_age_p95_seconds is None
    assert result.rate.maximum_encoder_gap_seconds is None
    assert result.observed_encoder_sources == ("auto_return", "poll")


def test_owner_schema_path_cycle_and_drop_mismatches_fail_closed() -> None:
    window = _window()
    bad = replace(
        window,
        owner_instance_id="other-owner",
        schema="phase1.evidence-window.v0",
        f5_dropped_rows=1,
        f5_rows=tuple({**row, "path_id": "other-path"} for row in window.f5_rows),
        settle_rows=tuple(
            {**row, "read_cycle_id": row["read_cycle_id"] + (1 if i == 2 else 0)}
            for i, row in enumerate(window.settle_rows)
        ),
    )
    result = reduce_axis_evidence(bad)

    assert "window_schema_mismatch" in result.integrity_gaps
    assert "capture_owner_missing_or_mismatch" in result.integrity_gaps
    assert "f5_dropped_rows_nonzero" in result.integrity_gaps
    assert result.rate.moving_f5_average_rate_hz is None
    assert result.motion.runtime_settled is None
    assert result.motion.axes[0].endpoint_samples == ()


def test_malformed_encoder_row_preserves_expected_source_and_fails_closed() -> None:
    result = reduce_axis_evidence(replace(_window(), encoder_0x35_rows=(None,)))

    assert "encoder_0x35_rows_schema_mismatch" in result.integrity_gaps
    assert result.expected_encoder_source == "auto_return"
    assert result.observed_encoder_sources == ()
    assert result.rate.encoder_rate_hz is None


def test_unmatched_or_noncontiguous_read_cycles_never_form_endpoint_samples() -> None:
    window = _window()
    speed_rows = tuple(row for row in window.speed_rows if row["read_cycle_id"] != 11)
    settle_rows = tuple(
        {**row, "read_cycle_id": row["read_cycle_id"] + (2 if index == 2 else 0)}
        for index, row in enumerate(window.settle_rows)
    )
    result = reduce_axis_evidence(replace(window, speed_rows=speed_rows, settle_rows=settle_rows))

    assert "settle_0x31_cycle_gap_or_reorder" in result.integrity_gaps
    assert "speed_0x32_cycle_unmatched" in result.integrity_gaps
    assert result.motion.axes[0].endpoint_samples == ()
    assert assess_motion_acceptance(result.motion).status is MotionAcceptanceStatus.INSUFFICIENT_FEEDBACK


def test_extra_unmatched_0x32_cycle_invalidates_endpoint_window() -> None:
    window = _window()
    extra_speed = {
        "sample_kind": "speed_feedback",
        "status": "ok",
        "read_cycle_id": 99,
        "velocity_degrees_per_second": 0.1,
    }
    result = reduce_axis_evidence(replace(window, speed_rows=window.speed_rows + (extra_speed,)))

    assert "speed_0x32_cycle_unmatched" in result.integrity_gaps
    assert result.motion.axes[0].endpoint_samples == ()
    assert assess_motion_acceptance(result.motion).status is MotionAcceptanceStatus.INSUFFICIENT_FEEDBACK


def test_stale_31_endpoint_sample_invalidates_the_entire_endpoint_window() -> None:
    window = _window()
    rows = list(window.settle_rows)
    rows[0] = {**rows[0], "is_fresh": False}
    result = reduce_axis_evidence(replace(window, settle_rows=tuple(rows)))

    assert "settle_0x31_stale_sample" in result.integrity_gaps
    assert result.motion.axes[0].endpoint_samples == ()
    assert assess_motion_acceptance(result.motion).status is MotionAcceptanceStatus.INSUFFICIENT_FEEDBACK
