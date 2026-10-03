from __future__ import annotations

import pytest

from gimbalctl.motion_trace import (
    FEEDBACK_TRACE_CAPACITY,
    EncoderFeedbackTrace,
    PositionSendTrace,
    SpeedReadbackTrace,
    distribution,
)


def test_position_send_trace_keeps_bounded_ordered_evidence_and_cursors() -> None:
    trace = PositionSendTrace()

    for index in range(8193):
        trace.append(
            sent_at=float(index),
            write_duration_ms=0.5,
            fields={"generation": index + 1, "mode": "angle"},
        )

    assert trace.sequence == 8193
    assert trace.dropped == 1
    assert len(trace.samples) == 8192
    assert trace.samples[0]["sequence"] == 2
    assert tuple(trace.samples[-1]) == (
        "sequence",
        "monotonic",
        "can_write_duration_ms",
        "generation",
        "mode",
    )
    assert trace.send_times.maxlen == 256
    assert trace.write_durations_ms.maxlen == 256


def test_position_send_trace_metrics_use_caller_time_and_keep_distribution_schema() -> None:
    trace = PositionSendTrace()
    for sent_at in (1.0, 1.01, 1.02):
        trace.append(sent_at=sent_at, write_duration_ms=1.25, fields={})

    rate, intervals_ms = trace.update_metrics(1.02)

    assert rate == pytest.approx(100.0)
    assert intervals_ms == pytest.approx([10.0, 10.0])
    assert distribution(intervals_ms) == {
        "count": 2,
        "min": 10.0,
        "mean": 10.0,
        "p50": 10.0,
        "p95": 10.0,
        "p99": 10.0,
        "max": 10.0,
    }


def test_position_send_trace_reset_clears_samples_and_counters() -> None:
    trace = PositionSendTrace()
    trace.append(sent_at=2.0, write_duration_ms=None, fields={"mode": "hold"})

    trace.reset()

    assert not trace.samples
    assert not trace.send_times
    assert not trace.write_durations_ms
    assert trace.sequence == 0
    assert trace.dropped == 0


def test_encoder_feedback_trace_returns_the_retained_row_for_late_annotations() -> None:
    trace = EncoderFeedbackTrace()
    row = trace.append({"sample_kind": "settle_feedback", "status": "ok"})

    row["endpoint_correction_applied"] = True

    assert row is trace.samples[-1]
    assert trace.snapshot_samples(after_sequence=0, limit=1) == [
        {
            "sequence": 1,
            "sample_kind": "settle_feedback",
            "status": "ok",
            "endpoint_correction_applied": True,
        }
    ]


def test_feedback_trace_capacity_cursor_and_reset_semantics() -> None:
    encoder = EncoderFeedbackTrace()
    speed = SpeedReadbackTrace()
    for index in range(FEEDBACK_TRACE_CAPACITY + 1):
        encoder.append({"status": "ok", "coordinate_counts": index})
        speed.append({"status": "read_error", "monotonic": float(index)})

    assert encoder.sequence == speed.sequence == FEEDBACK_TRACE_CAPACITY + 1
    assert encoder.dropped == speed.dropped == 1
    assert len(encoder.samples) == len(speed.samples) == FEEDBACK_TRACE_CAPACITY
    assert encoder.first_available_sequence == speed.first_available_sequence == 2
    assert encoder.snapshot_samples(after_sequence=2, limit=2)[0]["sequence"] == 3
    assert speed.snapshot_samples(after_sequence=2, limit=2)[0]["sequence"] == 3

    encoder.reset()
    speed.reset()

    assert encoder.sequence == encoder.dropped == 0
    assert speed.sequence == speed.dropped == 0
    assert not encoder.samples and not speed.samples
    assert encoder.first_available_sequence is speed.first_available_sequence is None


def test_speed_trace_peak_is_updated_only_by_successful_samples_and_clear_keeps_cursor() -> None:
    trace = SpeedReadbackTrace()
    trace.append({"status": "read_error", "velocity_degrees_per_second": None})
    trace.append(
        {"status": "ok", "velocity_degrees_per_second": -4.0},
        observed_velocity_dps=-4.0,
    )
    for index in range(FEEDBACK_TRACE_CAPACITY + 1):
        trace.append({"status": "read_error", "monotonic": float(index)})

    assert trace.observed_peak_velocity_dps == 4.0
    assert trace.sequence == FEEDBACK_TRACE_CAPACITY + 3
    assert trace.dropped == 3

    trace.reset_observed_peak()
    trace.clear_samples()

    assert trace.observed_peak_velocity_dps == 0.0
    assert not trace.samples
    assert trace.sequence == FEEDBACK_TRACE_CAPACITY + 3
    assert trace.dropped == 3
