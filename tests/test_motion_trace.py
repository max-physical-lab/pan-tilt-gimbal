from __future__ import annotations

from collections import deque

import pytest

from gimbalctl.motion.send_trace import (
    FEEDBACK_TRACE_CAPACITY,
    EncoderFeedbackTrace,
    PositionCommandMetrics,
    PositionSendTrace,
    PositionWriteAttempt,
    SpeedReadbackTrace,
    distribution,
)


def _receipt_attempt(
    *,
    attempt_completed_at: float,
    wire_completed_at: float,
    write_duration_ms: float = 0.5,
) -> PositionWriteAttempt:
    wire_started_at = wire_completed_at - write_duration_ms / 1000.0
    return PositionWriteAttempt(
        attempt_started_monotonic_seconds=attempt_completed_at - 0.05,
        attempt_completed_monotonic_seconds=attempt_completed_at,
        status="success",
        attempt_duration_ms=50.0,
        write_started_monotonic_seconds=wire_started_at,
        write_completed_monotonic_seconds=wire_completed_at,
        can_write_duration_ms=write_duration_ms,
        timing_source="can_tx_receipt",
    )


def test_position_command_metrics_reset_seeds_reference_and_clears_accounting() -> None:
    metrics = PositionCommandMetrics()
    metrics.reset_for_reference(coordinate_counts=123, captured_at=4.0)
    metrics.record_scheduled_tick()
    metrics.record_busy_tick()
    metrics.record_missed_deadlines(2)
    metrics.record_write_error()
    metrics.record_send(
        target_coordinate_counts=456,
        sent_at=4.5,
        stale_generation=True,
        is_hold=False,
        can_write_completed_at=4.49,
    )

    metrics.reset_for_reference(coordinate_counts=789, captured_at=5.0)

    snapshot = metrics.snapshot(now=5.0)
    assert snapshot.last_sent_coordinate_counts == 789
    assert snapshot.last_send_age_seconds == 0.0
    assert snapshot.last_can_write_age_seconds is None
    assert snapshot.command_count == 0
    assert snapshot.successful_f5_write_count == 0
    assert snapshot.due_tick_count == 0
    assert snapshot.scheduled_tick_count == 0
    assert snapshot.deadline_miss_ratio is None
    assert snapshot.command_loss_ratio is None
    assert snapshot.busy_tick_count == 0
    assert snapshot.missed_deadline_count == 0
    assert snapshot.f5_write_error_count == 0
    assert snapshot.stale_generation_write_count == 0


def test_position_command_metrics_preserve_send_tick_and_ratio_semantics() -> None:
    metrics = PositionCommandMetrics()
    metrics.reset_for_reference(coordinate_counts=100, captured_at=1.0)
    metrics.record_scheduled_tick()
    metrics.record_busy_tick()
    metrics.record_missed_deadlines(2)
    metrics.record_write_error()
    metrics.record_send(
        target_coordinate_counts=200,
        sent_at=1.25,
        stale_generation=False,
        is_hold=False,
        can_write_completed_at=1.24,
    )
    metrics.record_send(
        target_coordinate_counts=300,
        sent_at=1.5,
        stale_generation=True,
        is_hold=False,
        can_write_completed_at=1.49,
    )
    stale_snapshot = metrics.snapshot(now=1.6)
    assert stale_snapshot.last_sent_coordinate_counts == 200
    assert stale_snapshot.last_send_age_seconds == pytest.approx(0.35)
    assert stale_snapshot.last_can_write_age_seconds == pytest.approx(0.11)
    assert stale_snapshot.command_count == 2
    assert stale_snapshot.successful_f5_write_count == 2
    assert stale_snapshot.stale_generation_write_count == 1
    metrics.record_send(
        target_coordinate_counts=400,
        sent_at=1.75,
        stale_generation=False,
        is_hold=True,
        can_write_completed_at=1.74,
    )

    snapshot = metrics.snapshot(now=1.25)

    assert snapshot.last_sent_coordinate_counts == 400
    assert snapshot.last_send_age_seconds == 0.0
    assert snapshot.last_can_write_age_seconds == pytest.approx(0.0)
    assert snapshot.command_count == 3
    assert snapshot.successful_f5_write_count == 2
    assert snapshot.due_tick_count == 3
    assert snapshot.scheduled_tick_count == 1
    assert snapshot.deadline_miss_ratio == pytest.approx(1.0)
    assert snapshot.command_loss_ratio == pytest.approx(1.0 / 3.0)
    assert snapshot.busy_tick_count == 1
    assert snapshot.missed_deadline_count == 3
    assert snapshot.f5_write_error_count == 1
    assert snapshot.stale_generation_write_count == 1


def test_position_command_metrics_snapshot_uses_caller_time_and_zero_timestamp_semantics() -> None:
    metrics = PositionCommandMetrics()

    assert metrics.snapshot(now=2.0).last_send_age_seconds is None

    metrics.reset_for_reference(coordinate_counts=10, captured_at=2.0)
    assert metrics.snapshot(now=1.0).last_send_age_seconds == 0.0
    assert metrics.snapshot(now=2.1236).last_send_age_seconds == 0.124
    assert metrics.snapshot(now=2.1236).last_can_write_age_seconds is None


def test_position_send_trace_keeps_bounded_ordered_evidence_and_cursors() -> None:
    trace = PositionSendTrace()

    for index in range(8193):
        sent_at = float(index)
        trace.append(
            sent_at=sent_at,
            write_duration_ms=0.5,
            fields={"generation": index + 1, "mode": "angle"},
            attempt=_receipt_attempt(
                attempt_completed_at=sent_at,
                wire_completed_at=sent_at - 0.0001,
            ),
        )

    assert trace.sequence == 8193
    assert trace.dropped == 1
    assert len(trace.samples) == 8192
    assert trace.samples[0]["sequence"] == 2
    assert tuple(trace.samples[-1])[:5] == (
        "sequence",
        "monotonic",
        "can_write_duration_ms",
        "generation",
        "mode",
    )
    assert trace.samples[-1]["write_status"] == "success"
    assert trace.can_write_completed_times.maxlen == 256
    assert trace.write_durations_ms.maxlen == 256


def test_position_write_attempt_validates_wire_timing_provenance() -> None:
    attempt_envelope = PositionWriteAttempt(
        attempt_started_monotonic_seconds=1.0,
        attempt_completed_monotonic_seconds=1.01,
        status="success",
        attempt_duration_ms=10.0,
        timing_source="attempt_envelope",
    )
    assert attempt_envelope.can_write_duration_ms is None
    PositionWriteAttempt(
        attempt_started_monotonic_seconds=1.0,
        attempt_completed_monotonic_seconds=1.01,
        status="success",
        attempt_duration_ms=10.0,
        write_started_monotonic_seconds=1.002,
        write_completed_monotonic_seconds=1.006,
        can_write_duration_ms=4.0,
        timing_source="can_tx_receipt",
    )

    invalid_attempts = (
        {
            "timing_source": "unknown",
        },
        {
            "timing_source": "can_tx_receipt",
        },
        {
            "write_started_monotonic_seconds": 1.002,
            "write_completed_monotonic_seconds": 1.006,
            "can_write_duration_ms": 4.0,
        },
        {
            "timing_source": "can_tx_receipt",
            "write_started_monotonic_seconds": 1.002,
            "write_completed_monotonic_seconds": 1.006,
        },
        {
            "timing_source": "can_tx_receipt",
            "write_started_monotonic_seconds": 1.006,
            "write_completed_monotonic_seconds": 1.002,
            "can_write_duration_ms": 4.0,
        },
        {
            "timing_source": "can_tx_receipt",
            "write_started_monotonic_seconds": float("nan"),
            "write_completed_monotonic_seconds": 1.006,
            "can_write_duration_ms": 4.0,
        },
        {
            "timing_source": "can_tx_receipt",
            "write_started_monotonic_seconds": 1.002,
            "write_completed_monotonic_seconds": 1.006,
            "can_write_duration_ms": 5.0,
        },
        {
            "timing_source": "can_tx_receipt",
            "status": "write_error",
            "error_type": "TimeoutError",
            "write_started_monotonic_seconds": 1.002,
            "write_completed_monotonic_seconds": 1.006,
            "can_write_duration_ms": 4.0,
        },
        {
            "timing_source": "attempt_envelope",
            "can_write_duration_ms": 0.0,
        },
        {
            "timing_source": "attempt_envelope",
            "write_started_monotonic_seconds": 1.002,
        },
    )
    for overrides in invalid_attempts:
        values = {
            "attempt_started_monotonic_seconds": 1.0,
            "attempt_completed_monotonic_seconds": 1.01,
            "status": "success",
            "attempt_duration_ms": 10.0,
        }
        values.update(overrides)
        with pytest.raises(ValueError):
            PositionWriteAttempt(**values)  # type: ignore[arg-type]


def test_position_write_receipt_duration_validation_accounts_for_large_uptime_ulp() -> None:
    wire_start = 100_000_000.0
    wire_end = wire_start + 10e-9
    receipt_duration_ms = 10 / 1_000_000
    measured_duration_ms = (wire_end - wire_start) * 1000.0
    assert abs(receipt_duration_ms - measured_duration_ms) > 1e-6

    PositionWriteAttempt(
        attempt_started_monotonic_seconds=wire_start - 0.01,
        attempt_completed_monotonic_seconds=wire_end + 0.01,
        status="success",
        attempt_duration_ms=20.0,
        write_started_monotonic_seconds=wire_start,
        write_completed_monotonic_seconds=wire_end,
        can_write_duration_ms=receipt_duration_ms,
        timing_source="can_tx_receipt",
    )

    with pytest.raises(ValueError, match="duration does not match"):
        PositionWriteAttempt(
            attempt_started_monotonic_seconds=wire_start - 0.01,
            attempt_completed_monotonic_seconds=wire_end + 0.01,
            status="success",
            attempt_duration_ms=20.0,
            write_started_monotonic_seconds=wire_start,
            write_completed_monotonic_seconds=wire_end,
            can_write_duration_ms=0.1,
            timing_source="can_tx_receipt",
        )


def test_position_send_trace_metrics_use_receipt_time_and_keep_distribution_schema() -> None:
    trace = PositionSendTrace()
    for attempt_completed_at, wire_completed_at in (
        (1.010, 1.001),
        (1.020, 1.012),
        (1.030, 1.029),
    ):
        trace.append(
            sent_at=attempt_completed_at,
            write_duration_ms=1.0,
            fields={},
            attempt=_receipt_attempt(
                attempt_completed_at=attempt_completed_at,
                wire_completed_at=wire_completed_at,
                write_duration_ms=1.0,
            ),
        )

    rate, intervals_ms, sample_count, status = trace.update_metrics(1.03)

    assert rate == pytest.approx(2 / 0.028)
    assert intervals_ms == pytest.approx([11.0, 17.0])
    assert sample_count == 3
    assert status == "available"
    assert distribution(intervals_ms) == {
        "count": 2,
        "min": 11.0,
        "mean": 14.0,
        "p50": 11.0,
        "p95": 17.0,
        "p99": 17.0,
        "max": 17.0,
    }


def test_position_send_trace_keeps_failed_attempts_without_counting_them_as_updates() -> None:
    trace = PositionSendTrace()
    trace.samples = deque(maxlen=2)
    trace.append(
        sent_at=1.0,
        write_duration_ms=0.5,
        fields={},
        attempt=_receipt_attempt(attempt_completed_at=1.0, wire_completed_at=0.9995),
    )
    trace.append(
        sent_at=1.01,
        write_duration_ms=None,
        fields={"generation": 3},
        attempt=PositionWriteAttempt(
            attempt_started_monotonic_seconds=1.005,
            attempt_completed_monotonic_seconds=1.01,
            status="write_error",
            attempt_duration_ms=5.0,
            error_type="TimeoutError",
            error_message="CAN write timed out",
        ),
    )
    trace.append(
        sent_at=1.02,
        write_duration_ms=0.5,
        fields={},
        attempt=_receipt_attempt(attempt_completed_at=1.02, wire_completed_at=1.0195),
    )

    rate, intervals_ms, sample_count, status = trace.update_metrics(1.02)
    failure = trace.samples[0]

    assert trace.sequence == 3
    assert trace.dropped == 1
    assert failure["sequence"] == 2
    assert rate == pytest.approx(50.0)
    assert intervals_ms == pytest.approx([20.0])
    assert sample_count == 2
    assert status == "available"
    assert failure["write_status"] == "write_error"
    assert failure["write_error_type"] == "TimeoutError"
    assert failure["write_error_message"] == "CAN write timed out"
    assert failure["attempt_started_monotonic_seconds"] == 1.005
    assert failure["attempt_completed_monotonic_seconds"] == 1.01
    assert failure["attempt_duration_ms"] == 5.0
    assert failure["can_write_duration_ms"] is None


def test_position_send_trace_requires_two_moving_receipts_for_cadence() -> None:
    trace = PositionSendTrace()
    trace.append(
        sent_at=1.0,
        write_duration_ms=1.0,
        fields={},
        attempt=_receipt_attempt(
            attempt_completed_at=1.0,
            wire_completed_at=0.999,
            write_duration_ms=1.0,
        ),
    )
    trace.append(
        sent_at=1.01,
        write_duration_ms=2.0,
        fields={"hold": True},
        attempt=_receipt_attempt(
            attempt_completed_at=1.01,
            wire_completed_at=1.009,
            write_duration_ms=2.0,
        ),
        is_hold=True,
    )
    one_rate, one_intervals, one_count, one_status = trace.update_metrics(1.01)

    assert one_rate is None
    assert one_intervals == []
    assert one_count == 1
    assert one_status == "insufficient_recent_moving_receipts"
    assert list(trace.write_durations_ms) == [1.0]

    trace.append(
        sent_at=1.02,
        write_duration_ms=None,
        fields={},
        attempt=PositionWriteAttempt(
            attempt_started_monotonic_seconds=1.01,
            attempt_completed_monotonic_seconds=1.02,
            status="success",
            attempt_duration_ms=10.0,
        ),
    )
    no_receipt_rate, _, no_receipt_count, no_receipt_status = trace.update_metrics(1.02)
    assert no_receipt_rate is None
    assert no_receipt_count == 1
    assert no_receipt_status == "insufficient_recent_moving_receipts"


def test_position_send_trace_rejects_nonmonotonic_receipt_cadence() -> None:
    trace = PositionSendTrace()
    for attempt_completed_at, wire_completed_at in (
        (1.01, 1.009),
        (1.02, 1.019),
        (1.03, 1.018),
        (1.04, 1.039),
    ):
        trace.append(
            sent_at=attempt_completed_at,
            write_duration_ms=0.5,
            fields={},
            attempt=_receipt_attempt(
                attempt_completed_at=attempt_completed_at,
                wire_completed_at=wire_completed_at,
            ),
        )

    rate, intervals_ms, sample_count, status = trace.update_metrics(1.04)

    assert rate is None
    assert intervals_ms == []
    assert sample_count == 4
    assert status == "nonincreasing_receipt_completion_times"


def test_position_send_trace_reset_clears_samples_and_counters() -> None:
    trace = PositionSendTrace()
    trace.append(sent_at=2.0, write_duration_ms=None, fields={"mode": "hold"})

    trace.reset()

    assert not trace.samples
    assert not trace.can_write_completed_times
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
