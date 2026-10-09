"""Tests for encoder telemetry, settling, and motion trace derivation."""

from __future__ import annotations

import math

import pytest
from gimbalctl.motion.runtime import PlannedMotionRuntime
from motion.motion_runtime_support import _raw_encoder_sample


def test_raw_encoder_telemetry_preserves_rx_metadata_and_rejects_duplicate_or_reordered_samples() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=10_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 10.0, now=0.0)
    runtime.step(0.01, now=0.01)
    counts_per_degree = runtime._axes[1].profile.position_counts_per_platform_degree
    first_count = 20_000

    first = _raw_encoder_sample(
        sequence=1,
        raw_counts=first_count,
        received_at=0.02,
        source="poll",
    )
    second = _raw_encoder_sample(
        sequence=2,
        raw_counts=first_count + round(counts_per_degree * 0.5),
        received_at=0.12,
        source="auto_return",
    )
    runtime.record_motion_encoder_telemetry(1, first, stream_generation=7)
    runtime.record_motion_encoder_telemetry(1, second, stream_generation=7)

    assert runtime.record_motion_encoder_telemetry(1, second, stream_generation=7) is None
    assert runtime.record_motion_encoder_telemetry(
        1,
        _raw_encoder_sample(
            sequence=1,
            raw_counts=first_count + 100,
            received_at=0.13,
            source="poll",
        ),
        stream_generation=7,
    ) is None
    assert runtime.record_motion_encoder_telemetry(
        1,
        _raw_encoder_sample(
            sequence=2,
            raw_counts=first_count + 100,
            received_at=0.13,
            source="poll",
        ),
        stream_generation=7,
    ) is None
    assert runtime.record_motion_encoder_telemetry(
        1,
        _raw_encoder_sample(
            sequence=3,
            raw_counts=first_count + 200,
            received_at=0.11,
            source="auto_return",
        ),
        stream_generation=7,
    ) is None

    accepted = _raw_encoder_sample(
        sequence=4,
        raw_counts=first_count + round(counts_per_degree * 1.5),
        received_at=0.22,
        source="auto_return",
    )
    runtime.record_motion_encoder_telemetry(1, accepted, stream_generation=7)
    trace = runtime.encoder_trace_snapshot(1)
    rows = [row for row in trace["samples"] if row["sample_kind"] == "raw_encoder_0x35_telemetry"]

    assert [row["source_sequence"] for row in rows] == [1, 2, 4]
    assert [row["source"] for row in rows] == ["poll", "auto_return", "auto_return"]
    assert [row["received_at_monotonic_seconds"] for row in rows] == [0.02, 0.12, 0.22]
    assert rows[1]["monotonic"] == 0.12
    assert rows[1]["encoder_velocity_degrees_per_second"] == pytest.approx(5.0, abs=0.05)
    assert rows[2]["encoder_velocity_degrees_per_second"] == pytest.approx(10.0, abs=0.05)
    assert all(row["position_metrics_available"] is False for row in rows)
    assert all(row["planner_feedback"] is False for row in rows)
    assert all("tracking_error_degrees" not in row for row in rows)
    assert all("planned_velocity_degrees_per_second" not in row for row in rows)
    assert all("velocity_error_degrees_per_second" not in row for row in rows)
    assert all("target_degrees" not in row for row in rows)
    assert runtime.snapshot(now=0.23)["axes"]["1"]["state"] == "moving"

    restarted_owner_sample = _raw_encoder_sample(
        sequence=1,
        raw_counts=first_count + round(counts_per_degree * 1.6),
        received_at=0.32,
        source="poll",
    )
    runtime.record_motion_encoder_telemetry(1, restarted_owner_sample, stream_generation=8)
    restarted = [
        row
        for row in runtime.encoder_trace_snapshot(1)["samples"]
        if row["sample_kind"] == "raw_encoder_0x35_telemetry"
    ][-1]
    assert restarted["source_sequence"] == 1
    assert restarted["stream_generation"] == 8
    assert restarted["encoder_velocity_degrees_per_second"] is None


def test_raw_encoder_telemetry_reports_receive_observation_times_and_backlog_age() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=10_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 5.0, now=0.0)
    runtime.step(0.01, now=0.01)

    result = runtime.record_motion_encoder_telemetry(
        1,
        _raw_encoder_sample(
            sequence=1,
            raw_counts=123_456,
            received_at=10.0,
            source="poll",
        ),
        stream_generation=1,
        observed_at_monotonic=12.5,
    )
    assert result is not None
    row = next(
        row
        for row in runtime.encoder_trace_snapshot(1)["samples"]
        if row["sample_kind"] == "raw_encoder_0x35_telemetry"
    )
    assert row["monotonic"] == row["received_at_monotonic_seconds"] == 10.0
    assert row["observed_at_monotonic_seconds"] == 12.5
    assert row["sample_age_seconds"] == 2.5
    assert row["sample_age_seconds"] >= 0


@pytest.mark.parametrize("source", ["poll", "auto_return"])
def test_poll_and_auto_return_samples_share_raw_encoder_velocity_semantics(source: str) -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=10_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 5.0, now=0.0)
    runtime.step(0.01, now=0.01)
    counts_per_degree = runtime._axes[1].profile.position_counts_per_platform_degree

    for sequence, (raw_counts, received_at) in enumerate(
        ((40_000, 0.02), (40_000 + round(counts_per_degree * 0.4), 0.12)),
        start=1,
    ):
        runtime.record_motion_encoder_telemetry(
            1,
            _raw_encoder_sample(
                sequence=sequence,
                raw_counts=raw_counts,
                received_at=received_at,
                source=source,
            ),
            stream_generation=1,
        )

    rows = [
        row
        for row in runtime.encoder_trace_snapshot(1)["samples"]
        if row["sample_kind"] == "raw_encoder_0x35_telemetry"
    ]
    assert len(rows) == 2
    assert all(row["source"] == source for row in rows)
    assert rows[-1]["encoder_velocity_degrees_per_second"] == pytest.approx(4.0, abs=0.05)
    assert rows[-1]["position_metrics_available"] is False


def test_settle_stationarity_uses_immediately_previous_trace_row_after_read_error() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=10_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 0.0, now=0.0)
    setpoint = runtime.step(0.01, now=0.01)[0]
    runtime.mark_sent(setpoint, sent_at=0.01)
    runtime.record_motion_encoder_readback(
        1,
        coordinate_counts=setpoint.target_coordinate_counts,
        now=0.04,
    )
    runtime.record_motion_encoder_readback_error(
        1,
        error="CanTimeout: intervening encoder sample missed",
        now=0.05,
    )

    state = runtime.update_feedback(
        1,
        coordinate_counts=setpoint.target_coordinate_counts,
        speed_rpm=0,
        now=0.1,
    )

    assert state["stationary_feedback_samples"] == 0
    assert state["tracking_samples"] == 1
    encoder_trace = runtime.encoder_trace_snapshot(1)
    assert [sample["status"] for sample in encoder_trace["samples"]] == [
        "ok",
        "read_error",
        "ok",
    ]


def test_motion_encoder_trace_derives_continuous_velocity_and_preserves_errors() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 10.0, now=0.0)
    runtime.step(0.01, now=0.01)
    first = runtime.record_motion_encoder_readback(
        1,
        coordinate_counts=0,
        now=0.02,
    )
    counts_per_degree = runtime._axes[1].profile.position_counts_per_platform_degree
    runtime.record_motion_encoder_readback_error(
        1,
        error="CanTimeout: skipped velocity sample",
        now=0.025,
    )
    runtime.step(0.01, now=0.03)
    runtime.record_motion_encoder_readback(
        1,
        coordinate_counts=round(counts_per_degree * 0.3),
        now=0.03,
    )
    runtime.record_motion_encoder_readback_error(
        1,
        error="CanTimeout: no encoder response",
        now=0.04,
    )

    trace = runtime.encoder_trace_snapshot(1)
    assert first["encoder_feedback_sequence"] == 1
    assert trace["latest_sequence"] == 4
    assert trace["samples"][1]["status"] == "read_error"
    assert trace["samples"][2]["sample_kind"] == "motion_encoder"
    assert trace["samples"][2]["encoder_velocity_degrees_per_second"] == pytest.approx(
        30.0,
        abs=0.05,
    )
    assert trace["samples"][2]["encoder_velocity_radians_per_second"] == pytest.approx(
        30.0 * math.pi / 180.0,
        abs=1e-3,
    )
    assert trace["samples"][2]["velocity_error_degrees_per_second"] is not None
    assert trace["samples"][3]["status"] == "read_error"
    assert tuple(trace["samples"][2]) == (
        "sequence",
        "sample_kind",
        "status",
        "monotonic",
        "coordinate_counts",
        "relative_position_degrees",
        "tracking_error_degrees",
        "planned_position_degrees",
        "planned_velocity_degrees_per_second",
        "planned_velocity_radians_per_second",
        "encoder_velocity_degrees_per_second",
        "encoder_velocity_radians_per_second",
        "velocity_error_degrees_per_second",
        "sample_interval_seconds",
        "target_degrees",
        "endpoint_correction_count",
    )
