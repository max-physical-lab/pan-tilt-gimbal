from dataclasses import FrozenInstanceError

import pytest

from gimbalctl.motion_feedback_cycle import MotionFeedbackCycle, MotionReadbackCycleStatus
from gimbalctl.phase1_study_evidence_reducer import (
    Phase1AxisEvidenceWindow,
    reduce_axis_evidence,
)
from gimbalctl.phase1_study_motion_acceptance import (
    MotionAcceptanceStatus,
    MotionAxis,
    assess_motion_acceptance,
)
from gimbalctl.motion_runtime import PlannedMotionRuntime


def _cycle(runtime: PlannedMotionRuntime, *, node_id: int = 1, age_ns: int = 10_000_000):
    cycle_id = runtime.next_feedback_cycle_id(node_id)
    started = 1_000_000_000 + cycle_id * 1_000_000_000
    encoder_received = started + 2_000_000
    speed_received = encoder_received + age_ns
    return MotionFeedbackCycle(
        node_id=node_id,
        read_cycle_id=cycle_id,
        owner_instance_id="owner-1",
        status=MotionReadbackCycleStatus.COMPLETE,
        cycle_started_monotonic_ns=started,
        encoder_request_started_monotonic_ns=started,
        encoder_received_monotonic_ns=encoder_received,
        coordinate_counts=100,
        speed_request_started_monotonic_ns=encoder_received,
        speed_received_monotonic_ns=speed_received,
        speed_rpm=0,
    )


def test_feedback_cycle_is_immutable_and_retains_source_timing() -> None:
    runtime = PlannedMotionRuntime()
    cycle = _cycle(runtime)

    assert cycle.encoder_sample_age_seconds == pytest.approx(0.01)
    assert cycle.as_dict()["is_fresh"] is True
    with pytest.raises(FrozenInstanceError):
        cycle.speed_rpm = 10


def test_feedback_cycle_requires_explicit_partial_or_failure_reason() -> None:
    with pytest.raises(ValueError, match="error description"):
        MotionFeedbackCycle(
            node_id=1,
            read_cycle_id=1,
            owner_instance_id="owner-1",
            status=MotionReadbackCycleStatus.PARTIAL,
            cycle_started_monotonic_ns=1,
            encoder_request_started_monotonic_ns=1,
            encoder_received_monotonic_ns=2,
            coordinate_counts=99,
            speed_request_started_monotonic_ns=None,
            speed_received_monotonic_ns=None,
            speed_rpm=None,
        )


def test_runtime_exposes_same_cycle_id_in_endpoint_and_speed_rows() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=100,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 0.0, now=0.0)
    setpoint = runtime.step(0.01, now=0.01)[0]
    runtime.mark_sent(setpoint, sent_at=0.01)
    cycle = _cycle(runtime)
    runtime.update_feedback(
        1,
        coordinate_counts=setpoint.target_coordinate_counts,
        speed_rpm=0,
        now=cycle.speed_received_monotonic_ns / 1_000_000_000,
        readback_cycle=cycle,
    )

    encoder_rows = runtime.encoder_trace_snapshot(1)["samples"]
    speed_rows = runtime.speed_trace_snapshot(1)["samples"]
    assert encoder_rows[-1]["read_cycle_id"] == cycle.read_cycle_id
    assert speed_rows[-1]["read_cycle_id"] == cycle.read_cycle_id
    assert encoder_rows[-1]["owner_instance_id"] == "owner-1"
    assert encoder_rows[-1]["is_fresh"] is True
    assert runtime.feedback_cycle_snapshot(1)["cycles"] == [cycle.as_dict()]


def test_runtime_retains_partial_cycle_without_claiming_freshness() -> None:
    runtime = PlannedMotionRuntime()
    cycle_id = runtime.next_feedback_cycle_id(2)
    partial = MotionFeedbackCycle(
        node_id=2,
        read_cycle_id=cycle_id,
        owner_instance_id="owner-1",
        status=MotionReadbackCycleStatus.PARTIAL,
        cycle_started_monotonic_ns=1_000_000_000,
        encoder_request_started_monotonic_ns=1_000_000_000,
        encoder_received_monotonic_ns=1_001_000_000,
        coordinate_counts=123,
        speed_request_started_monotonic_ns=None,
        speed_received_monotonic_ns=None,
        speed_rpm=None,
        error="0x32 timeout",
    )
    runtime.record_feedback_cycle(partial)

    row = runtime.feedback_cycle_snapshot(2)["cycles"][0]
    assert row["status"] == "partial"
    assert row["is_fresh"] is False
    assert row["error"] == "0x32 timeout"


def test_runtime_0x31_0x32_rows_join_in_frozen_phase1_reducer() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=100,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 0.0, now=0.0)
    setpoint = runtime.step(0.01, now=0.01)[0]
    runtime.mark_sent(setpoint, sent_at=0.01)
    for index in range(3):
        cycle_id = runtime.next_feedback_cycle_id(1)
        started = 1_000_000_000 + index * 110_000_000
        encoder_received = started + 2_000_000
        speed_received = encoder_received + 2_000_000
        runtime.update_feedback(
            1,
            coordinate_counts=setpoint.target_coordinate_counts,
            speed_rpm=0,
            now=speed_received / 1_000_000_000,
            readback_cycle=MotionFeedbackCycle(
                node_id=1,
                read_cycle_id=cycle_id,
                owner_instance_id="owner-1",
                status=MotionReadbackCycleStatus.COMPLETE,
                cycle_started_monotonic_ns=started,
                encoder_request_started_monotonic_ns=started,
                encoder_received_monotonic_ns=encoder_received,
                coordinate_counts=setpoint.target_coordinate_counts,
                speed_request_started_monotonic_ns=encoder_received,
                speed_received_monotonic_ns=speed_received,
                speed_rpm=0,
            ),
        )

    write_rows = tuple(
        {
            "sequence": index,
            "path_id": "path-1",
            "stale_generation_at_completion": False,
            "hold": False,
            "write_status": "success",
            "velocity_degrees_per_second": 1.0,
            "write_timing_source": "can_tx_receipt",
            "write_completed_monotonic_seconds": 1.0 + (index - 1) * 0.01,
        }
        for index in (1, 2)
    )
    encoder_telemetry = tuple(
        {
            "sample_kind": "raw_encoder_0x35_telemetry",
            "status": "ok",
            "planner_feedback": False,
            "position_metrics_available": False,
            "source": "poll",
            "source_sequence": index,
            "received_at_monotonic_seconds": 1.0 + (index - 1) * 0.01,
            "sample_age_seconds": 0.001,
            "raw_encoder_counts_0x35": 1000 + index,
            "stream_generation": 1,
        }
        for index in (1, 2)
    )
    window = Phase1AxisEvidenceWindow(
        axis=MotionAxis.PAN,
        target_rate_hz=100,
        maximum_absolute_target_offset_degrees=0.0,
        owner_instance_id="owner-1",
        expected_owner_instance_id="owner-1",
        path_id="path-1",
        expected_encoder_source="poll",
        f5_rows=write_rows,
        encoder_0x35_rows=encoder_telemetry,
        settle_rows=tuple(runtime.encoder_trace_snapshot(1)["samples"]),
        speed_rows=tuple(runtime.speed_trace_snapshot(1)["samples"]),
        runtime_settled=runtime.state_for_axis(1) == "settled",
    )

    reduced = reduce_axis_evidence(window)
    assert reduced.integrity_gaps == ()
    assert [item.read_cycle_id for item in reduced.motion.axes[0].endpoint_samples] == [1, 2, 3]
    assert reduced.motion.axes[0].peak_tracking_error_degrees == 0.0
    assert reduced.rate.encoder_rate_hz == 100.0
    assert assess_motion_acceptance(reduced.motion).status is MotionAcceptanceStatus.PASSED
