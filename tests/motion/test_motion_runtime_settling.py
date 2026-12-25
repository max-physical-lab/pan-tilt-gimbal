"""Tests for settling tolerance, endpoint correction, and position feedback."""

from __future__ import annotations

import pytest
from gimbalctl.motion.runtime import POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES, PlannedMotionRuntime
from gimbalctl.motion.runtime_model import POSITION_TRACKING_TOLERANCE_DEGREES
from motion.motion_runtime_support import _raw_encoder_sample


@pytest.mark.parametrize(
    ("encoder_residual_counts", "expected_state", "accuracy_within_tolerance"),
    [
        (46, "settled", True),
        (59, "settled", False),
        (70, "settled", False),
        (4_000, "settling", False),
    ],
)
def test_settling_tolerance_accepts_or_corrects_static_encoder_residual(
    encoder_residual_counts: int,
    expected_state: str,
    accuracy_within_tolerance: bool,
) -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=30,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )
    runtime.set_target(1, -4.5, now=0.0)

    now = 0.0
    for _ in range(2_000):
        now += 0.01
        runtime.step(0.01, now=now)
        if runtime.state_for_axis(1) == "settling":
            break
    assert runtime.state_for_axis(1) == "settling"
    target_counts = runtime.hold_setpoint(1).target_coordinate_counts

    for index in range(4):
        state = runtime.update_feedback(
            1,
            coordinate_counts=target_counts + encoder_residual_counts,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
            encoder_received_at=now + 0.1 * (index + 1) - 0.002,
        )

    assert runtime.encoder_trace_snapshot(1)["samples"][-1]["monotonic"] == pytest.approx(now + 0.398)
    expected_error = -encoder_residual_counts / runtime._axes[1].profile.position_counts_per_platform_degree
    assert POSITION_TRACKING_TOLERANCE_DEGREES == 0.20
    assert POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES == 0.35
    assert state["tracking_error_degrees"] == pytest.approx(expected_error)
    assert state["state"] == expected_state
    assert state["position_accuracy_within_tolerance"] is accuracy_within_tolerance
    if encoder_residual_counts == 100:
        assert state["endpoint_correction_count"] == 1
        assert state["endpoint_correction_last_error_degrees"] == pytest.approx(
            expected_error, abs=1e-6
        )


def test_endpoint_correction_replans_from_encoder_and_settles_on_target() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=30,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )
    runtime.set_target(1, -4.5, now=0.0)

    now = 0.0
    for _ in range(2_000):
        now += 0.01
        runtime.step(0.01, now=now)
        if runtime.state_for_axis(1) == "settling":
            break
    assert runtime.state_for_axis(1) == "settling"
    target_counts = runtime.hold_setpoint(1).target_coordinate_counts
    residual_counts = target_counts + 100

    for index in range(4):
        state = runtime.update_feedback(
            1,
            coordinate_counts=residual_counts,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
        )
    assert state["state"] == "moving"
    assert state["endpoint_correction_count"] == 1
    correction_sample = runtime.encoder_trace_snapshot(1, after_sequence=3, limit=1)[
        "samples"
    ][0]
    assert correction_sample["endpoint_correction_applied"] is True

    final_setpoint = None
    for _ in range(2_000):
        now += 0.01
        setpoints = runtime.step(0.01, now=now)
        if setpoints:
            final_setpoint = setpoints[-1]
        if runtime.state_for_axis(1) == "settling":
            break
    assert runtime.state_for_axis(1) == "settling"
    assert final_setpoint is not None
    assert final_setpoint.target_coordinate_counts == target_counts

    for index in range(3):
        state = runtime.update_feedback(
            1,
            coordinate_counts=target_counts,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
        )
    assert state["state"] == "settled"
    assert state["tracking_error_degrees"] == pytest.approx(0.0)
    assert state["endpoint_correction_count"] == 1


def test_stationary_out_of_tolerance_axis_corrects_before_reference_release() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=30,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )
    runtime.set_target(1, -4.5, now=0.0)

    now = 0.0
    for _ in range(2_000):
        now += 0.01
        runtime.step(0.01, now=now)
        if runtime.state_for_axis(1) == "settling":
            break
    assert runtime.state_for_axis(1) == "settling"
    target_counts = runtime.hold_setpoint(1).target_coordinate_counts

    for index in range(3):
        state = runtime.update_feedback(
            1,
            coordinate_counts=target_counts + 140 - index * 10,
            speed_rpm=0,
            now=now + 0.05 * (index + 1),
        )
        assert state["stationary_feedback_samples"] == 0

    for index in range(4):
        state = runtime.update_feedback(
            1,
            coordinate_counts=target_counts + 100,
            speed_rpm=0,
            now=now + 0.2 + 0.1 * (index + 1),
        )
        if index == 1:
            assert state["stationary_feedback_samples"] == 1
            runtime.record_motion_encoder_telemetry(
                1,
                _raw_encoder_sample(
                    sequence=1,
                    raw_counts=765_432,
                    received_at=now + 0.45,
                    source="auto_return",
                ),
                stream_generation=1,
                observed_at_monotonic=now + 0.46,
            )
            assert runtime.snapshot(now=now + 0.46)["axes"]["1"][
                "stationary_feedback_samples"
            ] == 1

    assert state["state"] == "moving"
    assert state["position_accuracy_within_tolerance"] is False
    assert state["tracking_speed_degrees_per_second"] == 0.0
    assert state["endpoint_correction_count"] == 1
    released = runtime.release_reference(1, now=now + 0.61)
    assert released["released"] is False
    assert released["state"] == "moving"
