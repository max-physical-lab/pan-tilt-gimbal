from __future__ import annotations

from dataclasses import FrozenInstanceError

import pytest

from gimbalctl.motion.position_feedback import (
    MotionEncoderInput,
    SettleFeedbackInput,
    calculate_motion_encoder_readback,
    calculate_settle_feedback,
)


def test_settle_feedback_calculates_metrics_and_advances_both_sample_counters() -> None:
    result = calculate_settle_feedback(
        SettleFeedbackInput(
            coordinate_counts=1_012,
            reference_coordinate_counts=1_000,
            target_coordinate_counts=1_010,
            counts_per_platform_degree=100.0,
            speed_rpm=0,
            gear_reduction_ratio=4.0,
            previous_trace_coordinate_counts=1_011,
            tracking_samples=2,
            stationary_feedback_samples=2,
        )
    )

    assert result.relative_position_degrees == pytest.approx(0.12)
    assert result.tracking_error_degrees == pytest.approx(-0.02)
    assert result.speed_degrees_per_second == 0.0
    assert result.encoder_position_stationary is True
    assert result.tracking_tolerance_met is True
    assert result.tracking_samples == 3
    assert result.stationary_feedback_samples == 3
    assert result.tracking_samples_sufficient is True


def test_settle_feedback_preserves_rpm_sign_and_resets_counters_outside_limits() -> None:
    result = calculate_settle_feedback(
        SettleFeedbackInput(
            coordinate_counts=1_000,
            reference_coordinate_counts=1_000,
            target_coordinate_counts=1_000,
            counts_per_platform_degree=100.0,
            speed_rpm=1,
            gear_reduction_ratio=4.0,
            previous_trace_coordinate_counts=1_000,
            tracking_samples=2,
            stationary_feedback_samples=2,
        )
    )

    assert result.speed_degrees_per_second == pytest.approx(-1.5)
    assert result.encoder_position_stationary is True
    assert result.tracking_tolerance_met is False
    assert result.tracking_samples == 0
    assert result.stationary_feedback_samples == 0
    assert result.tracking_samples_sufficient is False


def test_settle_feedback_includes_tracking_speed_error_and_stationary_boundaries() -> None:
    result = calculate_settle_feedback(
        SettleFeedbackInput(
            coordinate_counts=1_000,
            reference_coordinate_counts=1_000,
            target_coordinate_counts=1_035,
            counts_per_platform_degree=100.0,
            speed_rpm=1,
            gear_reduction_ratio=24.0,
            previous_trace_coordinate_counts=1_000,
            tracking_samples=2,
            stationary_feedback_samples=2,
        )
    )

    assert result.tracking_error_degrees == pytest.approx(0.35)
    assert result.speed_degrees_per_second == pytest.approx(-0.25)
    assert result.tracking_tolerance_met is True
    assert result.tracking_samples == 3
    assert result.tracking_samples_sufficient is True
    assert result.stationary_feedback_samples == 0

    stationary = calculate_settle_feedback(
        SettleFeedbackInput(
            coordinate_counts=1_000,
            reference_coordinate_counts=1_000,
            target_coordinate_counts=1_000,
            counts_per_platform_degree=100.0,
            speed_rpm=1,
            gear_reduction_ratio=600.0,
            previous_trace_coordinate_counts=1_000,
            tracking_samples=0,
            stationary_feedback_samples=2,
        )
    )
    assert stationary.speed_degrees_per_second == pytest.approx(-0.01)
    assert stationary.stationary_feedback_samples == 3


@pytest.mark.parametrize(
    ("previous_coordinate_counts", "stationary"),
    [(1_012, True), (1_011, True), (1_010, False), (None, False), (True, False)],
)
def test_settle_feedback_stationary_counter_uses_one_count_previous_row_rule(
    previous_coordinate_counts: object,
    stationary: bool,
) -> None:
    result = calculate_settle_feedback(
        SettleFeedbackInput(
            coordinate_counts=1_012,
            reference_coordinate_counts=1_000,
            target_coordinate_counts=1_012,
            counts_per_platform_degree=100.0,
            speed_rpm=0,
            gear_reduction_ratio=4.0,
            previous_trace_coordinate_counts=previous_coordinate_counts,
            tracking_samples=0,
            stationary_feedback_samples=2,
        )
    )

    assert result.encoder_position_stationary is stationary
    assert result.stationary_feedback_samples == (3 if stationary else 0)


def test_settle_feedback_read_error_row_is_not_stationary_evidence() -> None:
    result = calculate_settle_feedback(
        SettleFeedbackInput(
            coordinate_counts=1_000,
            reference_coordinate_counts=1_000,
            target_coordinate_counts=1_000,
            counts_per_platform_degree=100.0,
            speed_rpm=0,
            gear_reduction_ratio=4.0,
            previous_trace_coordinate_counts=None,
            tracking_samples=1,
            stationary_feedback_samples=2,
        )
    )

    assert result.encoder_position_stationary is False
    assert result.stationary_feedback_samples == 0
    assert result.tracking_samples == 2


def test_motion_encoder_calculation_uses_previous_sample_and_preserves_sign() -> None:
    result = calculate_motion_encoder_readback(
        MotionEncoderInput(
            coordinate_counts=1_012,
            reference_coordinate_counts=1_000,
            target_coordinate_counts=1_010,
            counts_per_platform_degree=100.0,
            monotonic=2.01,
            previous_coordinate_counts=1_000,
            previous_monotonic=2.0,
            planned_velocity_degrees_per_second=10.0,
        )
    )

    assert result.relative_position_degrees == pytest.approx(0.12)
    assert result.tracking_error_degrees == pytest.approx(-0.02)
    assert result.sample_interval_seconds == pytest.approx(0.01)
    assert result.encoder_velocity_degrees_per_second == pytest.approx(12.0)
    assert result.velocity_error_degrees_per_second == pytest.approx(2.0)


@pytest.mark.parametrize("sample_interval", [1e-6, 0.5e-6])
def test_motion_encoder_velocity_is_unavailable_for_tiny_sample_intervals(
    sample_interval: float,
) -> None:
    result = calculate_motion_encoder_readback(
        MotionEncoderInput(
            coordinate_counts=2,
            reference_coordinate_counts=0,
            target_coordinate_counts=2,
            counts_per_platform_degree=1.0,
            monotonic=sample_interval,
            previous_coordinate_counts=0,
            previous_monotonic=0.0,
            planned_velocity_degrees_per_second=0.0,
        )
    )

    assert result.sample_interval_seconds == pytest.approx(sample_interval)
    assert result.encoder_velocity_degrees_per_second is None
    assert result.velocity_error_degrees_per_second is None


def test_feedback_calculation_inputs_and_results_are_frozen() -> None:
    values = SettleFeedbackInput(
        coordinate_counts=1_000,
        reference_coordinate_counts=1_000,
        target_coordinate_counts=1_000,
        counts_per_platform_degree=100.0,
        speed_rpm=0,
        gear_reduction_ratio=4.0,
        previous_trace_coordinate_counts=1_000,
        tracking_samples=0,
        stationary_feedback_samples=0,
    )
    result = calculate_settle_feedback(values)

    with pytest.raises(FrozenInstanceError):
        values.coordinate_counts = 1_001  # type: ignore[misc]
    with pytest.raises(FrozenInstanceError):
        result.tracking_error_degrees = 1.0  # type: ignore[misc]


def test_motion_encoder_velocity_is_unavailable_without_a_previous_valid_row() -> None:
    result = calculate_motion_encoder_readback(
        MotionEncoderInput(
            coordinate_counts=2,
            reference_coordinate_counts=0,
            target_coordinate_counts=2,
            counts_per_platform_degree=1.0,
            monotonic=2.0,
            previous_coordinate_counts=None,
            previous_monotonic=None,
            planned_velocity_degrees_per_second=0.0,
        )
    )

    assert result.sample_interval_seconds is None
    assert result.encoder_velocity_degrees_per_second is None
    assert result.velocity_error_degrees_per_second is None
