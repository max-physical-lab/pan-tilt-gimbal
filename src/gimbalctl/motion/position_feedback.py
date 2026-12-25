"""Pure encoder feedback calculations and per-axis settle progress.

The motion runtime owns API-input validation, trace selection and mutation,
locking, endpoint correction, and coordinated state transitions. This module
consumes caller-selected sample values and returns immutable calculations only.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass


F6_RPM_TO_COORDINATE_DIRECTION = -1
POSITION_SETTLE_VELOCITY_EPSILON_DPS = 0.01
POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES = 0.35
POSITION_TRACKING_SPEED_TOLERANCE_DPS = 0.25
POSITION_TRACKING_REQUIRED_SAMPLES = 3
POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS = 0.5


def path_outcome(target: Mapping[int, float], pose: Mapping[int, float | None]) -> str:
    """done: every axis was read back at its target; short: one was read back elsewhere; stale: one was not read back."""

    misses = [None if at is None else abs(at - target[node_id]) for node_id, at in pose.items()]
    if None in misses:
        return "stale"
    return "done" if max(misses) <= POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES else "short"


@dataclass(frozen=True)
class SettleFeedbackInput:
    """Settle-readback values and prior-row coordinate selected by the runtime."""

    coordinate_counts: int
    reference_coordinate_counts: int
    target_coordinate_counts: int
    counts_per_platform_degree: float
    speed_rpm: int
    gear_reduction_ratio: float
    previous_trace_coordinate_counts: object
    tracking_samples: int
    stationary_feedback_samples: int


@dataclass(frozen=True)
class SettleFeedbackResult:
    """Position, speed, and single-axis settle-counter calculations."""

    relative_position_degrees: float
    tracking_error_degrees: float
    speed_degrees_per_second: float
    encoder_position_stationary: bool
    tracking_samples: int
    stationary_feedback_samples: int
    tracking_tolerance_met: bool
    tracking_samples_sufficient: bool


@dataclass(frozen=True)
class MotionEncoderInput:
    """Position sample and latest valid encoder sample chosen by the runtime.

    Raw 0x35 telemetry can provide count deltas and velocity without sharing
    the 0x31 zero-adjusted coordinate origin. In that case both position
    coordinates are ``None`` and only velocity fields are calculated.
    """

    coordinate_counts: int
    reference_coordinate_counts: int | None
    target_coordinate_counts: int | None
    counts_per_platform_degree: float
    monotonic: float
    previous_coordinate_counts: int | None
    previous_monotonic: float | None
    planned_velocity_degrees_per_second: float | None


@dataclass(frozen=True)
class MotionEncoderResult:
    """Pure position and encoder-derived velocity metrics for one sample."""

    relative_position_degrees: float | None
    tracking_error_degrees: float | None
    sample_interval_seconds: float | None
    encoder_velocity_degrees_per_second: float | None
    velocity_error_degrees_per_second: float | None


def _position_metrics(
    coordinate_counts: int,
    reference_coordinate_counts: int,
    target_coordinate_counts: int,
    counts_per_platform_degree: float,
) -> tuple[float, float]:
    relative_position_degrees = (
        coordinate_counts - reference_coordinate_counts
    ) / counts_per_platform_degree
    tracking_error_degrees = (
        target_coordinate_counts - coordinate_counts
    ) / counts_per_platform_degree
    return relative_position_degrees, tracking_error_degrees


def calculate_settle_feedback(
    values: SettleFeedbackInput,
) -> SettleFeedbackResult:
    """Calculate a settle readback without consulting or mutating runtime state."""

    relative_position_degrees, tracking_error_degrees = _position_metrics(
        values.coordinate_counts,
        values.reference_coordinate_counts,
        values.target_coordinate_counts,
        values.counts_per_platform_degree,
    )
    speed_degrees_per_second = (
        F6_RPM_TO_COORDINATE_DIRECTION
        * values.speed_rpm
        * 6.0
        / values.gear_reduction_ratio
    )
    previous_coordinate_counts = values.previous_trace_coordinate_counts
    encoder_position_stationary = (
        isinstance(previous_coordinate_counts, int)
        and not isinstance(previous_coordinate_counts, bool)
        and abs(values.coordinate_counts - previous_coordinate_counts) <= 1
    )
    if (
        abs(speed_degrees_per_second) <= POSITION_SETTLE_VELOCITY_EPSILON_DPS
        and encoder_position_stationary
    ):
        stationary_feedback_samples = values.stationary_feedback_samples + 1
    else:
        stationary_feedback_samples = 0

    tracking_tolerance_met = (
        abs(tracking_error_degrees) <= POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES
        and abs(speed_degrees_per_second) <= POSITION_TRACKING_SPEED_TOLERANCE_DPS
    )
    tracking_samples = values.tracking_samples + 1 if tracking_tolerance_met else 0
    return SettleFeedbackResult(
        relative_position_degrees=relative_position_degrees,
        tracking_error_degrees=tracking_error_degrees,
        speed_degrees_per_second=speed_degrees_per_second,
        encoder_position_stationary=encoder_position_stationary,
        tracking_samples=tracking_samples,
        stationary_feedback_samples=stationary_feedback_samples,
        tracking_tolerance_met=tracking_tolerance_met,
        tracking_samples_sufficient=(
            tracking_samples >= POSITION_TRACKING_REQUIRED_SAMPLES
        ),
    )


def calculate_motion_encoder_readback(
    values: MotionEncoderInput,
) -> MotionEncoderResult:
    """Calculate motion telemetry using the latest valid prior encoder row.

    Position metrics require coordinates in the same zero-adjusted frame.
    Velocity is derived from count deltas and remains valid for raw 0x35
    observations, whose origin is intentionally independent of 0x31.
    """

    if (values.reference_coordinate_counts is None) != (values.target_coordinate_counts is None):
        raise ValueError("reference and target coordinates must both be present or both be absent")
    if values.reference_coordinate_counts is None:
        relative_position_degrees = None
        tracking_error_degrees = None
    else:
        assert values.target_coordinate_counts is not None
        relative_position_degrees, tracking_error_degrees = _position_metrics(
            values.coordinate_counts,
            values.reference_coordinate_counts,
            values.target_coordinate_counts,
            values.counts_per_platform_degree,
        )
    sample_interval_seconds = None
    encoder_velocity_degrees_per_second = None
    velocity_error_degrees_per_second = None
    if values.previous_coordinate_counts is not None and values.previous_monotonic is not None:
        sample_interval_seconds = values.monotonic - values.previous_monotonic
        if sample_interval_seconds > 1e-6:
            encoder_velocity_degrees_per_second = (
                values.coordinate_counts - values.previous_coordinate_counts
            ) / values.counts_per_platform_degree / sample_interval_seconds
            if values.planned_velocity_degrees_per_second is not None:
                velocity_error_degrees_per_second = (
                    encoder_velocity_degrees_per_second
                    - values.planned_velocity_degrees_per_second
                )
    return MotionEncoderResult(
        relative_position_degrees=relative_position_degrees,
        tracking_error_degrees=tracking_error_degrees,
        sample_interval_seconds=sample_interval_seconds,
        encoder_velocity_degrees_per_second=encoder_velocity_degrees_per_second,
        velocity_error_degrees_per_second=velocity_error_degrees_per_second,
    )
