"""Versioned static types for the existing motion status dictionaries.

These ``TypedDict`` declarations describe the dictionaries already produced by
``PlannedMotionRuntime``. They add no runtime wrapper and do not define a JSON
schema version field; the V1 suffix versions the internal Python contract.
"""

from __future__ import annotations

from typing import Literal, TypedDict


class MotionPositionRangeV1(TypedDict):
    """Configured angular range reported for one axis."""

    minimum: float | None
    maximum: float | None


class MotionDistributionV1(TypedDict):
    """Nearest-rank timing statistics returned by the motion trace helper."""

    count: int
    min: float
    mean: float
    p50: float
    p95: float
    p99: float
    max: float


MotionAxisModeV1 = Literal["planned_position", "speed"]
MotionAxisStateV1 = Literal[
    "speed",
    "ready",
    "moving",
    "stopping",
    "settling",
    "settled",
    "fault",
]


class MotionAxisSnapshotV1(TypedDict):
    """All fixed fields in the current per-axis motion status mapping."""

    node_id: int
    mode: MotionAxisModeV1
    state: MotionAxisStateV1
    reference_captured: bool
    reference_coordinate_counts: int | None
    position_range_degrees: MotionPositionRangeV1
    gear_reduction_ratio_motor_rev_per_platform_rev: float
    motor_subdivision: int
    f5_speed_command_scale: float
    max_velocity_degrees_per_second: float
    max_acceleration_degrees_per_second_squared: float
    max_jerk_degrees_per_second_cubed: float
    f5_speed_limit_rpm: int
    f5_speed_command_value: int
    f5_effective_speed_limit_motor_rpm: float
    f5_effective_speed_limit_degrees_per_second: float
    f5_acceleration_parameter: int
    target_degrees: float | None
    tracking_error_degrees: float | None
    position_accuracy_within_tolerance: bool | None
    tracking_speed_degrees_per_second: float | None
    tracking_samples: int
    stationary_feedback_samples: int
    endpoint_correction_count: int
    endpoint_correction_attempts: int
    endpoint_correction_last_error_degrees: float | None
    feedback_age_seconds: float | None
    planned_position_degrees: float | None
    planned_velocity_degrees_per_second: float | None
    planned_acceleration_degrees_per_second_squared: float | None
    planned_jerk_degrees_per_second_cubed: float | None
    trajectory_remaining_seconds: float | None
    planned_peak_velocity_degrees_per_second: float | None
    planned_peak_acceleration_degrees_per_second_squared: float | None
    planned_peak_jerk_degrees_per_second_cubed: float | None
    velocity_cap_reached: bool | None
    observed_peak_velocity_degrees_per_second: float
    last_sent_coordinate_counts: int | None
    last_send_age_seconds: float | None
    last_can_write_age_seconds: float | None
    command_count: int
    successful_f5_write_count: int
    due_tick_count: int
    trace_sequence: int
    trace_dropped_samples: int
    measured_update_rate_hz: float | None
    position_update_rate_hz: float | None
    update_interval_ms: MotionDistributionV1 | None
    can_write_duration_ms: MotionDistributionV1 | None
    can_update_timing_sample_count: int
    can_update_timing_status: Literal[
        "available",
        "insufficient_recent_moving_receipts",
        "nonincreasing_receipt_completion_times",
    ]
    scheduled_tick_count: int
    deadline_miss_ratio: float | None
    command_loss_ratio: float | None
    busy_tick_count: int
    missed_deadline_count: int
    f5_write_error_count: int
    stale_generation_write_count: int
    encoder_feedback_sequence: int
    encoder_feedback_dropped_samples: int
    write_error: str | None


class MotionStatusSnapshotV1(TypedDict):
    """All fixed fields in the current whole-runtime motion status mapping."""

    status: Literal["ok"]
    controller: Literal["pi_jerk_limited_f5_position"]
    requested_update_rate_hz: int
    supported_update_rates_hz: list[int]
    coordinated_path: dict[str, object] | None
    axis_coordinates: Literal["relative to captured 0x31 coordinate; no homing or 0x92 zero"]
    axes: dict[str, MotionAxisSnapshotV1]
