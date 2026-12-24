"""Per-axis planned-position state transitions.

This module owns one axis' validated position-mode lifecycle. The caller
serializes access and coordinates paths spanning multiple axes; this object
does not acquire locks or perform CAN/API I/O.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from gimbalctl.motion.axis_planner import JerkLimitedAxisPlanner
from gimbalctl.motion.value_types import AxisLimits, MotionIntent, MotionMode, MotionReference
from gimbalctl.motion.axis_profiles import F5_SPEED_PARAMETER_BASE_SUBDIVISION, MotionAxisProfile
from gimbalctl.motion.send_trace import (
    EncoderFeedbackTrace,
    PositionCommandMetrics,
    PositionSendTrace,
    SpeedReadbackTrace,
)
from gimbalctl.motion.position_feedback import (
    POSITION_TRACKING_REQUIRED_SAMPLES,
    POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES,
    SettleFeedbackResult,
)


POSITION_STOP_SPEED_EPSILON_DPS = 0.05
MAX_ENDPOINT_CORRECTION_DEGREES = 1.0
MAX_ENDPOINT_CORRECTION_ATTEMPTS = 2


@dataclass
class AxisPositionState:
    """Mutable state and transitions for one planned-position axis.

    Runtime-level input validation and the lock that protects these fields
    remain in ``PlannedMotionRuntime``. Multi-axis admission, cancellation,
    and settle barriers also remain with that coordinator.
    """

    profile: MotionAxisProfile
    f5_speed_command_scale: float = field(init=False)
    motor_subdivision: int = F5_SPEED_PARAMETER_BASE_SUBDIVISION
    limits: AxisLimits | None = None
    planner: JerkLimitedAxisPlanner | None = None
    reference_coordinate_counts: int | None = None
    state: str = "speed"
    target_deg: float | None = None
    intent_sequence: int = 0
    generation: int = 0
    reference_generation: int = 0
    last_reference: MotionReference | None = None
    command_metrics: PositionCommandMetrics = field(default_factory=PositionCommandMetrics)
    position_trace: PositionSendTrace = field(default_factory=PositionSendTrace)
    speed_trace: SpeedReadbackTrace = field(default_factory=SpeedReadbackTrace)
    encoder_trace: EncoderFeedbackTrace = field(default_factory=EncoderFeedbackTrace)
    planned_profile: dict[str, Any] | None = None
    write_error: str | None = None
    tracking_error_degrees: float | None = None
    tracking_speed_dps: float | None = None
    tracking_samples: int = 0
    stationary_feedback_samples: int = 0
    last_feedback_at: float = 0.0
    endpoint_correction_count: int = 0
    endpoint_correction_attempts: int = 0
    endpoint_correction_last_error_degrees: float | None = None
    path_id: str | None = None  # the coordinated path that last moved this axis from its reference
    settle_position_deg: float | None = None

    def __post_init__(self) -> None:
        self.f5_speed_command_scale = self.profile.f5_speed_command_scale

    @property
    def still_position_deg(self) -> float | None:
        """The last 0x31 position, if it was read standing still and no motion was commanded since."""

        return self.settle_position_deg if self.stationary_feedback_samples else None

    def capture_reference(
        self,
        *,
        coordinate_counts: int,
        motor_subdivision: int,
        limits: AxisLimits,
        initial_velocity_dps: float,
        now: float,
    ) -> None:
        """Commit a reference after the runtime has validated its envelope."""

        self.generation += 1
        self.reference_generation += 1
        self.motor_subdivision = motor_subdivision
        self.intent_sequence = 0
        self.reference_coordinate_counts = coordinate_counts
        self.limits = limits
        self.target_deg = 0.0
        self.write_error = None
        self.command_metrics.reset_for_reference(
            coordinate_counts=coordinate_counts,
            captured_at=now,
        )
        self.position_trace.reset()
        self.speed_trace.reset()
        self.encoder_trace.reset()
        self.tracking_error_degrees = None
        self.tracking_speed_dps = None
        self.tracking_samples = 0
        self.stationary_feedback_samples = 0
        self.last_feedback_at = 0.0
        self.endpoint_correction_count = 0
        self.endpoint_correction_attempts = 0
        self.endpoint_correction_last_error_degrees = None
        self.path_id = None
        self.planned_profile = None
        self.planner = JerkLimitedAxisPlanner(
            limits,
            initial_position_deg=0.0,
            initial_velocity_dps=initial_velocity_dps,
        )
        if abs(initial_velocity_dps) <= POSITION_STOP_SPEED_EPSILON_DPS:
            self.state = "ready"
            self.last_reference = None
            return

        self.intent_sequence = 1
        self.planner.apply(
            MotionIntent(
                self.profile.node_id,
                self.intent_sequence,
                "mode-transition",
                MotionMode.STOP,
                0.0,
                1.0,
            ),
            received_at=now,
        )
        self.state = "stopping"
        self.planned_profile = self.planner.profile_summary()
        self.last_reference = None

    def accept_target(self, target_deg: float, *, now: float) -> None:
        """Start a validated static target on this axis."""

        assert self.planner is not None
        self.intent_sequence += 1
        self.generation += 1
        self.planner.apply(
            MotionIntent(
                self.profile.node_id,
                self.intent_sequence,
                "operator-panel",
                MotionMode.ANGLE,
                target_deg,
                10.0,
            ),
            received_at=now,
        )
        self.state = "moving"
        self.path_id = None
        self.target_deg = target_deg
        self.planned_profile = self.planner.profile_summary()
        self.speed_trace.reset_observed_peak()
        self.write_error = None
        self.tracking_error_degrees = None
        self.tracking_speed_dps = None
        self.tracking_samples = 0
        self.stationary_feedback_samples = 0
        self.endpoint_correction_attempts = 0

    def configure_velocity_cap(
        self,
        *,
        limits: AxisLimits,
        speed_command_scale: float,
        current_position: float,
    ) -> None:
        """Apply a runtime-validated idle-axis profile update."""

        self.limits = limits
        self.f5_speed_command_scale = speed_command_scale
        self.planner = JerkLimitedAxisPlanner(
            limits,
            initial_position_deg=current_position,
        )
        self.target_deg = current_position
        self.planned_profile = None

    def record_motion_encoder_metrics(
        self,
        *,
        tracking_error_degrees: float,
        now: float,
    ) -> None:
        self.tracking_error_degrees = tracking_error_degrees
        self.last_feedback_at = now

    def begin_coordinated_path(
        self,
        *,
        path_id: str,
        target_deg: float,
        moving: bool,
        planned_profile: dict[str, Any],
        first_sample: tuple[float, float, float, float],
        duration_seconds: float,
    ) -> None:
        """Initialize this axis for a coordinator-admitted shared path."""

        self.generation += 1
        self.intent_sequence += 1
        self.path_id = path_id
        self.target_deg = target_deg
        self.state = "moving" if moving else "settled"
        self.write_error = None
        self.tracking_error_degrees = None
        self.tracking_speed_dps = None
        self.tracking_samples = 0
        self.stationary_feedback_samples = 0
        self.endpoint_correction_attempts = 0
        self.speed_trace.reset_observed_peak()
        self.planned_profile = planned_profile
        self.last_reference = MotionReference(
            position_deg=first_sample[0],
            velocity_dps=first_sample[1],
            acceleration_dps2=first_sample[2],
            jerk_dps3=first_sample[3],
            active_mode=MotionMode.ANGLE,
            target=self.target_deg,
            intent_sequence=self.intent_sequence,
            intent_age_seconds=0.0,
            stale_transition=False,
            trajectory_duration_seconds=duration_seconds,
            trajectory_remaining_seconds=duration_seconds,
        )

    def accept_path_reference(self, reference: MotionReference) -> None:
        """Store a sampled reference supplied by the dual-axis planner."""

        self.last_reference = reference

    def advance(self, dt_seconds: float, *, now: float) -> MotionReference | None:
        """Advance the per-axis planner without deciding shared path timing."""

        if self.state not in {"moving", "stopping"} or self.planner is None:
            return None
        reference = self.planner.step(dt_seconds, now=now)
        self.last_reference = reference
        return reference

    def mark_trajectory_settling(self, reference: MotionReference) -> None:
        self.state = "settling"
        self.target_deg = reference.position_deg

    def finish_coordinated_path(
        self,
        *,
        reference: MotionReference,
        target_deg: float,
    ) -> None:
        """Turn a terminal path sample into a stationary encoder target."""

        self.state = "settling"
        self.tracking_samples = 0
        self.stationary_feedback_samples = 0
        self.planner = JerkLimitedAxisPlanner(
            self.limits or self.profile.limits,
            initial_position_deg=reference.position_deg,
        )
        self.target_deg = target_deg

    def begin_stationary_settle(self, position_deg: float) -> None:
        """Invalidate no generation; use for an already stationary axis stop."""

        self.state = "settling"
        self.target_deg = position_deg
        self.last_reference = MotionReference(
            position_deg=position_deg,
            velocity_dps=0.0,
            acceleration_dps2=0.0,
            jerk_dps3=0.0,
            active_mode=MotionMode.ANGLE,
            target=position_deg,
            intent_sequence=self.intent_sequence,
            intent_age_seconds=0.0,
            stale_transition=False,
            trajectory_duration_seconds=0.0,
            trajectory_remaining_seconds=0.0,
        )
        self.tracking_samples = 0
        self.stationary_feedback_samples = 0

    def start_single_axis_stop(self, *, now: float) -> None:
        """Apply a stop intent to the already-running single-axis planner."""

        assert self.planner is not None
        self.intent_sequence += 1
        self.generation += 1
        position = self.last_reference.position_deg if self.last_reference else 0.0
        self.planner.apply(
            MotionIntent(
                self.profile.node_id,
                self.intent_sequence,
                "operator-stop",
                MotionMode.STOP,
                0.0,
                1.0,
            ),
            received_at=now,
        )
        self.state = "stopping"
        self.target_deg = position
        self.tracking_samples = 0
        self.stationary_feedback_samples = 0

    def mark_coordinated_settled(self) -> None:
        """Apply the coordinator's all-axes-settled decision to this axis."""

        self.state = "settled"

    def invalidate_coordinated_cancel(self, position_deg: float) -> None:
        """Invalidate this axis' queued commands during global path cancel."""

        self.generation += 1
        self.intent_sequence += 1
        self.begin_stationary_settle(position_deg)

    def invalidate_command(self) -> None:
        """Advance command identity before installing a stop or fault."""

        self.generation += 1
        self.intent_sequence += 1

    def start_stop_planner(
        self,
        *,
        initial_state: tuple[float, float, float, float],
        now: float,
    ) -> None:
        """Install a stop planner from a runtime-selected kinematic sample."""

        assert self.limits is not None
        planner = JerkLimitedAxisPlanner(
            self.limits,
            initial_position_deg=initial_state[0],
            initial_velocity_dps=initial_state[1],
            initial_acceleration_dps2=initial_state[2],
            initial_jerk_dps3=initial_state[3],
        )
        planner.apply(
            MotionIntent(
                self.profile.node_id,
                self.intent_sequence,
                "operator-stop",
                MotionMode.STOP,
                0.0,
                1.0,
            ),
            received_at=now,
        )
        self.planner = planner
        self.target_deg = initial_state[0]
        self.state = "stopping"
        self.planned_profile = planner.profile_summary()
        self.stationary_feedback_samples = 0
        self.tracking_samples = 0

    def update_settle_feedback(
        self,
        feedback: SettleFeedbackResult,
        *,
        now: float,
        coordinated_path_active: bool,
    ) -> None:
        """Apply the per-axis portion of a validated settle calculation."""

        self.tracking_error_degrees = feedback.tracking_error_degrees
        self.tracking_speed_dps = feedback.speed_degrees_per_second
        self.stationary_feedback_samples = feedback.stationary_feedback_samples
        self.last_feedback_at = now
        self.settle_position_deg = feedback.relative_position_degrees
        self.tracking_samples = feedback.tracking_samples
        if feedback.tracking_tolerance_met:
            if feedback.tracking_samples_sufficient and not coordinated_path_active:
                self.state = "settled"
        else:
            self.state = "settling"

    def start_endpoint_correction(
        self,
        *,
        coordinate_counts: int,
        speed_dps: float,
        error_degrees: float,
        now: float,
    ) -> bool:
        """Replan a small stationary endpoint residual from live encoder data."""

        if (
            self.stationary_feedback_samples < POSITION_TRACKING_REQUIRED_SAMPLES
            or self.endpoint_correction_attempts >= MAX_ENDPOINT_CORRECTION_ATTEMPTS
            or abs(error_degrees) <= POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES
            or abs(error_degrees) > MAX_ENDPOINT_CORRECTION_DEGREES
            or self.limits is None
            or self.target_deg is None
            or self.reference_coordinate_counts is None
        ):
            return False

        measured_position = self.profile.coordinate_degrees(
            coordinate_counts,
            self.reference_coordinate_counts,
        )
        try:
            self.limits.validate_angle(measured_position)
            self.limits.validate_angle(self.target_deg)
            planner = JerkLimitedAxisPlanner(
                self.limits,
                initial_position_deg=measured_position,
                initial_velocity_dps=speed_dps,
            )
            self.intent_sequence += 1
            planner.apply(
                MotionIntent(
                    axis=self.profile.node_id,
                    sequence=self.intent_sequence,
                    source="position-endpoint-correction",
                    mode=MotionMode.ANGLE,
                    target=self.target_deg,
                    valid_for_seconds=10.0,
                ),
                received_at=now,
            )
        except ValueError:
            return False

        self.generation += 1
        self.planner = planner
        self.state = "moving"
        self.planned_profile = planner.profile_summary()
        self.tracking_samples = 0
        self.stationary_feedback_samples = 0
        self.endpoint_correction_count += 1
        self.endpoint_correction_attempts += 1
        self.endpoint_correction_last_error_degrees = round(error_degrees, 6)
        return True

    def release_reference(self) -> None:
        """Return this axis to speed mode after the runtime's release gate."""

        self.generation += 1
        self.path_id = None
        self.planner = None
        self.reference_coordinate_counts = None
        self.limits = self.profile.limits
        self.f5_speed_command_scale = self.profile.f5_speed_command_scale
        self.state = "speed"
        self.target_deg = None
        self.last_reference = None
        self.command_metrics.clear_last_sent_coordinate()
        self.write_error = None
        self.stationary_feedback_samples = 0

    def fail(self, error: str, *, invalidate_generation: bool = True) -> None:
        if invalidate_generation:
            self.generation += 1
        self.state = "fault"
        self.write_error = str(error)[:512]

    def is_current(self, generation: int) -> bool:
        return self.generation == generation and self.state in {
            "moving",
            "stopping",
            "settling",
            "settled",
        }

    def deactivate(self) -> None:
        """Clear live position state while retaining historical command traces."""

        self.generation += 1
        self.path_id = None
        self.planner = None
        self.reference_coordinate_counts = None
        self.limits = self.profile.limits
        self.f5_speed_command_scale = self.profile.f5_speed_command_scale
        self.state = "speed"
        self.target_deg = None
        self.last_reference = None
        self.command_metrics.clear_last_sent_coordinate()
        self.write_error = None
        self.tracking_error_degrees = None
        self.tracking_speed_dps = None
        self.tracking_samples = 0
        self.last_feedback_at = 0.0
        self.planned_profile = None
        self.speed_trace.reset_observed_peak()
        self.speed_trace.clear_samples()
