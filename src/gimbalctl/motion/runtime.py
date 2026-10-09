"""Position-mode state for the Pi-local jerk-limited motion controller.

The planner produces platform-space references; this module converts them to
SERVO42D absolute-coordinate setpoints. A reference frame is captured from the
current 0x31 encoder coordinate and never sends the driver's 0x92 zero command,
so selecting position mode does not move or home an axis.
"""

from __future__ import annotations

import threading
from collections import deque

from gimbalctl.motion.axis_position_state import (
    MAX_ENDPOINT_CORRECTION_ATTEMPTS as MAX_ENDPOINT_CORRECTION_ATTEMPTS,
    MAX_ENDPOINT_CORRECTION_DEGREES as MAX_ENDPOINT_CORRECTION_DEGREES,
    POSITION_STOP_SPEED_EPSILON_DPS as POSITION_STOP_SPEED_EPSILON_DPS,
    AxisPositionState,
)
from gimbalctl.motion.axis_profiles import (
    EXPERIMENT_F5_SPEED_COMMAND_SCALE as EXPERIMENT_F5_SPEED_COMMAND_SCALE,
    MAX_CONFIGURABLE_POSITION_SPEED_DPS as MAX_CONFIGURABLE_POSITION_SPEED_DPS,
    PAN_F5_SPEED_COMMAND_SCALE as PAN_F5_SPEED_COMMAND_SCALE,
    TILT_F5_SPEED_COMMAND_SCALE as TILT_F5_SPEED_COMMAND_SCALE,
)
from gimbalctl.motion.send_trace import distribution
from gimbalctl.motion.f5_feedforward import (
    F5FeedforwardFollower,
)
from gimbalctl.motion.position_feedback import (
    F6_RPM_TO_COORDINATE_DIRECTION as F6_RPM_TO_COORDINATE_DIRECTION,
    POSITION_SETTLE_VELOCITY_EPSILON_DPS as POSITION_SETTLE_VELOCITY_EPSILON_DPS,
    POSITION_TRACKING_REQUIRED_SAMPLES as POSITION_TRACKING_REQUIRED_SAMPLES,
    POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES as POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES,
    POSITION_TRACKING_SPEED_TOLERANCE_DPS as POSITION_TRACKING_SPEED_TOLERANCE_DPS,
)
from gimbalctl.motion.position_controller import (
    MIN_REQUESTED_PATH_SAMPLES_PER_SEGMENT as MIN_REQUESTED_PATH_SAMPLES_PER_SEGMENT,
    POSITION_SETTLE_ACCELERATION_EPSILON_DPS2 as POSITION_SETTLE_ACCELERATION_EPSILON_DPS2,
    POSITION_SETTLE_JERK_EPSILON_DPS3 as POSITION_SETTLE_JERK_EPSILON_DPS3,
    POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS as POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS,
    PositionController,
)

from gimbalctl.motion.runtime_configuration import PlannedMotionConfigurationMixin
from gimbalctl.motion.runtime_diagnostics import PlannedMotionDiagnosticsMixin
from gimbalctl.motion.runtime_execution import PlannedMotionMotionExecutionMixin
from gimbalctl.motion.runtime_feedback_cycles import PlannedMotionFeedbackCycleMixin
from gimbalctl.motion.runtime_model import MOTION_AXIS_PROFILES, POSITION_UPDATE_RATE_HZ, _MotionEncoderTelemetryCursor
from gimbalctl.motion.runtime_references import PlannedMotionReferenceManagementMixin
from gimbalctl.motion.runtime_telemetry import PlannedMotionTelemetryMixin


class PlannedMotionRuntime(
    PlannedMotionConfigurationMixin,
    PlannedMotionReferenceManagementMixin,
    PlannedMotionMotionExecutionMixin,
    PlannedMotionFeedbackCycleMixin,
    PlannedMotionTelemetryMixin,
    PlannedMotionDiagnosticsMixin,
):
    """Thread-safe planner state; the API's one CAN owner performs each write."""

    def __init__(
        self,
        *,
        update_rate_hz: int = POSITION_UPDATE_RATE_HZ,
        feedback_cycle_capacity: int = 8192,
    ) -> None:
        self._validate_update_rate(update_rate_hz)
        if isinstance(feedback_cycle_capacity, bool) or not isinstance(feedback_cycle_capacity, int) or feedback_cycle_capacity < 1:
            raise ValueError("feedback_cycle_capacity must be a positive integer")
        self._lock = threading.RLock()
        self._update_rate_hz = update_rate_hz
        self._axes = {
            node_id: AxisPositionState(profile, limits=profile.limits)
            for node_id, profile in MOTION_AXIS_PROFILES.items()
        }
        self._position_controller = PositionController()
        self._f5_followers = {node_id: F5FeedforwardFollower() for node_id in self._axes}
        self._encoder_telemetry_cursors = {
            node_id: _MotionEncoderTelemetryCursor() for node_id in self._axes
        }
        self._feedback_cycle_capacity = feedback_cycle_capacity
        self._feedback_cycle_sequence = {node_id: 0 for node_id in self._axes}
        self._feedback_cycles = {
            node_id: deque(maxlen=feedback_cycle_capacity) for node_id in self._axes
        }

    @staticmethod
    def _axis(node_id: int) -> None:
        if node_id not in MOTION_AXIS_PROFILES:
            raise ValueError(f"unknown gimbal axis ID: {node_id}")

                    # This tick was scheduled but no planned F5 target was
                    # generated because shared control/CAN ownership was busy.

    _distribution = staticmethod(distribution)
