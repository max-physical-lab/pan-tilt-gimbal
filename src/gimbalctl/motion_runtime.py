"""Position-mode state for the Pi-local jerk-limited motion controller.

The planner produces platform-space references; this module converts them to
SERVO42D absolute-coordinate setpoints. A reference frame is captured from the
current 0x31 encoder coordinate and never sends the driver's 0x92 zero command,
so selecting position mode does not move or home an axis.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import os
import threading
import time
from collections import deque
from collections.abc import Mapping, Sequence
from typing import Any

from .axis_position_state import (
    MAX_ENDPOINT_CORRECTION_ATTEMPTS as MAX_ENDPOINT_CORRECTION_ATTEMPTS,
    MAX_ENDPOINT_CORRECTION_DEGREES as MAX_ENDPOINT_CORRECTION_DEGREES,
    POSITION_STOP_SPEED_EPSILON_DPS as POSITION_STOP_SPEED_EPSILON_DPS,
    AxisPositionState,
)
from .motion_types import AxisLimits, MotionMode
from .motion_axis_profiles import (
    EXPERIMENT_F5_SPEED_COMMAND_SCALE as EXPERIMENT_F5_SPEED_COMMAND_SCALE,
    F5_SPEED_PARAMETER_BASE_SUBDIVISION,
    DRIVER_MAX_MOTOR_RPM,
    MAX_CONFIGURABLE_POSITION_SPEED_DPS as MAX_CONFIGURABLE_POSITION_SPEED_DPS,
    PAN_F5_SPEED_COMMAND_SCALE as PAN_F5_SPEED_COMMAND_SCALE,
    TILT_F5_SPEED_COMMAND_SCALE as TILT_F5_SPEED_COMMAND_SCALE,
    MotionAxisProfile,
    _f5_speed_limit_rpm,
    _optional_angle_from_environment as _optional_angle_from_mapping,
    _positive_limit_from_environment as _positive_limit_from_mapping,
    build_motion_axis_profiles,
)
from .motion_snapshot import MotionAxisSnapshotV1, MotionStatusSnapshotV1
from .motion_trace import PositionWriteAttempt, distribution, samples_after
from .motion_feedback_cycle import MotionFeedbackCycle, MotionReadbackCycleStatus
from .encoder_feedback import EncoderSample
from .f5_feedforward import (
    F5_STREAM_ACCELERATION,
    F5FeedforwardFollower,
    F5StreamCommand,
    extrapolated_lead_position_deg,
    stream_lead_seconds,
)
from .position_feedback import (
    F6_RPM_TO_COORDINATE_DIRECTION as F6_RPM_TO_COORDINATE_DIRECTION,
    POSITION_SETTLE_VELOCITY_EPSILON_DPS as POSITION_SETTLE_VELOCITY_EPSILON_DPS,
    POSITION_TRACKING_REQUIRED_SAMPLES as POSITION_TRACKING_REQUIRED_SAMPLES,
    POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES as POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES,
    POSITION_TRACKING_SPEED_TOLERANCE_DPS as POSITION_TRACKING_SPEED_TOLERANCE_DPS,
    MotionEncoderInput,
    SettleFeedbackInput,
    calculate_motion_encoder_readback,
    calculate_settle_feedback,
)
from .position_controller import (
    MIN_REQUESTED_PATH_SAMPLES_PER_SEGMENT as MIN_REQUESTED_PATH_SAMPLES_PER_SEGMENT,
    POSITION_SETTLE_ACCELERATION_EPSILON_DPS2 as POSITION_SETTLE_ACCELERATION_EPSILON_DPS2,
    POSITION_SETTLE_JERK_EPSILON_DPS3 as POSITION_SETTLE_JERK_EPSILON_DPS3,
    POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS as POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS,
    PositionController,
    reference_is_settled,
    stationary_settle_can_be_released,
)


POSITION_UPDATE_RATE_HZ = 100
POSITION_UPDATE_PERIOD_SECONDS = 1.0 / POSITION_UPDATE_RATE_HZ
# Measured on Lyra (SLCAN CANable, 500 kbit/s, two axes per tick): the sustained F5 write
# rate saturates near 400 Hz (about 2 ms per two-axis tick) and rates of 1 kHz and above
# end the path with "SLCAN write timed out". Offer only rates the link can actually deliver.
SUPPORTED_POSITION_UPDATE_RATES_HZ = (100, 200, 300, 400, 500)
POSITION_KEEPALIVE_SECONDS = 0.5
# Streamed trajectory frames use velocity feedforward with no drive-side ramp
# (see f5_feedforward). Keep a slow ramp only for passive endpoint keepalives.
POSITION_F5_ACCELERATION = F5_STREAM_ACCELERATION
POSITION_F5_HOLD_ACCELERATION = 2
# The experiment keeps a strict 0.20-degree accuracy verdict. The controller
# settles within 0.25 degrees; a stationary residual above that threshold gets
# at most two encoder-based corrections, each bounded to a 1-degree error.
POSITION_TRACKING_TOLERANCE_DEGREES = 0.20
POSITION_FEEDBACK_INTERVAL_SECONDS = 0.1

def _positive_limit_from_environment(
    name: str,
    default: float,
    *,
    maximum: float | None = None,
) -> float:
    """Compatibility wrapper using this process' environment."""

    return _positive_limit_from_mapping(os.environ, name, default, maximum=maximum)


def _optional_angle_from_environment(name: str) -> float | None:
    """Compatibility wrapper using this process' environment."""

    return _optional_angle_from_mapping(os.environ, name)


def _build_default_motion_axis_profiles() -> Mapping[int, MotionAxisProfile]:
    """Retain the historical import-time environment configuration."""

    return build_motion_axis_profiles(os.environ)


MOTION_AXIS_PROFILES = _build_default_motion_axis_profiles()


@dataclass(frozen=True)
class PositionSetpoint:
    node_id: int
    target_coordinate_counts: int
    speed_limit_rpm: int
    acceleration: int
    generation: int
    mode: MotionMode
    position_deg: float
    velocity_dps: float
    acceleration_dps2: float = 0.0
    jerk_dps3: float = 0.0
    is_hold: bool = field(default=False, compare=False)
    path_id: str | None = None
    path_progress_normalized: float | None = None
    path_segment_index: int | None = None
    path_segment_count: int | None = None


@dataclass
class _MotionEncoderTelemetryCursor:
    """Reject duplicate or regressing 0x35 observations within one CAN owner."""

    stream_generation: int = -1
    source_sequence: int = 0
    received_at_monotonic: float | None = None


# Kept as a compatibility alias for this module's internal annotations.
_AxisMotionState = AxisPositionState


class PlannedMotionRuntime:
    """Thread-safe planner state; the API's one CAN owner performs each write."""

    def __init__(
        self,
        *,
        update_rate_hz: int = POSITION_UPDATE_RATE_HZ,
        feedback_cycle_capacity: int = 8192,
        f5_follow_mode: str = "lead",
    ) -> None:
        if f5_follow_mode not in {"lead", "diff"}:
            raise ValueError("f5_follow_mode must be 'lead' or 'diff'")
        # "lead": speed = gap to the plan one lead (30 ms) ahead / lead (a 5 Hz
        # low-pass of the plan). "diff": speed = deadbeat difference to the plan
        # one frame ahead; the lead position only fences a late frame.
        self._f5_follow_mode = f5_follow_mode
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

    def next_feedback_cycle_id(self, node_id: int) -> int:
        """Allocate a monotonic per-axis identifier for one owner read attempt."""

        self._axis(node_id)
        with self._lock:
            self._feedback_cycle_sequence[node_id] += 1
            return self._feedback_cycle_sequence[node_id]

    def record_feedback_cycle(self, cycle: MotionFeedbackCycle) -> None:
        """Append one immutable owner read cycle, including partial failures."""

        if not isinstance(cycle, MotionFeedbackCycle):
            raise TypeError("cycle must be MotionFeedbackCycle")
        self._axis(cycle.node_id)
        with self._lock:
            if cycle.read_cycle_id != self._feedback_cycle_sequence[cycle.node_id]:
                raise ValueError("read cycle ID must be the latest allocated ID for its axis")
            rows = self._feedback_cycles[cycle.node_id]
            if rows and cycle.read_cycle_id <= rows[-1].read_cycle_id:
                raise ValueError("read cycle IDs must increase within each axis")
            rows.append(cycle)

    def feedback_cycle_snapshot(
        self,
        node_id: int,
        *,
        after_read_cycle_id: int = 0,
        limit: int = 2048,
    ) -> dict[str, Any]:
        """Return bounded immutable 0x31/0x32 cycle evidence for one axis."""

        self._axis(node_id)
        if isinstance(after_read_cycle_id, bool) or not isinstance(after_read_cycle_id, int) or after_read_cycle_id < 0:
            raise ValueError("after_read_cycle_id must be a non-negative integer")
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 8192:
            raise ValueError("limit must be an integer from 1 to 8192")
        with self._lock:
            rows = tuple(self._feedback_cycles[node_id])
            first_available = rows[0].read_cycle_id if rows else self._feedback_cycle_sequence[node_id] + 1
            selected = tuple(row for row in rows if row.read_cycle_id > after_read_cycle_id)[:limit]
            return {
                "node_id": node_id,
                "first_available_read_cycle_id": first_available,
                "latest_read_cycle_id": self._feedback_cycle_sequence[node_id],
                "dropped_cycles": max(0, first_available - 1),
                "cycles": [row.as_dict() for row in selected],
                "sample_source": "single monolithic CAN owner; fresh SERVO42D 0x31 and 0x32 transactions",
            }

    @staticmethod
    def _validate_update_rate(update_rate_hz: int) -> None:
        if (
            isinstance(update_rate_hz, bool)
            or not isinstance(update_rate_hz, int)
            or update_rate_hz not in SUPPORTED_POSITION_UPDATE_RATES_HZ
        ):
            choices = ", ".join(str(rate) for rate in SUPPORTED_POSITION_UPDATE_RATES_HZ)
            raise ValueError(f"update_rate_hz must be one of {choices}")

    @property
    def update_rate_hz(self) -> int:
        with self._lock:
            return self._update_rate_hz

    @property
    def update_period_seconds(self) -> float:
        # Read once per control tick; a plain int read is atomic, and taking the
        # runtime lock here would stall the loop behind every status snapshot.
        return 1.0 / self._update_rate_hz

    def set_update_rate(self, update_rate_hz: int) -> dict[str, Any]:
        """Set the Pi planner tick while idle; F6 speed control is unaffected."""

        self._validate_update_rate(update_rate_hz)
        with self._lock:
            if any(state.state in {"moving", "stopping", "settling"} for state in self._axes.values()):
                raise ValueError("position update rate can only change while both axes are idle")
            previous = self._update_rate_hz
            self._update_rate_hz = update_rate_hz
            return {
                "previous_update_rate_hz": previous,
                "requested_update_rate_hz": update_rate_hz,
                "update_period_seconds": 1.0 / update_rate_hz,
                "applies_to": "planned-position F5 update loop only",
            }

    def set_velocity_cap(
        self,
        node_id: int,
        max_velocity_dps: float,
        *,
        f5_speed_command_scale: float | None = None,
    ) -> dict[str, Any]:
        """Change one referenced axis velocity cap while it is safely idle."""

        return self.set_axis_limits(
            node_id,
            max_velocity_dps=max_velocity_dps,
            f5_speed_command_scale=f5_speed_command_scale,
        )

    @staticmethod
    def _positive_limit(name: str, value: object) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a finite positive number")
        number = float(value)
        if not math.isfinite(number) or number <= 0.0:
            raise ValueError(f"{name} must be a finite positive number")
        return number

    def set_axis_limits(
        self,
        node_id: int,
        *,
        max_velocity_dps: float | None = None,
        max_acceleration_dps2: float | None = None,
        max_jerk_dps3: float | None = None,
        f5_speed_command_scale: float | None = None,
    ) -> dict[str, Any]:
        """Change planner limits and the F5 speed scale of one axis while it is idle.

        Omitted fields keep their current value. Changes live until the axis reference is released
        (which restores the profile defaults), never past a service restart.
        """

        self._axis(node_id)
        with self._lock:
            state = self._axes[node_id]
            previous = state.limits
            if state.reference_coordinate_counts is None or state.planner is None or previous is None:
                raise ValueError("capture the position reference before changing its limits")
            if state.state not in {"ready", "settled"} or self._position_controller.owns_path:
                raise ValueError("limits can only change while the axis is idle and settled")
            velocity = previous.max_velocity_dps if max_velocity_dps is None else self._positive_limit("max_velocity_dps", max_velocity_dps)
            acceleration = previous.max_acceleration_dps2 if max_acceleration_dps2 is None else self._positive_limit("max_acceleration_dps2", max_acceleration_dps2)
            jerk = previous.max_jerk_dps3 if max_jerk_dps3 is None else self._positive_limit("max_jerk_dps3", max_jerk_dps3)
            scale = state.f5_speed_command_scale if f5_speed_command_scale is None else f5_speed_command_scale
            if (
                isinstance(scale, bool)
                or not isinstance(scale, (int, float))
                or not math.isfinite(float(scale))
                or not 0.0 < float(scale) <= 1.0
            ):
                raise ValueError("f5_speed_command_scale must be finite and in (0, 1]")
            scale = float(scale)
            current_position = (
                state.last_reference.position_deg
                if state.last_reference is not None
                else state.planner.position_deg
            )
            limits = AxisLimits(
                max_velocity_dps=velocity,
                max_acceleration_dps2=acceleration,
                max_jerk_dps3=jerk,
                minimum_angle_deg=previous.minimum_angle_deg,
                maximum_angle_deg=previous.maximum_angle_deg,
            )
            limits.validate_angle(current_position)
            speed_command_value = _f5_speed_limit_rpm(
                velocity,
                state.profile.gear_reduction_ratio,
                motor_subdivision=state.motor_subdivision,
                speed_command_scale=scale,
            )
            if speed_command_value > DRIVER_MAX_MOTOR_RPM:
                raise ValueError(
                    f"max_velocity_dps needs an F5 speed field of {speed_command_value}, above the "
                    f"driver's {DRIVER_MAX_MOTOR_RPM} rpm limit"
                )
            state.configure_velocity_cap(
                limits=limits,
                speed_command_scale=scale,
                current_position=current_position,
            )
            effective_rpm = speed_command_value * F5_SPEED_PARAMETER_BASE_SUBDIVISION / state.motor_subdivision
            return {
                "node_id": node_id,
                "previous_max_velocity_dps": previous.max_velocity_dps,
                "previous_max_acceleration_dps2": previous.max_acceleration_dps2,
                "previous_max_jerk_dps3": previous.max_jerk_dps3,
                "max_velocity_dps": velocity,
                "max_acceleration_dps2": acceleration,
                "max_jerk_dps3": jerk,
                "f5_speed_limit_rpm": speed_command_value,
                "f5_speed_command_value": speed_command_value,
                "f5_speed_command_scale": state.f5_speed_command_scale,
                "motor_subdivision": state.motor_subdivision,
                "f5_effective_speed_limit_motor_rpm": effective_rpm,
                "f5_effective_speed_limit_degrees_per_second": effective_rpm * 6.0 / state.profile.gear_reduction_ratio,
            }

    def limits_overview(self) -> dict[str, Any]:
        """Current, default and ceiling values per axis, with the F5 granularity they imply."""

        with self._lock:
            axes: dict[str, Any] = {}
            for node_id, state in self._axes.items():
                current = state.limits or state.profile.limits
                default = state.profile.limits
                speed_rpm = self._position_speed_limit_rpm(state)
                ratio = state.profile.gear_reduction_ratio
                axes[str(node_id)] = {
                    "node_id": node_id,
                    "editable": (
                        state.reference_coordinate_counts is not None
                        and state.state in {"ready", "settled"}
                        and not self._position_controller.owns_path
                    ),
                    "reference_captured": state.reference_coordinate_counts is not None,
                    "current": {
                        "max_velocity_dps": current.max_velocity_dps,
                        "max_acceleration_dps2": current.max_acceleration_dps2,
                        "max_jerk_dps3": current.max_jerk_dps3,
                        "f5_speed_command_scale": state.f5_speed_command_scale,
                    },
                    "defaults": {
                        "max_velocity_dps": default.max_velocity_dps,
                        "max_acceleration_dps2": default.max_acceleration_dps2,
                        "max_jerk_dps3": default.max_jerk_dps3,
                        "f5_speed_command_scale": state.profile.f5_speed_command_scale,
                    },
                    # Only the drive's own 3000 rpm F5 limit bounds velocity; a and j have no ceiling.
                    "ceilings": {
                        "max_velocity_dps": (
                            DRIVER_MAX_MOTOR_RPM * 6.0 / ratio / state.f5_speed_command_scale
                            * state.motor_subdivision / F5_SPEED_PARAMETER_BASE_SUBDIVISION
                        ),
                        "max_acceleration_dps2": None,
                        "max_jerk_dps3": None,
                        "f5_speed_command_scale": 1.0,
                    },
                    "f5": {
                        "speed_field_rpm": speed_rpm,
                        "effective_motor_rpm": speed_rpm * F5_SPEED_PARAMETER_BASE_SUBDIVISION / state.motor_subdivision,
                        "effective_platform_dps": speed_rpm * F5_SPEED_PARAMETER_BASE_SUBDIVISION / state.motor_subdivision * 6.0 / ratio,
                        "one_rpm_step_platform_dps": 6.0 / ratio,
                        "driver_max_motor_rpm": 3000,
                        "gear_reduction_ratio": ratio,
                        "acceleration_parameter": POSITION_F5_ACCELERATION,
                    },
                }
            return {"axes": axes}

    @staticmethod
    def _position_speed_limit_rpm(state: _AxisMotionState) -> int:
        limits = state.limits or state.profile.limits
        return _f5_speed_limit_rpm(
            limits.max_velocity_dps,
            state.profile.gear_reduction_ratio,
            motor_subdivision=state.motor_subdivision,
            speed_command_scale=state.f5_speed_command_scale,
        )

    @staticmethod
    def _axis(node_id: int) -> None:
        if node_id not in MOTION_AXIS_PROFILES:
            raise ValueError(f"unknown gimbal axis ID: {node_id}")

    def capture_reference(
        self,
        node_id: int,
        *,
        coordinate_counts: int,
        speed_rpm: int,
        motor_subdivision: int = F5_SPEED_PARAMETER_BASE_SUBDIVISION,
        minimum_angle_deg: float | None = None,
        maximum_angle_deg: float | None = None,
        now: float | None = None,
    ) -> dict[str, Any]:
        """Capture current coordinates, then jerk-limit any low-speed handoff."""

        self._axis(node_id)
        if isinstance(coordinate_counts, bool) or not isinstance(coordinate_counts, int):
            raise ValueError("encoder coordinate must be an integer count")
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int):
            raise ValueError("measured motor speed must be an integer RPM")
        if (
            isinstance(motor_subdivision, bool)
            or not isinstance(motor_subdivision, int)
            or not 1 <= motor_subdivision <= 256
        ):
            raise ValueError("motor_subdivision must be an integer from 1 to 256")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")

        with self._lock:
            state = self._axes[node_id]
            if self._position_controller.owns_path or state.state in {
                "moving", "stopping", "settling", "fault"
            }:
                raise ValueError(f"cannot capture a position reference while axis is {state.state}")
            profile = state.profile
            base_limits = profile.limits
            _f5_speed_limit_rpm(
                base_limits.max_velocity_dps,
                profile.gear_reduction_ratio,
                motor_subdivision=motor_subdivision,
                speed_command_scale=state.f5_speed_command_scale,
            )
            if minimum_angle_deg is None and maximum_angle_deg is None:
                if base_limits.minimum_angle_deg is not None:
                    minimum = base_limits.minimum_angle_deg
                    maximum = base_limits.maximum_angle_deg
                else:
                    minimum, maximum = self._f5_relative_range(profile, coordinate_counts)
            else:
                minimum = (
                    base_limits.minimum_angle_deg
                    if minimum_angle_deg is None
                    else self._finite_angle(minimum_angle_deg, "minimum_angle_deg")
                )
                maximum = (
                    base_limits.maximum_angle_deg
                    if maximum_angle_deg is None
                    else self._finite_angle(maximum_angle_deg, "maximum_angle_deg")
                )
            if minimum is None or maximum is None:
                raise ValueError("bounded position limits are required")
            if minimum >= maximum:
                raise ValueError("minimum_angle_deg must be less than maximum_angle_deg")
            if (
                base_limits.minimum_angle_deg is not None
                and minimum < base_limits.minimum_angle_deg
            ) or (
                base_limits.maximum_angle_deg is not None
                and maximum > base_limits.maximum_angle_deg
            ):
                raise ValueError("requested motion range exceeds the configured axis envelope")
            limits = AxisLimits(
                max_velocity_dps=base_limits.max_velocity_dps,
                max_acceleration_dps2=base_limits.max_acceleration_dps2,
                max_jerk_dps3=base_limits.max_jerk_dps3,
                minimum_angle_deg=minimum,
                maximum_angle_deg=maximum,
            )
            limits.validate_angle(0.0)
            for endpoint in (minimum, maximum):
                endpoint_counts = profile.target_coordinate(coordinate_counts, endpoint)
                if not profile.coordinate_is_representable(endpoint_counts):
                    raise ValueError(
                        "the captured reference and motion range do not fit the signed 24-bit F5 coordinate"
                    )
            velocity_dps = (
                F6_RPM_TO_COORDINATE_DIRECTION
                * speed_rpm
                * 6.0
                / profile.gear_reduction_ratio
            )
            if abs(velocity_dps) > profile.limits.max_velocity_dps:
                raise ValueError(
                    "measured speed exceeds the planned-position handoff limit; "
                    "reduce speed and retry"
                )

            self._f5_followers[node_id].reset()
            state.capture_reference(
                coordinate_counts=coordinate_counts,
                motor_subdivision=motor_subdivision,
                limits=limits,
                initial_velocity_dps=velocity_dps,
                now=now,
            )
            return self._snapshot_axis(state, now)

    @staticmethod
    def _f5_relative_range(profile: MotionAxisProfile, coordinate_counts: int) -> tuple[float, float]:
        """Return whole-degree limits whose rounded F5 targets stay signed-24-bit."""

        limits = profile.representable_relative_degree_range(coordinate_counts)
        if limits is None:
            raise ValueError("captured F5 coordinate leaves no usable Tilt rotation range")
        return limits

    def set_target(
        self,
        node_id: int,
        target_deg: float,
        *,
        now: float | None = None,
    ) -> dict[str, Any]:
        self._axis(node_id)
        if isinstance(target_deg, bool) or not isinstance(target_deg, (int, float)):
            raise ValueError("target_degrees must be a number")
        target = float(target_deg)
        if not math.isfinite(target):
            raise ValueError("target_degrees must be finite")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")

        with self._lock:
            if self._position_controller.owns_path:
                raise ValueError("a coordinated waypoint path owns both planned-position axes")
            state = self._axes[node_id]
            if state.planner is None or state.reference_coordinate_counts is None:
                raise ValueError("capture the current position reference first")
            if state.state in {"stopping", "settling"}:
                raise ValueError("axis is still settling; wait for the planned move to finish")
            if state.state == "fault":
                raise ValueError("position controller is faulted; inspect CAN state before retrying")
            assert state.limits is not None
            state.limits.validate_angle(target)
            state.accept_target(target, now=now)
            return self._snapshot_axis(state, now)

    def set_waypoints(
        self,
        destinations: Sequence[Mapping[int, float]],
        *,
        requested_duration_seconds: float | None = None,
        allow_retarget: bool = True,
        now: float | None = None,
    ) -> dict[str, Any]:
        """Plan and start one synchronized route through exact Pan/Tilt points."""

        if not isinstance(allow_retarget, bool):
            raise ValueError("allow_retarget must be a boolean")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            if self._position_controller.owns_path:
                if not allow_retarget:
                    raise ValueError("active path replacement is disabled for experiment-owned motion")
                result = self._position_controller.replace_active_path(
                    self._axes,
                    destinations,
                    requested_duration_seconds=requested_duration_seconds,
                )
            else:
                path = self._position_controller.start(
                    self._axes,
                    destinations,
                    update_rate_hz=self._update_rate_hz,
                    requested_duration_seconds=requested_duration_seconds,
                )
                result = {"status": "accepted", "path": path}
            if result.get("status") == "accepted":
                result["motion"] = self.snapshot(now=now)
            return result

    def retarget_latest_pose(
        self,
        destination: Mapping[int, float],
        *,
        now: float | None = None,
    ) -> dict[str, Any]:
        """Replace the active coupled path, rejecting idle and settle states."""

        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            result = self._position_controller.retarget_latest_pose(self._axes, destination)
            if result.get("status") == "accepted":
                result["motion"] = self.snapshot(now=now)
            return result

    def request_stop(self, node_id: int, *, now: float | None = None) -> dict[str, Any]:
        self._axis(node_id)
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            path_axes = self._position_controller.request_stop_if_coordinated(
                node_id,
                self._axes,
                now=now,
            )
            if path_axes is not None:
                return {
                    "coordinated_stop": True,
                    "axes": {
                        str(path_axis): self._snapshot_axis(self._axes[path_axis], now)
                        for path_axis in path_axes
                    },
                }
            state = self._axes[node_id]
            if state.planner is None or state.state in {"speed", "fault"}:
                return self._snapshot_axis(state, now)
            if state.state == "stopping":
                return self._snapshot_axis(state, now)
            if state.state in {"ready", "settled"}:
                position = state.last_reference.position_deg if state.last_reference else 0.0
                state.begin_stationary_settle(position)
                return self._snapshot_axis(state, now)
            state.start_single_axis_stop(now=now)
            return self._snapshot_axis(state, now)

    @staticmethod
    def _stationary_settle_can_be_released(state: _AxisMotionState, now: float) -> bool:
        return stationary_settle_can_be_released(state, now)

    def release_reference(self, node_id: int, *, now: float | None = None) -> dict[str, Any]:
        self._axis(node_id)
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            state = self._axes[node_id]
            if (
                self._position_controller.owns_axis(node_id)
                and not self._position_controller.release_barrier_satisfied(
                    self._axes,
                    now=now,
                )
            ):
                return {"released": False, **self._snapshot_axis(state, now)}
            if state.state in {"moving", "stopping"} or (
                state.state == "settling"
                and not self._stationary_settle_can_be_released(state, now)
            ):
                return {"released": False, **self._snapshot_axis(state, now)}
            if state.state == "fault":
                raise ValueError("position controller fault must be resolved before release")
            self._position_controller.on_axis_released(node_id)
            state.release_reference()
            self._f5_followers[node_id].reset()
            return {"released": True, **self._snapshot_axis(state, now)}

    def step(self, dt_seconds: float, *, now: float | None = None) -> list[PositionSetpoint]:
        if not math.isfinite(dt_seconds) or dt_seconds <= 0:
            raise ValueError("dt_seconds must be finite and positive")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        outputs: list[PositionSetpoint] = []
        with self._lock:
            lead_seconds = stream_lead_seconds(self._update_rate_hz)
            path_tick = self._position_controller.advance(
                dt_seconds,
                self._axes,
                lead_seconds=lead_seconds,
            )
            if path_tick is not None:
                setpoint_axes: set[int] = set()
                for node_id in path_tick.moving_axes:
                    state = self._axes[node_id]
                    reference = path_tick.references[node_id]
                    if state.reference_coordinate_counts is None:
                        state.fail(
                            "coordinated path lost its captured encoder reference",
                            invalidate_generation=False,
                        )
                        continue
                    command = self._f5_stream_command(
                        state,
                        now,
                        reference.position_deg,
                        path_tick.lead_positions[node_id],
                        lead_seconds,
                        next_position_deg=path_tick.next_positions[node_id],
                    )
                    if command is None:
                        continue
                    outputs.append(
                        PositionSetpoint(
                            node_id=state.profile.node_id,
                            target_coordinate_counts=command.target_counts,
                            speed_limit_rpm=command.speed_field,
                            acceleration=POSITION_F5_ACCELERATION,
                            generation=state.generation,
                            mode=reference.active_mode,
                            position_deg=reference.position_deg,
                            velocity_dps=reference.velocity_dps,
                            acceleration_dps2=reference.acceleration_dps2,
                            jerk_dps3=reference.jerk_dps3,
                            path_id=path_tick.path_id,
                            path_progress_normalized=path_tick.normalized_progress,
                            path_segment_index=path_tick.segment_index,
                            path_segment_count=path_tick.segment_count,
                        )
                    )
                    setpoint_axes.add(node_id)
                self._position_controller.finish_tick(
                    path_tick,
                    self._axes,
                    setpoint_axes=setpoint_axes,
                )
                return outputs

            for state in self._axes.values():
                reference = state.advance(dt_seconds, now=now)
                if reference is None:
                    continue
                command = self._f5_stream_command(
                    state,
                    now,
                    reference.position_deg,
                    extrapolated_lead_position_deg(reference, lead_seconds),
                    lead_seconds,
                    next_position_deg=extrapolated_lead_position_deg(reference, self.update_period_seconds),
                )
                if command is None:
                    continue
                outputs.append(
                    PositionSetpoint(
                        node_id=state.profile.node_id,
                        target_coordinate_counts=command.target_counts,
                        speed_limit_rpm=command.speed_field,
                        acceleration=POSITION_F5_ACCELERATION,
                        generation=state.generation,
                        mode=reference.active_mode,
                        position_deg=reference.position_deg,
                        velocity_dps=reference.velocity_dps,
                        acceleration_dps2=reference.acceleration_dps2,
                        jerk_dps3=reference.jerk_dps3,
                    )
                )
                if self._reference_is_settled(reference):
                    state.mark_trajectory_settling(reference)
        return outputs

    def _f5_stream_command(
        self,
        state: _AxisMotionState,
        now: float,
        position_deg: float,
        lead_position_deg: float,
        lead_seconds: float,
        *,
        next_position_deg: float | None = None,
    ) -> F5StreamCommand | None:
        """Feedforward F5 command, or None after failing an unrepresentable target."""

        reference_counts = state.reference_coordinate_counts or 0
        current = state.profile.target_coordinate(reference_counts, position_deg)
        lead = state.profile.target_coordinate(reference_counts, lead_position_deg)
        if not (
            state.profile.coordinate_is_representable(current)
            and state.profile.coordinate_is_representable(lead)
        ):
            state.fail("F5 target exceeds the signed 24-bit coordinate range")
            return None
        track = None
        if self._f5_follow_mode == "diff" and next_position_deg is not None:
            track = state.profile.target_coordinate(reference_counts, next_position_deg)
            if not state.profile.coordinate_is_representable(track):
                track = None
        return self._f5_followers[state.profile.node_id].command(
            now=now,
            current_counts=current,
            lead_counts=lead,
            lead_seconds=lead_seconds,
            motor_subdivision=state.motor_subdivision,
            max_speed_field=self._position_speed_limit_rpm(state),
            track_counts=track,
            track_seconds=None if track is None else self.update_period_seconds,
        )

    @staticmethod
    def _reference_is_settled(reference: Any) -> bool:
        return reference_is_settled(reference)

    def is_current(self, setpoint: PositionSetpoint) -> bool:
        with self._lock:
            state = self._axes[setpoint.node_id]
            return state.is_current(setpoint.generation)

    def hold_setpoint(self, node_id: int) -> PositionSetpoint | None:
        """Return the last trajectory endpoint while waiting for encoder feedback."""

        self._axis(node_id)
        with self._lock:
            state = self._axes[node_id]
            if (
                state.state not in {"settling", "settled"}
                or state.last_reference is None
                or state.reference_coordinate_counts is None
            ):
                return None
            return PositionSetpoint(
                node_id=node_id,
                target_coordinate_counts=state.profile.target_coordinate(
                    state.reference_coordinate_counts,
                    state.last_reference.position_deg,
                ),
                speed_limit_rpm=self._position_speed_limit_rpm(state),
                acceleration=POSITION_F5_HOLD_ACCELERATION,
                generation=state.generation,
                mode=state.last_reference.active_mode,
                position_deg=state.last_reference.position_deg,
                velocity_dps=state.last_reference.velocity_dps,
                acceleration_dps2=state.last_reference.acceleration_dps2,
                jerk_dps3=state.last_reference.jerk_dps3,
                is_hold=True,
            )

    def update_feedback(
        self,
        node_id: int,
        *,
        coordinate_counts: int,
        speed_rpm: int,
        now: float | None = None,
        readback_cycle: MotionFeedbackCycle | None = None,
    ) -> dict[str, Any]:
        """Confirm a commanded endpoint against encoder and speed readback."""

        self._axis(node_id)
        if isinstance(coordinate_counts, bool) or not isinstance(coordinate_counts, int):
            raise ValueError("encoder coordinate must be an integer count")
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int):
            raise ValueError("measured motor speed must be an integer RPM")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        cycle_fields: dict[str, Any] = {}
        if readback_cycle is not None:
            if not isinstance(readback_cycle, MotionFeedbackCycle):
                raise TypeError("readback_cycle must be MotionFeedbackCycle or None")
            if (
                readback_cycle.node_id != node_id
                or readback_cycle.status is not MotionReadbackCycleStatus.COMPLETE
                or readback_cycle.coordinate_counts != coordinate_counts
                or readback_cycle.speed_rpm != speed_rpm
            ):
                raise ValueError("settle feedback must match one complete cycle for the same axis")
            self.record_feedback_cycle(readback_cycle)
            cycle_fields = {
                "read_cycle_id": readback_cycle.read_cycle_id,
                "owner_instance_id": readback_cycle.owner_instance_id,
                "encoder_request_started_monotonic_ns": readback_cycle.encoder_request_started_monotonic_ns,
                "encoder_received_monotonic_ns": readback_cycle.encoder_received_monotonic_ns,
                "speed_request_started_monotonic_ns": readback_cycle.speed_request_started_monotonic_ns,
                "speed_received_monotonic_ns": readback_cycle.speed_received_monotonic_ns,
                "sample_age_seconds": readback_cycle.encoder_sample_age_seconds,
                "is_fresh": readback_cycle.as_dict()["is_fresh"],
            }
        with self._lock:
            state = self._axes[node_id]
            if state.state not in {"settling", "settled"} or state.last_reference is None:
                return self._snapshot_axis(state, now)
            assert state.reference_coordinate_counts is not None
            target_counts = state.profile.target_coordinate(
                state.reference_coordinate_counts,
                state.last_reference.position_deg,
            )
            previous_0x31_sample = next(
                (
                    sample
                    for sample in reversed(state.encoder_trace.samples)
                    if sample.get("sample_kind") != "raw_encoder_0x35_telemetry"
                ),
                None,
            )
            # 0x35 has a distinct, unaligned raw-count coordinate frame. It
            # must not interrupt the prior-0x31 stationarity comparison.
            previous_coordinate_counts = (
                None
                if previous_0x31_sample is None
                else previous_0x31_sample.get("coordinate_counts")
            )
            feedback = calculate_settle_feedback(
                SettleFeedbackInput(
                    coordinate_counts=coordinate_counts,
                    reference_coordinate_counts=state.reference_coordinate_counts,
                    target_coordinate_counts=target_counts,
                    counts_per_platform_degree=state.profile.position_counts_per_platform_degree,
                    speed_rpm=speed_rpm,
                    gear_reduction_ratio=state.profile.gear_reduction_ratio,
                    previous_trace_coordinate_counts=previous_coordinate_counts,
                    tracking_samples=state.tracking_samples,
                    stationary_feedback_samples=state.stationary_feedback_samples,
                )
            )
            error_degrees = feedback.tracking_error_degrees
            speed_dps = feedback.speed_degrees_per_second
            self._record_speed_readback_locked(
                state,
                speed_rpm,
                speed_dps,
                now,
                **({"sample_kind": "speed_feedback", **cycle_fields} if readback_cycle is not None else {}),
            )
            feedback_sample = state.encoder_trace.append({
                "sample_kind": "settle_feedback",
                "status": "ok",
                "monotonic": round(
                    now
                    if readback_cycle is None
                    else readback_cycle.encoder_received_monotonic_ns / 1_000_000_000,
                    6,
                ),
                "coordinate_counts": coordinate_counts,
                "relative_position_degrees": round(feedback.relative_position_degrees, 6),
                "speed_rpm": speed_rpm,
                "speed_degrees_per_second": round(speed_dps, 6),
                "target_degrees": round(state.last_reference.position_deg, 6),
                "tracking_error_degrees": round(error_degrees, 6),
                "endpoint_correction_count": state.endpoint_correction_count,
                **cycle_fields,
            })
            state.update_settle_feedback(
                feedback,
                now=now,
                coordinated_path_active=self._position_controller.owns_path,
            )
            if not feedback.tracking_tolerance_met:
                corrected = self._start_endpoint_correction_locked(
                    node_id,
                    state,
                    coordinate_counts=coordinate_counts,
                    speed_dps=speed_dps,
                    error_degrees=error_degrees,
                    now=now,
                )
                if corrected:
                    feedback_sample["endpoint_correction_count"] = state.endpoint_correction_count
                    feedback_sample["endpoint_correction_applied"] = True
                    feedback_sample["endpoint_correction_error_degrees"] = round(
                        error_degrees, 6
                    )
            self._position_controller.advance_feedback_settle_barrier(self._axes)
            return self._snapshot_axis(state, now)

    def record_motion_encoder_readback(
        self,
        node_id: int,
        *,
        coordinate_counts: int,
        now: float | None = None,
    ) -> dict[str, Any]:
        """Record non-blocking encoder telemetry without changing the planner state."""

        self._axis(node_id)
        if isinstance(coordinate_counts, bool) or not isinstance(coordinate_counts, int):
            raise ValueError("encoder coordinate must be an integer count")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            state = self._axes[node_id]
            if state.reference_coordinate_counts is None or state.last_reference is None:
                return self._snapshot_axis(state, now)
            target_counts = state.profile.target_coordinate(
                state.reference_coordinate_counts,
                state.last_reference.position_deg,
            )
            previous = next(
                (
                    sample
                    for sample in reversed(state.encoder_trace.samples)
                    if sample.get("status") == "ok"
                    and isinstance(sample.get("coordinate_counts"), int)
                    and isinstance(sample.get("monotonic"), (int, float))
                ),
                None,
            )
            planned_velocity_dps = float(state.last_reference.velocity_dps)
            encoder_feedback = calculate_motion_encoder_readback(
                MotionEncoderInput(
                    coordinate_counts=coordinate_counts,
                    reference_coordinate_counts=state.reference_coordinate_counts,
                    target_coordinate_counts=target_counts,
                    counts_per_platform_degree=state.profile.position_counts_per_platform_degree,
                    monotonic=now,
                    previous_coordinate_counts=(
                        None if previous is None else int(previous["coordinate_counts"])
                    ),
                    previous_monotonic=(
                        None if previous is None else float(previous["monotonic"])
                    ),
                    planned_velocity_degrees_per_second=planned_velocity_dps,
                )
            )
            state.encoder_trace.append({
                "sample_kind": "motion_encoder",
                "status": "ok",
                "monotonic": round(now, 6),
                "coordinate_counts": coordinate_counts,
                "relative_position_degrees": round(
                    encoder_feedback.relative_position_degrees,
                    6,
                ),
                "tracking_error_degrees": round(
                    encoder_feedback.tracking_error_degrees,
                    6,
                ),
                "planned_position_degrees": round(float(state.last_reference.position_deg), 6),
                "planned_velocity_degrees_per_second": round(planned_velocity_dps, 6),
                "planned_velocity_radians_per_second": round(
                    planned_velocity_dps * math.pi / 180.0,
                    9,
                ),
                "encoder_velocity_degrees_per_second": (
                    None
                    if encoder_feedback.encoder_velocity_degrees_per_second is None
                    else round(encoder_feedback.encoder_velocity_degrees_per_second, 6)
                ),
                "encoder_velocity_radians_per_second": (
                    None
                    if encoder_feedback.encoder_velocity_degrees_per_second is None
                    else round(
                        encoder_feedback.encoder_velocity_degrees_per_second
                        * math.pi
                        / 180.0,
                        9,
                    )
                ),
                "velocity_error_degrees_per_second": (
                    None
                    if encoder_feedback.velocity_error_degrees_per_second is None
                    else round(encoder_feedback.velocity_error_degrees_per_second, 6)
                ),
                "sample_interval_seconds": (
                    None
                    if encoder_feedback.sample_interval_seconds is None
                    else round(encoder_feedback.sample_interval_seconds, 6)
                ),
                "target_degrees": round(float(state.last_reference.position_deg), 6),
                "endpoint_correction_count": state.endpoint_correction_count,
            })
            state.record_motion_encoder_metrics(
                tracking_error_degrees=encoder_feedback.tracking_error_degrees,
                now=now,
            )
            return self._snapshot_axis(state, now)

    def record_motion_encoder_telemetry(
        self,
        node_id: int,
        sample: EncoderSample,
        *,
        stream_generation: int,
        observed_at_monotonic: float | None = None,
    ) -> dict[str, Any] | None:
        """Record one sequenced raw 0x35 sample as telemetry, never as settle feedback.

        The 0x35 accumulator is not zeroed with 0x92, so it has no known
        positional offset from the 0x31 trajectory coordinate. This path
        records the raw count and offset-invariant velocity only. The separate
        0x31 endpoint and settle reads remain authoritative for arrival.
        Returns a copy of the recorded trace row, or None for a rejected sample.
        """

        self._axis(node_id)
        if not isinstance(sample, EncoderSample):
            raise TypeError("sample must be an EncoderSample")
        if sample.axis != node_id:
            raise ValueError("encoder sample axis does not match motion axis")
        if isinstance(stream_generation, bool) or not isinstance(stream_generation, int) or stream_generation < 0:
            raise ValueError("stream_generation must be a non-negative integer")
        if isinstance(sample.sequence, bool) or not isinstance(sample.sequence, int) or sample.sequence < 1:
            raise ValueError("encoder sample sequence must be a positive integer")
        if isinstance(sample.raw_counts, bool) or not isinstance(sample.raw_counts, int):
            raise ValueError("raw encoder counts must be an integer")
        if not isinstance(sample.source, str) or not sample.source:
            raise ValueError("encoder sample source must be a non-empty string")
        received_at = sample.received_at_monotonic
        if not math.isfinite(received_at):
            raise ValueError("encoder sample time must be finite monotonic time")
        observed_at = time.monotonic() if observed_at_monotonic is None else observed_at_monotonic
        if not math.isfinite(observed_at):
            raise ValueError("observation time must be finite monotonic time")
        sample_age = max(0.0, observed_at - received_at)

        with self._lock:
            cursor = self._encoder_telemetry_cursors[node_id]
            if cursor.stream_generation != stream_generation:
                cursor.stream_generation = stream_generation
                cursor.source_sequence = 0
                cursor.received_at_monotonic = None
            if sample.sequence <= cursor.source_sequence:
                return None
            # Advance the sequence even for a timestamp regression so this
            # malformed observation cannot be retried and appended later.
            previous_received_at = cursor.received_at_monotonic
            cursor.source_sequence = sample.sequence
            if previous_received_at is not None and received_at < previous_received_at:
                return None

            state = self._axes[node_id]
            if state.reference_coordinate_counts is None or state.last_reference is None:
                cursor.received_at_monotonic = received_at
                return None
            previous = next(
                (
                    row
                    for row in reversed(state.encoder_trace.samples)
                    if row.get("sample_kind") == "raw_encoder_0x35_telemetry"
                    and row.get("status") == "ok"
                    and row.get("stream_generation") == stream_generation
                    and isinstance(row.get("raw_encoder_counts_0x35"), int)
                    and isinstance(row.get("monotonic"), (int, float))
                ),
                None,
            )
            feedback = calculate_motion_encoder_readback(
                MotionEncoderInput(
                    coordinate_counts=sample.raw_counts,
                    reference_coordinate_counts=None,
                    target_coordinate_counts=None,
                    counts_per_platform_degree=state.profile.position_counts_per_platform_degree,
                    monotonic=received_at,
                    previous_coordinate_counts=(
                        None if previous is None else int(previous["raw_encoder_counts_0x35"])
                    ),
                    previous_monotonic=(
                        None if previous is None else float(previous["monotonic"])
                    ),
                    planned_velocity_degrees_per_second=None,
                )
            )
            row = state.encoder_trace.append({
                "sample_kind": "raw_encoder_0x35_telemetry",
                "status": "ok",
                "monotonic": received_at,
                "received_at_monotonic_seconds": received_at,
                "observed_at_monotonic_seconds": observed_at,
                "sample_age_seconds": sample_age,
                "raw_encoder_counts_0x35": sample.raw_counts,
                "source": sample.source,
                "source_sequence": sample.sequence,
                "stream_generation": stream_generation,
                "position_metrics_available": False,
                "planner_feedback": False,
                "encoder_velocity_degrees_per_second": (
                    None
                    if feedback.encoder_velocity_degrees_per_second is None
                    else round(feedback.encoder_velocity_degrees_per_second, 6)
                ),
                "encoder_velocity_radians_per_second": (
                    None
                    if feedback.encoder_velocity_degrees_per_second is None
                    else round(
                        feedback.encoder_velocity_degrees_per_second * math.pi / 180.0,
                        9,
                    )
                ),
                "sample_interval_seconds": (
                    None
                    if feedback.sample_interval_seconds is None
                    else round(feedback.sample_interval_seconds, 6)
                ),
            })
            cursor.received_at_monotonic = received_at
            # The recorded row, not an axis snapshot: this runs for every 0x35
            # sample inside the control loop.
            return dict(row)

    def record_motion_encoder_readback_error(
        self,
        node_id: int,
        *,
        error: str,
        now: float | None = None,
    ) -> None:
        """Preserve a missed non-blocking trajectory encoder sample."""

        self._axis(node_id)
        if not isinstance(error, str) or not error.strip():
            raise ValueError("encoder readback error must be a non-empty string")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            state = self._axes[node_id]
            state.encoder_trace.append({
                "sample_kind": "motion_encoder",
                "status": "read_error",
                "monotonic": round(now, 6),
                "error": error,
            })

    def _start_endpoint_correction_locked(
        self,
        node_id: int,
        state: _AxisMotionState,
        *,
        coordinate_counts: int,
        speed_dps: float,
        error_degrees: float,
        now: float,
    ) -> bool:
        """Replan a small stationary endpoint residual from the live encoder."""
        return state.start_endpoint_correction(
            coordinate_counts=coordinate_counts,
            speed_dps=speed_dps,
            error_degrees=error_degrees,
            now=now,
        )

    def record_speed_readback(
        self,
        node_id: int,
        *,
        speed_rpm: int,
        now: float | None = None,
        request_started_at: float | None = None,
    ) -> None:
        """Record a drive-reported speed sample during an active trajectory."""

        self._axis(node_id)
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int):
            raise ValueError("measured motor speed must be an integer RPM")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        if request_started_at is not None and (
            not math.isfinite(request_started_at) or request_started_at > now
        ):
            raise ValueError("speed request time must be finite and no later than its response")
        with self._lock:
            state = self._axes[node_id]
            speed_dps = (
                F6_RPM_TO_COORDINATE_DIRECTION
                * speed_rpm
                * 6.0
                / state.profile.gear_reduction_ratio
            )
            self._record_speed_readback_locked(
                state,
                speed_rpm,
                speed_dps,
                now,
                request_started_at=request_started_at,
            )

    def record_speed_readback_error(
        self,
        node_id: int,
        *,
        error: str,
        now: float | None = None,
        request_started_at: float | None = None,
    ) -> None:
        """Preserve a missed asynchronous telemetry sample in the speed trace."""

        self._axis(node_id)
        if not isinstance(error, str) or not error.strip():
            raise ValueError("speed readback error must be a non-empty string")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        if request_started_at is not None and (
            not math.isfinite(request_started_at) or request_started_at > now
        ):
            raise ValueError("speed request time must be finite and no later than its response")
        with self._lock:
            state = self._axes[node_id]
            state.speed_trace.append(
                {
                    "monotonic": now,
                    "status": "read_error",
                    "error": error,
                    "request_started_monotonic": request_started_at,
                    "request_round_trip_seconds": (
                        None
                        if request_started_at is None
                        else round(now - request_started_at, 6)
                    ),
                    "velocity_degrees_per_second": None,
                }
            )

    @staticmethod
    def _record_speed_readback_locked(
        state: _AxisMotionState,
        speed_rpm: int,
        speed_dps: float,
        now: float,
        *,
        request_started_at: float | None = None,
        **cycle_fields: Any,
    ) -> None:
        state.speed_trace.append(
            {
                "monotonic": now,
                "status": "ok",
                "speed_rpm": speed_rpm,
                "request_started_monotonic": request_started_at,
                "request_round_trip_seconds": (
                    None
                    if request_started_at is None
                    else round(now - request_started_at, 6)
                ),
                "velocity_degrees_per_second": speed_dps,
                **cycle_fields,
            },
            observed_velocity_dps=speed_dps,
        )

    def speed_trace_snapshot(
        self,
        node_id: int,
        *,
        after_sequence: int = 0,
        limit: int = 2048,
    ) -> dict[str, Any]:
        self._axis(node_id)
        if isinstance(after_sequence, bool) or not isinstance(after_sequence, int) or after_sequence < 0:
            raise ValueError("after_sequence must be a non-negative integer")
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 8192:
            raise ValueError("limit must be an integer from 1 to 8192")
        with self._lock:
            state = self._axes[node_id]
            samples = state.speed_trace.snapshot_samples(
                after_sequence=after_sequence,
                limit=limit,
            )
            return {
                "node_id": node_id,
                "first_available_sequence": state.speed_trace.first_available_sequence,
                "latest_sequence": state.speed_trace.sequence,
                "dropped_samples": state.speed_trace.dropped,
                "samples": samples,
                "sample_source": "SERVO42D 0x32 speed readback",
            }

    def encoder_trace_snapshot(
        self,
        node_id: int,
        *,
        after_sequence: int = 0,
        limit: int = 2048,
    ) -> dict[str, Any]:
        """Return typed 0x31 settle rows and 0x35 raw motion telemetry rows."""

        self._axis(node_id)
        if isinstance(after_sequence, bool) or not isinstance(after_sequence, int) or after_sequence < 0:
            raise ValueError("after_sequence must be a non-negative integer")
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 8192:
            raise ValueError("limit must be an integer from 1 to 8192")
        with self._lock:
            state = self._axes[node_id]
            samples = state.encoder_trace.snapshot_samples(
                after_sequence=after_sequence,
                limit=limit,
            )
            return {
                "node_id": node_id,
                "first_available_sequence": state.encoder_trace.first_available_sequence,
                "latest_sequence": state.encoder_trace.sequence,
                "dropped_samples": state.encoder_trace.dropped,
                "samples": samples,
                "sample_source": (
                    "SERVO42D 0x31 trajectory/settle readback and 0x35 raw encoder telemetry; "
                    "only 0x31 confirms endpoint settling"
                ),
            }

    def mark_sent(
        self,
        setpoint: PositionSetpoint,
        *,
        sent_at: float | None = None,
        write_duration_ms: float | None = None,
    ) -> None:
        """Record legacy success with an envelope, not a CAN wire receipt."""

        sent_at = time.monotonic() if sent_at is None else sent_at
        if not math.isfinite(sent_at):
            raise ValueError("send time must be finite monotonic time")
        if write_duration_ms is not None and (
            not math.isfinite(write_duration_ms) or write_duration_ms < 0
        ):
            raise ValueError("write_duration_ms must be finite and non-negative")
        duration_ms = 0.0 if write_duration_ms is None else write_duration_ms
        self.record_write_attempt(
            setpoint,
            attempt=PositionWriteAttempt(
                attempt_started_monotonic_seconds=sent_at - duration_ms / 1000.0,
                attempt_completed_monotonic_seconds=sent_at,
                status="success",
                attempt_duration_ms=duration_ms,
                timing_source="attempt_envelope",
            ),
        )

    def record_write_attempt(
        self,
        setpoint: PositionSetpoint,
        *,
        attempt: PositionWriteAttempt,
    ) -> None:
        """Record one started F5 attempt, including write errors."""

        sent_at = attempt.attempt_completed_monotonic_seconds
        with self._lock:
            state = self._axes[setpoint.node_id]
            stale_generation = state.generation != setpoint.generation
            if attempt.status == "success":
                state.command_metrics.record_send(
                    target_coordinate_counts=setpoint.target_coordinate_counts,
                    sent_at=sent_at,
                    stale_generation=stale_generation,
                    is_hold=setpoint.is_hold,
                    can_write_completed_at=attempt.write_completed_monotonic_seconds,
                )
            else:
                state.command_metrics.record_write_error()
            trace_fields = {
                "generation": setpoint.generation,
                "target_coordinate_counts": setpoint.target_coordinate_counts,
                "speed_limit_rpm": setpoint.speed_limit_rpm,
                "acceleration": setpoint.acceleration,
                "position_degrees": round(setpoint.position_deg, 6),
                "velocity_degrees_per_second": round(setpoint.velocity_dps, 6),
                "planned_acceleration_degrees_per_second_squared": round(
                    setpoint.acceleration_dps2, 6
                ),
                "planned_jerk_degrees_per_second_cubed": round(setpoint.jerk_dps3, 6),
                "mode": setpoint.mode.value,
                "stale_generation_at_completion": stale_generation,
                "path_id": setpoint.path_id,
                "path_progress_normalized": (
                    None
                    if setpoint.path_progress_normalized is None
                    else round(setpoint.path_progress_normalized, 9)
                ),
                "path_segment_index": setpoint.path_segment_index,
                "path_segment_count": setpoint.path_segment_count,
            }
            if setpoint.is_hold:
                trace_fields["hold"] = True
            state.position_trace.append(
                sent_at=sent_at,
                write_duration_ms=attempt.can_write_duration_ms,
                fields=trace_fields,
                attempt=attempt,
                is_hold=setpoint.is_hold,
            )

    def trace_snapshot(
        self,
        node_id: int,
        *,
        after_sequence: int = 0,
        limit: int = 512,
    ) -> dict[str, Any]:
        """Return streamed F5 write evidence without delaying the control tick."""

        self._axis(node_id)
        if isinstance(after_sequence, bool) or not isinstance(after_sequence, int) or after_sequence < 0:
            raise ValueError("after_sequence must be a non-negative integer")
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 2048:
            raise ValueError("limit must be an integer from 1 to 2048")
        with self._lock:
            state = self._axes[node_id]
            samples = samples_after(
                state.position_trace.samples,
                after_sequence=after_sequence,
                limit=limit,
            )
            oldest = (
                state.position_trace.samples[0]["sequence"]
                if state.position_trace.samples
                else None
            )
            latest = state.position_trace.sequence
            return {
                "node_id": node_id,
                "first_available_sequence": oldest,
                "latest_sequence": latest,
                "dropped_samples": state.position_trace.dropped,
                "samples": samples,
            }

    def note_busy_tick(self) -> None:
        with self._lock:
            for state in self._axes.values():
                if state.state in {"moving", "stopping"}:
                    state.command_metrics.record_busy_tick()
                    # This tick was scheduled but no planned F5 target was
                    # generated because shared control/CAN ownership was busy.

    def note_scheduled_tick(self) -> None:
        with self._lock:
            for state in self._axes.values():
                if state.state in {"moving", "stopping"}:
                    state.command_metrics.record_scheduled_tick()

    def note_missed_deadline(self, count: int = 1) -> None:
        if isinstance(count, bool) or not isinstance(count, int) or count < 1:
            raise ValueError("missed deadline count must be a positive integer")
        with self._lock:
            for state in self._axes.values():
                if state.state in {"moving", "stopping"}:
                    state.command_metrics.record_missed_deadlines(count)

    def note_write_error(self, node_id: int) -> None:
        self._axis(node_id)
        with self._lock:
            state = self._axes[node_id]
            if state.state in {"moving", "stopping"}:
                state.command_metrics.record_write_error()

    def fail(self, node_id: int, error: str) -> None:
        self._axis(node_id)
        with self._lock:
            self._position_controller.fail(node_id, self._axes, error)

    def deactivate_all(self) -> None:
        """Invalidate queued setpoints before a manual supply/drive transition."""

        with self._lock:
            self._position_controller.deactivate()
            for state in self._axes.values():
                state.deactivate()

    def has_active_motion(self, node_id: int | None = None) -> bool:
        with self._lock:
            selected = (
                (self._axes[node_id],)
                if node_id is not None
                else tuple(self._axes.values())
            )
            return any(
                state.state in {"moving", "stopping", "settling"}
                for state in selected
            )

    def has_trajectory_in_progress(self) -> bool:
        """Return whether any axis still needs time-critical trajectory setpoints."""

        with self._lock:
            return any(
                state.state in {"moving", "stopping"}
                for state in self._axes.values()
            )

    def axes_in_trajectory(self) -> list[int]:
        with self._lock:
            return [
                node_id
                for node_id, state in self._axes.items()
                if state.state in {"moving", "stopping"}
            ]

    def axes_awaiting_feedback(self) -> list[int]:
        with self._lock:
            return [
                node_id
                for node_id, state in self._axes.items()
                if state.state == "settling"
            ]

    def has_reference(self, node_id: int) -> bool:
        self._axis(node_id)
        with self._lock:
            return self._axes[node_id].reference_coordinate_counts is not None

    def reference_generation(self, node_id: int) -> int:
        """Return the monotonic captured-reference epoch for one axis."""
        self._axis(node_id)
        with self._lock:
            return self._axes[node_id].reference_generation

    def state_for_axis(self, node_id: int) -> str:
        self._axis(node_id)
        with self._lock:
            return self._axes[node_id].state

    def last_send_age_seconds(self, node_id: int, *, now: float) -> float | None:
        """Age of the last current-generation F5 write; cheap enough for every tick."""

        with self._lock:
            sent_at = self._axes[node_id].command_metrics.last_sent_at
        return None if not sent_at else max(0.0, now - sent_at)

    def axis_snapshot(self, node_id: int, *, now: float | None = None) -> MotionAxisSnapshotV1:
        """One axis of :meth:`snapshot` without building the rest of the status."""

        self._axis(node_id)
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            return self._snapshot_axis(self._axes[node_id], now)

    def snapshot(self, *, now: float | None = None) -> MotionStatusSnapshotV1:
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            axes = {
                str(node_id): self._snapshot_axis(state, now)
                for node_id, state in self._axes.items()
            }
            update_rate_hz = self._update_rate_hz
            path_summary = self._position_controller.snapshot(axes)
        return {
            "status": "ok",
            "controller": "pi_jerk_limited_f5_position",
            "requested_update_rate_hz": update_rate_hz,
            "supported_update_rates_hz": list(SUPPORTED_POSITION_UPDATE_RATES_HZ),
            "coordinated_path": path_summary,
            "axis_coordinates": "relative to captured 0x31 coordinate; no homing or 0x92 zero",
            "axes": axes,
        }

    def _snapshot_axis(self, state: _AxisMotionState, now: float) -> MotionAxisSnapshotV1:
        reference = state.last_reference
        rate, intervals_ms, timing_sample_count, timing_status = (
            state.position_trace.update_metrics(now)
        )
        command_metrics = state.command_metrics.snapshot(now=now)
        return {
            "node_id": state.profile.node_id,
            "mode": "planned_position" if state.planner is not None else "speed",
            "state": state.state,
            "reference_captured": state.reference_coordinate_counts is not None,
            "reference_coordinate_counts": state.reference_coordinate_counts,
            "position_range_degrees": {
                "minimum": None if state.limits is None else state.limits.minimum_angle_deg,
                "maximum": None if state.limits is None else state.limits.maximum_angle_deg,
            },
            "gear_reduction_ratio_motor_rev_per_platform_rev": state.profile.gear_reduction_ratio,
            "motor_subdivision": state.motor_subdivision,
            "f5_speed_command_scale": state.f5_speed_command_scale,
            "max_velocity_degrees_per_second": (
                state.limits or state.profile.limits
            ).max_velocity_dps,
            "max_acceleration_degrees_per_second_squared": (
                state.limits or state.profile.limits
            ).max_acceleration_dps2,
            "max_jerk_degrees_per_second_cubed": (
                state.limits or state.profile.limits
            ).max_jerk_dps3,
            "f5_speed_limit_rpm": self._position_speed_limit_rpm(state),
            "f5_speed_command_value": self._position_speed_limit_rpm(state),
            "f5_effective_speed_limit_motor_rpm": (
                self._position_speed_limit_rpm(state)
                * F5_SPEED_PARAMETER_BASE_SUBDIVISION
                / state.motor_subdivision
            ),
            "f5_effective_speed_limit_degrees_per_second": (
                self._position_speed_limit_rpm(state)
                * F5_SPEED_PARAMETER_BASE_SUBDIVISION
                / state.motor_subdivision
                * 6.0
                / state.profile.gear_reduction_ratio
            ),
            "f5_acceleration_parameter": POSITION_F5_ACCELERATION,
            "target_degrees": state.target_deg,
            "tracking_error_degrees": state.tracking_error_degrees,
            "position_accuracy_within_tolerance": (
                None
                if state.tracking_error_degrees is None
                else abs(state.tracking_error_degrees) <= POSITION_TRACKING_TOLERANCE_DEGREES
            ),
            "tracking_speed_degrees_per_second": state.tracking_speed_dps,
            "tracking_samples": state.tracking_samples,
            "stationary_feedback_samples": state.stationary_feedback_samples,
            "endpoint_correction_count": state.endpoint_correction_count,
            "endpoint_correction_attempts": state.endpoint_correction_attempts,
            "endpoint_correction_last_error_degrees": (
                state.endpoint_correction_last_error_degrees
            ),
            "feedback_age_seconds": (
                None
                if not state.last_feedback_at
                else round(max(0.0, now - state.last_feedback_at), 3)
            ),
            "planned_position_degrees": None if reference is None else reference.position_deg,
            "planned_velocity_degrees_per_second": None if reference is None else reference.velocity_dps,
            "planned_acceleration_degrees_per_second_squared": None if reference is None else reference.acceleration_dps2,
            "planned_jerk_degrees_per_second_cubed": None if reference is None else reference.jerk_dps3,
            "trajectory_remaining_seconds": None if reference is None else reference.trajectory_remaining_seconds,
            "planned_peak_velocity_degrees_per_second": (
                None
                if state.planned_profile is None
                else state.planned_profile.get(
                    "peak_velocity_dps",
                    state.planned_profile.get("planned_peak_velocity_dps"),
                )
            ),
            "planned_peak_acceleration_degrees_per_second_squared": (
                None
                if state.planned_profile is None
                else state.planned_profile.get(
                    "peak_acceleration_dps2",
                    state.planned_profile.get("planned_peak_acceleration_dps2"),
                )
            ),
            "planned_peak_jerk_degrees_per_second_cubed": (
                None
                if state.planned_profile is None
                else state.planned_profile.get(
                    "peak_jerk_dps3",
                    state.planned_profile.get("planned_peak_jerk_dps3"),
                )
            ),
            "velocity_cap_reached": (
                None if state.planned_profile is None else state.planned_profile.get("velocity_cap_reached")
            ),
            "observed_peak_velocity_degrees_per_second": round(
                state.speed_trace.observed_peak_velocity_dps, 4
            ),
            "last_sent_coordinate_counts": command_metrics.last_sent_coordinate_counts,
            "last_send_age_seconds": command_metrics.last_send_age_seconds,
            "last_can_write_age_seconds": command_metrics.last_can_write_age_seconds,
            "command_count": command_metrics.command_count,
            "successful_f5_write_count": command_metrics.successful_f5_write_count,
            "due_tick_count": command_metrics.due_tick_count,
            "trace_sequence": state.position_trace.sequence,
            "trace_dropped_samples": state.position_trace.dropped,
            "measured_update_rate_hz": None if rate is None else round(rate, 1),
            "position_update_rate_hz": rate,
            "update_interval_ms": distribution(intervals_ms),
            "can_write_duration_ms": distribution(list(state.position_trace.write_durations_ms)),
            "can_update_timing_sample_count": timing_sample_count,
            "can_update_timing_status": timing_status,
            "scheduled_tick_count": command_metrics.scheduled_tick_count,
            "deadline_miss_ratio": command_metrics.deadline_miss_ratio,
            "command_loss_ratio": command_metrics.command_loss_ratio,
            "busy_tick_count": command_metrics.busy_tick_count,
            "missed_deadline_count": command_metrics.missed_deadline_count,
            "f5_write_error_count": command_metrics.f5_write_error_count,
            "stale_generation_write_count": command_metrics.stale_generation_write_count,
            "encoder_feedback_sequence": state.encoder_trace.sequence,
            "encoder_feedback_dropped_samples": state.encoder_trace.dropped,
            "write_error": state.write_error,
        }

    _distribution = staticmethod(distribution)

    @staticmethod
    def _finite_angle(value: float, name: str) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a number")
        result = float(value)
        if not math.isfinite(result):
            raise ValueError(f"{name} must be finite")
        return result
