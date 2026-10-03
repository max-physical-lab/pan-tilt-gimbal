"""Position-mode state for the Pi-local jerk-limited motion controller.

The planner produces platform-space references; this module converts them to
SERVO42D absolute-coordinate setpoints. A reference frame is captured from the
current 0x31 encoder coordinate and never sends the driver's 0x92 zero command,
so selecting position mode does not move or home an axis.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
import os
import threading
import time
from collections.abc import Mapping, Sequence
from typing import Any

from .axis_calibration import (
    PAN_GEAR_REDUCTION_RATIO,
    TILT_GEAR_REDUCTION_RATIO,
)
from .gimbal_can import DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
from .coordinated_retarget import CoordinatedRetargetPlanner
from .motion import (
    AxisLimits,
    CoordinatedWaypointPlanner,
    JerkLimitedAxisPlanner,
    MotionIntent,
    MotionMode,
    MotionReference,
)


POSITION_UPDATE_RATE_HZ = 100
POSITION_UPDATE_PERIOD_SECONDS = 1.0 / POSITION_UPDATE_RATE_HZ
SUPPORTED_POSITION_UPDATE_RATES_HZ = (
    100,
    200,
    500,
    750,
    1000,
    1250,
    1500,
    1750,
    2000,
    2250,
    2500,
    2750,
    3000,
    3250,
    3500,
    3750,
)
POSITION_KEEPALIVE_SECONDS = 0.5
# The drive's own speed ramp must respond quickly enough to track the Pi's
# jerk-limited setpoints. With F5 acc=2, a 30 dps Pan canary reached only
# 26 dps and the 0x32 speed readback lagged the planner by about a second.
# Keep a slow ramp only for passive endpoint keepalives.
# F5 is refreshed from the smooth host-planned trajectory; use the drive's
# supported maximum acceleration so its internal follower does not lag that
# reference. Trajectory acceleration and jerk remain governed by AxisLimits.
POSITION_F5_ACCELERATION = 255
POSITION_F5_HOLD_ACCELERATION = 2
MAX_CONFIGURABLE_POSITION_SPEED_DPS = 960.0
F5_SPEED_PARAMETER_BASE_SUBDIVISION = 16
# On this gimbal, an F5 limit at the nominal RPM can read back one RPM high
# under motion (observed 15 commanded -> 16 read back). Bias the integer F5
# field down by one representable step; live 0x32 readback remains authoritative.
# Keep ordinary panel motion one representable F5 step below the nominal cap;
# the speed-ladder experiment opts into an exact F5 scale and verifies readback.
PAN_F5_SPEED_COMMAND_SCALE = 0.97
TILT_F5_SPEED_COMMAND_SCALE = 0.97
EXPERIMENT_F5_SPEED_COMMAND_SCALE = 1.0
POSITION_STOP_SPEED_EPSILON_DPS = 0.05
POSITION_SETTLE_VELOCITY_EPSILON_DPS = 0.01
POSITION_SETTLE_ACCELERATION_EPSILON_DPS2 = 0.05
POSITION_SETTLE_JERK_EPSILON_DPS3 = 0.5
# The experiment keeps a strict 0.20-degree accuracy verdict. The controller
# settles within 0.25 degrees; a stationary residual above that threshold gets
# at most two encoder-based corrections, each bounded to a 1-degree error.
POSITION_TRACKING_TOLERANCE_DEGREES = 0.20
POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES = 0.35
POSITION_TRACKING_SPEED_TOLERANCE_DPS = 0.25
POSITION_TRACKING_REQUIRED_SAMPLES = 3
POSITION_FEEDBACK_INTERVAL_SECONDS = 0.1
POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS = 0.5
MAX_ENDPOINT_CORRECTION_DEGREES = 1.0
MAX_ENDPOINT_CORRECTION_ATTEMPTS = 2
MIN_REQUESTED_PATH_SAMPLES_PER_SEGMENT = 5

# Angle is expressed in the increasing SERVO42D 0x31 coordinate direction.
# The drive reports positive F6 RPM for CCW while its accumulated encoder count
# increases in the opposite direction.
F6_RPM_TO_COORDINATE_DIRECTION = -1


def _f5_speed_limit_rpm(
    max_velocity_dps: float,
    gear_reduction_ratio: float,
    *,
    motor_subdivision: int = F5_SPEED_PARAMETER_BASE_SUBDIVISION,
    speed_command_scale: float = 1.0,
) -> int:
    """Convert platform degrees/second to a safe integer F5 speed field.

    SERVO42D calibrates its speed field to real motor RPM at 16 subdivisions.
    Other subdivisions scale actual RPM as ``field * 16 / subdivision``.
    Apply the axis-specific empirical command scale before flooring. The
    research runner separately checks measured drive speed because the F5
    field is not a substitute for live hardware verification. Reject caps
    below one representable field instead of silently exceeding the cap.
    """

    if (
        isinstance(motor_subdivision, bool)
        or not isinstance(motor_subdivision, int)
        or not 1 <= motor_subdivision <= 256
    ):
        raise ValueError("motor_subdivision must be an integer from 1 to 256")
    if (
        isinstance(speed_command_scale, bool)
        or not isinstance(speed_command_scale, (int, float))
        or not math.isfinite(float(speed_command_scale))
        or not 0.0 < float(speed_command_scale) <= 1.0
    ):
        raise ValueError("speed_command_scale must be finite and in (0, 1]")
    command_value = (
        max_velocity_dps
        * gear_reduction_ratio
        * motor_subdivision
        / (6.0 * F5_SPEED_PARAMETER_BASE_SUBDIVISION)
        * float(speed_command_scale)
    )
    limit = math.floor(command_value + 1e-9)
    if limit < 1:
        raise ValueError("velocity cap is below the minimum safe F5 speed-field resolution")
    return limit


@dataclass(frozen=True)
class MotionAxisProfile:
    node_id: int
    name: str
    gear_reduction_ratio: float
    limits: AxisLimits
    f5_speed_command_scale: float = 1.0

    @property
    def position_counts_per_platform_degree(self) -> float:
        return (
            DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
            * self.gear_reduction_ratio
            / 360.0
        )

    @property
    def position_speed_limit_rpm(self) -> int:
        return _f5_speed_limit_rpm(
            self.limits.max_velocity_dps,
            self.gear_reduction_ratio,
            speed_command_scale=self.f5_speed_command_scale,
        )

    def target_coordinate(self, reference_counts: int, position_deg: float) -> int:
        return reference_counts + round(
            position_deg * self.position_counts_per_platform_degree
        )


def _positive_limit_from_environment(
    name: str,
    default: float,
    *,
    maximum: float | None = None,
) -> float:
    raw = os.environ.get(name)
    if raw is None:
        return default
    try:
        value = float(raw)
    except ValueError as exc:
        raise ValueError(f"{name} must be a finite positive number") from exc
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be a finite positive number")
    if maximum is not None and value > maximum:
        raise ValueError(f"{name} must not exceed {maximum:g}")
    return value


def _optional_angle_from_environment(name: str) -> float | None:
    raw = os.environ.get(name)
    if raw is None:
        return None
    try:
        value = float(raw)
    except ValueError as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return value


MOTION_AXIS_PROFILES = {
    1: MotionAxisProfile(
        node_id=1,
        name="Pan / 水平",
        gear_reduction_ratio=PAN_GEAR_REDUCTION_RATIO,
        f5_speed_command_scale=PAN_F5_SPEED_COMMAND_SCALE,
        limits=AxisLimits(
            max_velocity_dps=_positive_limit_from_environment(
                "GIMBAL_PAN_MAX_VELOCITY_DPS",
                15.0,
                maximum=MAX_CONFIGURABLE_POSITION_SPEED_DPS,
            ),
            max_acceleration_dps2=_positive_limit_from_environment(
                "GIMBAL_PAN_MAX_ACCELERATION_DPS2", 20.0
            ),
            max_jerk_dps3=_positive_limit_from_environment("GIMBAL_PAN_MAX_JERK_DPS3", 80.0),
            minimum_angle_deg=_optional_angle_from_environment("GIMBAL_PAN_MINIMUM_ANGLE_DEG")
            if "GIMBAL_PAN_MINIMUM_ANGLE_DEG" in os.environ
            else -90.0,
            maximum_angle_deg=_optional_angle_from_environment("GIMBAL_PAN_MAXIMUM_ANGLE_DEG")
            if "GIMBAL_PAN_MAXIMUM_ANGLE_DEG" in os.environ
            else 90.0,
        ),
    ),
    2: MotionAxisProfile(
        node_id=2,
        name="Tilt / 垂直",
        gear_reduction_ratio=TILT_GEAR_REDUCTION_RATIO,
        f5_speed_command_scale=TILT_F5_SPEED_COMMAND_SCALE,
        limits=AxisLimits(
            max_velocity_dps=_positive_limit_from_environment(
                "GIMBAL_TILT_MAX_VELOCITY_DPS",
                15.0,
                maximum=MAX_CONFIGURABLE_POSITION_SPEED_DPS,
            ),
            max_acceleration_dps2=_positive_limit_from_environment(
                "GIMBAL_TILT_MAX_ACCELERATION_DPS2", 20.0
            ),
            max_jerk_dps3=_positive_limit_from_environment("GIMBAL_TILT_MAX_JERK_DPS3", 80.0),
            # Tilt has no mechanical home or turn limit. Its position range is
            # derived at reference capture from the signed 24-bit F5 counter.
            minimum_angle_deg=_optional_angle_from_environment("GIMBAL_TILT_MINIMUM_ANGLE_DEG"),
            maximum_angle_deg=_optional_angle_from_environment("GIMBAL_TILT_MAXIMUM_ANGLE_DEG"),
        ),
    ),
}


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


@dataclass
class _AxisMotionState:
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
    last_reference: Any | None = None
    last_sent_coordinate_counts: int | None = None
    last_sent_at: float = 0.0
    send_times: deque[float] = field(default_factory=lambda: deque(maxlen=256))
    write_durations_ms: deque[float] = field(default_factory=lambda: deque(maxlen=256))
    observed_velocity_samples: deque[dict[str, Any]] = field(
        default_factory=lambda: deque(maxlen=8192)
    )
    encoder_feedback_samples: deque[dict[str, Any]] = field(
        default_factory=lambda: deque(maxlen=8192)
    )
    encoder_feedback_sequence: int = 0
    encoder_feedback_dropped: int = 0
    sent_trace: deque[dict[str, Any]] = field(default_factory=lambda: deque(maxlen=8192))
    trace_sequence: int = 0
    trace_dropped: int = 0
    command_count: int = 0
    due_tick_count: int = 0
    scheduled_tick_count: int = 0
    busy_ticks: int = 0
    missed_deadlines: int = 0
    successful_f5_write_count: int = 0
    f5_write_error_count: int = 0
    stale_generation_write_count: int = 0
    observed_peak_velocity_dps: float = 0.0
    observed_speed_sequence: int = 0
    observed_speed_dropped: int = 0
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

    def __post_init__(self) -> None:
        self.f5_speed_command_scale = self.profile.f5_speed_command_scale


class PlannedMotionRuntime:
    """Thread-safe planner state; the API's one CAN owner performs each write."""

    def __init__(self, *, update_rate_hz: int = POSITION_UPDATE_RATE_HZ) -> None:
        self._validate_update_rate(update_rate_hz)
        self._lock = threading.RLock()
        self._update_rate_hz = update_rate_hz
        self._axes = {
            node_id: _AxisMotionState(profile, limits=profile.limits)
            for node_id, profile in MOTION_AXIS_PROFILES.items()
        }
        self._waypoint_planner: CoordinatedWaypointPlanner | CoordinatedRetargetPlanner | None = None
        self._coordinated_path_axes: tuple[int, ...] | None = None
        self._coordinated_path_moving_axes: tuple[int, ...] | None = None
        self._waypoint_elapsed_seconds = 0.0
        self._waypoint_summary: dict[str, Any] | None = None
        self._waypoint_terminal_state = "complete"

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
        with self._lock:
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

        self._axis(node_id)
        if isinstance(max_velocity_dps, bool) or not isinstance(max_velocity_dps, (int, float)):
            raise ValueError("max_velocity_dps must be a finite positive number")
        value = float(max_velocity_dps)
        if not math.isfinite(value) or not 0.0 < value <= MAX_CONFIGURABLE_POSITION_SPEED_DPS:
            raise ValueError(
                f"max_velocity_dps must be greater than 0 and at most {MAX_CONFIGURABLE_POSITION_SPEED_DPS:g}"
            )
        with self._lock:
            state = self._axes[node_id]
            scale = (
                state.f5_speed_command_scale
                if f5_speed_command_scale is None
                else f5_speed_command_scale
            )
            if (
                isinstance(scale, bool)
                or not isinstance(scale, (int, float))
                or not math.isfinite(float(scale))
                or not 0.0 < float(scale) <= 1.0
            ):
                raise ValueError("f5_speed_command_scale must be finite and in (0, 1]")
            scale = float(scale)
            if state.reference_coordinate_counts is None or state.planner is None:
                raise ValueError("capture the position reference before changing its velocity cap")
            if state.state not in {"ready", "settled"} or self._waypoint_planner is not None:
                raise ValueError("velocity cap can only change while the axis is idle and settled")
            previous = state.limits
            assert previous is not None
            current_position = (
                state.last_reference.position_deg
                if state.last_reference is not None
                else state.planner.position_deg
            )
            limits = AxisLimits(
                max_velocity_dps=value,
                max_acceleration_dps2=previous.max_acceleration_dps2,
                max_jerk_dps3=previous.max_jerk_dps3,
                minimum_angle_deg=previous.minimum_angle_deg,
                maximum_angle_deg=previous.maximum_angle_deg,
            )
            limits.validate_angle(current_position)
            speed_command_value = _f5_speed_limit_rpm(
                value,
                state.profile.gear_reduction_ratio,
                motor_subdivision=state.motor_subdivision,
                speed_command_scale=scale,
            )
            state.limits = limits
            state.f5_speed_command_scale = scale
            state.planner = JerkLimitedAxisPlanner(limits, initial_position_deg=current_position)
            state.target_deg = current_position
            state.planned_profile = None
            return {
                "node_id": node_id,
                "previous_max_velocity_dps": previous.max_velocity_dps,
                "max_velocity_dps": value,
                "max_acceleration_dps2": limits.max_acceleration_dps2,
                "max_jerk_dps3": limits.max_jerk_dps3,
                "f5_speed_limit_rpm": speed_command_value,
                "f5_speed_command_value": speed_command_value,
                "f5_speed_command_scale": state.f5_speed_command_scale,
                "motor_subdivision": state.motor_subdivision,
                "f5_effective_speed_limit_motor_rpm": (
                    speed_command_value
                    * F5_SPEED_PARAMETER_BASE_SUBDIVISION
                    / state.motor_subdivision
                ),
                "f5_effective_speed_limit_degrees_per_second": (
                    speed_command_value
                    * F5_SPEED_PARAMETER_BASE_SUBDIVISION
                    / state.motor_subdivision
                    * 6.0
                    / state.profile.gear_reduction_ratio
                ),
            }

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
            if self._coordinated_path_axes is not None or state.state in {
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
                if not -(1 << 23) < endpoint_counts < (1 << 23):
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

            state.generation += 1
            state.motor_subdivision = motor_subdivision
            state.intent_sequence = 0
            state.reference_coordinate_counts = coordinate_counts
            state.limits = limits
            state.target_deg = 0.0
            state.write_error = None
            state.last_sent_coordinate_counts = coordinate_counts
            state.last_sent_at = now
            state.command_count = 0
            state.due_tick_count = 0
            state.successful_f5_write_count = 0
            state.f5_write_error_count = 0
            state.stale_generation_write_count = 0
            state.busy_ticks = 0
            state.missed_deadlines = 0
            state.scheduled_tick_count = 0
            state.send_times.clear()
            state.write_durations_ms.clear()
            state.sent_trace.clear()
            state.observed_velocity_samples.clear()
            state.encoder_feedback_samples.clear()
            state.encoder_feedback_sequence = 0
            state.encoder_feedback_dropped = 0
            state.trace_sequence = 0
            state.trace_dropped = 0
            state.tracking_error_degrees = None
            state.tracking_speed_dps = None
            state.tracking_samples = 0
            state.stationary_feedback_samples = 0
            state.last_feedback_at = 0.0
            state.endpoint_correction_count = 0
            state.endpoint_correction_attempts = 0
            state.endpoint_correction_last_error_degrees = None
            state.observed_peak_velocity_dps = 0.0
            state.observed_speed_sequence = 0
            state.observed_speed_dropped = 0
            state.planned_profile = None
            state.planner = JerkLimitedAxisPlanner(
                limits,
                initial_position_deg=0.0,
                initial_velocity_dps=velocity_dps,
            )
            if abs(velocity_dps) <= POSITION_STOP_SPEED_EPSILON_DPS:
                state.state = "ready"
                state.last_reference = None
            else:
                state.intent_sequence = 1
                state.planner.apply(
                    MotionIntent(
                        node_id,
                        state.intent_sequence,
                        "mode-transition",
                        MotionMode.STOP,
                        0.0,
                        1.0,
                    ),
                    received_at=now,
                )
                state.state = "stopping"
                state.planned_profile = state.planner.profile_summary()
                state.last_reference = None
            return self._snapshot_axis(state, now)

    @staticmethod
    def _f5_relative_range(profile: MotionAxisProfile, coordinate_counts: int) -> tuple[float, float]:
        """Return whole-degree limits whose rounded F5 targets stay signed-24-bit."""

        f5_limit = (1 << 23) - 1
        counts_per_degree = profile.position_counts_per_platform_degree
        minimum = math.ceil((-f5_limit - coordinate_counts) / counts_per_degree)
        maximum = math.floor((f5_limit - coordinate_counts) / counts_per_degree)
        if minimum > 0 or maximum < 0 or minimum >= maximum:
            raise ValueError("captured F5 coordinate leaves no usable Tilt rotation range")
        return float(minimum), float(maximum)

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
            if self._coordinated_path_axes is not None:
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
            state.intent_sequence += 1
            state.generation += 1
            state.planner.apply(
                MotionIntent(
                    node_id,
                    state.intent_sequence,
                    "operator-panel",
                    MotionMode.ANGLE,
                    target,
                    10.0,
                ),
                received_at=now,
            )
            state.state = "moving"
            state.target_deg = target
            state.planned_profile = state.planner.profile_summary()
            state.observed_peak_velocity_dps = 0.0
            state.write_error = None
            state.tracking_error_degrees = None
            state.tracking_speed_dps = None
            state.tracking_samples = 0
            state.stationary_feedback_samples = 0
            state.endpoint_correction_attempts = 0
            state.observed_peak_velocity_dps = 0.0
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
            if self._coordinated_path_axes is not None:
                if not allow_retarget:
                    raise ValueError("active path replacement is disabled for experiment-owned motion")
                return self._retarget_active_path_locked(
                    destinations,
                    requested_duration_seconds=requested_duration_seconds,
                    now=now,
                )
            selected_axes = tuple(sorted(self._axes))
            start_positions: dict[int, float] = {}
            limits_by_axis: dict[int, AxisLimits] = {}
            for node_id in selected_axes:
                state = self._axes[node_id]
                if state.reference_coordinate_counts is None or state.planner is None:
                    raise ValueError("capture position references for both axes before planning a route")
                if state.state not in {"ready", "settled"}:
                    raise ValueError(f"axis {node_id} is not idle and settled")
                assert state.limits is not None
                limits_by_axis[node_id] = state.limits
                start_positions[node_id] = (
                    state.last_reference.position_deg
                    if state.last_reference is not None
                    else state.planner.position_deg
                )

            planner = CoordinatedWaypointPlanner(
                limits_by_axis,
                start_positions,
                destinations,
                requested_duration_seconds=requested_duration_seconds,
            )
            if requested_duration_seconds is not None:
                minimum_segment_duration = (
                    MIN_REQUESTED_PATH_SAMPLES_PER_SEGMENT / self._update_rate_hz
                )
                if any(
                    duration < minimum_segment_duration
                    for duration in planner.segment_durations
                ):
                    raise ValueError(
                        "requested duration would provide fewer than "
                        f"{MIN_REQUESTED_PATH_SAMPLES_PER_SEGMENT} position updates per segment"
                    )
            for node_id in selected_axes:
                state = self._axes[node_id]
                assert state.reference_coordinate_counts is not None
                for point in planner.points:
                    target_counts = state.profile.target_coordinate(
                        state.reference_coordinate_counts,
                        point[node_id],
                    )
                    if not -(1 << 23) < target_counts < (1 << 23):
                        raise ValueError(
                            f"waypoint for axis {node_id} exceeds the signed 24-bit F5 coordinate range"
                        )

            self._waypoint_planner = planner
            self._waypoint_elapsed_seconds = 0.0
            self._waypoint_summary = planner.snapshot()
            self._waypoint_terminal_state = "complete"
            self._coordinated_path_axes = selected_axes
            moving_axes = tuple(
                node_id
                for node_id in selected_axes
                if any(
                    not math.isclose(
                        point[node_id],
                        start_positions[node_id],
                        rel_tol=0.0,
                        abs_tol=1e-12,
                    )
                    for point in planner.points
                )
            )
            self._coordinated_path_moving_axes = moving_axes
            first_sample = planner.sample(0.0)
            for node_id in selected_axes:
                state = self._axes[node_id]
                state.generation += 1
                state.intent_sequence += 1
                state.target_deg = planner.points[-1][node_id]
                state.state = "moving" if node_id in moving_axes else "settled"
                state.write_error = None
                state.tracking_error_degrees = None
                state.tracking_speed_dps = None
                state.tracking_samples = 0
                state.stationary_feedback_samples = 0
                state.endpoint_correction_attempts = 0
                state.observed_peak_velocity_dps = 0.0
                state.planned_profile = {
                    "duration_seconds": planner.duration_seconds,
                    "planned_peak_velocity_dps": planner.planned_peaks[node_id][0],
                    "planned_peak_acceleration_dps2": planner.planned_peaks[node_id][1],
                    "planned_peak_jerk_dps3": planner.planned_peaks[node_id][2],
                    "velocity_cap_reached": planner.planned_peaks[node_id][0]
                    >= 0.9 * state.limits.max_velocity_dps,
                    "kind": "coordinated_waypoint_path",
                }
                state.last_reference = MotionReference(
                    position_deg=first_sample[node_id][0],
                    velocity_dps=first_sample[node_id][1],
                    acceleration_dps2=first_sample[node_id][2],
                    jerk_dps3=first_sample[node_id][3],
                    active_mode=MotionMode.ANGLE,
                    target=state.target_deg,
                    intent_sequence=state.intent_sequence,
                    intent_age_seconds=0.0,
                    stale_transition=False,
                    trajectory_duration_seconds=planner.duration_seconds,
                    trajectory_remaining_seconds=planner.duration_seconds,
                )
            return {
                "status": "accepted",
                "path": planner.snapshot(),
                "motion": self.snapshot(now=now),
            }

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
            if self._coordinated_path_axes is None or self._waypoint_planner is None:
                return {
                    "status": "blocked",
                    "reason": "latest-wins requires a running coordinated path",
                }
            return self._retarget_active_path_locked(
                [destination],
                requested_duration_seconds=None,
                now=now,
            )

    def _retarget_active_path_locked(
        self,
        destinations: Sequence[Mapping[int, float]],
        *,
        requested_duration_seconds: float | None,
        now: float,
    ) -> dict[str, Any]:
        """Replace an executing static target without queuing an old target."""

        planner = self._waypoint_planner
        if planner is None:
            raise ValueError("a coordinated path is waiting for feedback or stopping")
        if requested_duration_seconds is not None:
            raise ValueError(
                "active path retarget does not accept an absolute requested duration; "
                "the new target is planned from the current kinematic state"
            )
        if not isinstance(destinations, Sequence) or isinstance(destinations, (str, bytes)):
            raise ValueError("destinations must be a sequence of waypoint maps")
        if len(destinations) != 1:
            raise ValueError("active path latest-wins accepts one static Pan/Tilt target")
        axes = self._coordinated_path_axes or ()
        selected_axes = tuple(sorted(self._axes))
        if axes != selected_axes or any(
            self._axes[axis].state not in {"moving", "settled"}
            for axis in selected_axes
        ):
            raise ValueError("active path latest-wins requires both axes in a running coordinated path")

        destination = destinations[0]
        if not isinstance(destination, Mapping) or set(destination) != set(selected_axes):
            raise ValueError("latest-wins target must contain exactly Pan and Tilt")
        start_sample = planner.sample(self._waypoint_elapsed_seconds)
        limits_by_axis: dict[int, AxisLimits] = {}
        start_by_axis: dict[int, tuple[float, float, float, float]] = {}
        for node_id in selected_axes:
            state = self._axes[node_id]
            if state.reference_coordinate_counts is None or state.limits is None:
                raise ValueError("capture position references for both axes before retargeting")
            limits_by_axis[node_id] = state.limits
            start_by_axis[node_id] = start_sample[node_id]
        retarget = CoordinatedRetargetPlanner(
            limits_by_axis,
            start_by_axis,
            destination,
        )
        for node_id in selected_axes:
            state = self._axes[node_id]
            assert state.reference_coordinate_counts is not None
            target_counts = state.profile.target_coordinate(
                state.reference_coordinate_counts,
                retarget.destination_by_axis[node_id],
            )
            if not -(1 << 23) < target_counts < (1 << 23):
                raise ValueError(
                    f"latest-wins target for axis {node_id} exceeds the signed 24-bit F5 coordinate range"
                )

        start_positions = {
            axis: start_sample[axis][0] for axis in selected_axes
        }
        moving_axes = tuple(
            axis
            for axis in selected_axes
            if any(abs(value) > 1e-12 for value in start_sample[axis][1:])
            or not math.isclose(
                retarget.destination_by_axis[axis],
                start_positions[axis],
                rel_tol=0.0,
                abs_tol=1e-12,
            )
        )
        summary = retarget.snapshot()
        summary["supersedes_active_path"] = True
        summary["superseded_target"] = {
            str(axis): planner.points[-1][axis] for axis in selected_axes
        }

        self._waypoint_planner = retarget
        self._waypoint_elapsed_seconds = 0.0
        self._waypoint_summary = summary
        self._waypoint_terminal_state = "complete"
        self._coordinated_path_axes = selected_axes
        self._coordinated_path_moving_axes = moving_axes
        first_sample = retarget.sample(0.0)
        for node_id in selected_axes:
            state = self._axes[node_id]
            state.generation += 1
            state.intent_sequence += 1
            state.target_deg = retarget.destination_by_axis[node_id]
            state.state = "moving" if node_id in moving_axes else "settled"
            state.write_error = None
            state.tracking_error_degrees = None
            state.tracking_speed_dps = None
            state.tracking_samples = 0
            state.stationary_feedback_samples = 0
            state.endpoint_correction_attempts = 0
            state.observed_peak_velocity_dps = 0.0
            state.planned_profile = {
                "duration_seconds": retarget.duration_seconds,
                "planned_peak_velocity_dps": retarget.planned_peaks[node_id][0],
                "planned_peak_acceleration_dps2": retarget.planned_peaks[node_id][1],
                "planned_peak_jerk_dps3": retarget.planned_peaks[node_id][2],
                "velocity_cap_reached": (
                    retarget.planned_peaks[node_id][0]
                    >= 0.9 * state.limits.max_velocity_dps
                ),
                "kind": "coordinated_latest_wins_retarget",
            }
            state.last_reference = MotionReference(
                position_deg=first_sample[node_id][0],
                velocity_dps=first_sample[node_id][1],
                acceleration_dps2=first_sample[node_id][2],
                jerk_dps3=first_sample[node_id][3],
                active_mode=MotionMode.ANGLE,
                target=state.target_deg,
                intent_sequence=state.intent_sequence,
                intent_age_seconds=0.0,
                stale_transition=False,
                trajectory_duration_seconds=retarget.duration_seconds,
                trajectory_remaining_seconds=retarget.duration_seconds,
            )
        return {
            "status": "accepted",
            "path": dict(summary),
            "motion": self.snapshot(now=now),
        }

    def request_stop(self, node_id: int, *, now: float | None = None) -> dict[str, Any]:
        self._axis(node_id)
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            if node_id in (self._coordinated_path_axes or ()):
                path_axes = self._coordinated_path_axes or ()
                moving_axes = self._coordinated_path_moving_axes or ()
                correction_restarted_after_cancel = any(
                    self._axes[path_axis].state == "moving"
                    for path_axis in path_axes
                )
                if (
                    self._waypoint_terminal_state == "cancelled"
                    and not correction_restarted_after_cancel
                ):
                    return {
                        "coordinated_stop": True,
                        "axes": {
                            str(path_axis): self._snapshot_axis(self._axes[path_axis], now)
                            for path_axis in path_axes
                        },
                    }
                for path_axis in path_axes:
                    state = self._axes[path_axis]
                    if state.state in {"moving", "stopping"}:
                        state.generation += 1
                        state.intent_sequence += 1
                        if state.limits is None:
                            state.state = "fault"
                            state.write_error = "coordinated path stop has no configured axis limits"
                            continue
                        if self._waypoint_planner is not None and path_axis in moving_axes:
                            reference = state.last_reference
                            if reference is None:
                                state.state = "fault"
                                state.write_error = "coordinated path stop has no current path reference"
                                continue
                            initial_state = (
                                reference.position_deg,
                                reference.velocity_dps,
                                reference.acceleration_dps2,
                                reference.jerk_dps3,
                            )
                        elif state.planner is not None:
                            initial_state = (
                                state.planner.position_deg,
                                state.planner.velocity_dps,
                                state.planner.acceleration_dps2,
                                state.planner.jerk_dps3,
                            )
                        else:
                            state.state = "fault"
                            state.write_error = "coordinated path stop cannot reconstruct the current reference"
                            continue
                        stop_planner = JerkLimitedAxisPlanner(
                            state.limits,
                            initial_position_deg=initial_state[0],
                            initial_velocity_dps=initial_state[1],
                            initial_acceleration_dps2=initial_state[2],
                            initial_jerk_dps3=initial_state[3],
                        )
                        stop_planner.apply(
                            MotionIntent(
                                path_axis,
                                state.intent_sequence,
                                "operator-stop",
                                MotionMode.STOP,
                                0.0,
                                1.0,
                            ),
                            received_at=now,
                        )
                        state.planner = stop_planner
                        state.target_deg = initial_state[0]
                        state.state = "stopping"
                        state.planned_profile = stop_planner.profile_summary()
                        state.stationary_feedback_samples = 0
                        state.tracking_samples = 0
                    elif state.state == "fault":
                        # A canceled path owns every axis generation until its
                        # queued F5 commands have become stale, even on faults.
                        state.generation += 1
                        state.intent_sequence += 1
                    else:
                        # Invalidate endpoint holds on every coordinated axis,
                        # including one that began with zero path displacement.
                        state.generation += 1
                        state.intent_sequence += 1
                        position = (
                            state.last_reference.position_deg
                            if state.last_reference is not None
                            else state.target_deg or 0.0
                        )
                        state.target_deg = position
                        state.last_reference = MotionReference(
                            position_deg=position,
                            velocity_dps=0.0,
                            acceleration_dps2=0.0,
                            jerk_dps3=0.0,
                            active_mode=MotionMode.ANGLE,
                            target=position,
                            intent_sequence=state.intent_sequence,
                            intent_age_seconds=0.0,
                            stale_transition=False,
                            trajectory_duration_seconds=0.0,
                            trajectory_remaining_seconds=0.0,
                        )
                        state.state = "settling"
                        state.tracking_samples = 0
                        state.stationary_feedback_samples = 0
                self._waypoint_planner = None
                self._waypoint_elapsed_seconds = 0.0
                self._waypoint_terminal_state = "cancelled"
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
                state.state = "settling"
                state.target_deg = position
                state.last_reference = MotionReference(
                    position_deg=position,
                    velocity_dps=0.0,
                    acceleration_dps2=0.0,
                    jerk_dps3=0.0,
                    active_mode=MotionMode.ANGLE,
                    target=position,
                    intent_sequence=state.intent_sequence,
                    intent_age_seconds=0.0,
                    stale_transition=False,
                    trajectory_duration_seconds=0.0,
                    trajectory_remaining_seconds=0.0,
                )
                state.tracking_samples = 0
                state.stationary_feedback_samples = 0
                return self._snapshot_axis(state, now)
            state.intent_sequence += 1
            state.generation += 1
            position = state.last_reference.position_deg if state.last_reference else 0.0
            state.planner.apply(
                MotionIntent(
                    node_id,
                    state.intent_sequence,
                    "operator-stop",
                    MotionMode.STOP,
                    0.0,
                    1.0,
                ),
                received_at=now,
            )
            state.state = "stopping"
            state.target_deg = position
            state.tracking_samples = 0
            state.stationary_feedback_samples = 0
            return self._snapshot_axis(state, now)

    @staticmethod
    def _stationary_settle_can_be_released(state: _AxisMotionState, now: float) -> bool:
        reference = state.last_reference
        return (
            state.state == "settling"
            and state.reference_coordinate_counts is not None
            and state.stationary_feedback_samples >= POSITION_TRACKING_REQUIRED_SAMPLES
            and state.last_feedback_at > 0.0
            and 0.0 <= now - state.last_feedback_at <= POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS
            and state.tracking_speed_dps is not None
            and abs(state.tracking_speed_dps) <= POSITION_SETTLE_VELOCITY_EPSILON_DPS
            and reference is not None
            and PlannedMotionRuntime._reference_is_settled(reference)
        )

    def release_reference(self, node_id: int, *, now: float | None = None) -> dict[str, Any]:
        self._axis(node_id)
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            state = self._axes[node_id]
            if self._coordinated_path_axes is not None and node_id in self._coordinated_path_axes:
                if any(
                    self._axes[path_axis].state not in {"ready", "settled"}
                    and not self._stationary_settle_can_be_released(
                        self._axes[path_axis], now
                    )
                    for path_axis in self._coordinated_path_axes
                ):
                    return {"released": False, **self._snapshot_axis(state, now)}
            if state.state in {"moving", "stopping"} or (
                state.state == "settling"
                and not self._stationary_settle_can_be_released(state, now)
            ):
                return {"released": False, **self._snapshot_axis(state, now)}
            if state.state == "fault":
                raise ValueError("position controller fault must be resolved before release")
            if self._coordinated_path_axes is not None and node_id in self._coordinated_path_axes:
                remaining = tuple(
                    path_axis
                    for path_axis in self._coordinated_path_axes
                    if path_axis != node_id
                )
                self._coordinated_path_axes = remaining or None
                if not remaining:
                    self._coordinated_path_moving_axes = None
                    self._waypoint_planner = None
                    self._waypoint_elapsed_seconds = 0.0
            state.generation += 1
            state.planner = None
            state.reference_coordinate_counts = None
            state.limits = state.profile.limits
            state.f5_speed_command_scale = state.profile.f5_speed_command_scale
            state.state = "speed"
            state.target_deg = None
            state.last_reference = None
            state.last_sent_coordinate_counts = None
            state.write_error = None
            state.stationary_feedback_samples = 0
            return {"released": True, **self._snapshot_axis(state, now)}

    def step(self, dt_seconds: float, *, now: float | None = None) -> list[PositionSetpoint]:
        if not math.isfinite(dt_seconds) or dt_seconds <= 0:
            raise ValueError("dt_seconds must be finite and positive")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        outputs: list[PositionSetpoint] = []
        with self._lock:
            if self._waypoint_planner is not None:
                planner = self._waypoint_planner
                self._waypoint_elapsed_seconds = min(
                    planner.duration_seconds,
                    self._waypoint_elapsed_seconds + dt_seconds,
                )
                path_sample = planner.sample(self._waypoint_elapsed_seconds)
                remaining = max(0.0, planner.duration_seconds - self._waypoint_elapsed_seconds)
                finished = remaining <= 1e-9
                for node_id in self._coordinated_path_moving_axes or ():
                    state = self._axes[node_id]
                    reference_values = path_sample[node_id]
                    reference = MotionReference(
                        position_deg=reference_values[0],
                        velocity_dps=reference_values[1],
                        acceleration_dps2=reference_values[2],
                        jerk_dps3=reference_values[3],
                        active_mode=MotionMode.ANGLE,
                        target=planner.points[-1][node_id],
                        intent_sequence=state.intent_sequence,
                        intent_age_seconds=0.0,
                        stale_transition=False,
                        trajectory_duration_seconds=planner.duration_seconds,
                        trajectory_remaining_seconds=remaining,
                    )
                    state.last_reference = reference
                    if state.reference_coordinate_counts is None:
                        state.state = "fault"
                        state.write_error = "coordinated path lost its captured encoder reference"
                        continue
                    target_coordinate = state.profile.target_coordinate(
                        state.reference_coordinate_counts,
                        reference.position_deg,
                    )
                    if not -(1 << 23) < target_coordinate < (1 << 23):
                        state.state = "fault"
                        state.generation += 1
                        state.write_error = "F5 target exceeds the signed 24-bit coordinate range"
                        continue
                    outputs.append(
                        PositionSetpoint(
                            node_id=state.profile.node_id,
                            target_coordinate_counts=target_coordinate,
                            speed_limit_rpm=self._position_speed_limit_rpm(state),
                            acceleration=POSITION_F5_ACCELERATION,
                            generation=state.generation,
                            mode=reference.active_mode,
                            position_deg=reference.position_deg,
                            velocity_dps=reference.velocity_dps,
                            acceleration_dps2=reference.acceleration_dps2,
                            jerk_dps3=reference.jerk_dps3,
                        )
                    )
                    if finished:
                        state.state = "settling"
                        state.tracking_samples = 0
                        state.stationary_feedback_samples = 0
                        state.planner = JerkLimitedAxisPlanner(
                            state.limits or state.profile.limits,
                            initial_position_deg=reference.position_deg,
                        )
                        state.target_deg = reference.position_deg
                if finished:
                    for node_id in self._coordinated_path_axes or ():
                        if node_id in (self._coordinated_path_moving_axes or ()):
                            continue
                        state = self._axes[node_id]
                        values = path_sample[node_id]
                        state.last_reference = MotionReference(
                            position_deg=values[0],
                            velocity_dps=values[1],
                            acceleration_dps2=values[2],
                            jerk_dps3=values[3],
                            active_mode=MotionMode.ANGLE,
                            target=planner.points[-1][node_id],
                            intent_sequence=state.intent_sequence,
                            intent_age_seconds=0.0,
                            stale_transition=False,
                            trajectory_duration_seconds=planner.duration_seconds,
                            trajectory_remaining_seconds=0.0,
                        )
                        state.target_deg = planner.points[-1][node_id]
                        state.state = "settling"
                        state.tracking_samples = 0
                        state.stationary_feedback_samples = 0
                        state.planner = JerkLimitedAxisPlanner(
                            state.limits or state.profile.limits,
                            initial_position_deg=values[0],
                        )
                    self._waypoint_planner = None
                return outputs

            for state in self._axes.values():
                if state.state not in {"moving", "stopping"} or state.planner is None:
                    continue
                reference = state.planner.step(dt_seconds, now=now)
                state.last_reference = reference
                target_coordinate = state.profile.target_coordinate(
                    state.reference_coordinate_counts or 0,
                    reference.position_deg,
                )
                if not -(1 << 23) < target_coordinate < (1 << 23):
                    state.state = "fault"
                    state.generation += 1
                    state.write_error = "F5 target exceeds the signed 24-bit coordinate range"
                    continue
                outputs.append(
                    PositionSetpoint(
                        node_id=state.profile.node_id,
                        target_coordinate_counts=target_coordinate,
                        speed_limit_rpm=self._position_speed_limit_rpm(state),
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
                    state.state = "settling"
                    state.target_deg = reference.position_deg
        return outputs

    @staticmethod
    def _reference_is_settled(reference: Any) -> bool:
        return (
            reference.trajectory_remaining_seconds <= 1e-9
            and abs(reference.velocity_dps) <= POSITION_SETTLE_VELOCITY_EPSILON_DPS
            and abs(reference.acceleration_dps2) <= POSITION_SETTLE_ACCELERATION_EPSILON_DPS2
            and abs(reference.jerk_dps3) <= POSITION_SETTLE_JERK_EPSILON_DPS3
        )

    def is_current(self, setpoint: PositionSetpoint) -> bool:
        with self._lock:
            state = self._axes[setpoint.node_id]
            return (
                state.generation == setpoint.generation
                and state.state in {"moving", "stopping", "settling", "settled"}
            )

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
        with self._lock:
            state = self._axes[node_id]
            if state.state not in {"settling", "settled"} or state.last_reference is None:
                return self._snapshot_axis(state, now)
            assert state.reference_coordinate_counts is not None
            target_counts = state.profile.target_coordinate(
                state.reference_coordinate_counts,
                state.last_reference.position_deg,
            )
            error_degrees = (
                target_counts - coordinate_counts
            ) / state.profile.position_counts_per_platform_degree
            speed_dps = (
                F6_RPM_TO_COORDINATE_DIRECTION
                * speed_rpm
                * 6.0
                / state.profile.gear_reduction_ratio
            )
            state.tracking_error_degrees = error_degrees
            state.tracking_speed_dps = speed_dps
            self._record_speed_readback_locked(state, speed_rpm, speed_dps, now)
            previous_coordinate_counts = (
                state.encoder_feedback_samples[-1].get("coordinate_counts")
                if state.encoder_feedback_samples
                else None
            )
            encoder_position_stationary = (
                isinstance(previous_coordinate_counts, int)
                and not isinstance(previous_coordinate_counts, bool)
                and abs(coordinate_counts - previous_coordinate_counts) <= 1
            )
            if (
                abs(speed_dps) <= POSITION_SETTLE_VELOCITY_EPSILON_DPS
                and encoder_position_stationary
            ):
                state.stationary_feedback_samples += 1
            else:
                state.stationary_feedback_samples = 0
            state.encoder_feedback_sequence += 1
            if len(state.encoder_feedback_samples) == state.encoder_feedback_samples.maxlen:
                state.encoder_feedback_dropped += 1
            feedback_sample = {
                "sequence": state.encoder_feedback_sequence,
                "sample_kind": "settle_feedback",
                "status": "ok",
                "monotonic": round(now, 6),
                "coordinate_counts": coordinate_counts,
                "relative_position_degrees": round(
                    (coordinate_counts - state.reference_coordinate_counts)
                    / state.profile.position_counts_per_platform_degree,
                    6,
                ),
                "speed_rpm": speed_rpm,
                "speed_degrees_per_second": round(speed_dps, 6),
                "target_degrees": round(state.last_reference.position_deg, 6),
                "tracking_error_degrees": round(error_degrees, 6),
                "endpoint_correction_count": state.endpoint_correction_count,
            }
            state.encoder_feedback_samples.append(feedback_sample)
            state.last_feedback_at = now
            if (
                abs(error_degrees) <= POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES
                and abs(speed_dps) <= POSITION_TRACKING_SPEED_TOLERANCE_DPS
            ):
                state.tracking_samples += 1
                if (
                    state.tracking_samples >= POSITION_TRACKING_REQUIRED_SAMPLES
                    and self._coordinated_path_axes is None
                ):
                    state.state = "settled"
            else:
                state.tracking_samples = 0
                state.state = "settling"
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
            if (
                self._coordinated_path_axes is not None
            ):
                path_axes = self._coordinated_path_axes
                if all(
                    self._axes[path_axis].tracking_samples >= POSITION_TRACKING_REQUIRED_SAMPLES
                    and self._axes[path_axis].stationary_feedback_samples
                    >= POSITION_TRACKING_REQUIRED_SAMPLES
                    for path_axis in path_axes
                ):
                    for path_axis in path_axes:
                        self._axes[path_axis].state = "settled"
                    self._coordinated_path_axes = None
                    self._coordinated_path_moving_axes = None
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
            counts_per_degree = state.profile.position_counts_per_platform_degree
            relative_position = (
                coordinate_counts - state.reference_coordinate_counts
            ) / counts_per_degree
            target_counts = state.profile.target_coordinate(
                state.reference_coordinate_counts,
                state.last_reference.position_deg,
            )
            tracking_error = (target_counts - coordinate_counts) / counts_per_degree
            previous = next(
                (
                    sample
                    for sample in reversed(state.encoder_feedback_samples)
                    if sample.get("status") == "ok"
                    and isinstance(sample.get("coordinate_counts"), int)
                    and isinstance(sample.get("monotonic"), (int, float))
                ),
                None,
            )
            measured_velocity_dps = None
            sample_interval_seconds = None
            if previous is not None:
                sample_interval_seconds = now - float(previous["monotonic"])
                if sample_interval_seconds > 1e-6:
                    measured_velocity_dps = (
                        coordinate_counts - int(previous["coordinate_counts"])
                    ) / counts_per_degree / sample_interval_seconds
            planned_velocity_dps = float(state.last_reference.velocity_dps)
            state.encoder_feedback_sequence += 1
            if len(state.encoder_feedback_samples) == state.encoder_feedback_samples.maxlen:
                state.encoder_feedback_dropped += 1
            sample = {
                "sequence": state.encoder_feedback_sequence,
                "sample_kind": "motion_encoder",
                "status": "ok",
                "monotonic": round(now, 6),
                "coordinate_counts": coordinate_counts,
                "relative_position_degrees": round(relative_position, 6),
                "tracking_error_degrees": round(tracking_error, 6),
                "planned_position_degrees": round(float(state.last_reference.position_deg), 6),
                "planned_velocity_degrees_per_second": round(planned_velocity_dps, 6),
                "planned_velocity_radians_per_second": round(
                    planned_velocity_dps * math.pi / 180.0,
                    9,
                ),
                "encoder_velocity_degrees_per_second": (
                    None if measured_velocity_dps is None else round(measured_velocity_dps, 6)
                ),
                "encoder_velocity_radians_per_second": (
                    None
                    if measured_velocity_dps is None
                    else round(measured_velocity_dps * math.pi / 180.0, 9)
                ),
                "velocity_error_degrees_per_second": (
                    None
                    if measured_velocity_dps is None
                    else round(measured_velocity_dps - planned_velocity_dps, 6)
                ),
                "sample_interval_seconds": (
                    None
                    if sample_interval_seconds is None
                    else round(sample_interval_seconds, 6)
                ),
                "target_degrees": round(float(state.last_reference.position_deg), 6),
                "endpoint_correction_count": state.endpoint_correction_count,
            }
            state.encoder_feedback_samples.append(sample)
            state.tracking_error_degrees = tracking_error
            state.last_feedback_at = now
            return self._snapshot_axis(state, now)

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
            state.encoder_feedback_sequence += 1
            if len(state.encoder_feedback_samples) == state.encoder_feedback_samples.maxlen:
                state.encoder_feedback_dropped += 1
            state.encoder_feedback_samples.append({
                "sequence": state.encoder_feedback_sequence,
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

        if (
            state.stationary_feedback_samples < POSITION_TRACKING_REQUIRED_SAMPLES
            or state.endpoint_correction_attempts >= MAX_ENDPOINT_CORRECTION_ATTEMPTS
            or abs(error_degrees) <= POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES
            or abs(error_degrees) > MAX_ENDPOINT_CORRECTION_DEGREES
            or state.limits is None
            or state.target_deg is None
            or state.reference_coordinate_counts is None
        ):
            return False

        measured_position = (
            coordinate_counts - state.reference_coordinate_counts
        ) / state.profile.position_counts_per_platform_degree
        try:
            state.limits.validate_angle(measured_position)
            state.limits.validate_angle(state.target_deg)
            planner = JerkLimitedAxisPlanner(
                state.limits,
                initial_position_deg=measured_position,
                initial_velocity_dps=speed_dps,
            )
            state.intent_sequence += 1
            planner.apply(
                MotionIntent(
                    axis=node_id,
                    sequence=state.intent_sequence,
                    source="position-endpoint-correction",
                    mode=MotionMode.ANGLE,
                    target=state.target_deg,
                    valid_for_seconds=10.0,
                ),
                received_at=now,
            )
        except ValueError:
            return False

        state.generation += 1
        state.planner = planner
        state.state = "moving"
        state.planned_profile = planner.profile_summary()
        state.tracking_samples = 0
        state.stationary_feedback_samples = 0
        state.endpoint_correction_count += 1
        state.endpoint_correction_attempts += 1
        state.endpoint_correction_last_error_degrees = round(error_degrees, 6)
        return True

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
            if len(state.observed_velocity_samples) == state.observed_velocity_samples.maxlen:
                state.observed_speed_dropped += 1
            state.observed_speed_sequence += 1
            state.observed_velocity_samples.append(
                {
                    "sequence": state.observed_speed_sequence,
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
    ) -> None:
        if len(state.observed_velocity_samples) == state.observed_velocity_samples.maxlen:
            state.observed_speed_dropped += 1
        state.observed_speed_sequence += 1
        state.observed_peak_velocity_dps = max(
            state.observed_peak_velocity_dps,
            abs(speed_dps),
        )
        state.observed_velocity_samples.append(
            {
                "sequence": state.observed_speed_sequence,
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
            }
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
            samples = [
                dict(sample)
                for sample in state.observed_velocity_samples
                if int(sample["sequence"]) > after_sequence
            ][:limit]
            return {
                "node_id": node_id,
                "first_available_sequence": (
                    None
                    if not state.observed_velocity_samples
                    else state.observed_velocity_samples[0]["sequence"]
                ),
                "latest_sequence": state.observed_speed_sequence,
                "dropped_samples": state.observed_speed_dropped,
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
        """Return encoder and 0x32 samples acquired by endpoint settling reads."""

        self._axis(node_id)
        if isinstance(after_sequence, bool) or not isinstance(after_sequence, int) or after_sequence < 0:
            raise ValueError("after_sequence must be a non-negative integer")
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 8192:
            raise ValueError("limit must be an integer from 1 to 8192")
        with self._lock:
            state = self._axes[node_id]
            samples = [
                dict(sample)
                for sample in state.encoder_feedback_samples
                if int(sample["sequence"]) > after_sequence
            ][:limit]
            return {
                "node_id": node_id,
                "first_available_sequence": (
                    None
                    if not state.encoder_feedback_samples
                    else state.encoder_feedback_samples[0]["sequence"]
                ),
                "latest_sequence": state.encoder_feedback_sequence,
                "dropped_samples": state.encoder_feedback_dropped,
                "samples": samples,
                "sample_source": "SERVO42D 0x31 trajectory/settle encoder readback",
            }

    def mark_sent(
        self,
        setpoint: PositionSetpoint,
        *,
        sent_at: float | None = None,
        write_duration_ms: float | None = None,
    ) -> None:
        sent_at = time.monotonic() if sent_at is None else sent_at
        if not math.isfinite(sent_at):
            raise ValueError("send time must be finite monotonic time")
        if write_duration_ms is not None and (
            not math.isfinite(write_duration_ms) or write_duration_ms < 0
        ):
            raise ValueError("write_duration_ms must be finite and non-negative")
        with self._lock:
            state = self._axes[setpoint.node_id]
            stale_generation = state.generation != setpoint.generation
            if stale_generation:
                state.stale_generation_write_count += 1
            else:
                state.last_sent_coordinate_counts = setpoint.target_coordinate_counts
                state.last_sent_at = sent_at
            state.command_count += 1
            if not setpoint.is_hold:
                state.successful_f5_write_count += 1
            state.send_times.append(sent_at)
            if write_duration_ms is not None:
                state.write_durations_ms.append(write_duration_ms)
            state.trace_sequence += 1
            if len(state.sent_trace) == state.sent_trace.maxlen:
                state.trace_dropped += 1
            trace_sample = {
                "sequence": state.trace_sequence,
                "monotonic": round(sent_at, 6),
                "can_write_duration_ms": (
                    None if write_duration_ms is None else round(write_duration_ms, 3)
                ),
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
            }
            if setpoint.is_hold:
                trace_sample["hold"] = True
            state.sent_trace.append(trace_sample)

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
            samples = [
                dict(sample)
                for sample in state.sent_trace
                if sample["sequence"] > after_sequence
            ][:limit]
            oldest = state.sent_trace[0]["sequence"] if state.sent_trace else None
            latest = state.trace_sequence
            return {
                "node_id": node_id,
                "first_available_sequence": oldest,
                "latest_sequence": latest,
                "dropped_samples": state.trace_dropped,
                "samples": samples,
            }

    def note_busy_tick(self) -> None:
        with self._lock:
            for state in self._axes.values():
                if state.state in {"moving", "stopping"}:
                    state.busy_ticks += 1
                    # This tick was scheduled but no planned F5 target was
                    # generated because shared control/CAN ownership was busy.
                    state.missed_deadlines += 1

    def note_scheduled_tick(self) -> None:
        with self._lock:
            for state in self._axes.values():
                if state.state in {"moving", "stopping"}:
                    state.due_tick_count += 1
                    state.scheduled_tick_count += 1

    def note_missed_deadline(self, count: int = 1) -> None:
        if isinstance(count, bool) or not isinstance(count, int) or count < 1:
            raise ValueError("missed deadline count must be a positive integer")
        with self._lock:
            for state in self._axes.values():
                if state.state in {"moving", "stopping"}:
                    state.due_tick_count += count
                    state.missed_deadlines += count

    def note_write_error(self, node_id: int) -> None:
        self._axis(node_id)
        with self._lock:
            state = self._axes[node_id]
            if state.state in {"moving", "stopping"}:
                state.f5_write_error_count += 1

    def fail(self, node_id: int, error: str) -> None:
        self._axis(node_id)
        with self._lock:
            affected = (
                self._coordinated_path_axes
                if self._coordinated_path_axes is not None
                and node_id in self._coordinated_path_axes
                else (node_id,)
            )
            self._waypoint_planner = None
            self._waypoint_elapsed_seconds = 0.0
            for affected_axis in affected:
                state = self._axes[affected_axis]
                state.generation += 1
                state.state = "fault"
                state.write_error = str(error)[:512]

    def deactivate_all(self) -> None:
        """Invalidate queued setpoints before a manual supply/drive transition."""

        with self._lock:
            self._waypoint_planner = None
            self._coordinated_path_axes = None
            self._coordinated_path_moving_axes = None
            self._waypoint_elapsed_seconds = 0.0
            self._waypoint_terminal_state = "complete"
            for state in self._axes.values():
                state.generation += 1
                state.planner = None
                state.reference_coordinate_counts = None
                state.limits = state.profile.limits
                state.f5_speed_command_scale = state.profile.f5_speed_command_scale
                state.state = "speed"
                state.target_deg = None
                state.last_reference = None
                state.last_sent_coordinate_counts = None
                state.write_error = None
                state.tracking_error_degrees = None
                state.tracking_speed_dps = None
                state.tracking_samples = 0
                state.last_feedback_at = 0.0
                state.planned_profile = None
                state.observed_peak_velocity_dps = 0.0
                state.observed_velocity_samples.clear()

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

    def state_for_axis(self, node_id: int) -> str:
        self._axis(node_id)
        with self._lock:
            return self._axes[node_id].state

    def snapshot(self, *, now: float | None = None) -> dict[str, Any]:
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            axes = {
                str(node_id): self._snapshot_axis(state, now)
                for node_id, state in self._axes.items()
            }
            update_rate_hz = self._update_rate_hz
            path_summary = None if self._waypoint_summary is None else dict(self._waypoint_summary)
            path_planner_active = self._waypoint_planner is not None
            path_axes_active = self._coordinated_path_axes is not None
            path_stopping = any(
                axes[str(axis)]["state"] == "stopping"
                for axis in (self._coordinated_path_axes or ())
            )
            path_elapsed = self._waypoint_elapsed_seconds
            path_faulted = any(
                axes[str(axis)]["state"] == "fault"
                for axis in (self._coordinated_path_axes or ())
            )
        if path_summary is not None:
            path_state = (
                "fault"
                if path_faulted
                else "running"
                if path_planner_active
                else "stopping"
                if path_axes_active and path_stopping
                else "awaiting_encoder_settle"
                if path_axes_active
                else self._waypoint_terminal_state
            )
            path_summary.update(
                {
                    "state": path_state,
                    "elapsed_seconds": round(path_elapsed, 6),
                }
            )
        return {
            "status": "ok",
            "controller": "pi_jerk_limited_f5_position",
            "requested_update_rate_hz": update_rate_hz,
            "supported_update_rates_hz": list(SUPPORTED_POSITION_UPDATE_RATES_HZ),
            "coordinated_path": path_summary,
            "axis_coordinates": "relative to captured 0x31 coordinate; no homing or 0x92 zero",
            "axes": axes,
        }

    def _snapshot_axis(self, state: _AxisMotionState, now: float) -> dict[str, Any]:
        reference = state.last_reference
        recent = [sent_at for sent_at in state.send_times if now - sent_at <= 1.0]
        rate = None
        if len(recent) >= 2 and recent[-1] > recent[0]:
            rate = (len(recent) - 1) / (recent[-1] - recent[0])
        intervals_ms = [
            (second - first) * 1000.0
            for first, second in zip(recent, recent[1:])
        ]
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
            "observed_peak_velocity_degrees_per_second": round(state.observed_peak_velocity_dps, 4),
            "last_sent_coordinate_counts": state.last_sent_coordinate_counts,
            "last_send_age_seconds": None if not state.last_sent_at else round(max(0.0, now - state.last_sent_at), 3),
            "command_count": state.command_count,
            "successful_f5_write_count": state.successful_f5_write_count,
            "due_tick_count": state.due_tick_count,
            "trace_sequence": state.trace_sequence,
            "trace_dropped_samples": state.trace_dropped,
            "measured_update_rate_hz": None if rate is None else round(rate, 1),
            "position_update_rate_hz": rate,
            "update_interval_ms": self._distribution(intervals_ms),
            "can_write_duration_ms": self._distribution(list(state.write_durations_ms)),
            "scheduled_tick_count": state.scheduled_tick_count,
            "deadline_miss_ratio": (
                None
                if state.due_tick_count == 0
                else state.missed_deadlines
                / state.due_tick_count
            ),
            "command_loss_ratio": (
                None
                if state.due_tick_count == 0
                else max(0.0, state.due_tick_count - state.successful_f5_write_count)
                / state.due_tick_count
            ),
            "busy_tick_count": state.busy_ticks,
            "missed_deadline_count": state.missed_deadlines,
            "f5_write_error_count": state.f5_write_error_count,
            "stale_generation_write_count": state.stale_generation_write_count,
            "encoder_feedback_sequence": state.encoder_feedback_sequence,
            "encoder_feedback_dropped_samples": state.encoder_feedback_dropped,
            "write_error": state.write_error,
        }

    @staticmethod
    def _distribution(values: Sequence[float]) -> dict[str, float | int] | None:
        if not values:
            return None
        ordered = sorted(values)

        def percentile(fraction: float) -> float:
            index = min(len(ordered) - 1, math.ceil(fraction * len(ordered)) - 1)
            return ordered[max(0, index)]

        return {
            "count": len(ordered),
            "min": round(ordered[0], 3),
            "mean": round(sum(ordered) / len(ordered), 3),
            "p50": round(percentile(0.50), 3),
            "p95": round(percentile(0.95), 3),
            "p99": round(percentile(0.99), 3),
            "max": round(ordered[-1], 3),
        }

    @staticmethod
    def _finite_angle(value: float, name: str) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a number")
        result = float(value)
        if not math.isfinite(result):
            raise ValueError(f"{name} must be finite")
        return result
