"""Immutable axis profiles and SERVO42D F5 speed-field configuration.

The builder consumes an explicit environment mapping so profile policy can be
tested without depending on process-global environment state. Runtime motion
state and the decisions that mutate active limits remain in
``motion_runtime``.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import math
from types import MappingProxyType

from .axis_calibration import PAN_GEAR_REDUCTION_RATIO, TILT_GEAR_REDUCTION_RATIO
from .gimbal_can import DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
from .motion_types import AxisLimits
from .position_coordinates import (
    f5_count_delta_to_platform_degrees,
    f5_coordinate_to_platform_degrees,
    f5_relative_platform_degree_range,
    is_f5_coordinate_representable,
    platform_degrees_to_f5_coordinate,
    position_counts_per_platform_degree,
)


MAX_CONFIGURABLE_POSITION_SPEED_DPS = 960.0
# SERVO42D's F5 speed field is at most 3000 rpm at the motor; the drive rejects anything above it.
DRIVER_MAX_MOTOR_RPM = 3000
F5_SPEED_PARAMETER_BASE_SUBDIVISION = 16
PAN_F5_SPEED_COMMAND_SCALE = 0.97
TILT_F5_SPEED_COMMAND_SCALE = 0.97
EXPERIMENT_F5_SPEED_COMMAND_SCALE = 1.0
# Acceleration and jerk have no protocol bound; the defaults are simply very large.
DEFAULT_MAX_ACCELERATION_DPS2 = 100_000.0
DEFAULT_MAX_JERK_DPS3 = 100_000.0


def _driver_max_velocity_dps(gear_reduction_ratio: float, f5_speed_command_scale: float) -> float:
    """Platform speed at which the F5 field reaches the driver's 3000 rpm bound."""

    return DRIVER_MAX_MOTOR_RPM * 6.0 / gear_reduction_ratio / f5_speed_command_scale



def _f5_speed_limit_rpm(
    max_velocity_dps: float,
    gear_reduction_ratio: float,
    *,
    motor_subdivision: int = F5_SPEED_PARAMETER_BASE_SUBDIVISION,
    speed_command_scale: float = 1.0,
) -> int:
    """Convert a platform velocity cap to its safe integer F5 speed field.

    SERVO42D calibrates the speed field to motor RPM at 16 subdivisions.
    Other subdivisions scale actual RPM as ``field * 16 / subdivision``.
    Apply the axis-specific command scale before flooring. Reject a cap below
    one representable field rather than silently exceeding the requested cap.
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
    """Static calibration and configured limits for one controlled axis."""

    node_id: int
    name: str
    gear_reduction_ratio: float
    limits: AxisLimits
    f5_speed_command_scale: float = 1.0

    @property
    def position_counts_per_platform_degree(self) -> float:
        return position_counts_per_platform_degree(
            DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
            self.gear_reduction_ratio,
        )

    @property
    def position_speed_limit_rpm(self) -> int:
        return _f5_speed_limit_rpm(
            self.limits.max_velocity_dps,
            self.gear_reduction_ratio,
            speed_command_scale=self.f5_speed_command_scale,
        )

    def target_coordinate(self, reference_counts: int, position_deg: float) -> int:
        return platform_degrees_to_f5_coordinate(
            reference_counts,
            position_deg,
            encoder_counts_per_revolution=DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
            gear_reduction_ratio=self.gear_reduction_ratio,
        )

    def count_delta_degrees(self, count_delta: int) -> float:
        return f5_count_delta_to_platform_degrees(
            count_delta,
            encoder_counts_per_revolution=DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
            gear_reduction_ratio=self.gear_reduction_ratio,
        )

    def coordinate_degrees(self, coordinate_counts: int, reference_counts: int) -> float:
        return f5_coordinate_to_platform_degrees(
            coordinate_counts,
            reference_counts,
            encoder_counts_per_revolution=DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
            gear_reduction_ratio=self.gear_reduction_ratio,
        )

    @staticmethod
    def coordinate_is_representable(coordinate_counts: int) -> bool:
        return is_f5_coordinate_representable(coordinate_counts)

    def representable_relative_degree_range(
        self,
        reference_counts: int,
    ) -> tuple[float, float] | None:
        return f5_relative_platform_degree_range(
            reference_counts,
            encoder_counts_per_revolution=DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
            gear_reduction_ratio=self.gear_reduction_ratio,
        )


def _positive_limit_from_environment(
    environment: Mapping[str, str],
    name: str,
    default: float,
    *,
    maximum: float | None = None,
) -> float:
    raw = environment.get(name)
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


def _optional_angle_from_environment(
    environment: Mapping[str, str],
    name: str,
    default: float | None = None,
) -> float | None:
    raw = environment.get(name)
    if raw is None:
        return default
    try:
        value = float(raw)
    except ValueError as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return value


def build_motion_axis_profiles(
    environment: Mapping[str, str],
) -> Mapping[int, MotionAxisProfile]:
    """Build immutable Pan/Tilt profiles from an explicit environment map."""

    profiles = {
        1: MotionAxisProfile(
            node_id=1,
            name="Pan / 水平",
            gear_reduction_ratio=PAN_GEAR_REDUCTION_RATIO,
            f5_speed_command_scale=PAN_F5_SPEED_COMMAND_SCALE,
            limits=AxisLimits(
                max_velocity_dps=_positive_limit_from_environment(
                    environment,
                    "GIMBAL_PAN_MAX_VELOCITY_DPS",
                    _driver_max_velocity_dps(PAN_GEAR_REDUCTION_RATIO, PAN_F5_SPEED_COMMAND_SCALE),
                    maximum=None,
                ),
                max_acceleration_dps2=_positive_limit_from_environment(
                    environment,
                    "GIMBAL_PAN_MAX_ACCELERATION_DPS2",
                    DEFAULT_MAX_ACCELERATION_DPS2,
                ),
                max_jerk_dps3=_positive_limit_from_environment(
                    environment,
                    "GIMBAL_PAN_MAX_JERK_DPS3",
                    DEFAULT_MAX_JERK_DPS3,
                ),
                # Same model as Tilt: no angle bound (a slip ring makes Pan
                # continuous); only the signed 24-bit F5 coordinate range limits it.
                minimum_angle_deg=_optional_angle_from_environment(
                    environment,
                    "GIMBAL_PAN_MINIMUM_ANGLE_DEG",
                ),
                maximum_angle_deg=_optional_angle_from_environment(
                    environment,
                    "GIMBAL_PAN_MAXIMUM_ANGLE_DEG",
                ),
            ),
        ),
        2: MotionAxisProfile(
            node_id=2,
            name="Tilt / 垂直",
            gear_reduction_ratio=TILT_GEAR_REDUCTION_RATIO,
            f5_speed_command_scale=TILT_F5_SPEED_COMMAND_SCALE,
            limits=AxisLimits(
                max_velocity_dps=_positive_limit_from_environment(
                    environment,
                    "GIMBAL_TILT_MAX_VELOCITY_DPS",
                    _driver_max_velocity_dps(TILT_GEAR_REDUCTION_RATIO, TILT_F5_SPEED_COMMAND_SCALE),
                    maximum=None,
                ),
                max_acceleration_dps2=_positive_limit_from_environment(
                    environment,
                    "GIMBAL_TILT_MAX_ACCELERATION_DPS2",
                    DEFAULT_MAX_ACCELERATION_DPS2,
                ),
                max_jerk_dps3=_positive_limit_from_environment(
                    environment,
                    "GIMBAL_TILT_MAX_JERK_DPS3",
                    DEFAULT_MAX_JERK_DPS3,
                ),
                minimum_angle_deg=_optional_angle_from_environment(
                    environment,
                    "GIMBAL_TILT_MINIMUM_ANGLE_DEG",
                ),
                maximum_angle_deg=_optional_angle_from_environment(
                    environment,
                    "GIMBAL_TILT_MAXIMUM_ANGLE_DEG",
                ),
            ),
        ),
    }
    return MappingProxyType(profiles)
