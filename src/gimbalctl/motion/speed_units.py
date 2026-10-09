"""Conversions for platform angular velocity and the SERVO42D F6 speed field.

The public command unit is signed platform radians per second. F6 still accepts
an integer motor RPM field, so the conversion reports both the request and the
effective rate after device-field quantization.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from gimbalctl.motion.axis_calibration import gear_reduction_ratio_for_axis

F6_MAX_SPEED_RPM = 3000


@dataclass(frozen=True)
class F6SpeedCommand:
    node_id: int
    requested_platform_rad_s: float
    motor_rpm: int
    speed_field_rpm: int
    clockwise: bool
    effective_platform_rad_s: float


def motor_rpm_to_platform_rad_s(node_id: int, motor_rpm: float) -> float:
    """Convert signed motor RPM to signed platform angular velocity."""
    if isinstance(motor_rpm, bool):
        raise ValueError("motor_rpm must be finite")
    ratio = gear_reduction_ratio_for_axis(node_id)
    if ratio is None:
        raise ValueError(f"axis {node_id} has no configured gear ratio")
    value = float(motor_rpm)
    if not math.isfinite(value):
        raise ValueError("motor_rpm must be finite")
    return value * (2.0 * math.pi) / (60.0 * ratio)


def platform_rad_s_to_f6(node_id: int, angular_velocity_rad_s: float) -> F6SpeedCommand:
    """Quantize one platform-rate request to the nearest integer F6 motor RPM.

    Half steps round away from zero. An exact zero remains the F6 zero-stop;
    nonzero rates below half a device RPM are rejected rather than silently
    turned into a stop. The physical driver resolution remains one RPM.
    """
    if isinstance(angular_velocity_rad_s, bool) or not isinstance(
        angular_velocity_rad_s, (int, float)
    ):
        raise ValueError("angular_velocity_rad_s must be a finite number")
    requested = float(angular_velocity_rad_s)
    if not math.isfinite(requested):
        raise ValueError("angular_velocity_rad_s must be a finite number")
    ratio = gear_reduction_ratio_for_axis(node_id)
    if ratio is None:
        raise ValueError(f"axis {node_id} has no configured gear ratio")
    motor_rpm = requested * ratio * 60.0 / (2.0 * math.pi)
    if not math.isfinite(motor_rpm):
        raise ValueError("angular_velocity_rad_s is outside the supported numeric range")
    magnitude = int(math.floor(abs(motor_rpm) + 0.5))
    quantized = magnitude if motor_rpm >= 0 else -magnitude
    if requested != 0.0 and quantized == 0:
        raise ValueError("requested angular velocity is below the 1 RPM F6 resolution")
    if abs(quantized) > F6_MAX_SPEED_RPM:
        raise ValueError(f"F6 speed field must be between {-F6_MAX_SPEED_RPM} and {F6_MAX_SPEED_RPM} RPM")
    return F6SpeedCommand(
        node_id=node_id,
        requested_platform_rad_s=requested,
        motor_rpm=quantized,
        speed_field_rpm=abs(quantized),
        clockwise=quantized < 0,
        effective_platform_rad_s=motor_rpm_to_platform_rad_s(node_id, quantized),
    )
