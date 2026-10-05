"""F5 speed-field compensation used by the retained duration-study adapter."""

from __future__ import annotations

import math

from .axis_calibration import TILT_GEAR_REDUCTION_RATIO
from .motion_axis_profiles import (
    EXPERIMENT_F5_SPEED_COMMAND_SCALE,
    F5_SPEED_PARAMETER_BASE_SUBDIVISION,
)


def duration_study_f5_command_scale(
    axis: int,
    velocity_cap_dps: float,
    motor_subdivision: int,
    *,
    policy: str = "conservative",
) -> float:
    """Map a legacy duration-study cap to its calibrated F5 speed scale.

    ``nominal`` is retained for old archived workflow compatibility. This
    helper contains no session policy, CAN access, or motion lifecycle.
    """
    if axis not in (1, 2):
        raise ValueError("axis must be 1 (Pan) or 2 (Tilt)")
    if (
        isinstance(velocity_cap_dps, bool)
        or not isinstance(velocity_cap_dps, (int, float))
        or not math.isfinite(float(velocity_cap_dps))
        or float(velocity_cap_dps) <= 0.0
    ):
        raise ValueError("velocity_cap_dps must be finite and positive")
    if (
        isinstance(motor_subdivision, bool)
        or not isinstance(motor_subdivision, int)
        or not 1 <= motor_subdivision <= 256
    ):
        raise ValueError("motor_subdivision must be an integer from 1 to 256")
    if policy not in {"conservative", "nominal"}:
        raise ValueError("policy must be 'conservative' or 'nominal'")
    if policy == "nominal" or axis == 1:
        return 1.0 if policy == "nominal" else EXPERIMENT_F5_SPEED_COMMAND_SCALE

    nominal_field = (
        float(velocity_cap_dps)
        * TILT_GEAR_REDUCTION_RATIO
        * motor_subdivision
        / (6.0 * F5_SPEED_PARAMETER_BASE_SUBDIVISION)
    )
    nominal_integer_field = math.floor(nominal_field + 1e-9)
    one_motor_rpm_in_fields = max(
        1,
        math.ceil(motor_subdivision / F5_SPEED_PARAMETER_BASE_SUBDIVISION - 1e-9),
    )
    calibrated_field = nominal_integer_field - one_motor_rpm_in_fields
    if calibrated_field < 1:
        return EXPERIMENT_F5_SPEED_COMMAND_SCALE
    return calibrated_field / nominal_field
