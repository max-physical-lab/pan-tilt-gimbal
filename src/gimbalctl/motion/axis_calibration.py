"""Per-axis mechanical calibration used to convert motor readings to platform units.

Pan (CAN ID 1) has a physically confirmed 6:1 reduction ratio. Tilt (CAN ID 2)
has a measured 15:60 gear pair, or 4:1 motor-to-platform reduction.
"""

from __future__ import annotations

import math
from types import MappingProxyType
from typing import Mapping

PAN_NODE_ID = 1
TILT_NODE_ID = 2
PAN_GEAR_REDUCTION_RATIO = 6.0
TILT_GEAR_REDUCTION_RATIO = 4.0

AXIS_GEAR_REDUCTION_RATIOS: Mapping[int, float | None] = MappingProxyType(
    {
        PAN_NODE_ID: PAN_GEAR_REDUCTION_RATIO,
        TILT_NODE_ID: TILT_GEAR_REDUCTION_RATIO,
    }
)


def gear_reduction_ratio_for_axis(node_id: int) -> float | None:
    """Return motor revolutions per platform revolution, or ``None`` if unknown."""

    try:
        ratio = AXIS_GEAR_REDUCTION_RATIOS[node_id]
    except KeyError as exc:
        raise ValueError(f"unknown gimbal axis ID: {node_id}") from exc
    if ratio is not None and (not math.isfinite(ratio) or ratio <= 0):
        raise ValueError(f"invalid gear reduction ratio for axis {node_id}: {ratio}")
    return ratio


def platform_scale_payload(node_id: int) -> dict[str, float | bool | None]:
    """Describe whether platform-side values can be computed for an axis."""

    ratio = gear_reduction_ratio_for_axis(node_id)
    return {
        "platform_scale_configured": ratio is not None,
        "gear_reduction_ratio_motor_rev_per_platform_rev": ratio,
    }


def motor_rpm_to_platform_degrees_per_second(node_id: int, rpm: float | None) -> float | None:
    ratio = gear_reduction_ratio_for_axis(node_id)
    if ratio is None or rpm is None or not math.isfinite(float(rpm)):
        return None
    return float(rpm) * 6.0 / ratio


def motor_degrees_to_platform_degrees(node_id: int, motor_degrees: float | None) -> float | None:
    ratio = gear_reduction_ratio_for_axis(node_id)
    if ratio is None or motor_degrees is None or not math.isfinite(float(motor_degrees)):
        return None
    return float(motor_degrees) / ratio
