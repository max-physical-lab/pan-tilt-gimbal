"""Shared constants, types, and utilities for motion runtime."""

from __future__ import annotations

import os
from collections.abc import Mapping
from dataclasses import dataclass, field

from gimbalctl.motion.axis_position_state import AxisPositionState
from gimbalctl.motion.axis_profiles import (
    MotionAxisProfile,
    _optional_angle_from_environment as _optional_angle_from_mapping,
    _positive_limit_from_environment as _positive_limit_from_mapping,
    build_motion_axis_profiles,
)
from gimbalctl.motion.f5_feedforward import F5_STREAM_ACCELERATION
from gimbalctl.motion.value_types import MotionMode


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
