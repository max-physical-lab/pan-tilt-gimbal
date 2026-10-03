"""Compatibility exports for the pure gimbal motion domain.

New domain code should import from ``motion_types``, ``axis_planner``, or
``coordinated_planner`` according to responsibility. This module remains for
existing runtime and external callers until a later migration gate.
"""

from .axis_planner import JerkLimitedAxisPlanner
from .coordinated_planner import CoordinatedWaypointPlanner
from .motion_types import AxisLimits, IntentMailbox, MotionIntent, MotionMode, MotionReference

__all__ = [
    "AxisLimits",
    "CoordinatedWaypointPlanner",
    "IntentMailbox",
    "JerkLimitedAxisPlanner",
    "MotionIntent",
    "MotionMode",
    "MotionReference",
]
