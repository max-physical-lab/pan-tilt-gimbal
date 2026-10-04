"""Legacy compatibility exports for the pure gimbal motion domain.

New and production code should import from ``motion_types``, ``axis_planner``,
or ``coordinated_planner`` according to symbol ownership. This module remains
for legacy and external callers that use the historical import path.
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
