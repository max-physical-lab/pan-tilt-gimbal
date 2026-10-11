"""The narrow interface the benchmark needs from a gimbal, and the data it exchanges.

Runners only talk to a ``GimbalPort``. ``HttpGimbal`` (api.py) speaks to the real control API;
``SimGimbal`` (sim.py) is a virtual-time stand-in so the whole pipeline is testable with no hardware.
Everything here is standard library only: the capture side also runs on the Pi, which has no numpy.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Protocol

AXES = (1, 2)  # CAN node ids: 1 = Pan, 2 = Tilt
GEAR_RATIO = {1: 6.0, 2: 4.0}  # motor revolutions per platform revolution
COUNTS_PER_MOTOR_REV = 16384.0


class BenchmarkError(RuntimeError):
    """A refusal or failure the operator must read; never swallowed by the runners."""


class SetupLost(BenchmarkError):
    """Setup ended without a standing CAN enable on every axis (an unanswered CAN request drops the ack).

    Nothing has moved. Releasing the axes and setting up again fixes it, which the runner does itself.
    """


@dataclass(frozen=True)
class PathPlan:
    """What the planner says it will do for a request, before or as it starts."""

    duration_s: float
    minimum_duration_s: float | None
    peaks: dict[int, tuple[float, float, float]]  # node -> (velocity dps, acceleration dps2, jerk dps3)
    raw: dict[str, Any] = field(default_factory=dict, repr=False)


@dataclass(frozen=True)
class PowerReading:
    t: float
    motor_watts: dict[int, float]  # node -> watts (motor_1 -> 1, motor_2 -> 2)
    saturated: bool = False

    @property
    def total_watts(self) -> float:
        return sum(self.motor_watts.values())


class GimbalPort(Protocol):
    def clock(self) -> float: ...
    def sleep(self, seconds: float) -> None: ...
    def status(self) -> dict[str, Any]: ...
    def power(self) -> PowerReading | None: ...
    def enable_axis(self, node: int) -> None: ...
    def set_encoder_auto_return(self, node: int, period_ms: int) -> None: ...
    def capture_reference(self, node: int) -> None: ...
    def set_limits(self, node: int, velocity_dps: float, acceleration_dps2: float, jerk_dps3: float) -> None: ...
    def confirm_enabled(self) -> None: ...
    def preview(self, pan: float, tilt: float, t_ref_s: float, rate_hz: int) -> PathPlan: ...
    def start_path(self, waypoints: list[tuple[float, float]], t_ref_s: float, rate_hz: int) -> PathPlan: ...
    def retarget(self, pan: float, tilt: float) -> None: ...
    def path_state(self) -> str | None: ...
    def cancel_path(self) -> None: ...
    def release(self, node: int) -> None: ...
    def encoder_rows(self, node: int, after: int) -> tuple[list[dict[str, Any]], int]: ...
    def command_rows(self, node: int, after: int) -> tuple[list[dict[str, Any]], int]: ...
