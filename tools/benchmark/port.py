"""The narrow interface the benchmark needs from a gimbal, and the data it exchanges.

The runner only talks to a ``GimbalPort``. ``HttpGimbal`` (api.py) speaks to the real control API;
``SimGimbal`` (sim.py) is a virtual-time stand-in so the whole pipeline is testable with no hardware.
Standard library only.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Protocol

AXES = (1, 2)  # CAN node ids: 1 = Pan, 2 = Tilt
GEAR_RATIO = {1: 6.0, 2: 4.0}  # motor revolutions per platform revolution
COUNTS_PER_MOTOR_REV = 16384.0


class BenchmarkError(RuntimeError):
    """A refusal or failure the operator must read; never swallowed by the runner."""


class SetupLost(BenchmarkError):
    """Setup ended without a standing CAN enable on every axis (an unanswered CAN request drops the ack).

    Nothing has moved. Releasing the axes and setting up again fixes it, which the runner does itself.
    """


@dataclass(frozen=True)
class PowerReading:
    t: float
    motor_watts: dict[int, float]  # node -> watts (motor_1 -> 1, motor_2 -> 2)
    saturated: bool = False

    @property
    def total_watts(self) -> float:
        return sum(self.motor_watts.values())


@dataclass(frozen=True)
class CanCounters:
    """Cumulative frame counters of the Pi's CAN owner, read from the status page (the bus itself cannot be tapped)."""

    t: float  # client clock at the middle of the request
    f5_stream_frames: int  # frames the F5 pacer wrote from the planned stream
    relayed_frames: int  # every other write the owner relayed to the pacer (polls, holds, setup)
    rx_frames: int  # every frame received from the bus
    rx_unrelated: int  # received frames nobody asked for
    rx_errors: int = 0  # reads of the adapter that failed
    rx_invalid: int = 0  # received lines that were not a valid frame
    adapter_bell: int = 0  # BELLs the SLCAN adapter sent: it rejected something
    # Slot polling (encoder_poll_hz), all cumulative: the pacer's own counts of the encoder queries it was given and wrote, the
    # stream's count of slots it could not reserve a query for, and the feedback service's count of queries whose reply never came.
    polls_scheduled: int = 0
    polls_sent: int = 0
    polls_fenced: int = 0
    polls_failed: int = 0
    poll_slots_skipped: int = 0
    poll_timeouts: int = 0
    poll_ambiguous_replies: int = 0
    # The pacer's counters (f5_stream_frames, relayed_frames, polls_* and poll_slots_skipped) were this old when served: 0 on
    # a runtime that reads them for each page; an older one serves a status snapshot it does not refresh while a path runs.
    # None when the page did not say (taken as fresh).
    pacer_age_s: float | None = None
    t_error_s: float = 0.0  # half the request: the runtime answered at some moment within this of t


class GimbalPort(Protocol):
    def clock(self) -> float: ...
    def sleep(self, seconds: float) -> None: ...
    def status(self) -> dict[str, Any]: ...
    def release_identity(self) -> dict[str, Any]: ...
    def motion_snapshot(self) -> dict[str, Any]: ...
    def power(self) -> PowerReading | None: ...
    def can_counters(self) -> CanCounters | None: ...
    def enable_axis(self, node: int) -> None: ...
    def set_encoder_auto_return(self, node: int, period_ms: int, allow_unsafe: bool = False) -> None: ...
    def capture_reference(self, node: int) -> None: ...
    def confirm_enabled(self, rate_hz: int | None = None, encoder_poll_hz: int | None = None) -> None: ...
    def start_path(self, waypoints: list[tuple[float, float]], t_ref_s: float, rate_hz: int, encoder_poll_hz: int | None = None) -> dict[str, Any]: ...
    def path_state(self) -> str | None: ...
    def cancel_path(self) -> None: ...
    def release(self, node: int) -> None: ...
    def encoder_rows(self, node: int, after: int) -> tuple[list[dict[str, Any]], int]: ...
    def command_rows(self, node: int, after: int) -> tuple[list[dict[str, Any]], int]: ...
    def start_imu(self) -> None: ...
    def stop_imu(self) -> None: ...
    def imu_rows(self, after: int) -> tuple[list[dict[str, Any]], int]: ...
