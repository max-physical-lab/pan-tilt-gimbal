"""Pure value types and command mailbox for gimbal motion planning."""

from __future__ import annotations

import math
import time
from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from typing import Any


class MotionMode(StrEnum):
    ANGLE = "angle"
    CRUISE = "cruise"
    TRACK = "track"
    STOP = "stop"

@dataclass(frozen=True)
class AxisLimits:
    """Server-owned per-axis motion limits, never supplied by a client."""

    max_velocity_dps: float
    max_acceleration_dps2: float
    max_jerk_dps3: float
    minimum_angle_deg: float | None = None
    maximum_angle_deg: float | None = None

    def __post_init__(self) -> None:
        for name in ("max_velocity_dps", "max_acceleration_dps2", "max_jerk_dps3"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if (self.minimum_angle_deg is None) != (self.maximum_angle_deg is None):
            raise ValueError("soft angle limits must be configured as a pair")
        if self.minimum_angle_deg is not None:
            assert self.maximum_angle_deg is not None
            if not math.isfinite(self.minimum_angle_deg) or not math.isfinite(self.maximum_angle_deg):
                raise ValueError("soft angle limits must be finite")
            if self.minimum_angle_deg >= self.maximum_angle_deg:
                raise ValueError("minimum angle must be less than maximum angle")

    def validate_angle(self, angle_deg: float) -> None:
        if not math.isfinite(angle_deg):
            raise ValueError("angle target must be finite")
        if self.minimum_angle_deg is not None:
            assert self.maximum_angle_deg is not None
            if not self.minimum_angle_deg <= angle_deg <= self.maximum_angle_deg:
                raise ValueError("angle target is outside the configured soft limits")

@dataclass(frozen=True)
class MotionIntent:
    """One latest-wins command in platform degrees and degrees/second.

    ``valid_for_seconds`` begins at Pi receipt time. ANGLE is an accepted
    one-shot target; CRUISE and TRACK are leases and transition to a smooth
    stop when their updates expire. Sequence numbers are monotonic per axis
    across sources, so a delayed command cannot overwrite a newer mode.
    """

    axis: int
    sequence: int
    source: str
    mode: MotionMode
    target: float
    valid_for_seconds: float

    def __post_init__(self) -> None:
        if not isinstance(self.mode, MotionMode):
            raise ValueError("mode must be a MotionMode")
        if self.axis not in (1, 2):
            raise ValueError("axis must be 1 or 2")
        if self.sequence < 1:
            raise ValueError("sequence must be positive")
        if not self.source or len(self.source) > 64:
            raise ValueError("source must contain 1..64 characters")
        if not math.isfinite(self.target):
            raise ValueError("intent target must be finite")
        if not math.isfinite(self.valid_for_seconds) or not 0.05 <= self.valid_for_seconds <= 10:
            raise ValueError("valid_for_seconds must be between 0.05 and 10")
        if self.mode is MotionMode.STOP and self.target != 0:
            raise ValueError("stop intent target must be zero")

class CommandRefused(ValueError):
    """A well-formed command that its sender may no longer give; it changed nothing."""

    def __init__(self, reason: str, message: str) -> None:
        super().__init__(message)
        self.reason = reason
        self.job: str | None = None  # set once the command had a job id

    def body(self) -> dict[str, str]:
        job = {} if self.job is None else {"job": self.job}
        return {"status": "blocked", "reason": self.reason, "message": str(self), **job}


def refuse_expired(start_by: float | None) -> None:
    """Call right before a command takes effect; ``None`` is a command from inside this process."""

    if start_by is not None and time.monotonic() >= start_by:
        raise CommandRefused(
            "request_expired_before_start", "the sender stopped waiting before this command could start; nothing was moved"
        )


@dataclass(eq=False)
class MotionJob:
    """One planned path on its way from its sender to its start."""

    id: str
    by: Mapping[str, Any]
    overtaken_by: str | None = None  # what came in after it and wins
    started: bool = False


def refuse_late(job: MotionJob, start_by: float | None) -> None:
    """Call right before a job takes effect: something newer may have come in, or its sender may have left."""

    if job.overtaken_by is not None:
        raise CommandRefused(
            "overtaken_before_start", f"{job.overtaken_by} came in before this command could start; nothing was moved for it"
        )
    refuse_expired(start_by)


class IntentMailbox:
    """Per-axis ordered command ingress; networking never becomes the clock."""

    def __init__(self) -> None:
        self._latest_sequence: dict[int, int] = {}
        self._latest: dict[int, tuple[MotionIntent, float]] = {}

    def submit(self, intent: MotionIntent, *, received_at: float) -> bool:
        if not math.isfinite(received_at):
            raise ValueError("received_at must be finite monotonic time")
        if intent.sequence <= self._latest_sequence.get(intent.axis, 0):
            return False
        self._latest_sequence[intent.axis] = intent.sequence
        self._latest[intent.axis] = (intent, received_at)
        return True

    def latest(self, axis: int) -> tuple[MotionIntent, float] | None:
        if axis not in (1, 2):
            raise ValueError("axis must be 1 or 2")
        return self._latest.get(axis)

@dataclass(frozen=True)
class MotionReference:
    """A planned reference sample, not a claim about measured hardware state."""

    position_deg: float
    velocity_dps: float
    acceleration_dps2: float
    jerk_dps3: float
    active_mode: MotionMode
    target: float
    intent_sequence: int | None
    intent_age_seconds: float | None
    stale_transition: bool
    trajectory_duration_seconds: float
    trajectory_remaining_seconds: float

@dataclass(frozen=True)
class JobEnd:
    """How one planned path ended; the job journal keeps it."""

    job: str
    outcome: str  # done, short or stale, see position_feedback.path_outcome
    stopped: bool  # a Stop, or a release before its endpoint was confirmed, ended it
    why: str | None  # what ended it, None when its endpoint was confirmed
    ended_by: Mapping[str, Any] | None  # who asked for the end; None when nobody did or it is not known
    replaced_by: str | None  # the job that took over from it
    pose: Mapping[int, float | None]
    run_t: float
