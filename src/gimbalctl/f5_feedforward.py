"""Velocity-feedforward shaping of streamed SERVO42D 0xF5 position targets.

A 0xF5 frame carries a target coordinate, a speed field and an acceleration
field. The drive moves its internal reference toward the target at the speed
field and stops there. Streaming the planner position with a fixed high speed
field (the earlier behaviour) makes the drive dash to each new target and
brake before the next frame arrives; with a ramped acceleration field it also
starts braking whenever its stopping distance exceeds the one-tick lead. On
Lyra (2026-10-07, SR_CLOSE, T_ref 0.5 s, Pan 40 deg / Tilt 180 deg) that
stop-go pattern measured 106 % (Pan) and 39 % (Tilt) velocity ripple relative
to the planned peak at 100 Hz.

This module instead models the drive's internal reference and, each tick,
aims the drive at the planner position ``lead`` seconds ahead with exactly the
speed that reaches it at that time, using acceleration field 0 (no internal
ramp). The drive therefore moves at the planner velocity, never reaches its
target before the next frame, and a late frame only extends the current
constant-speed segment instead of producing a stop. The same configuration
measured 12-16 % raw / 2-5 % (10-40 Hz) ripple at 500 Hz.

The model is open loop: it integrates the speed fields actually commanded and
clamps at the commanded target, as the drive does. It never reads a clock,
sends CAN or touches runtime locks.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .gimbal_can import DEFAULT_ENCODER_COUNTS_PER_REVOLUTION as COUNTS_PER_MOTOR_REVOLUTION
from .motion_axis_profiles import F5_SPEED_PARAMETER_BASE_SUBDIVISION
from .motion_types import MotionReference

# Acceleration field 0 disables the drive's internal ramp: the speed field takes
# effect at once, so the drive follows the streamed feedforward speed exactly.
F5_STREAM_ACCELERATION = 0
# Aim at least two update periods ahead so the drive never reaches its target
# before the next frame. The floor absorbs host jitter: a frame that arrives
# while the drive is within a few ms of its previous target makes it dip
# (Lyra 2026-10-07, constant 300 rpm stream replaying API frame intervals up
# to 8.9 ms: 10-40 Hz ripple 2.9 % at a 10 ms lead, 0.27 % at 20 ms, equal to
# perfectly regular frames). Full T_ref paths under replayed intervals: about
# 10 % at 10 ms, 5 % at 30 ms; with regular frames 10-50 ms all measured alike.
F5_STREAM_LEAD_PERIODS = 2.0
F5_STREAM_MIN_LEAD_SECONDS = 0.030


def stream_lead_seconds(update_rate_hz: float) -> float:
    """Feedforward lead for one update rate."""

    return max(F5_STREAM_LEAD_PERIODS / update_rate_hz, F5_STREAM_MIN_LEAD_SECONDS)


def extrapolated_lead_position_deg(reference: MotionReference, lead_seconds: float) -> float:
    """Taylor-extrapolate a single-axis reference, never past a target it approaches.

    Coordinated paths sample their planner ahead instead; single-axis planners
    advance statefully and cannot be queried at a future time.
    """

    lead = (
        reference.position_deg
        + reference.velocity_dps * lead_seconds
        + reference.acceleration_dps2 * lead_seconds**2 / 2.0
        + reference.jerk_dps3 * lead_seconds**3 / 6.0
    )
    remaining = reference.target - reference.position_deg
    step = lead - reference.position_deg
    if remaining * step > 0 and abs(step) > abs(remaining):
        return reference.target
    return lead


@dataclass(frozen=True, slots=True)
class F5StreamCommand:
    target_counts: int
    speed_field: int


class F5FeedforwardFollower:
    """Per-axis model of the drive's internal 0xF5 reference."""

    __slots__ = ("_position", "_velocity", "_target", "_updated_at")

    def __init__(self) -> None:
        self._position: float | None = None
        self._velocity = 0.0
        self._target: float | None = None
        self._updated_at: float | None = None

    @property
    def modelled_position_counts(self) -> float | None:
        return self._position

    def reset(self) -> None:
        """Forget the model; the next command starts from the planner position."""

        self._position = None
        self._velocity = 0.0
        self._target = None
        self._updated_at = None

    def note_stationary_target(self, target_counts: int, *, now: float) -> None:
        """Record a non-streamed target the drive is assumed to have reached."""

        self._position = float(target_counts)
        self._velocity = 0.0
        self._target = float(target_counts)
        self._updated_at = now

    def _advance_model(self, now: float) -> None:
        if self._position is None or self._target is None or self._updated_at is None:
            return
        elapsed = max(0.0, now - self._updated_at)
        step = self._velocity * elapsed
        remaining = self._target - self._position
        if abs(step) >= abs(remaining):
            self._position = self._target
        else:
            self._position += step
        self._updated_at = now

    def command(
        self,
        *,
        now: float,
        current_counts: float,
        lead_counts: float,
        lead_seconds: float,
        motor_subdivision: int,
        max_speed_field: int,
        track_counts: float | None = None,
        track_seconds: float | None = None,
    ) -> F5StreamCommand:
        """Return this tick's F5 target and integer speed field.

        ``current_counts`` is the planner position now (used only to seed the
        model), ``lead_counts`` the planner position ``lead_seconds`` ahead.
        The speed field is quantized exactly as the drive receives it (motor
        RPM x subdivision / 16, at least 1, at most ``max_speed_field``) and
        the model integrates that quantized speed.

        ``track_counts`` / ``track_seconds`` select the deadbeat mode: the
        speed field is the finite difference that carries the modelled drive
        reference onto the planner position ``track_seconds`` ahead (one frame),
        so the reference follows the plan instead of low-pass filtering it;
        ``lead_counts`` then only serves as a fence the drive stops at if the
        next frame is late.
        """

        if not (math.isfinite(now) and math.isfinite(current_counts) and math.isfinite(lead_counts)):
            raise ValueError("feedforward inputs must be finite")
        if not math.isfinite(lead_seconds) or lead_seconds <= 0:
            raise ValueError("lead_seconds must be positive and finite")
        if isinstance(max_speed_field, bool) or not isinstance(max_speed_field, int) or max_speed_field < 1:
            raise ValueError("max_speed_field must be a positive integer")
        if (
            isinstance(motor_subdivision, bool)
            or not isinstance(motor_subdivision, int)
            or not 1 <= motor_subdivision <= 256
        ):
            raise ValueError("motor_subdivision must be an integer from 1 to 256")
        if self._position is None:
            self._position = float(current_counts)
            self._target = float(current_counts)
            self._updated_at = now
        else:
            self._advance_model(now)
        target = round(lead_counts)
        gap = target - self._position
        speed_gap, speed_seconds = gap, lead_seconds
        if track_counts is not None and track_seconds is not None and track_seconds > 0:
            speed_gap, speed_seconds = track_counts - self._position, track_seconds
            if not (speed_gap * gap > 0 and abs(gap) >= abs(speed_gap)):
                # The fence must lie beyond the tracked point in the same
                # direction; otherwise (reversal, rounding) aim at the point.
                target = round(track_counts)
        desired_rpm = abs(speed_gap) / speed_seconds * 60.0 / COUNTS_PER_MOTOR_REVOLUTION
        speed_field = min(
            max_speed_field,
            max(1, round(desired_rpm * motor_subdivision / F5_SPEED_PARAMETER_BASE_SUBDIVISION)),
        )
        motor_rpm = speed_field * F5_SPEED_PARAMETER_BASE_SUBDIVISION / motor_subdivision
        self._target = float(target)
        self._velocity = (
            math.copysign(motor_rpm * COUNTS_PER_MOTOR_REVOLUTION / 60.0, speed_gap) if speed_gap else 0.0
        )
        return F5StreamCommand(target_counts=target, speed_field=speed_field)
