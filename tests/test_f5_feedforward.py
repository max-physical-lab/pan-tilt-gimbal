from __future__ import annotations

import math

import pytest

from gimbalctl.f5_feedforward import (
    COUNTS_PER_MOTOR_REVOLUTION,
    F5FeedforwardFollower,
    extrapolated_lead_position_deg,
    stream_lead_seconds,
)
from gimbalctl.motion_types import MotionMode, MotionReference


def _septic(tau: float) -> float:
    tau = min(1.0, max(0.0, tau))
    return tau**4 * (35 - 84 * tau + 70 * tau**2 - 20 * tau**3)


def _counts_per_second(rpm: float) -> float:
    return rpm * COUNTS_PER_MOTOR_REVOLUTION / 60.0


def _command(follower: F5FeedforwardFollower, now: float, current: float, lead: float, **overrides):
    kwargs = dict(
        now=now,
        current_counts=current,
        lead_counts=lead,
        lead_seconds=0.004,
        motor_subdivision=16,
        max_speed_field=3000,
    )
    kwargs.update(overrides)
    return follower.command(**kwargs)


def test_constant_velocity_commands_the_planner_speed_and_aims_one_lead_ahead() -> None:
    follower = F5FeedforwardFollower()
    speed = _counts_per_second(300.0)
    period = 0.002
    for tick in range(50):
        now = tick * period
        command = _command(follower, now, speed * now, speed * (now + 0.004))
    assert command.speed_field == 300
    assert command.target_counts == round(speed * (now + 0.004))
    # The modelled drive sits on the reference, so it never reaches the target early.
    assert follower.modelled_position_counts == pytest.approx(speed * now, abs=2.0)


def test_late_frame_extends_the_segment_and_the_model_stops_at_the_last_target() -> None:
    follower = F5FeedforwardFollower()
    speed = _counts_per_second(30.0)
    _command(follower, 0.0, 0.0, speed * 0.004)
    _command(follower, 0.002, speed * 0.002, speed * 0.006)
    # 50 ms gap: the drive reached its last target and stopped there.
    command = _command(follower, 0.052, speed * 0.052, speed * 0.056)
    gap = command.target_counts - round(speed * 0.006)
    assert command.speed_field == round(gap / 0.004 * 60 / COUNTS_PER_MOTOR_REVOLUTION)


def test_speed_field_is_quantized_bounded_and_scaled_by_subdivision() -> None:
    follower = F5FeedforwardFollower()
    assert _command(follower, 0.0, 0.0, 0.0).speed_field == 1
    capped = F5FeedforwardFollower()
    assert _command(capped, 0.0, 0.0, 10**6, max_speed_field=120).speed_field == 120
    fine = F5FeedforwardFollower()
    # 375 rpm at 32 microsteps needs field 750 (actual rpm = field * 16 / 32).
    assert _command(fine, 0.0, 0.0, _counts_per_second(375.0) * 0.005, lead_seconds=0.005, motor_subdivision=32).speed_field == 750


def test_reset_and_stationary_target_reseed_the_model() -> None:
    follower = F5FeedforwardFollower()
    _command(follower, 0.0, 0.0, 1000.0)
    follower.note_stationary_target(5000, now=1.0)
    assert follower.modelled_position_counts == 5000.0
    follower.reset()
    assert follower.modelled_position_counts is None
    _command(follower, 2.0, 7000.0, 7000.0)
    assert follower.modelled_position_counts == 7000.0


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_non_finite_inputs_are_rejected(bad: float) -> None:
    with pytest.raises(ValueError):
        _command(F5FeedforwardFollower(), 0.0, bad, 0.0)
    with pytest.raises(ValueError):
        _command(F5FeedforwardFollower(), 0.0, 0.0, 0.0, lead_seconds=bad)


def test_streamed_septic_move_tracks_without_mid_path_stops() -> None:
    """Simulate a T_ref-like 180 deg Tilt move (4:1) at 500 Hz with 1 ms jitter."""

    duration = 0.5136
    amplitude = 180.0 * 4.0 / 360.0 * COUNTS_PER_MOTOR_REVOLUTION
    period = 0.002
    follower = F5FeedforwardFollower()
    drive_position = 0.0
    drive_velocity = 0.0
    drive_target = 0.0
    previous = 0.0
    worst_error = 0.0
    stopped_mid_path = 0
    tick = 0
    while tick * period < duration + 0.02:
        now = tick * period + (0.001 if tick % 37 == 0 else 0.0)
        # Drive physics: constant speed toward its target, stop on arrival.
        step = drive_velocity * (now - previous)
        if abs(step) >= abs(drive_target - drive_position):
            if 0.05 < now / duration < 0.95:
                stopped_mid_path += 1
            drive_position = drive_target
        else:
            drive_position += step
        previous = now
        current = amplitude * _septic(now / duration)
        lead = amplitude * _septic((now + 0.004) / duration)
        worst_error = max(worst_error, abs(drive_position - current))
        command = _command(follower, now, current, lead)
        drive_target = command.target_counts
        drive_velocity = math.copysign(
            _counts_per_second(command.speed_field), drive_target - drive_position
        )
        tick += 1
    assert stopped_mid_path == 0
    # Within 0.1 deg of platform angle (4:1) throughout.
    assert worst_error < 0.1 / 360.0 * 4.0 * COUNTS_PER_MOTOR_REVOLUTION + 2


def _reference(position: float, velocity: float, acceleration: float, target: float) -> MotionReference:
    return MotionReference(
        position_deg=position,
        velocity_dps=velocity,
        acceleration_dps2=acceleration,
        jerk_dps3=0.0,
        active_mode=MotionMode.ANGLE,
        target=target,
        intent_sequence=None,
        intent_age_seconds=None,
        stale_transition=False,
        trajectory_duration_seconds=1.0,
        trajectory_remaining_seconds=0.5,
    )


def test_extrapolated_lead_never_passes_an_approached_target() -> None:
    assert extrapolated_lead_position_deg(_reference(0.0, 100.0, 0.0, 50.0), 0.01) == pytest.approx(1.0)
    assert extrapolated_lead_position_deg(_reference(49.9, 100.0, 0.0, 50.0), 0.01) == 50.0
    # Moving away from the target (e.g. a stop ramp) is not clamped.
    assert extrapolated_lead_position_deg(_reference(10.0, -100.0, 0.0, 50.0), 0.01) == pytest.approx(9.0)


def test_lead_is_two_periods_with_a_jitter_floor() -> None:
    assert stream_lead_seconds(10) == pytest.approx(0.200)
    assert stream_lead_seconds(100) == pytest.approx(0.030)
    assert stream_lead_seconds(500) == pytest.approx(0.030)


def _simulate(mode: str, *, total_counts: float = 40_000.0, duration: float = 0.5, rate: float = 500.0):
    """Drive a follower along a quintic plan; return the modelled reference error series."""

    from gimbalctl.f5_feedforward import F5FeedforwardFollower, stream_lead_seconds

    def plan(t: float) -> float:
        s = min(1.0, max(0.0, t / duration))
        return total_counts * (10 * s**3 - 15 * s**4 + 6 * s**5)

    follower = F5FeedforwardFollower()
    period = 1.0 / rate
    lead = stream_lead_seconds(rate)
    errors = []
    for k in range(int((duration + 0.2) * rate)):
        t = k * period
        if follower.modelled_position_counts is not None:
            follower._advance_model(t)  # noqa: SLF001 - read the model at the frame start
        reference = follower.modelled_position_counts
        errors.append(0.0 if reference is None else reference - plan(t))
        kwargs = {}
        if mode == "diff":
            kwargs = {"track_counts": plan(t + period), "track_seconds": period}
        follower.command(
            now=t,
            current_counts=plan(t),
            lead_counts=plan(t + lead),
            lead_seconds=lead,
            motor_subdivision=16,
            max_speed_field=3000,
            **kwargs,
        )
    return errors


def test_deadbeat_mode_keeps_the_drive_reference_on_the_plan_where_lead_mode_runs_ahead() -> None:
    lead_error = max(abs(e) for e in _simulate("lead"))
    diff_error = max(abs(e) for e in _simulate("diff"))
    # Lead mode overshoots by about a*L^2/2 at peak acceleration; deadbeat only
    # carries the integer-rpm quantization (under a count out of 40 000).
    assert lead_error > 300
    assert diff_error < 5


def test_deadbeat_mode_stops_exactly_at_the_end_and_never_runs_past_the_fence() -> None:
    from gimbalctl.f5_feedforward import F5FeedforwardFollower

    follower = F5FeedforwardFollower()
    command = follower.command(
        now=0.0, current_counts=0.0, lead_counts=2000.0, lead_seconds=0.03,
        motor_subdivision=16, max_speed_field=3000, track_counts=100.0, track_seconds=0.002,
    )
    assert command.target_counts == 2000  # the fence is the 30 ms point
    # Tracked point behind the model (reversal): aim at the point, not at the fence.
    reverse = follower.command(
        now=0.002, current_counts=0.0, lead_counts=2000.0, lead_seconds=0.03,
        motor_subdivision=16, max_speed_field=3000, track_counts=-50.0, track_seconds=0.002,
    )
    assert reverse.target_counts == -50
    # At rest on the target: nothing to chase.
    follower.note_stationary_target(500, now=1.0)
    rest = follower.command(
        now=1.002, current_counts=500.0, lead_counts=500.0, lead_seconds=0.03,
        motor_subdivision=16, max_speed_field=3000, track_counts=500.0, track_seconds=0.002,
    )
    assert rest.target_counts == 500 and follower._velocity == 0.0  # noqa: SLF001
