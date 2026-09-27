from __future__ import annotations

import pytest

from gimbalctl.motion import (
    AxisLimits,
    IntentMailbox,
    JerkLimitedAxisPlanner,
    MotionIntent,
    MotionMode,
)


def limits(**overrides: float) -> AxisLimits:
    values = {
        "max_velocity_dps": 40.0,
        "max_acceleration_dps2": 50.0,
        "max_jerk_dps3": 200.0,
        "minimum_angle_deg": -90.0,
        "maximum_angle_deg": 90.0,
    }
    values.update(overrides)
    return AxisLimits(**values)


def test_intent_mailbox_accepts_only_increasing_per_axis_sequences() -> None:
    mailbox = IntentMailbox()
    first = MotionIntent(1, 8, "manual", MotionMode.CRUISE, 5.0, 1.0)
    late = MotionIntent(1, 7, "tracker", MotionMode.TRACK, 10.0, 0.2)
    next_axis = MotionIntent(2, 1, "manual", MotionMode.STOP, 0.0, 0.1)

    assert mailbox.submit(first, received_at=10.0)
    assert not mailbox.submit(late, received_at=10.1)
    assert mailbox.submit(next_axis, received_at=10.2)
    assert mailbox.latest(1) == (first, 10.0)
    assert mailbox.latest(2) == (next_axis, 10.2)


@pytest.mark.parametrize("update_hz", (50, 100, 200, 500))
def test_angle_trajectory_obeys_dynamic_limits_at_supported_update_rates(update_hz: int) -> None:
    dt = 1.0 / update_hz
    planner = JerkLimitedAxisPlanner(limits(), initial_position_deg=0.0)
    planner.apply(
        MotionIntent(1, 1, "manual", MotionMode.ANGLE, 30.0, 1.0),
        received_at=0.0,
    )

    references = [planner.step(dt, now=(index + 1) * dt) for index in range(update_hz * 8)]
    assert max(abs(sample.velocity_dps) for sample in references) <= 40.0 * 1.01
    assert max(abs(sample.acceleration_dps2) for sample in references) <= 50.0 * 1.01
    assert max(abs(sample.jerk_dps3) for sample in references) <= 200.0 * 1.01
    assert max(sample.position_deg for sample in references) < 31.0
    assert references[-1].position_deg == pytest.approx(30.0)
    assert references[-1].velocity_dps == 0.0


@pytest.mark.parametrize("update_hz", (50, 100, 200, 500))
def test_cruise_ramps_then_stale_lease_decelerates_at_supported_rates(update_hz: int) -> None:
    dt = 1.0 / update_hz
    planner = JerkLimitedAxisPlanner(limits(), initial_position_deg=0.0)
    planner.apply(
        MotionIntent(1, 1, "manual", MotionMode.CRUISE, 12.0, 1.2),
        received_at=0.0,
    )

    samples = [planner.step(dt, now=(index + 1) * dt) for index in range(update_hz * 4)]
    stale_samples = [sample for sample in samples if sample.stale_transition]

    assert samples[int(0.8 * update_hz)].velocity_dps == pytest.approx(12.0, abs=0.2)
    assert len(stale_samples) == 1
    assert stale_samples[0].active_mode is MotionMode.STOP
    assert samples[-1].velocity_dps == pytest.approx(0.0, abs=0.1)
    assert max(abs(sample.velocity_dps) for sample in samples) <= 40.0 * 1.01
    assert max(abs(sample.acceleration_dps2) for sample in samples) <= 50.0 * 1.01
    assert max(abs(sample.jerk_dps3) for sample in samples) <= 200.0 * 1.01


def test_tracking_timeout_drops_stale_target_and_uses_smooth_stop() -> None:
    planner = JerkLimitedAxisPlanner(limits(), initial_position_deg=0.0)
    planner.apply(
        MotionIntent(1, 1, "tracker", MotionMode.TRACK, 25.0, 0.2),
        received_at=0.0,
    )

    before = planner.step(0.01, now=0.19)
    expired = planner.step(0.01, now=0.21)
    assert before.active_mode is MotionMode.TRACK
    assert expired.active_mode is MotionMode.STOP
    assert expired.stale_transition
    assert expired.position_deg == pytest.approx(before.position_deg, abs=0.001)
    assert expired.velocity_dps == pytest.approx(before.velocity_dps, abs=0.001)
    assert expired.acceleration_dps2 == pytest.approx(before.acceleration_dps2, abs=0.01)
    settled = [planner.step(0.01, now=0.22 + index * 0.01) for index in range(200)]
    assert settled[-1].velocity_dps == pytest.approx(0.0, abs=0.1)


def test_tracking_retarget_replans_without_a_state_discontinuity() -> None:
    planner = JerkLimitedAxisPlanner(limits(), initial_position_deg=0.0)
    planner.apply(
        MotionIntent(1, 1, "tracker", MotionMode.TRACK, 30.0, 1.0),
        received_at=0.0,
    )
    before = None
    for index in range(20):
        before = planner.step(0.01, now=index * 0.01)
    assert before is not None

    planner.apply(
        MotionIntent(1, 2, "tracker", MotionMode.TRACK, -10.0, 1.0),
        received_at=0.2,
    )
    after = planner.step(0.01, now=0.21)

    assert abs(after.position_deg - before.position_deg) <= 40.0 * 0.01
    assert abs(after.velocity_dps - before.velocity_dps) <= 50.0 * 0.01 * 1.01
    assert abs(after.acceleration_dps2 - before.acceleration_dps2) <= 200.0 * 0.01 * 1.01
    assert after.intent_sequence == 2
    assert after.active_mode is MotionMode.TRACK


def test_cruise_soft_limit_stops_reference_at_boundary() -> None:
    planner = JerkLimitedAxisPlanner(
        limits(
            max_velocity_dps=30.0,
            minimum_angle_deg=-5.0,
            maximum_angle_deg=5.0,
        ),
        initial_position_deg=0.0,
    )
    planner.apply(
        MotionIntent(1, 1, "manual", MotionMode.CRUISE, 20.0, 5.0),
        received_at=0.0,
    )

    samples = [planner.step(0.01, now=index * 0.01) for index in range(2000)]
    assert max(sample.position_deg for sample in samples) <= 5.0
    assert max(abs(sample.velocity_dps) for sample in samples) <= 30.0
    assert max(abs(sample.acceleration_dps2) for sample in samples) <= 50.0
    assert max(abs(sample.jerk_dps3) for sample in samples) <= 200.0
    assert samples[-1].position_deg == pytest.approx(5.0)
    assert samples[-1].velocity_dps == pytest.approx(0.0, abs=0.1)


def test_angle_intent_outside_calibrated_soft_limits_is_rejected() -> None:
    planner = JerkLimitedAxisPlanner(limits(), initial_position_deg=0.0)
    with pytest.raises(ValueError, match="soft limits"):
        planner.apply(
            MotionIntent(1, 1, "manual", MotionMode.ANGLE, 91.0, 1.0),
            received_at=0.0,
        )


def test_intent_rejects_invalid_mode_nonfinite_target_and_invalid_ttl() -> None:
    with pytest.raises(ValueError, match="mode must be a MotionMode"):
        MotionIntent(1, 1, "manual", "cruise", 1.0, 1.0)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="finite"):
        MotionIntent(1, 1, "manual", MotionMode.ANGLE, float("nan"), 1.0)
    with pytest.raises(ValueError, match="valid_for_seconds"):
        MotionIntent(1, 1, "tracker", MotionMode.TRACK, 0.0, 0.01)
