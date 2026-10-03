from __future__ import annotations

import math

import pytest

from gimbalctl import motion as legacy_motion
from gimbalctl.axis_planner import JerkLimitedAxisPlanner
from gimbalctl.coordinated_planner import CoordinatedWaypointPlanner
from gimbalctl.motion_types import (
    AxisLimits,
    IntentMailbox,
    MotionIntent,
    MotionMode,
    MotionReference,
)


def test_legacy_motion_import_path_reexports_split_domain_contract() -> None:
    assert legacy_motion.AxisLimits is AxisLimits
    assert legacy_motion.IntentMailbox is IntentMailbox
    assert legacy_motion.MotionIntent is MotionIntent
    assert legacy_motion.MotionMode is MotionMode
    assert legacy_motion.MotionReference is MotionReference
    assert legacy_motion.JerkLimitedAxisPlanner is JerkLimitedAxisPlanner
    assert legacy_motion.CoordinatedWaypointPlanner is CoordinatedWaypointPlanner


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
@pytest.mark.parametrize("target_deg", (-350.0, 0.5, 5.0, 350.0))
def test_rest_to_rest_s_curve_obeys_limits_and_finishes_without_overshoot(
    update_hz: int,
    target_deg: float,
) -> None:
    trajectory_limits = limits(
        max_velocity_dps=15.0,
        max_acceleration_dps2=20.0,
        max_jerk_dps3=80.0,
        minimum_angle_deg=-400.0,
        maximum_angle_deg=400.0,
    )
    dt = 1.0 / update_hz
    planner = JerkLimitedAxisPlanner(trajectory_limits, initial_position_deg=0.0)
    planner.apply(
        MotionIntent(1, 1, "manual", MotionMode.ANGLE, target_deg, 1.0),
        received_at=0.0,
    )

    first = planner.step(dt, now=dt)
    duration = first.trajectory_duration_seconds
    sample_count = math.ceil(duration / dt) + 2
    references = [first]
    references.extend(
        planner.step(dt, now=(index + 2) * dt)
        for index in range(sample_count - 1)
    )

    assert max(abs(sample.velocity_dps) for sample in references) <= 15.0 * 1.001
    assert max(abs(sample.acceleration_dps2) for sample in references) <= 20.0 * 1.001
    assert max(abs(sample.jerk_dps3) for sample in references) <= 80.0
    assert all(
        min(0.0, target_deg) - 1e-9
        <= sample.position_deg
        <= max(0.0, target_deg) + 1e-9
        for sample in references
    )
    assert references[-1].position_deg == pytest.approx(target_deg)
    assert references[-1].velocity_dps == 0.0
    assert references[-1].acceleration_dps2 == 0.0
    assert references[-1].jerk_dps3 == 0.0


def test_long_rest_to_rest_s_curve_uses_velocity_limit_without_polynomial_slowdown() -> None:
    trajectory_limits = limits(
        max_velocity_dps=15.0,
        max_acceleration_dps2=20.0,
        max_jerk_dps3=80.0,
        minimum_angle_deg=-400.0,
        maximum_angle_deg=400.0,
    )
    planner = JerkLimitedAxisPlanner(trajectory_limits, initial_position_deg=0.0)
    planner.apply(
        MotionIntent(1, 1, "manual", MotionMode.ANGLE, 350.0, 1.0),
        received_at=0.0,
    )

    reference = planner.step(0.01, now=0.01)

    # 1 s acceleration + 1 s deceleration, with 335 degrees at 15 deg/s.
    assert reference.trajectory_duration_seconds == pytest.approx(24.3333333333)


def test_rest_to_rest_s_curve_phase_rounding_finishes_with_zero_jerk() -> None:
    trajectory_limits = limits(
        max_velocity_dps=15.0,
        max_acceleration_dps2=20.0,
        max_jerk_dps3=80.0,
        minimum_angle_deg=-60.0,
        maximum_angle_deg=60.0,
    )
    dt = 0.01
    planner = JerkLimitedAxisPlanner(trajectory_limits, initial_position_deg=30.8)
    planner.apply(
        MotionIntent(1, 1, "manual", MotionMode.ANGLE, 39.2, 1.0),
        received_at=0.0,
    )
    segment = planner._segment
    assert segment is not None
    sample_count = math.ceil(segment.duration / dt) + 2

    references = [
        planner.step(dt, now=(index + 1) * dt)
        for index in range(sample_count)
    ]
    endpoint = next(
        sample for sample in references if sample.trajectory_remaining_seconds == 0.0
    )

    assert endpoint.position_deg == pytest.approx(39.2)
    assert endpoint.velocity_dps == 0.0
    assert endpoint.acceleration_dps2 == 0.0
    assert endpoint.jerk_dps3 == 0.0


def test_s_curve_phase_boundaries_keep_position_velocity_and_acceleration_continuous() -> None:
    planner = JerkLimitedAxisPlanner(
        limits(
            max_velocity_dps=15.0,
            max_acceleration_dps2=20.0,
            max_jerk_dps3=80.0,
            minimum_angle_deg=-20.0,
            maximum_angle_deg=20.0,
        ),
        initial_position_deg=0.0,
    )
    planner.apply(
        MotionIntent(1, 1, "manual", MotionMode.ANGLE, 5.0, 1.0),
        received_at=0.0,
    )
    segment = planner._segment
    assert segment is not None
    phases = getattr(segment, "phases")
    boundary = 0.0
    for phase in phases[:-1]:
        boundary += phase.duration
        before = segment.sample(boundary - 1e-7)
        after = segment.sample(boundary + 1e-7)
        assert after[0] == pytest.approx(before[0], abs=1e-5)
        assert after[1] == pytest.approx(before[1], abs=1e-5)
        assert after[2] == pytest.approx(before[2], abs=3e-5)
        assert abs(before[3]) <= 80.0
        assert abs(after[3]) <= 80.0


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


def test_profile_summary_reports_velocity_segment_dynamics_not_position() -> None:
    planner = JerkLimitedAxisPlanner(limits(), initial_position_deg=25.0)
    planner.apply(
        MotionIntent(1, 1, "manual", MotionMode.CRUISE, 12.0, 1.2),
        received_at=0.0,
    )

    summary = planner.profile_summary()

    assert summary is not None
    assert summary["peak_velocity_dps"] == pytest.approx(12.0, abs=0.03)
    assert 0.0 < summary["peak_acceleration_dps2"] <= 50.0
    assert 0.0 < summary["peak_jerk_dps3"] <= 200.0
    assert summary["velocity_cap_reached"] is False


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


def test_coordinated_waypoints_pass_through_with_shared_time_and_independent_limits() -> None:
    axis_limits = {
        1: limits(max_velocity_dps=18.0, max_acceleration_dps2=24.0, max_jerk_dps3=96.0),
        2: limits(
            max_velocity_dps=28.0,
            max_acceleration_dps2=32.0,
            max_jerk_dps3=128.0,
            minimum_angle_deg=-360.0,
            maximum_angle_deg=360.0,
        ),
    }
    planner = CoordinatedWaypointPlanner(
        axis_limits,
        {1: 0.0, 2: 0.0},
        [
            {1: 20.0, 2: 100.0},
            {1: 10.0, 2: 200.0},
            {1: 5.0, 2: 250.0},
        ],
    )

    assert planner.duration_seconds > 0
    assert planner.full_stop_waypoint_indices == ()
    assert planner.snapshot()["axis_stop_waypoint_indices"] == {"1": [1], "2": []}
    assert planner.snapshot()["endpoints_stopped"] is True
    elapsed_at_waypoint = 0.0
    for waypoint_index, duration in enumerate(planner.segment_durations[:-1], start=1):
        elapsed_at_waypoint += duration
        at_waypoint = planner.sample(elapsed_at_waypoint)
        before = planner.sample(elapsed_at_waypoint - 1e-6)
        after = planner.sample(elapsed_at_waypoint + 1e-6)
        expected = planner.points[waypoint_index]
        for axis in (1, 2):
            assert at_waypoint[axis][0] == pytest.approx(expected[axis], abs=1e-8)
            assert after[axis][0] == pytest.approx(before[axis][0], abs=1e-4)
            assert after[axis][1] == pytest.approx(before[axis][1], abs=2e-4)
            assert after[axis][2] == pytest.approx(before[axis][2], abs=5e-3)
            assert abs(at_waypoint[axis][1]) <= axis_limits[axis].max_velocity_dps
        if waypoint_index == 1:
            assert at_waypoint[1][1] == pytest.approx(0.0)
            assert abs(at_waypoint[2][1]) > 1e-5
        else:
            assert abs(at_waypoint[1][1]) > 1e-5
            assert abs(at_waypoint[2][1]) > 1e-5
        assert math.hypot(at_waypoint[1][1], at_waypoint[2][1]) > 1e-5

    for sample_index in range(5001):
        sample = planner.sample(planner.duration_seconds * sample_index / 5000)
        for axis, (position, velocity, acceleration, jerk) in sample.items():
            limits_for_axis = axis_limits[axis]
            assert abs(velocity) <= limits_for_axis.max_velocity_dps
            assert abs(acceleration) <= limits_for_axis.max_acceleration_dps2
            assert abs(jerk) <= limits_for_axis.max_jerk_dps3
            limits_for_axis.validate_angle(position)

    endpoint = planner.sample(planner.duration_seconds)
    assert endpoint[1] == (5.0, 0.0, 0.0, 0.0)
    assert endpoint[2] == (250.0, 0.0, 0.0, 0.0)


def test_coordinated_path_rejects_duplicate_or_out_of_range_waypoints() -> None:
    axis_limits = {1: limits(), 2: limits(minimum_angle_deg=-180.0, maximum_angle_deg=180.0)}
    with pytest.raises(ValueError, match="duplicates"):
        CoordinatedWaypointPlanner(axis_limits, {1: 0.0, 2: 0.0}, [{1: 0.0, 2: 0.0}])
    with pytest.raises(ValueError, match="soft limits"):
        CoordinatedWaypointPlanner(axis_limits, {1: 0.0, 2: 0.0}, [{1: 91.0, 2: 0.0}])


def test_coordinated_path_can_keep_shape_and_use_requested_duration() -> None:
    axis_limits = {
        1: limits(max_velocity_dps=18.0, max_acceleration_dps2=24.0, max_jerk_dps3=96.0),
        2: limits(
            max_velocity_dps=28.0,
            max_acceleration_dps2=32.0,
            max_jerk_dps3=128.0,
            minimum_angle_deg=-360.0,
            maximum_angle_deg=360.0,
        ),
    }
    route = [{1: 20.0, 2: 100.0}, {1: 10.0, 2: 200.0}, {1: 5.0, 2: 250.0}]
    slower = CoordinatedWaypointPlanner(
        axis_limits, {1: 0.0, 2: 0.0}, route, requested_duration_seconds=12.0
    )
    faster = CoordinatedWaypointPlanner(
        axis_limits, {1: 0.0, 2: 0.0}, route, requested_duration_seconds=6.0
    )

    assert slower.duration_seconds == pytest.approx(12.0)
    assert faster.duration_seconds == pytest.approx(6.0)
    assert faster.duration_policy == "requested"
    assert faster.minimum_duration_seconds > faster.duration_seconds
    slow_sample = slower.sample(slower.duration_seconds * 0.37)
    fast_sample = faster.sample(faster.duration_seconds * 0.37)
    for axis in (1, 2):
        assert fast_sample[axis][0] == pytest.approx(slow_sample[axis][0])
        assert fast_sample[axis][1] == pytest.approx(slow_sample[axis][1] * 2.0)
        assert fast_sample[axis][2] == pytest.approx(slow_sample[axis][2] * 4.0)
        assert fast_sample[axis][3] == pytest.approx(slow_sample[axis][3] * 8.0)


@pytest.mark.parametrize("duration", [0, -1, float("nan"), float("inf"), True, "1"])
def test_coordinated_path_rejects_invalid_requested_duration(duration: object) -> None:
    axis_limits = {1: limits(), 2: limits(minimum_angle_deg=-180.0, maximum_angle_deg=180.0)}
    with pytest.raises(ValueError, match="requested_duration_seconds"):
        CoordinatedWaypointPlanner(
            axis_limits,
            {1: 0.0, 2: 0.0},
            [{1: 1.0, 2: 1.0}],
            requested_duration_seconds=duration,  # type: ignore[arg-type]
        )


@pytest.mark.parametrize("duration", [1e-320, 1e308])
def test_coordinated_path_rejects_requested_duration_outside_numeric_range(duration: float) -> None:
    axis_limits = {1: limits(), 2: limits(minimum_angle_deg=-180.0, maximum_angle_deg=180.0)}
    with pytest.raises(ValueError, match="supported numeric range"):
        CoordinatedWaypointPlanner(
            axis_limits,
            {1: 0.0, 2: 0.0},
            [{1: 1.0, 2: 1.0}],
            requested_duration_seconds=duration,
        )
