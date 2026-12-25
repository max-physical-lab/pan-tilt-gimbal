"""Tests for coordinated waypoint paths, cancellation, and runtime behavior."""

from __future__ import annotations

import pytest
from gimbalctl.motion.runtime import PlannedMotionRuntime


def test_coordinated_waypoint_runtime_stops_at_end_and_requires_both_encoder_settles() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=200)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=10_000,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )

    accepted = runtime.set_waypoints(
        [{1: 12.0, 2: 15.0}, {1: 20.0, 2: 10.0}, {1: 25.0, 2: 20.0}],
        now=0.0,
    )
    assert accepted["status"] == "accepted"
    assert accepted["path"]["waypoint_count"] == 3
    assert accepted["path"]["endpoints_stopped"] is True
    assert runtime.snapshot()["requested_update_rate_hz"] == 200

    now = 0.0
    last_setpoints = {}
    for _ in range(20_000):
        now += runtime.update_period_seconds
        setpoints = runtime.step(runtime.update_period_seconds, now=now)
        for point in setpoints:
            last_setpoints[point.node_id] = point
        if all(runtime.state_for_axis(axis) == "settling" for axis in (1, 2)):
            break

    assert set(last_setpoints) == {1, 2}
    assert last_setpoints[1].position_deg == pytest.approx(25.0)
    assert last_setpoints[2].position_deg == pytest.approx(20.0)
    assert last_setpoints[1].velocity_dps == 0.0
    assert last_setpoints[2].velocity_dps == 0.0
    assert runtime.snapshot()["coordinated_path"]["state"] == "awaiting_encoder_settle"

    for index in range(4):
        for node_id in (1, 2):
            runtime.update_feedback(
                node_id,
                coordinate_counts=last_setpoints[node_id].target_coordinate_counts,
                speed_rpm=0,
                now=now + 0.1 * (index + 1),
            )
    assert all(runtime.state_for_axis(axis) == "settled" for axis in (1, 2))
    assert runtime.snapshot()["coordinated_path"]["state"] == "complete"


def test_cancel_after_one_axis_endpoint_correction_stops_coordinated_path() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=200)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=10_000,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    runtime.set_waypoints([{1: 20.0, 2: 15.0}], now=0.0)

    now = 0.0
    for _ in range(20_000):
        now += runtime.update_period_seconds
        runtime.step(runtime.update_period_seconds, now=now)
        path = runtime.snapshot(now=now)["coordinated_path"]
        if path["state"] == "awaiting_encoder_settle":
            break
    assert runtime.snapshot(now=now)["coordinated_path"]["state"] == "awaiting_encoder_settle"

    pan_target_counts = runtime.hold_setpoint(1).target_coordinate_counts
    for index in range(4):
        runtime.update_feedback(
            1,
            coordinate_counts=pan_target_counts + 100,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
        )
    assert runtime.state_for_axis(1) == "moving"
    assert runtime.state_for_axis(2) == "settling"

    stopped = runtime.request_stop(1, now=now + 0.5)
    assert stopped["coordinated_stop"] is True
    assert runtime.state_for_axis(1) == "stopping"
    assert runtime.state_for_axis(2) == "settling"
    assert {point.node_id for point in runtime.step(0.01, now=now + 0.51)} == {1}


def test_cancel_invalidates_zero_displacement_axis_endpoint_correction_setpoints() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=200)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=10_000,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    runtime.set_waypoints([{1: 20.0, 2: 0.0}], now=0.0)
    path_start = runtime.snapshot(now=0.0)
    assert path_start["axes"]["1"]["state"] == "moving"
    assert path_start["axes"]["2"]["state"] == "settled"

    now = 0.0
    last_pan_setpoint = None
    for _ in range(20_000):
        now += runtime.update_period_seconds
        for setpoint in runtime.step(runtime.update_period_seconds, now=now):
            if setpoint.node_id == 1:
                last_pan_setpoint = setpoint
        path = runtime.snapshot(now=now)["coordinated_path"]
        if path["state"] == "awaiting_encoder_settle":
            break
    assert last_pan_setpoint is not None
    assert runtime.state_for_axis(1) == "settling"
    assert runtime.state_for_axis(2) == "settling"

    pan_hold = runtime.hold_setpoint(1)
    tilt_hold = runtime.hold_setpoint(2)
    assert pan_hold is not None and tilt_hold is not None
    assert pan_hold.acceleration == 2
    for index in range(4):
        now += 0.1
        runtime.update_feedback(
            1,
            coordinate_counts=pan_hold.target_coordinate_counts,
            speed_rpm=0,
            now=now,
        )
        runtime.update_feedback(
            2,
            coordinate_counts=tilt_hold.target_coordinate_counts + 100,
            speed_rpm=0,
            now=now,
        )
    assert runtime.state_for_axis(1) == "settling"
    assert runtime.state_for_axis(2) == "moving"

    now += runtime.update_period_seconds
    correction_setpoints = runtime.step(runtime.update_period_seconds, now=now)
    assert len(correction_setpoints) == 1
    correction_setpoint = correction_setpoints[0]
    assert correction_setpoint.node_id == 2
    assert runtime.is_current(last_pan_setpoint)
    assert runtime.is_current(correction_setpoint)

    stopped = runtime.request_stop(1, now=now + 0.001)
    assert stopped["coordinated_stop"] is True
    assert runtime.state_for_axis(1) == "settling"
    assert runtime.state_for_axis(2) == "stopping"
    assert runtime.is_current(last_pan_setpoint) is False
    assert runtime.is_current(correction_setpoint) is False

    stop_setpoints = runtime.step(runtime.update_period_seconds, now=now + 0.01)
    assert [setpoint.node_id for setpoint in stop_setpoints] == [2]
    assert stop_setpoints[0].generation != correction_setpoint.generation
    assert stop_setpoints[0].mode.value == "stop"
    held_pan = runtime.hold_setpoint(1)
    assert held_pan is not None and held_pan.is_hold
    assert held_pan.generation != last_pan_setpoint.generation
    assert runtime.is_current(held_pan)


def test_second_cancel_stops_endpoint_correction_restarted_after_first_cancel() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=200)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=10_000,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    runtime.set_waypoints([{1: 20.0, 2: 0.0}], now=0.0)

    now = 0.0
    last_pan_setpoint = None
    for _ in range(20_000):
        now += runtime.update_period_seconds
        for setpoint in runtime.step(runtime.update_period_seconds, now=now):
            if setpoint.node_id == 1:
                last_pan_setpoint = setpoint
        path = runtime.snapshot(now=now)["coordinated_path"]
        if path["state"] == "awaiting_encoder_settle":
            break
    assert last_pan_setpoint is not None
    assert runtime.snapshot(now=now)["coordinated_path"]["state"] == "awaiting_encoder_settle"

    first_cancel = runtime.request_stop(1, now=now + 0.001)
    assert first_cancel["coordinated_stop"] is True
    assert runtime.snapshot(now=now + 0.001)["coordinated_path"]["state"] == "awaiting_encoder_settle"
    pan_hold_after_first_cancel = runtime.hold_setpoint(1)
    tilt_hold_after_first_cancel = runtime.hold_setpoint(2)
    assert pan_hold_after_first_cancel is not None
    assert tilt_hold_after_first_cancel is not None

    for index in range(4):
        now += 0.1
        runtime.update_feedback(
            1,
            coordinate_counts=pan_hold_after_first_cancel.target_coordinate_counts,
            speed_rpm=0,
            now=now,
        )
        runtime.update_feedback(
            2,
            coordinate_counts=tilt_hold_after_first_cancel.target_coordinate_counts + 100,
            speed_rpm=0,
            now=now,
        )
    assert runtime.state_for_axis(1) == "settling"
    assert runtime.state_for_axis(2) == "moving"

    now += runtime.update_period_seconds
    queued_correction = runtime.step(runtime.update_period_seconds, now=now)
    assert len(queued_correction) == 1
    queued_tilt_correction = queued_correction[0]
    assert queued_tilt_correction.node_id == 2
    assert runtime.is_current(queued_tilt_correction)
    assert runtime.is_current(last_pan_setpoint) is False

    second_cancel = runtime.request_stop(2, now=now + 0.001)
    assert second_cancel["coordinated_stop"] is True
    assert runtime.state_for_axis(1) == "settling"
    assert runtime.state_for_axis(2) == "stopping"
    assert runtime.is_current(queued_tilt_correction) is False
    assert runtime.is_current(pan_hold_after_first_cancel) is False

    stop_setpoints = runtime.step(runtime.update_period_seconds, now=now + 0.01)
    assert [setpoint.node_id for setpoint in stop_setpoints] == [2]
    assert stop_setpoints[0].mode.value == "stop"
    assert runtime.is_current(stop_setpoints[0])

    generations_before_repeat = {
        axis: runtime.hold_setpoint(axis).generation
        for axis in (1, 2)
        if runtime.hold_setpoint(axis) is not None
    }
    repeated_cancel = runtime.request_stop(1, now=now + 0.02)
    assert repeated_cancel["coordinated_stop"] is True
    generations_after_repeat = {
        axis: runtime.hold_setpoint(axis).generation
        for axis in (1, 2)
        if runtime.hold_setpoint(axis) is not None
    }
    assert generations_after_repeat == generations_before_repeat
    assert runtime.is_current(stop_setpoints[0])


def test_coordinated_waypoint_runtime_uses_requested_duration() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=200)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=10_000,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )

    accepted = runtime.set_waypoints(
        [{1: 30.0, 2: 20.0}],
        requested_duration_seconds=1.0,
        now=0.0,
    )
    assert accepted["path"]["duration_seconds"] == pytest.approx(1.0)
    assert accepted["path"]["duration_policy"] == "requested"
    assert accepted["path"]["minimum_duration_seconds_from_configured_limits"] > 1.0
    assert runtime.snapshot()["coordinated_path"]["duration_seconds"] == pytest.approx(1.0)


def test_requested_duration_cannot_leave_fewer_than_five_updates_per_segment() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=100)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=10_000,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )

    with pytest.raises(ValueError, match="fewer than 5 position updates per segment"):
        runtime.set_waypoints(
            [{1: 5.0, 2: 5.0}, {1: 10.0, 2: 10.0}],
            requested_duration_seconds=0.05,
            now=0.0,
        )


def test_requested_duration_checks_each_uneven_segment() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=100)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=10_000,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )

    with pytest.raises(ValueError, match="fewer than 5 position updates per segment"):
        runtime.set_waypoints(
            [{1: 0.01, 2: 0.01}, {1: 30.0, 2: 30.0}],
            requested_duration_seconds=1.0,
            now=0.0,
        )


def test_single_axis_waypoint_path_does_not_write_or_count_static_axis() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=200)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=10_000,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )

    accepted = runtime.set_waypoints([{1: 15.0, 2: 0.0}], now=0.0)
    assert accepted["status"] == "accepted"
    assert runtime.state_for_axis(1) == "moving"
    assert runtime.state_for_axis(2) == "settled"

    now = 0.0
    last_pan_setpoint = None
    for _ in range(20_000):
        now += runtime.update_period_seconds
        runtime.note_scheduled_tick()
        setpoints = runtime.step(runtime.update_period_seconds, now=now)
        assert {setpoint.node_id for setpoint in setpoints} == {1}
        if setpoints:
            last_pan_setpoint = setpoints[-1]
        if runtime.state_for_axis(1) == "settling":
            break

    assert last_pan_setpoint is not None
    assert last_pan_setpoint.position_deg == pytest.approx(15.0)
    assert runtime.state_for_axis(2) == "settling"
    assert runtime.snapshot()["axes"]["2"]["trajectory_remaining_seconds"] == 0.0
    assert runtime.snapshot()["coordinated_path"]["state"] == "awaiting_encoder_settle"
    assert runtime.snapshot()["axes"]["1"]["due_tick_count"] > 0
    assert runtime.snapshot()["axes"]["2"]["due_tick_count"] == 0
    assert runtime.axes_awaiting_feedback() == [1, 2]

    for index in range(4):
        runtime.update_feedback(
            1,
            coordinate_counts=last_pan_setpoint.target_coordinate_counts,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
        )
        runtime.update_feedback(
            2,
            coordinate_counts=10_000,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
        )
    assert runtime.state_for_axis(1) == "settled"
    assert runtime.state_for_axis(2) == "settled"
    assert runtime.snapshot()["coordinated_path"]["state"] == "complete"


def test_stopping_single_axis_path_requires_stationary_axis_feedback() -> None:
    runtime = PlannedMotionRuntime()
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    runtime.set_waypoints([{1: 40.0, 2: 0.0}], now=0.0)
    for index in range(20):
        runtime.step(0.01, now=(index + 1) * 0.01)

    result = runtime.request_stop(2, now=0.21)
    assert result["coordinated_stop"] is True
    assert runtime.state_for_axis(1) == "stopping"
    assert runtime.state_for_axis(2) == "settling"
    assert {setpoint.node_id for setpoint in runtime.step(0.01, now=0.22)} == {1}


def test_stopping_one_axis_during_coordinated_route_stops_both_axes() -> None:
    runtime = PlannedMotionRuntime()
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    runtime.set_waypoints([{1: 40.0, 2: 30.0}])
    for index in range(20):
        runtime.step(0.01, now=(index + 1) * 0.01)

    result = runtime.request_stop(2, now=0.21)
    assert result["coordinated_stop"] is True
    assert runtime.state_for_axis(1) == "stopping"
    assert runtime.state_for_axis(2) == "stopping"
    setpoints = runtime.step(0.01, now=0.22)
    assert {point.node_id for point in setpoints} == {1, 2}


def test_a_single_axis_path_stopped_from_its_still_axis_stays_open_without_that_axis_feedback() -> None:
    """Stopping the still Tilt stops the path; Pan settling alone must not finish it while Tilt never reports where it stands."""

    runtime = PlannedMotionRuntime()
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    runtime.set_waypoints([{1: 40.0, 2: 0.0}], now=0.0)
    now = 0.0
    for _ in range(20):
        now += 0.01
        runtime.step(0.01, now=now)
    runtime.request_stop(2, now=now)
    assert (runtime.state_for_axis(1), runtime.state_for_axis(2)) == ("stopping", "settling")

    pan_target = None
    for _ in range(20_000):
        now += runtime.update_period_seconds
        for setpoint in runtime.step(runtime.update_period_seconds, now=now):
            assert setpoint.node_id == 1
            pan_target = setpoint.target_coordinate_counts
        if runtime.state_for_axis(1) == "settling":
            break
    assert pan_target is not None and runtime.state_for_axis(1) == "settling"
    for index in range(4):
        runtime.update_feedback(1, coordinate_counts=pan_target, speed_rpm=0, now=now + 0.1 * (index + 1))
    now += 0.4
    for _ in range(1000):  # ten more seconds, still nothing from Tilt
        now += 0.01
        runtime.step(0.01, now=now)
    assert (runtime.state_for_axis(1), runtime.state_for_axis(2)) == ("settling", "settling")  # Pan waits at the shared settle barrier
    assert runtime.snapshot()["coordinated_path"]["state"] == "awaiting_encoder_settle"
    assert runtime.has_active_motion()

    for index in range(4):  # the control: Tilt's own stillness is what closes the path
        runtime.update_feedback(2, coordinate_counts=0, speed_rpm=0, now=now + 0.1 * (index + 1))
    assert runtime.snapshot()["coordinated_path"]["state"] == "cancelled"
