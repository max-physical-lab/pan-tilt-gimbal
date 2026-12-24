"""Tests for path planning, metrics, traces, and snapshots."""

from __future__ import annotations

import pytest
from motion.motion_runtime_support import (
    _confirm_settled,
    _force_axis_f5_coordinate_out_of_range,
    _referenced_runtime,
    _run_to_endpoint,
)
from gimbalctl.motion.runtime import PlannedMotionRuntime
from gimbalctl.motion.runtime_model import POSITION_F5_ACCELERATION, POSITION_UPDATE_PERIOD_SECONDS, PositionSetpoint
from gimbalctl.motion.send_trace import PositionWriteAttempt
from gimbalctl.motion.value_types import MotionMode


def test_busy_ticks_count_as_deadline_misses_without_double_counting_due_slots() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 10.0, now=0.0)

    runtime.note_scheduled_tick()
    runtime.note_busy_tick()
    runtime.note_missed_deadline(2)
    setpoint = runtime.step(0.01, now=0.01)[0]
    runtime.mark_sent(setpoint, sent_at=0.01, write_duration_ms=0.3)
    runtime.note_scheduled_tick()
    runtime.note_write_error(1)

    axis = runtime.snapshot(now=0.02)["axes"]["1"]
    assert axis["due_tick_count"] == 4
    assert axis["scheduled_tick_count"] == 2
    assert axis["busy_tick_count"] == 1
    assert axis["missed_deadline_count"] == 3
    assert axis["successful_f5_write_count"] == 1
    assert axis["deadline_miss_ratio"] == pytest.approx(0.75)
    assert axis["command_loss_ratio"] == pytest.approx(0.75)
    assert axis["f5_write_error_count"] == 1


def test_command_metrics_reset_on_reference_and_survive_release_or_deactivation() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=1000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=1.0,
    )
    first_setpoint = PositionSetpoint(
        node_id=1,
        target_coordinate_counts=1100,
        speed_limit_rpm=1,
        acceleration=POSITION_F5_ACCELERATION,
        generation=runtime._axes[1].generation,
        mode=MotionMode.ANGLE,
        position_deg=1.0,
        velocity_dps=0.0,
    )
    runtime.mark_sent(first_setpoint, sent_at=1.02)

    released = runtime.release_reference(1, now=1.1)

    assert released["last_sent_coordinate_counts"] is None
    assert released["last_send_age_seconds"] == pytest.approx(0.08)
    assert released["command_count"] == 1
    assert released["successful_f5_write_count"] == 1
    assert released["due_tick_count"] == 0

    runtime.capture_reference(
        1,
        coordinate_counts=2000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=2.0,
    )
    recaptured = runtime.snapshot(now=2.0)["axes"]["1"]
    assert recaptured["last_sent_coordinate_counts"] == 2000
    assert recaptured["last_send_age_seconds"] == 0.0
    assert recaptured["command_count"] == 0
    assert recaptured["due_tick_count"] == 0
    assert recaptured["f5_write_error_count"] == 0

    second_setpoint = PositionSetpoint(
        node_id=1,
        target_coordinate_counts=2100,
        speed_limit_rpm=1,
        acceleration=POSITION_F5_ACCELERATION,
        generation=runtime._axes[1].generation,
        mode=MotionMode.ANGLE,
        position_deg=1.0,
        velocity_dps=0.0,
    )
    runtime.mark_sent(second_setpoint, sent_at=2.02)
    runtime.deactivate_all()
    deactivated = runtime.snapshot(now=2.1)["axes"]["1"]

    assert deactivated["last_sent_coordinate_counts"] is None
    assert deactivated["last_send_age_seconds"] == pytest.approx(0.08)
    assert deactivated["command_count"] == 1
    assert deactivated["successful_f5_write_count"] == 1


def test_encoder_trace_returns_settling_readbacks_with_sequences() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=10_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 0.0, now=0.0)
    setpoint = runtime.step(0.01, now=0.01)[0]
    runtime.mark_sent(setpoint, sent_at=0.01)
    runtime.record_motion_encoder_readback_error(
        1,
        error="CanTimeout: delayed settle read",
        now=0.05,
    )
    for index in range(3):
        state = runtime.update_feedback(
            1,
            coordinate_counts=setpoint.target_coordinate_counts,
            speed_rpm=0,
            now=0.1 + index * 0.1,
        )
        if index == 0:
            assert state["stationary_feedback_samples"] == 0

    trace = runtime.encoder_trace_snapshot(1, after_sequence=1, limit=2)
    assert trace["sample_source"] == (
        "SERVO42D 0x31 trajectory/settle readback and 0x35 raw encoder telemetry; "
        "only 0x31 confirms endpoint settling"
    )
    assert trace["latest_sequence"] == 4
    assert [sample["sequence"] for sample in trace["samples"]] == [2, 3]
    assert trace["samples"][0]["tracking_error_degrees"] == pytest.approx(0.0)
    assert tuple(trace["samples"][0]) == (
        "sequence",
        "sample_kind",
        "status",
        "monotonic",
        "coordinate_counts",
        "relative_position_degrees",
        "speed_rpm",
        "speed_degrees_per_second",
        "target_degrees",
        "tracking_error_degrees",
        "endpoint_correction_count",
    )


def test_target_path_is_jerk_limited_and_requires_encoder_confirmation() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        2,
        coordinate_counts=123_456,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(2, 10.0, now=0.0)

    final_setpoint = None
    now = 0.0
    for _ in range(5000):
        now += 0.005
        setpoints = runtime.step(0.005, now=now)
        if setpoints:
            final_setpoint = setpoints[-1]
        if runtime.state_for_axis(2) == "settling":
            break

    assert final_setpoint is not None
    assert final_setpoint.target_coordinate_counts == 123_456 + round(10 * 16384 * 4 / 360)
    assert final_setpoint.acceleration == POSITION_F5_ACCELERATION
    assert runtime.state_for_axis(2) == "settling"
    assert runtime.has_active_motion(2)
    hold_setpoint = runtime.hold_setpoint(2)
    assert hold_setpoint is not None
    assert hold_setpoint.target_coordinate_counts == final_setpoint.target_coordinate_counts
    assert hold_setpoint.acceleration == 2

    for index in range(3):
        state = runtime.update_feedback(
            2,
            coordinate_counts=final_setpoint.target_coordinate_counts,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
        )
    assert state["state"] == "settled"
    assert state["tracking_error_degrees"] == 0.0
    assert not runtime.has_active_motion(2)

    released = runtime.release_reference(2, now=now + 0.4)
    assert released["released"] is True
    assert released["mode"] == "speed"


def test_short_pan_s_curve_after_long_move_reaches_encoder_settling() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=100_000,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    def complete_move(target_deg: float, now: float) -> float:
        runtime.set_target(1, target_deg, now=now)
        setpoint = None
        for index in range(5_000):
            now += POSITION_UPDATE_PERIOD_SECONDS
            setpoints = runtime.step(POSITION_UPDATE_PERIOD_SECONDS, now=now)
            if setpoints:
                setpoint = setpoints[-1]
            if runtime.state_for_axis(1) == "settling":
                break
        assert runtime.state_for_axis(1) == "settling"
        assert setpoint is not None
        for index in range(3):
            state = runtime.update_feedback(
                1,
                coordinate_counts=setpoint.target_coordinate_counts,
                speed_rpm=0,
                now=now + 0.1 * (index + 1),
            )
        assert state["state"] == "settled"
        return now + 0.3

    now = complete_move(30.8, 0.0)
    now = complete_move(39.2, now)

    assert runtime.state_for_axis(1) == "settled"


def test_encoder_feedback_window_waits_until_all_axis_trajectories_finish() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )
    runtime.capture_reference(2, coordinate_counts=0, speed_rpm=0, now=0.0)
    runtime.set_target(1, 1.0, now=0.0)
    runtime.set_target(2, 20.0, now=0.0)

    pan_waiting_for_feedback = False
    now = 0.0
    for _ in range(2_000):
        now += 0.01
        runtime.step(0.01, now=now)
        states = runtime.snapshot(now=now)["axes"]
        if states["1"]["state"] == "settling" and states["2"]["state"] == "moving":
            pan_waiting_for_feedback = True
            assert runtime.has_trajectory_in_progress()
        if not runtime.has_trajectory_in_progress():
            break

    assert pan_waiting_for_feedback
    assert states["1"]["state"] == "settling"
    assert states["2"]["state"] == "settling"
    assert not runtime.has_trajectory_in_progress()


def test_f5_trace_preserves_command_timing_and_detects_cursor_gaps() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=100_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=1.0,
    )
    runtime.set_target(1, 10.0, now=1.0)
    setpoint = runtime.step(0.005, now=1.005)[0]
    runtime.mark_sent(setpoint, sent_at=1.005)

    trace = runtime.trace_snapshot(1, after_sequence=0, limit=10)
    assert trace["latest_sequence"] == 1
    assert trace["dropped_samples"] == 0
    sample = trace["samples"][0]
    assert {
        key: sample[key]
        for key in (
            "sequence",
            "monotonic",
            "can_write_duration_ms",
            "generation",
            "target_coordinate_counts",
            "speed_limit_rpm",
            "acceleration",
            "position_degrees",
            "velocity_degrees_per_second",
            "planned_acceleration_degrees_per_second_squared",
            "planned_jerk_degrees_per_second_cubed",
            "mode",
        )
    } == {
        "sequence": 1,
        "monotonic": 1.005,
        "can_write_duration_ms": None,
        "generation": setpoint.generation,
        "target_coordinate_counts": setpoint.target_coordinate_counts,
        "speed_limit_rpm": setpoint.speed_limit_rpm,
        "acceleration": setpoint.acceleration,
        "position_degrees": round(setpoint.position_deg, 6),
        "velocity_degrees_per_second": round(setpoint.velocity_dps, 6),
        "planned_acceleration_degrees_per_second_squared": round(setpoint.acceleration_dps2, 6),
        "planned_jerk_degrees_per_second_cubed": round(setpoint.jerk_dps3, 6),
        "mode": "angle",
    }
    assert sample["write_status"] == "success"
    assert sample["path_id"] is None
    assert sample["path_progress_normalized"] is None
    assert sample["path_segment_index"] is None
    assert sample["path_segment_count"] is None
    assert runtime.trace_snapshot(1, after_sequence=1)["samples"] == []

    axis = runtime.snapshot(now=1.005)["axes"]["1"]
    assert axis["position_update_rate_hz"] is None
    assert axis["update_interval_ms"] is None
    assert axis["can_update_timing_sample_count"] == 0
    assert axis["can_update_timing_status"] == "insufficient_recent_moving_receipts"
    assert axis["last_can_write_age_seconds"] is None


def test_motion_snapshot_can_cadence_uses_receipt_completion_not_attempt_end() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=100_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=1.0,
    )
    runtime.set_target(1, 10.0, now=1.0)
    setpoint = runtime.step(0.01, now=1.01)[0]

    for attempt_end, wire_start, wire_end in (
        (1.02, 1.004, 1.005),
        (1.03, 1.024, 1.025),
    ):
        runtime.record_write_attempt(
            setpoint,
            attempt=PositionWriteAttempt(
                attempt_started_monotonic_seconds=attempt_end - 0.02,
                attempt_completed_monotonic_seconds=attempt_end,
                status="success",
                attempt_duration_ms=20.0,
                write_started_monotonic_seconds=wire_start,
                write_completed_monotonic_seconds=wire_end,
                can_write_duration_ms=(wire_end - wire_start) * 1000.0,
                timing_source="can_tx_receipt",
            ),
        )

    axis = runtime.snapshot(now=1.03)["axes"]["1"]
    assert axis["position_update_rate_hz"] == pytest.approx(50.0)
    assert axis["update_interval_ms"]["mean"] == pytest.approx(20.0)
    assert axis["can_update_timing_sample_count"] == 2
    assert axis["can_update_timing_status"] == "available"
    assert axis["last_send_age_seconds"] == pytest.approx(0.0)
    assert axis["last_can_write_age_seconds"] == pytest.approx(0.005)


def test_coordinated_f5_provenance_uses_planner_waypoint_boundaries() -> None:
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
    started = runtime.set_waypoints(
        [{1: 10.0, 2: 10.0}, {1: 20.0, 2: 20.0}],
        requested_duration_seconds=2.0,
        now=0.0,
    )
    original_path_id = started["path"]["path_id"]
    duration = started["path"]["duration_seconds"]
    path_snapshot = runtime.snapshot(now=0.0)["coordinated_path"]
    assert path_snapshot["path_id"] == original_path_id
    assert path_snapshot["duration_seconds"] == duration
    assert path_snapshot["elapsed_seconds"] == 0.0

    # Both legs have the same Pan/Tilt displacement, so the shared planner
    # assigns equal durations and the sole waypoint boundary is T / 2.
    first_half_setpoint = runtime.step(duration / 4, now=duration / 4)[0]
    assert first_half_setpoint.path_id == original_path_id
    assert first_half_setpoint.path_progress_normalized == pytest.approx(0.25)
    assert first_half_setpoint.path_segment_index == 0
    assert first_half_setpoint.path_segment_count == 2

    boundary_setpoints = runtime.step(duration / 4, now=duration / 2)
    boundary_setpoint = boundary_setpoints[0]
    assert boundary_setpoint.path_id == original_path_id
    assert boundary_setpoint.path_progress_normalized == pytest.approx(
        0.5
    )
    assert boundary_setpoint.path_segment_index == 1
    assert boundary_setpoint.path_segment_count == 2

    final_setpoints = runtime.step(
        duration / 2,
        now=duration,
    )
    final_setpoint = final_setpoints[0]
    assert final_setpoint.path_progress_normalized == 1.0
    assert final_setpoint.path_segment_index == 1
    assert final_setpoint.path_segment_count == 2


def test_retarget_assigns_a_new_path_identity_and_resets_segment_progress() -> None:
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
    first = runtime.set_waypoints([{1: 20.0, 2: 10.0}], now=0.0)
    runtime.step(0.01, now=0.01)
    retargeted = runtime.set_waypoints([{1: -10.0, 2: 5.0}], now=0.01)
    next_setpoint = runtime.step(0.01, now=0.02)[0]
    retargeted_duration = retargeted["path"]["duration_seconds"]
    path_snapshot = runtime.snapshot(now=0.02)["coordinated_path"]

    assert retargeted["path"]["path_id"] != first["path"]["path_id"]
    assert next_setpoint.path_id == retargeted["path"]["path_id"]
    assert next_setpoint.path_progress_normalized == pytest.approx(
        0.01 / retargeted_duration
    )
    assert next_setpoint.path_segment_index == 0
    assert next_setpoint.path_segment_count == 1
    assert path_snapshot["path_id"] == retargeted["path"]["path_id"]
    assert path_snapshot["duration_seconds"] == retargeted_duration


def test_motion_snapshot_and_position_trace_schema_order_remain_compatible() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=10_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=1.0,
    )
    runtime.set_target(1, 1.0, now=1.0)
    setpoint = runtime.step(0.01, now=1.01)[0]
    runtime.mark_sent(setpoint, sent_at=1.01, write_duration_ms=0.25)
    runtime.record_speed_readback_error(
        1,
        error="CanTimeout: speed read",
        now=1.015,
        request_started_at=1.01,
    )
    runtime.record_motion_encoder_readback_error(
        1,
        error="CanTimeout: encoder read",
        now=1.015,
    )

    snapshot = runtime.snapshot(now=1.02)
    trace = runtime.trace_snapshot(1)
    speed_trace = runtime.speed_trace_snapshot(1)
    encoder_trace = runtime.encoder_trace_snapshot(1)

    assert tuple(snapshot) == (
        "status",
        "controller",
        "requested_update_rate_hz",
        "supported_update_rates_hz",
        "coordinated_path",
        "axis_coordinates",
        "axes",
    )
    assert tuple(snapshot["axes"]["1"]) == (
        "node_id",
        "mode",
        "state",
        "reference_captured",
        "reference_coordinate_counts",
        "position_range_degrees",
        "gear_reduction_ratio_motor_rev_per_platform_rev",
        "motor_subdivision",
        "f5_speed_command_scale",
        "max_velocity_degrees_per_second",
        "max_acceleration_degrees_per_second_squared",
        "max_jerk_degrees_per_second_cubed",
        "f5_speed_limit_rpm",
        "f5_speed_command_value",
        "f5_effective_speed_limit_motor_rpm",
        "f5_effective_speed_limit_degrees_per_second",
        "f5_acceleration_parameter",
        "target_degrees",
        "tracking_error_degrees",
        "position_accuracy_within_tolerance",
        "tracking_speed_degrees_per_second",
        "tracking_samples",
        "stationary_feedback_samples",
        "endpoint_correction_count",
        "endpoint_correction_attempts",
        "endpoint_correction_last_error_degrees",
        "feedback_age_seconds",
        "planned_position_degrees",
        "planned_velocity_degrees_per_second",
        "planned_acceleration_degrees_per_second_squared",
        "planned_jerk_degrees_per_second_cubed",
        "trajectory_remaining_seconds",
        "planned_peak_velocity_degrees_per_second",
        "planned_peak_acceleration_degrees_per_second_squared",
        "planned_peak_jerk_degrees_per_second_cubed",
        "velocity_cap_reached",
        "observed_peak_velocity_degrees_per_second",
        "last_sent_coordinate_counts",
        "last_send_age_seconds",
        "last_can_write_age_seconds",
        "command_count",
        "successful_f5_write_count",
        "due_tick_count",
        "trace_sequence",
        "trace_dropped_samples",
        "measured_update_rate_hz",
        "position_update_rate_hz",
        "update_interval_ms",
        "can_write_duration_ms",
        "can_update_timing_sample_count",
        "can_update_timing_status",
        "scheduled_tick_count",
        "deadline_miss_ratio",
        "command_loss_ratio",
        "busy_tick_count",
        "missed_deadline_count",
        "f5_write_error_count",
        "stale_generation_write_count",
        "encoder_feedback_sequence",
        "encoder_feedback_dropped_samples",
        "write_error",
    )
    assert tuple(trace) == (
        "node_id",
        "first_available_sequence",
        "latest_sequence",
        "dropped_samples",
        "samples",
    )
    assert tuple(trace["samples"][0])[:12] == (
        "sequence",
        "monotonic",
        "can_write_duration_ms",
        "generation",
        "target_coordinate_counts",
        "speed_limit_rpm",
        "acceleration",
        "position_degrees",
        "velocity_degrees_per_second",
        "planned_acceleration_degrees_per_second_squared",
        "planned_jerk_degrees_per_second_cubed",
        "mode",
    )
    assert trace["samples"][0]["write_status"] == "success"
    assert tuple(speed_trace) == (
        "node_id",
        "first_available_sequence",
        "latest_sequence",
        "dropped_samples",
        "samples",
        "sample_source",
    )
    assert speed_trace["sample_source"] == "SERVO42D 0x32 speed readback"
    assert tuple(speed_trace["samples"][0]) == (
        "sequence",
        "monotonic",
        "status",
        "error",
        "request_started_monotonic",
        "request_round_trip_seconds",
        "velocity_degrees_per_second",
    )
    assert tuple(encoder_trace) == (
        "node_id",
        "first_available_sequence",
        "latest_sequence",
        "dropped_samples",
        "samples",
        "sample_source",
    )
    assert encoder_trace["sample_source"] == (
        "SERVO42D 0x31 trajectory/settle readback and 0x35 raw encoder telemetry; "
        "only 0x31 confirms endpoint settling"
    )
    assert tuple(encoder_trace["samples"][0]) == (
        "sequence",
        "sample_kind",
        "status",
        "monotonic",
        "error",
    )


@pytest.mark.parametrize(
    ("before_power_off", "shown_before", "shown_after"),
    [
        ("completed", "complete", "complete"),
        ("cancelled", "cancelled", "cancelled"),
        ("faulted", "fault", "fault"),
        ("running", "running", "power_off"),
        ("stopping", "stopping", "power_off"),
        ("settling", "awaiting_encoder_settle", "power_off"),
    ],
)
def test_a_power_off_keeps_the_end_a_path_had_and_ends_an_unfinished_one(
    before_power_off: str, shown_before: str, shown_after: str
) -> None:
    runtime = _referenced_runtime()
    path_id = runtime.set_waypoints([{1: 10.0, 2: 5.0}], now=0.0)["path"]["path_id"]
    now = 0.0
    for _ in range(20):
        now += runtime.update_period_seconds
        runtime.step(runtime.update_period_seconds, now=now)
    if before_power_off == "faulted":
        runtime.fail(1, "drive did not answer")
    if before_power_off in {"cancelled", "stopping"}:
        runtime.request_stop(1, now=now)
    if before_power_off in {"completed", "cancelled", "settling"}:
        coordinates, now = _run_to_endpoint(runtime, now=now)
        if before_power_off != "settling":
            _confirm_settled(runtime, coordinates, now=now)
    before = runtime.snapshot()["coordinated_path"]
    assert before["state"] == shown_before

    for _ in range(2):  # a second power-off finds the same path, already ended
        runtime.deactivate_all()
        after = runtime.snapshot()["coordinated_path"]
        assert after == before | {"state": shown_after}
        assert after["path_id"] == path_id


def test_a_new_reference_forgets_the_path_flown_from_the_old_one() -> None:
    runtime = _referenced_runtime()
    runtime.set_waypoints([{1: 10.0, 2: 5.0}], now=0.0)
    runtime.fail(1, "drive did not answer")
    with pytest.raises(ValueError, match="cannot capture"):
        runtime.capture_reference(1, coordinate_counts=0, speed_rpm=0, now=0.1)
    assert runtime.snapshot()["coordinated_path"]["state"] == "fault"

    runtime.deactivate_all()
    assert runtime.snapshot()["coordinated_path"]["state"] == "fault"
    runtime.capture_reference(1, coordinate_counts=0, speed_rpm=0, now=0.2)
    assert runtime.snapshot()["coordinated_path"] is None


def test_a_path_gets_one_end_whatever_happens_to_it_afterwards() -> None:
    runtime = _referenced_runtime()
    path_id = runtime.set_waypoints([{1: 10.0, 2: 5.0}], now=1.0)["path"]["path_id"]
    coordinates, now = _run_to_endpoint(runtime, now=1.0)
    assert runtime.take_path_ends() == [] and not runtime.has_path_ends  # the endpoint is not confirmed yet
    now = _confirm_settled(runtime, coordinates, now=now)
    assert runtime.has_path_ends

    runtime.request_stop(1, now=now)
    runtime.fail(1, "drive did not answer", now=now)
    runtime.deactivate_all(ended_by="api", now=now)
    (end,) = runtime.take_path_ends()
    assert (end.path_id, end.axes, end.outcome, end.reason) == (path_id, (1, 2), "reached", "endpoint_confirmed_by_encoder")
    assert (end.ended_by, end.error) == (None, None)
    assert end.final_encoder_position_deg == {1: pytest.approx(10.0, abs=0.05), 2: pytest.approx(5.0, abs=0.05)}
    assert end.elapsed_seconds == pytest.approx(now - 1.0, abs=0.3)  # the barrier closes within these readbacks
    assert runtime.take_path_ends() == []


def test_the_first_thing_that_ends_a_path_is_the_one_on_record() -> None:
    runtime = _referenced_runtime()
    runtime.set_waypoints([{1: 10.0, 2: 5.0}], now=0.0)
    runtime.step(0.01, now=0.01)
    runtime.request_stop(1, now=0.02, requested_by="operator_panel")
    assert not runtime.has_path_ends  # asked to stop, not standing yet
    for node_id in (1, 2):  # the loop faults a path one axis at a time
        runtime.fail(node_id, "drive did not answer", reason="can_position_update_failed", now=0.03)
    runtime.request_stop(1, now=0.04, requested_by="operator_panel")
    runtime.deactivate_all(ended_by="api", now=0.05)
    (end,) = runtime.take_path_ends()
    assert (end.outcome, end.reason, end.error) == ("faulted", "can_position_update_failed", "drive did not answer")
    assert (end.elapsed_seconds, end.final_encoder_position_deg) == (0.03, {})


def test_an_axis_that_faults_by_itself_ends_the_path_while_the_other_still_moves(monkeypatch: pytest.MonkeyPatch) -> None:
    runtime = _referenced_runtime()
    path_id = runtime.set_waypoints([{1: 10.0, 2: 5.0}], now=0.0)["path"]["path_id"]
    _force_axis_f5_coordinate_out_of_range(monkeypatch, 1)
    runtime.step(0.01, now=0.01)
    assert (runtime.state_for_axis(1), runtime.state_for_axis(2)) == ("fault", "moving")
    (end,) = runtime.take_path_ends()
    assert (end.path_id, end.outcome, end.reason) == (path_id, "faulted", "axis_faulted")
    assert "24-bit" in (end.error or "")
    assert runtime.snapshot()["coordinated_path"]["state"] == "fault"


def test_an_axis_that_faults_while_the_path_stops_ends_the_path(monkeypatch: pytest.MonkeyPatch) -> None:
    runtime = _referenced_runtime()
    runtime.set_waypoints([{1: 10.0, 2: 5.0}], now=0.0)
    for tick in range(1, 60):
        runtime.step(0.01, now=tick * 0.01)
    runtime.request_stop(1, now=0.6)
    _force_axis_f5_coordinate_out_of_range(monkeypatch, 2)
    runtime.step(0.01, now=0.61)
    assert (runtime.state_for_axis(1), runtime.state_for_axis(2)) == ("stopping", "fault")
    (end,) = runtime.take_path_ends()
    assert (end.outcome, end.reason) == ("faulted", "axis_faulted")


def test_a_refused_replacement_leaves_the_running_path_open() -> None:
    runtime = _referenced_runtime()
    path_id = runtime.set_waypoints([{1: 10.0, 2: 5.0}], now=0.0)["path"]["path_id"]
    runtime.step(0.01, now=0.01)
    with pytest.raises(ValueError):
        runtime.retarget_latest_pose({1: 500.0, 2: 5.0}, now=0.02)
    assert not runtime.has_path_ends
    assert runtime.snapshot()["coordinated_path"]["path_id"] == path_id


def test_a_release_before_the_endpoint_was_confirmed_is_a_stop_not_an_arrival() -> None:
    runtime = _referenced_runtime()
    path_id = runtime.set_waypoints([{1: 10.0, 2: 5.0}], now=0.0)["path"]["path_id"]
    coordinates, now = _run_to_endpoint(runtime, now=0.0)
    short = {node_id: round(counts * 0.7) for node_id, counts in coordinates.items()}  # standing still, far from the target
    now = _confirm_settled(runtime, short, now=now)
    assert not runtime.has_path_ends

    released = runtime.release_reference(1, now=now, requested_by="operator_panel")
    assert (released["released"], released["path_id"]) == (True, path_id)
    assert runtime.release_reference(2, now=now)["path_id"] == path_id
    (end,) = runtime.take_path_ends()
    assert (end.outcome, end.reason, end.ended_by) == ("stopped", "released_before_endpoint_was_confirmed", "operator_panel")
    assert end.final_encoder_position_deg == {1: pytest.approx(7.0, abs=0.05), 2: pytest.approx(3.5, abs=0.05)}
    assert runtime.snapshot()["coordinated_path"]["state"] == "cancelled"


def test_a_stop_or_release_names_only_the_path_that_moved_the_axis() -> None:
    runtime = _referenced_runtime()
    path_id = runtime.set_waypoints([{1: 10.0, 2: 5.0}], now=0.0)["path"]["path_id"]
    assert runtime.request_stop(1, now=0.0)["path_id"] == path_id
    assert runtime.fail(2, "drive did not answer", now=0.1) == path_id
    runtime.deactivate_all(now=0.2)
    runtime.capture_reference(1, coordinate_counts=0, speed_rpm=0, now=0.3)
    runtime.set_target(1, 1.0, now=0.3)
    assert "path_id" not in runtime.request_stop(1, now=0.4)
    assert runtime.release_reference(1, now=0.4)["path_id"] is None
    assert runtime.fail(1, "drive did not answer", now=0.5) is None


@pytest.mark.parametrize(
    ("readbacks", "known"),
    [(0, {}), (1, {}), (2, {1: pytest.approx(10.0, abs=0.05)})],  # one readback alone cannot show that the axis stands still
)
def test_the_final_position_is_only_what_the_encoder_read_standing_still(readbacks: int, known: dict[int, object]) -> None:
    runtime = _referenced_runtime()
    runtime.set_waypoints([{1: 10.0, 2: 5.0}], now=0.0)
    coordinates, now = _run_to_endpoint(runtime, now=0.0)
    for _ in range(readbacks):  # pan alone answers, so the path stays open
        now += 0.1
        runtime.update_feedback(1, coordinate_counts=coordinates[1], speed_rpm=0, now=now)
    runtime.deactivate_all(now=now)
    (end,) = runtime.take_path_ends()
    assert (end.outcome, end.final_encoder_position_deg) == ("power_off", known)
