from __future__ import annotations

import math

import pytest

from gimbalctl.encoder_feedback import EncoderSample
from gimbalctl.gimbal_can import CanFrame
from gimbalctl.motion_trace import PositionWriteAttempt
from gimbalctl.motion_runtime import (
    MAX_CONFIGURABLE_POSITION_SPEED_DPS,
    MotionAxisProfile,
    PositionSetpoint,
    PAN_F5_SPEED_COMMAND_SCALE,
    POSITION_F5_ACCELERATION,
    POSITION_TRACKING_TOLERANCE_DEGREES,
    POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES,
    POSITION_UPDATE_PERIOD_SECONDS,
    POSITION_UPDATE_RATE_HZ,
    PlannedMotionRuntime,
    TILT_F5_SPEED_COMMAND_SCALE,
    _positive_limit_from_environment,
)
from gimbalctl.motion_types import MotionMode


def _raw_encoder_sample(
    *,
    sequence: int,
    raw_counts: int,
    received_at: float,
    source: str,
) -> EncoderSample:
    return EncoderSample(
        axis=1,
        node_id=1,
        sequence=sequence,
        raw_counts=raw_counts,
        received_at_utc=received_at,
        received_at_monotonic=received_at,
        source=source,
        request_sequence=None,
        period_seconds=None,
        raw_frame=CanFrame(1, bytes(8)),
    )


def _force_axis_f5_coordinate_out_of_range(
    monkeypatch: pytest.MonkeyPatch,
    node_id: int,
) -> None:
    original = MotionAxisProfile.target_coordinate

    def target_coordinate(
        profile: MotionAxisProfile,
        reference_counts: int,
        position_deg: float,
    ) -> int:
        if profile.node_id == node_id:
            return 1 << 23
        return original(profile, reference_counts, position_deg)

    monkeypatch.setattr(MotionAxisProfile, "target_coordinate", target_coordinate)


def test_position_control_uses_can_verified_update_target() -> None:
    assert POSITION_UPDATE_RATE_HZ == 100
    assert POSITION_UPDATE_PERIOD_SECONDS == pytest.approx(0.01)


def test_environment_velocity_caps_share_the_api_960_degree_per_second_ceiling(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv("GIMBAL_PAN_MAX_VELOCITY_DPS", "960")
    assert _positive_limit_from_environment(
        "GIMBAL_PAN_MAX_VELOCITY_DPS",
        15.0,
        maximum=MAX_CONFIGURABLE_POSITION_SPEED_DPS,
    ) == MAX_CONFIGURABLE_POSITION_SPEED_DPS

    monkeypatch.setenv("GIMBAL_PAN_MAX_VELOCITY_DPS", "1000")
    with pytest.raises(ValueError, match="must not exceed 960"):
        _positive_limit_from_environment(
            "GIMBAL_PAN_MAX_VELOCITY_DPS",
            15.0,
            maximum=MAX_CONFIGURABLE_POSITION_SPEED_DPS,
        )


def test_position_update_rate_is_selectable_only_while_idle() -> None:
    runtime = PlannedMotionRuntime()
    assert runtime.snapshot()["requested_update_rate_hz"] == 100
    changed = runtime.set_update_rate(500)
    assert changed["requested_update_rate_hz"] == 500
    assert runtime.update_period_seconds == pytest.approx(0.002)
    for rate in (300, 400):
        changed = runtime.set_update_rate(rate)
        assert changed["requested_update_rate_hz"] == rate
        assert runtime.update_period_seconds == pytest.approx(1.0 / rate)
    for unsupported in (250, 1000, 3750):
        with pytest.raises(ValueError, match="one of 100, 200, 300, 400, 500"):
            runtime.set_update_rate(unsupported)

    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-30,
            maximum_angle_deg=30,
            now=0.0,
        )
    runtime.set_waypoints([{1: 5.0, 2: 10.0}])
    with pytest.raises(ValueError, match="both axes are idle"):
        runtime.set_update_rate(100)


def test_velocity_cap_changes_per_axis_and_release_restores_configured_baseline() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    updated = runtime.set_velocity_cap(1, 120.0)
    assert updated["previous_max_velocity_dps"] == 15.0
    assert updated["max_velocity_dps"] == 120.0
    assert runtime.snapshot()["axes"]["1"]["max_velocity_degrees_per_second"] == 120.0
    assert runtime.snapshot()["axes"]["1"]["f5_speed_limit_rpm"] == 116
    assert runtime.snapshot()["axes"]["1"]["f5_speed_command_scale"] == PAN_F5_SPEED_COMMAND_SCALE
    assert runtime.snapshot()["axes"]["2"]["max_velocity_degrees_per_second"] == 15.0
    assert runtime.snapshot()["axes"]["2"]["motor_subdivision"] == 16
    assert runtime.snapshot()["axes"]["2"]["f5_speed_limit_rpm"] == 9
    assert runtime.snapshot()["axes"]["2"]["f5_speed_command_scale"] == TILT_F5_SPEED_COMMAND_SCALE

    released = runtime.release_reference(1, now=0.1)
    assert released["released"] is True
    assert runtime.snapshot()["axes"]["1"]["max_velocity_degrees_per_second"] == 15.0
    assert runtime.snapshot()["axes"]["1"]["f5_speed_command_scale"] == PAN_F5_SPEED_COMMAND_SCALE


@pytest.mark.parametrize(
    ("node_id", "gear_ratio", "motor_subdivision", "speed_scale"),
    [
        (1, 6.0, 16, PAN_F5_SPEED_COMMAND_SCALE),
        (2, 4.0, 12, TILT_F5_SPEED_COMMAND_SCALE),
    ],
)
def test_f5_integer_speed_limit_accounts_for_drive_subdivision(
    node_id: int,
    gear_ratio: float,
    motor_subdivision: int,
    speed_scale: float,
) -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        node_id,
        coordinate_counts=0,
        speed_rpm=0,
        motor_subdivision=motor_subdivision,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    for cap_dps in (15.0, 30.0, 60.0, 120.0, 240.0, 480.0, 960.0, 17.6):
        result = runtime.set_velocity_cap(node_id, cap_dps)
        speed_command_value = result["f5_speed_command_value"]
        platform_limit_dps = speed_command_value * 16 / motor_subdivision * 6.0 / gear_ratio
        expected_command_value = int(
            cap_dps * gear_ratio * motor_subdivision / 96.0 * speed_scale + 1e-9
        )

        assert result["motor_subdivision"] == motor_subdivision
        assert result["f5_speed_command_scale"] == speed_scale
        assert speed_command_value == expected_command_value
        assert result["f5_speed_limit_rpm"] == speed_command_value
        assert platform_limit_dps <= cap_dps * speed_scale + 1e-9
        if node_id == 1 and cap_dps == 15.0:
            assert speed_command_value == 14
            assert platform_limit_dps == 14.0
        if node_id == 2 and cap_dps == 15.0:
            assert speed_command_value == 7
            assert platform_limit_dps == 14.0
        if node_id == 2 and cap_dps == 30.0:
            assert speed_command_value == expected_command_value == 14
            assert platform_limit_dps == 28.0


def test_tilt_30_dps_cap_maps_to_exact_drive_speed_field() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        2,
        coordinate_counts=0,
        speed_rpm=0,
        motor_subdivision=16,
        minimum_angle_deg=-180,
        maximum_angle_deg=180,
        now=0.0,
    )

    result = runtime.set_velocity_cap(2, 30.0, f5_speed_command_scale=1.0)

    assert result["f5_speed_command_scale"] == 1.0
    assert result["f5_speed_limit_rpm"] == 20
    assert result["f5_effective_speed_limit_degrees_per_second"] == 30.0


def test_pan_30_dps_cap_maps_to_exact_drive_speed_field() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        motor_subdivision=16,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    result = runtime.set_velocity_cap(1, 30.0, f5_speed_command_scale=1.0)

    assert result["f5_speed_command_scale"] == 1.0
    assert result["f5_speed_limit_rpm"] == 30
    assert result["f5_effective_speed_limit_degrees_per_second"] == 30.0


def test_pan_30_dps_explicit_scale_selects_29_rpm_drive_field() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        motor_subdivision=16,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    result = runtime.set_velocity_cap(1, 30.0, f5_speed_command_scale=0.966667)

    assert result["f5_speed_command_scale"] == 0.966667
    assert result["f5_speed_limit_rpm"] == 29
    assert result["f5_effective_speed_limit_degrees_per_second"] == 29.0


def test_experiment_f5_scale_is_explicit_and_reference_release_restores_panel_default() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )

    result = runtime.set_velocity_cap(1, 30.0, f5_speed_command_scale=1.0)
    assert result["f5_speed_limit_rpm"] == 30
    assert runtime.snapshot()["axes"]["1"]["f5_speed_command_scale"] == 1.0

    released = runtime.release_reference(1, now=0.1)
    assert released["released"] is True
    assert runtime.snapshot()["axes"]["1"]["f5_speed_command_scale"] == PAN_F5_SPEED_COMMAND_SCALE


def test_velocity_cap_below_drive_speed_resolution_is_rejected_without_mutation() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        2,
        coordinate_counts=0,
        speed_rpm=0,
        motor_subdivision=12,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
    )

    with pytest.raises(ValueError, match="minimum safe F5 speed-field resolution"):
        runtime.set_velocity_cap(2, 1.0)

    assert runtime.snapshot()["axes"]["2"]["max_velocity_degrees_per_second"] == 15.0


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


def test_raw_encoder_telemetry_preserves_rx_metadata_and_rejects_duplicate_or_reordered_samples() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=10_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 10.0, now=0.0)
    runtime.step(0.01, now=0.01)
    counts_per_degree = runtime._axes[1].profile.position_counts_per_platform_degree
    first_count = 20_000

    first = _raw_encoder_sample(
        sequence=1,
        raw_counts=first_count,
        received_at=0.02,
        source="poll",
    )
    second = _raw_encoder_sample(
        sequence=2,
        raw_counts=first_count + round(counts_per_degree * 0.5),
        received_at=0.12,
        source="auto_return",
    )
    runtime.record_motion_encoder_telemetry(1, first, stream_generation=7)
    runtime.record_motion_encoder_telemetry(1, second, stream_generation=7)

    assert runtime.record_motion_encoder_telemetry(1, second, stream_generation=7) is None
    assert runtime.record_motion_encoder_telemetry(
        1,
        _raw_encoder_sample(
            sequence=1,
            raw_counts=first_count + 100,
            received_at=0.13,
            source="poll",
        ),
        stream_generation=7,
    ) is None
    assert runtime.record_motion_encoder_telemetry(
        1,
        _raw_encoder_sample(
            sequence=2,
            raw_counts=first_count + 100,
            received_at=0.13,
            source="poll",
        ),
        stream_generation=7,
    ) is None
    assert runtime.record_motion_encoder_telemetry(
        1,
        _raw_encoder_sample(
            sequence=3,
            raw_counts=first_count + 200,
            received_at=0.11,
            source="auto_return",
        ),
        stream_generation=7,
    ) is None

    accepted = _raw_encoder_sample(
        sequence=4,
        raw_counts=first_count + round(counts_per_degree * 1.5),
        received_at=0.22,
        source="auto_return",
    )
    runtime.record_motion_encoder_telemetry(1, accepted, stream_generation=7)
    trace = runtime.encoder_trace_snapshot(1)
    rows = [row for row in trace["samples"] if row["sample_kind"] == "raw_encoder_0x35_telemetry"]

    assert [row["source_sequence"] for row in rows] == [1, 2, 4]
    assert [row["source"] for row in rows] == ["poll", "auto_return", "auto_return"]
    assert [row["received_at_monotonic_seconds"] for row in rows] == [0.02, 0.12, 0.22]
    assert rows[1]["monotonic"] == 0.12
    assert rows[1]["encoder_velocity_degrees_per_second"] == pytest.approx(5.0, abs=0.05)
    assert rows[2]["encoder_velocity_degrees_per_second"] == pytest.approx(10.0, abs=0.05)
    assert all(row["position_metrics_available"] is False for row in rows)
    assert all(row["planner_feedback"] is False for row in rows)
    assert all("tracking_error_degrees" not in row for row in rows)
    assert all("planned_velocity_degrees_per_second" not in row for row in rows)
    assert all("velocity_error_degrees_per_second" not in row for row in rows)
    assert all("target_degrees" not in row for row in rows)
    assert runtime.snapshot(now=0.23)["axes"]["1"]["state"] == "moving"

    restarted_owner_sample = _raw_encoder_sample(
        sequence=1,
        raw_counts=first_count + round(counts_per_degree * 1.6),
        received_at=0.32,
        source="poll",
    )
    runtime.record_motion_encoder_telemetry(1, restarted_owner_sample, stream_generation=8)
    restarted = [
        row
        for row in runtime.encoder_trace_snapshot(1)["samples"]
        if row["sample_kind"] == "raw_encoder_0x35_telemetry"
    ][-1]
    assert restarted["source_sequence"] == 1
    assert restarted["stream_generation"] == 8
    assert restarted["encoder_velocity_degrees_per_second"] is None


def test_raw_encoder_telemetry_reports_receive_observation_times_and_backlog_age() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=10_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 5.0, now=0.0)
    runtime.step(0.01, now=0.01)

    result = runtime.record_motion_encoder_telemetry(
        1,
        _raw_encoder_sample(
            sequence=1,
            raw_counts=123_456,
            received_at=10.0,
            source="poll",
        ),
        stream_generation=1,
        observed_at_monotonic=12.5,
    )
    assert result is not None
    row = next(
        row
        for row in runtime.encoder_trace_snapshot(1)["samples"]
        if row["sample_kind"] == "raw_encoder_0x35_telemetry"
    )
    assert row["monotonic"] == row["received_at_monotonic_seconds"] == 10.0
    assert row["observed_at_monotonic_seconds"] == 12.5
    assert row["sample_age_seconds"] == 2.5
    assert row["sample_age_seconds"] >= 0


@pytest.mark.parametrize("source", ["poll", "auto_return"])
def test_poll_and_auto_return_samples_share_raw_encoder_velocity_semantics(source: str) -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=10_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    runtime.set_target(1, 5.0, now=0.0)
    runtime.step(0.01, now=0.01)
    counts_per_degree = runtime._axes[1].profile.position_counts_per_platform_degree

    for sequence, (raw_counts, received_at) in enumerate(
        ((40_000, 0.02), (40_000 + round(counts_per_degree * 0.4), 0.12)),
        start=1,
    ):
        runtime.record_motion_encoder_telemetry(
            1,
            _raw_encoder_sample(
                sequence=sequence,
                raw_counts=raw_counts,
                received_at=received_at,
                source=source,
            ),
            stream_generation=1,
        )

    rows = [
        row
        for row in runtime.encoder_trace_snapshot(1)["samples"]
        if row["sample_kind"] == "raw_encoder_0x35_telemetry"
    ]
    assert len(rows) == 2
    assert all(row["source"] == source for row in rows)
    assert rows[-1]["encoder_velocity_degrees_per_second"] == pytest.approx(4.0, abs=0.05)
    assert rows[-1]["position_metrics_available"] is False


def test_settle_stationarity_uses_immediately_previous_trace_row_after_read_error() -> None:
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
    runtime.record_motion_encoder_readback(
        1,
        coordinate_counts=setpoint.target_coordinate_counts,
        now=0.04,
    )
    runtime.record_motion_encoder_readback_error(
        1,
        error="CanTimeout: intervening encoder sample missed",
        now=0.05,
    )

    state = runtime.update_feedback(
        1,
        coordinate_counts=setpoint.target_coordinate_counts,
        speed_rpm=0,
        now=0.1,
    )

    assert state["stationary_feedback_samples"] == 0
    assert state["tracking_samples"] == 1
    encoder_trace = runtime.encoder_trace_snapshot(1)
    assert [sample["status"] for sample in encoder_trace["samples"]] == [
        "ok",
        "read_error",
        "ok",
    ]


def test_motion_encoder_trace_derives_continuous_velocity_and_preserves_errors() -> None:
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
    runtime.step(0.01, now=0.01)
    first = runtime.record_motion_encoder_readback(
        1,
        coordinate_counts=0,
        now=0.02,
    )
    counts_per_degree = runtime._axes[1].profile.position_counts_per_platform_degree
    runtime.record_motion_encoder_readback_error(
        1,
        error="CanTimeout: skipped velocity sample",
        now=0.025,
    )
    runtime.step(0.01, now=0.03)
    runtime.record_motion_encoder_readback(
        1,
        coordinate_counts=round(counts_per_degree * 0.3),
        now=0.03,
    )
    runtime.record_motion_encoder_readback_error(
        1,
        error="CanTimeout: no encoder response",
        now=0.04,
    )

    trace = runtime.encoder_trace_snapshot(1)
    assert first["encoder_feedback_sequence"] == 1
    assert trace["latest_sequence"] == 4
    assert trace["samples"][1]["status"] == "read_error"
    assert trace["samples"][2]["sample_kind"] == "motion_encoder"
    assert trace["samples"][2]["encoder_velocity_degrees_per_second"] == pytest.approx(
        30.0,
        abs=0.05,
    )
    assert trace["samples"][2]["encoder_velocity_radians_per_second"] == pytest.approx(
        30.0 * math.pi / 180.0,
        abs=1e-3,
    )
    assert trace["samples"][2]["velocity_error_degrees_per_second"] is not None
    assert trace["samples"][3]["status"] == "read_error"
    assert tuple(trace["samples"][2]) == (
        "sequence",
        "sample_kind",
        "status",
        "monotonic",
        "coordinate_counts",
        "relative_position_degrees",
        "tracking_error_degrees",
        "planned_position_degrees",
        "planned_velocity_degrees_per_second",
        "planned_velocity_radians_per_second",
        "encoder_velocity_degrees_per_second",
        "encoder_velocity_radians_per_second",
        "velocity_error_degrees_per_second",
        "sample_interval_seconds",
        "target_degrees",
        "endpoint_correction_count",
    )


def test_capture_uses_axis_specific_scales_and_bounded_relative_limits() -> None:
    runtime = PlannedMotionRuntime()

    pan = runtime.capture_reference(
        1,
        coordinate_counts=100_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=45,
        now=1.0,
    )
    tilt = runtime.capture_reference(
        2,
        coordinate_counts=200_000,
        speed_rpm=0,
        minimum_angle_deg=-180,
        maximum_angle_deg=360,
        now=1.0,
    )

    assert pan["mode"] == "planned_position"
    assert pan["position_range_degrees"] == {"minimum": -30.0, "maximum": 45.0}
    assert pan["gear_reduction_ratio_motor_rev_per_platform_rev"] == 6.0
    assert tilt["position_range_degrees"] == {"minimum": -180.0, "maximum": 360.0}
    assert tilt["gear_reduction_ratio_motor_rev_per_platform_rev"] == 4.0


def test_tilt_without_requested_limits_uses_full_signed_f5_range() -> None:
    runtime = PlannedMotionRuntime()
    captured_counts = 125_000

    tilt = runtime.capture_reference(
        2,
        coordinate_counts=captured_counts,
        speed_rpm=0,
        now=1.0,
    )

    limits = tilt["position_range_degrees"]
    assert limits["minimum"] < -40_000
    assert limits["maximum"] > 40_000
    assert tilt["gear_reduction_ratio_motor_rev_per_platform_rev"] == 4.0
    assert -(1 << 23) < runtime._axes[2].profile.target_coordinate(captured_counts, limits["minimum"]) < (1 << 23)
    assert -(1 << 23) < runtime._axes[2].profile.target_coordinate(captured_counts, limits["maximum"]) < (1 << 23)


def test_capture_rejects_ranges_outside_envelope_or_f5_coordinate() -> None:
    runtime = PlannedMotionRuntime()
    with pytest.raises(ValueError, match="configured axis envelope"):
        runtime.capture_reference(
            1,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-91,
            maximum_angle_deg=45,
            now=1.0,
        )

    with pytest.raises(ValueError, match="signed 24-bit F5"):
        runtime.capture_reference(
            2,
            coordinate_counts=(1 << 23) - 100,
            speed_rpm=0,
            minimum_angle_deg=-1,
            maximum_angle_deg=1,
            now=1.0,
        )


def test_profile_coordinate_adapter_preserves_signed_48_bit_encoder_reference() -> None:
    runtime = PlannedMotionRuntime()
    profile = runtime._axes[1].profile
    reference_counts = (1 << 47) - 1

    assert profile.target_coordinate(reference_counts, 0.0) == reference_counts
    assert profile.coordinate_degrees(reference_counts - 1, reference_counts) == pytest.approx(
        -1 / profile.position_counts_per_platform_degree
    )
    assert not profile.coordinate_is_representable(reference_counts)


def test_waypoint_coordinate_admission_preserves_error_and_does_not_start_path(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    runtime = PlannedMotionRuntime()
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-30,
            maximum_angle_deg=30,
            now=0.0,
        )
    generations = {node_id: runtime._axes[node_id].generation for node_id in (1, 2)}
    _force_axis_f5_coordinate_out_of_range(monkeypatch, node_id=1)

    with pytest.raises(
        ValueError,
        match="waypoint for axis 1 exceeds the signed 24-bit F5 coordinate range",
    ):
        runtime.set_waypoints([{1: 5.0, 2: 5.0}], now=0.0)

    assert runtime.snapshot(now=0.0)["coordinated_path"] is None
    assert {node_id: runtime._axes[node_id].generation for node_id in (1, 2)} == generations


def test_latest_wins_coordinate_admission_preserves_error_and_active_path(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    runtime = PlannedMotionRuntime()
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-30,
            maximum_angle_deg=30,
            now=0.0,
        )
    runtime.set_waypoints([{1: 10.0, 2: 10.0}], now=0.0)
    active_path = runtime.snapshot(now=0.0)["coordinated_path"]
    generations = {node_id: runtime._axes[node_id].generation for node_id in (1, 2)}
    _force_axis_f5_coordinate_out_of_range(monkeypatch, node_id=1)

    with pytest.raises(
        ValueError,
        match="latest-wins target for axis 1 exceeds the signed 24-bit F5 coordinate range",
    ):
        runtime.set_waypoints([{1: 15.0, 2: 12.0}], now=0.1)

    assert runtime.snapshot(now=0.1)["coordinated_path"] == active_path
    assert {node_id: runtime._axes[node_id].generation for node_id in (1, 2)} == generations


@pytest.mark.parametrize("coordinated", [False, True])
def test_f5_coordinate_tick_fault_preserves_error_and_generation(
    monkeypatch: pytest.MonkeyPatch,
    coordinated: bool,
) -> None:
    runtime = PlannedMotionRuntime()
    axis_ids = (1, 2) if coordinated else (1,)
    for node_id in axis_ids:
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-30,
            maximum_angle_deg=30,
            now=0.0,
        )
    if coordinated:
        runtime.set_waypoints([{1: 10.0, 2: 10.0}], now=0.0)
    else:
        runtime.set_target(1, 10.0, now=0.0)
    generation = runtime._axes[1].generation
    _force_axis_f5_coordinate_out_of_range(monkeypatch, node_id=1)

    setpoints = runtime.step(0.01, now=0.01)

    assert all(setpoint.node_id != 1 for setpoint in setpoints)
    assert runtime._axes[1].state == "fault"
    assert runtime._axes[1].generation == generation + 1
    assert runtime._axes[1].write_error == "F5 target exceeds the signed 24-bit coordinate range"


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


@pytest.mark.parametrize(
    ("encoder_residual_counts", "expected_state", "accuracy_within_tolerance"),
    [
        (46, "settled", True),
        (59, "settled", False),
        (70, "settled", False),
        (4_000, "settling", False),
    ],
)
def test_settling_tolerance_accepts_or_corrects_static_encoder_residual(
    encoder_residual_counts: int,
    expected_state: str,
    accuracy_within_tolerance: bool,
) -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=30,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )
    runtime.set_target(1, -4.5, now=0.0)

    now = 0.0
    for _ in range(2_000):
        now += 0.01
        runtime.step(0.01, now=now)
        if runtime.state_for_axis(1) == "settling":
            break
    assert runtime.state_for_axis(1) == "settling"
    target_counts = runtime.hold_setpoint(1).target_coordinate_counts

    for index in range(4):
        state = runtime.update_feedback(
            1,
            coordinate_counts=target_counts + encoder_residual_counts,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
        )

    expected_error = -encoder_residual_counts / runtime._axes[1].profile.position_counts_per_platform_degree
    assert POSITION_TRACKING_TOLERANCE_DEGREES == 0.20
    assert POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES == 0.35
    assert state["tracking_error_degrees"] == pytest.approx(expected_error)
    assert state["state"] == expected_state
    assert state["position_accuracy_within_tolerance"] is accuracy_within_tolerance
    if encoder_residual_counts == 100:
        assert state["endpoint_correction_count"] == 1
        assert state["endpoint_correction_last_error_degrees"] == pytest.approx(
            expected_error, abs=1e-6
        )


def test_endpoint_correction_replans_from_encoder_and_settles_on_target() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=30,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )
    runtime.set_target(1, -4.5, now=0.0)

    now = 0.0
    for _ in range(2_000):
        now += 0.01
        runtime.step(0.01, now=now)
        if runtime.state_for_axis(1) == "settling":
            break
    assert runtime.state_for_axis(1) == "settling"
    target_counts = runtime.hold_setpoint(1).target_coordinate_counts
    residual_counts = target_counts + 100

    for index in range(4):
        state = runtime.update_feedback(
            1,
            coordinate_counts=residual_counts,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
        )
    assert state["state"] == "moving"
    assert state["endpoint_correction_count"] == 1
    correction_sample = runtime.encoder_trace_snapshot(1, after_sequence=3, limit=1)[
        "samples"
    ][0]
    assert correction_sample["endpoint_correction_applied"] is True

    final_setpoint = None
    for _ in range(2_000):
        now += 0.01
        setpoints = runtime.step(0.01, now=now)
        if setpoints:
            final_setpoint = setpoints[-1]
        if runtime.state_for_axis(1) == "settling":
            break
    assert runtime.state_for_axis(1) == "settling"
    assert final_setpoint is not None
    assert final_setpoint.target_coordinate_counts == target_counts

    for index in range(3):
        state = runtime.update_feedback(
            1,
            coordinate_counts=target_counts,
            speed_rpm=0,
            now=now + 0.1 * (index + 1),
        )
    assert state["state"] == "settled"
    assert state["tracking_error_degrees"] == pytest.approx(0.0)
    assert state["endpoint_correction_count"] == 1


def test_stationary_out_of_tolerance_axis_corrects_before_reference_release() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=30,
        speed_rpm=0,
        minimum_angle_deg=-60,
        maximum_angle_deg=60,
        now=0.0,
    )
    runtime.set_target(1, -4.5, now=0.0)

    now = 0.0
    for _ in range(2_000):
        now += 0.01
        runtime.step(0.01, now=now)
        if runtime.state_for_axis(1) == "settling":
            break
    assert runtime.state_for_axis(1) == "settling"
    target_counts = runtime.hold_setpoint(1).target_coordinate_counts

    for index in range(3):
        state = runtime.update_feedback(
            1,
            coordinate_counts=target_counts + 140 - index * 10,
            speed_rpm=0,
            now=now + 0.05 * (index + 1),
        )
        assert state["stationary_feedback_samples"] == 0

    for index in range(4):
        state = runtime.update_feedback(
            1,
            coordinate_counts=target_counts + 100,
            speed_rpm=0,
            now=now + 0.2 + 0.1 * (index + 1),
        )
        if index == 1:
            assert state["stationary_feedback_samples"] == 1
            runtime.record_motion_encoder_telemetry(
                1,
                _raw_encoder_sample(
                    sequence=1,
                    raw_counts=765_432,
                    received_at=now + 0.45,
                    source="auto_return",
                ),
                stream_generation=1,
                observed_at_monotonic=now + 0.46,
            )
            assert runtime.snapshot(now=now + 0.46)["axes"]["1"][
                "stationary_feedback_samples"
            ] == 1

    assert state["state"] == "moving"
    assert state["position_accuracy_within_tolerance"] is False
    assert state["tracking_speed_degrees_per_second"] == 0.0
    assert state["endpoint_correction_count"] == 1
    released = runtime.release_reference(1, now=now + 0.61)
    assert released["released"] is False
    assert released["state"] == "moving"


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


def test_coordinated_waypoint_runtime_uses_requested_duration_for_phase1_research() -> None:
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


def _planned_kinematics(snapshot: dict[str, object]) -> dict[int, tuple[float, ...]]:
    axes = snapshot["axes"]
    assert isinstance(axes, dict)
    fields = (
        "planned_position_degrees",
        "planned_velocity_degrees_per_second",
        "planned_acceleration_degrees_per_second_squared",
        "planned_jerk_degrees_per_second_cubed",
    )
    return {
        node_id: tuple(axes[str(node_id)][field] for field in fields)
        for node_id in (1, 2)
    }


def _assert_retarget_preserves_current_kinematics(
    before: dict[str, object], after: dict[str, object]
) -> None:
    assert _planned_kinematics(after) == _planned_kinematics(before)


def test_coordinated_static_target_is_latest_wins_with_continuity_and_limits() -> None:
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

    runtime.set_waypoints([{1: 30.0, 2: 25.0}], now=0.0)
    now = 0.0
    old_setpoint = None
    for _ in range(120):
        now += runtime.update_period_seconds
        setpoints = runtime.step(runtime.update_period_seconds, now=now)
        if setpoints:
            old_setpoint = setpoints[0]
    assert old_setpoint is not None
    before_first_retarget = runtime.snapshot(now=now)

    first_target = [{1: -10.0, 2: 35.0}]
    replaced = runtime.set_waypoints(first_target, now=now)
    assert replaced["status"] == "accepted"
    assert replaced["path"]["supersedes_active_path"] is True
    assert replaced["path"]["superseded_target"] == {"1": 30.0, "2": 25.0}
    assert not runtime.is_current(old_setpoint)
    _assert_retarget_preserves_current_kinematics(
        before_first_retarget, replaced["motion"]
    )

    for _ in range(10):
        now += runtime.update_period_seconds
        runtime.step(runtime.update_period_seconds, now=now)
    before_second_retarget = runtime.snapshot(now=now)
    latest_target = [{1: 12.0, 2: -15.0}]
    latest = runtime.set_waypoints(latest_target, now=now)
    assert latest["path"]["superseded_target"] == {"1": -10.0, "2": 35.0}
    assert latest["path"]["waypoints"] == [{1: 12.0, 2: -15.0}]
    _assert_retarget_preserves_current_kinematics(
        before_second_retarget, latest["motion"]
    )

    axis_limits = latest["motion"]["axes"]
    for node_id, peaks in latest["path"]["planned_peaks_by_axis"].items():
        limits = axis_limits[node_id]
        assert peaks["velocity_degrees_per_second"] <= (
            limits["max_velocity_degrees_per_second"] * 1.001
        )
        assert peaks["acceleration_degrees_per_second_squared"] <= (
            limits["max_acceleration_degrees_per_second_squared"] * 1.001
        )
        assert peaks["jerk_degrees_per_second_cubed"] <= (
            limits["max_jerk_degrees_per_second_cubed"] * 1.001
        )
    final_setpoints = {}
    for _ in range(20_000):
        now += runtime.update_period_seconds
        for point in runtime.step(runtime.update_period_seconds, now=now):
            final_setpoints[point.node_id] = point
        if runtime.snapshot(now=now)["coordinated_path"]["state"] == "awaiting_encoder_settle":
            break
    assert set(final_setpoints) == {1, 2}
    assert final_setpoints[1].position_deg == pytest.approx(12.0)
    assert final_setpoints[2].position_deg == pytest.approx(-15.0)
    assert runtime.snapshot(now=now)["coordinated_path"]["state"] == "awaiting_encoder_settle"


def test_active_latest_wins_rejects_queued_routes_duration_and_soft_limit_failure_atomically() -> None:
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
    runtime.set_waypoints([{1: 20.0, 2: 10.0}], now=0.0)
    for index in range(20):
        runtime.step(0.01, now=(index + 1) * 0.01)
    active_path = runtime.snapshot(now=0.2)["coordinated_path"]

    with pytest.raises(ValueError, match="one static Pan/Tilt target"):
        runtime.set_waypoints([{1: 10.0, 2: 5.0}, {1: 0.0, 2: 0.0}], now=0.2)
    with pytest.raises(ValueError, match="absolute requested duration"):
        runtime.set_waypoints(
            [{1: 10.0, 2: 5.0}], requested_duration_seconds=1.0, now=0.2
        )
    with pytest.raises(ValueError, match="outside the configured soft limits"):
        runtime.set_waypoints([{1: 61.0, 2: 5.0}], now=0.2)

    assert runtime.snapshot(now=0.2)["coordinated_path"] == active_path
    assert active_path["waypoints"] == [{1: 20.0, 2: 10.0}]


def test_active_retarget_can_be_cancelled_as_one_coordinated_stop() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=200)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    runtime.set_waypoints([{1: 25.0, 2: 18.0}], now=0.0)
    now = 0.0
    for _ in range(100):
        now += runtime.update_period_seconds
        runtime.step(runtime.update_period_seconds, now=now)
    runtime.set_waypoints([{1: -20.0, 2: -10.0}], now=now)
    for _ in range(10):
        now += runtime.update_period_seconds
        runtime.step(runtime.update_period_seconds, now=now)

    stopped = runtime.request_stop(1, now=now)
    assert stopped["coordinated_stop"] is True
    assert {runtime.state_for_axis(axis) for axis in (1, 2)} == {"stopping"}
    assert runtime.snapshot(now=now)["coordinated_path"]["state"] == "stopping"


def test_cancelled_waypoint_path_stays_nonterminal_until_both_axes_settle() -> None:
    runtime = PlannedMotionRuntime(update_rate_hz=200)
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
    now = 0.0
    for _ in range(20):
        now += runtime.update_period_seconds
        runtime.step(runtime.update_period_seconds, now=now)

    runtime.request_stop(1, now=now)
    assert runtime.snapshot()["coordinated_path"]["state"] == "stopping"
    final_setpoints = {}
    for _ in range(20_000):
        now += runtime.update_period_seconds
        for setpoint in runtime.step(runtime.update_period_seconds, now=now):
            final_setpoints[setpoint.node_id] = setpoint
        if all(runtime.state_for_axis(axis) == "settling" for axis in (1, 2)):
            break
    assert set(final_setpoints) == {1, 2}
    assert runtime.snapshot()["coordinated_path"]["state"] == "awaiting_encoder_settle"

    for index in range(4):
        for node_id in (1, 2):
            runtime.update_feedback(
                node_id,
                coordinate_counts=final_setpoints[node_id].target_coordinate_counts,
                speed_rpm=0,
                now=now + 0.1 * (index + 1),
            )
    assert runtime.snapshot()["coordinated_path"]["state"] == "cancelled"


def test_speed_handoff_uses_measured_motor_direction_and_planned_stop() -> None:
    runtime = PlannedMotionRuntime()
    state = runtime.capture_reference(
        2,
        coordinate_counts=0,
        speed_rpm=4,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=2.0,
    )

    assert state["state"] == "stopping"
    assert state["planned_velocity_degrees_per_second"] is None
    assert runtime.has_active_motion(2)
    stop = runtime.request_stop(2, now=2.1)
    assert stop["state"] == "stopping"


def test_target_outside_captured_range_is_rejected() -> None:
    runtime = PlannedMotionRuntime()
    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-10,
        maximum_angle_deg=20,
        now=1.0,
    )
    with pytest.raises(ValueError, match="outside the configured soft limits"):
        runtime.set_target(1, 21.0, now=1.1)


def test_speed_trace_preserves_read_errors_without_counting_them_as_motion() -> None:
    runtime = PlannedMotionRuntime()
    runtime.record_speed_readback_error(
        1,
        error="CanTimeout: no response",
        now=1.0,
        request_started_at=0.9,
    )
    runtime.record_speed_readback(
        1,
        speed_rpm=-4,
        now=1.1,
        request_started_at=1.05,
    )

    trace = runtime.speed_trace_snapshot(1)

    assert trace["latest_sequence"] == 2
    assert trace["samples"][0]["status"] == "read_error"
    assert trace["samples"][0]["velocity_degrees_per_second"] is None
    assert trace["samples"][0]["request_round_trip_seconds"] == pytest.approx(0.1)
    assert trace["samples"][1]["status"] == "ok"
    assert trace["samples"][1]["request_round_trip_seconds"] == pytest.approx(0.05)
    assert trace["samples"][1]["velocity_degrees_per_second"] == pytest.approx(4.0)
    assert tuple(trace["samples"][1]) == (
        "sequence",
        "monotonic",
        "status",
        "speed_rpm",
        "request_started_monotonic",
        "request_round_trip_seconds",
        "velocity_degrees_per_second",
    )
    assert runtime.snapshot()["axes"]["1"]["observed_peak_velocity_degrees_per_second"] == pytest.approx(4.0)


def test_trace_lifecycle_preserves_deactivate_and_capture_reset_semantics() -> None:
    runtime = PlannedMotionRuntime()
    runtime.record_speed_readback_error(
        1,
        error="CanTimeout: no speed response",
        now=1.0,
    )
    runtime.record_speed_readback(1, speed_rpm=-4, now=1.1)
    runtime.record_motion_encoder_readback_error(
        1,
        error="CanTimeout: no encoder response",
        now=1.1,
    )

    runtime.deactivate_all()

    speed = runtime.speed_trace_snapshot(1)
    encoder = runtime.encoder_trace_snapshot(1)
    assert speed["first_available_sequence"] is None
    assert speed["latest_sequence"] == 2
    assert speed["dropped_samples"] == 0
    assert speed["samples"] == []
    assert encoder["latest_sequence"] == 1
    assert encoder["samples"][0]["status"] == "read_error"
    assert runtime.snapshot(now=1.2)["axes"]["1"][
        "observed_peak_velocity_degrees_per_second"
    ] == 0.0

    runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=2.0,
    )
    speed = runtime.speed_trace_snapshot(1)
    encoder = runtime.encoder_trace_snapshot(1)
    assert speed["latest_sequence"] == speed["dropped_samples"] == 0
    assert speed["first_available_sequence"] is None
    assert encoder["latest_sequence"] == encoder["dropped_samples"] == 0
    assert encoder["first_available_sequence"] is None


def _referenced_runtime() -> PlannedMotionRuntime:
    runtime = PlannedMotionRuntime()
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-90 if node_id == 1 else None,
            maximum_angle_deg=90 if node_id == 1 else None,
            now=0.0,
        )
    return runtime


def test_axis_limits_have_no_ceiling_except_the_drivers_3000_rpm_f5_field() -> None:
    runtime = _referenced_runtime()
    result = runtime.set_axis_limits(1, max_acceleration_dps2=50.0, max_jerk_dps3=400.0)
    assert (result["max_velocity_dps"], result["max_acceleration_dps2"], result["max_jerk_dps3"]) == (15.0, 50.0, 400.0)
    assert result["previous_max_acceleration_dps2"] == 20.0
    axis = runtime.snapshot()["axes"]["1"]
    assert axis["max_acceleration_degrees_per_second_squared"] == 50.0 and axis["max_jerk_degrees_per_second_cubed"] == 400.0
    assert runtime.snapshot()["axes"]["2"]["max_acceleration_degrees_per_second_squared"] == 20.0
    huge = runtime.set_axis_limits(2, max_acceleration_dps2=1_000_000.0, max_jerk_dps3=50_000_000.0)
    assert (huge["max_acceleration_dps2"], huge["max_jerk_dps3"]) == (1_000_000.0, 50_000_000.0)
    fast = runtime.set_axis_limits(1, max_velocity_dps=961.0)
    assert fast["f5_speed_limit_rpm"] == 932
    for field, value in (("max_jerk_dps3", 0.0), ("max_acceleration_dps2", -1.0), ("max_velocity_dps", float("inf")), ("max_jerk_dps3", float("nan"))):
        with pytest.raises(ValueError, match="finite positive"):
            runtime.set_axis_limits(1, **{field: value})
    with pytest.raises(ValueError, match="3000 rpm"):
        runtime.set_axis_limits(1, max_velocity_dps=4000.0)
    with pytest.raises(ValueError, match="f5_speed_command_scale"):
        runtime.set_axis_limits(1, f5_speed_command_scale=1.5)
    runtime.release_reference(1, now=0.1)
    assert runtime.snapshot()["axes"]["1"]["max_acceleration_degrees_per_second_squared"] == 20.0, "release restores the defaults"


def test_axis_limits_require_a_reference_and_an_idle_axis() -> None:
    runtime = PlannedMotionRuntime()
    with pytest.raises(ValueError, match="capture the position reference"):
        runtime.set_axis_limits(1, max_velocity_dps=30.0)
    runtime = _referenced_runtime()
    runtime.set_waypoints([{1: 5.0, 2: 10.0}])
    with pytest.raises(ValueError, match="idle and settled"):
        runtime.set_axis_limits(1, max_velocity_dps=30.0)


def test_limits_overview_reports_current_defaults_ceilings_and_f5_granularity() -> None:
    runtime = _referenced_runtime()
    runtime.set_axis_limits(2, max_velocity_dps=30.0)
    overview = runtime.limits_overview()["axes"]
    pan, tilt = overview["1"], overview["2"]
    assert pan["editable"] and tilt["editable"]
    assert tilt["current"]["max_velocity_dps"] == 30.0 and tilt["defaults"]["max_velocity_dps"] == 15.0
    assert pan["ceilings"]["max_acceleration_dps2"] is None and pan["ceilings"]["max_jerk_dps3"] is None
    assert pan["ceilings"]["max_velocity_dps"] == pytest.approx(3000 * 6 / 6 / PAN_F5_SPEED_COMMAND_SCALE)
    # one F5 rpm step is 6 / ratio platform degrees per second: 1 for Pan (6:1), 1.5 for Tilt (4:1)
    assert (pan["f5"]["one_rpm_step_platform_dps"], tilt["f5"]["one_rpm_step_platform_dps"]) == (1.0, 1.5)
    assert pan["f5"]["speed_field_rpm"] == 14 and pan["f5"]["effective_platform_dps"] == 14.0
    assert pan["f5"]["driver_max_motor_rpm"] == 3000
    assert PlannedMotionRuntime().limits_overview()["axes"]["1"]["editable"] is False


def test_t_ref_preview_is_the_planner_curve_without_touching_runtime_state() -> None:
    from gimbalctl.operator_motion_path import preview_operator_t_ref_path

    runtime = _referenced_runtime()
    before = runtime.snapshot()
    preview = preview_operator_t_ref_path(runtime.snapshot(), [{1: 30.0, 2: 60.0}], t_ref_seconds=60.0, update_rate_hz=100, points=200)
    assert preview["status"] == "ok" and len(preview["time"]) == 200
    assert preview["time"][0] == 0.0 and preview["time"][-1] == pytest.approx(preview["duration_seconds"], abs=1e-5)
    pan, tilt = preview["axes"]["1"], preview["axes"]["2"]
    assert (pan["position"][0], pan["position"][-1]) == (0.0, 30.0) and tilt["position"][-1] == pytest.approx(60.0, abs=1e-5)
    assert pan["velocity"][0] == 0.0 and pan["velocity"][-1] == 0.0, "rest to rest"
    assert max(pan["velocity"]) <= pan["limits"]["max_velocity_dps"] * 1.002 + 1e-6, "a feasible T_ref respects the cap"
    assert preview["below_minimum"] is False and runtime.snapshot() == before

    fast = preview_operator_t_ref_path(runtime.snapshot(), [{1: 30.0, 2: 60.0}], t_ref_seconds=0.5, update_rate_hz=100)
    assert fast["below_minimum"] is True
    assert fast["axes"]["2"]["peaks"]["velocity_degrees_per_second"] > 15.0, "an infeasible T_ref is shown, not hidden"


def test_t_ref_preview_blocks_without_references_and_rejects_bad_arguments() -> None:
    from gimbalctl.operator_motion_path import preview_operator_t_ref_path

    blocked = preview_operator_t_ref_path(PlannedMotionRuntime().snapshot(), [{1: 5.0, 2: 5.0}], t_ref_seconds=3.0, update_rate_hz=100)
    assert blocked["status"] == "blocked" and "reference" in blocked["reason"]
    runtime = _referenced_runtime()
    assert preview_operator_t_ref_path(runtime.snapshot(), [{1: 0.0, 2: 0.0}], t_ref_seconds=3.0, update_rate_hz=100)["status"] == "already_at_target"
    with pytest.raises(ValueError, match="update_rate_hz"):
        preview_operator_t_ref_path(runtime.snapshot(), [{1: 5.0, 2: 5.0}], t_ref_seconds=3.0, update_rate_hz=250)
    with pytest.raises(ValueError, match="points"):
        preview_operator_t_ref_path(runtime.snapshot(), [{1: 5.0, 2: 5.0}], t_ref_seconds=3.0, update_rate_hz=100, points=1)


def test_t_ref_preview_ignores_stale_settled_feedback_that_blocks_a_real_start() -> None:
    from gimbalctl.operator_motion_path import plan_operator_t_ref_path, preview_operator_t_ref_path

    snapshot = _referenced_runtime().snapshot()
    snapshot = {**snapshot, "axes": {key: {**axis, "state": "settled", "planned_position_degrees": 0.0, "feedback_age_seconds": 90.0} for key, axis in snapshot["axes"].items()}}
    waypoints = [{1: 30.0, 2: 60.0}]
    assert plan_operator_t_ref_path(snapshot, waypoints, t_ref_seconds=5.0).status == "blocked"
    assert preview_operator_t_ref_path(snapshot, waypoints, t_ref_seconds=5.0, update_rate_hz=100)["status"] == "ok"


def test_coordinated_path_streams_velocity_feedforward_f5_frames() -> None:
    from gimbalctl.f5_feedforward import stream_lead_seconds

    runtime = PlannedMotionRuntime(update_rate_hz=500)
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=10_000,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )
    assert runtime.set_waypoints([{1: 40.0, 2: 0.0}], now=0.0)["status"] == "accepted"

    now = 0.0
    frames = []
    for _ in range(20_000):
        now += runtime.update_period_seconds
        frames.extend(runtime.step(runtime.update_period_seconds, now=now))
        if runtime.state_for_axis(1) == "settling":
            break

    assert frames and all(frame.acceleration == POSITION_F5_ACCELERATION == 0 for frame in frames)
    peak = max(frames, key=lambda frame: abs(frame.velocity_dps))
    planned_motor_rpm = abs(peak.velocity_dps) * 6.0 / 360.0 * 60.0
    # The speed field is the planned velocity, not the axis cap.
    assert peak.speed_limit_rpm == pytest.approx(planned_motor_rpm, rel=0.05, abs=2)
    # Each target leads the current reference by the feedforward lead time.
    lead_counts = peak.velocity_dps * stream_lead_seconds(500) * 6.0 / 360.0 * 16384
    current_counts = 10_000 + peak.position_deg * 6.0 / 360.0 * 16384
    assert abs(peak.target_coordinate_counts - current_counts) == pytest.approx(abs(lead_counts), rel=0.05)
    final = frames[-1]
    assert final.target_coordinate_counts == round(10_000 + 40.0 * 6.0 / 360.0 * 16384)


def test_deadbeat_follow_mode_streams_a_path_with_smaller_speed_steps_than_lead_mode() -> None:
    def speed_fields(mode: str) -> list[int]:
        runtime = PlannedMotionRuntime(update_rate_hz=500, f5_follow_mode=mode)
        runtime.capture_reference(
            2, coordinate_counts=0, speed_rpm=0, minimum_angle_deg=-200, maximum_angle_deg=200, now=0.0
        )
        runtime.capture_reference(
            1, coordinate_counts=0, speed_rpm=0, minimum_angle_deg=-60, maximum_angle_deg=60, now=0.0
        )
        runtime.set_waypoints([{1: 20.0, 2: 90.0}], requested_duration_seconds=0.5, now=0.0)
        fields: list[int] = []
        for tick in range(1, 260):
            for setpoint in runtime.step(0.002, now=tick * 0.002):
                if setpoint.node_id == 2:
                    fields.append(setpoint.speed_limit_rpm)
        return fields

    lead, diff = speed_fields("lead"), speed_fields("diff")
    assert max(lead) > 1 and max(diff) > 1  # tests pin tight planner limits (conftest.py)
    # Deadbeat follows the plan's velocity; lead mode overshoots it by a*L^2/2
    # in position, so its peak speed field runs ahead of the plan's.
    assert diff != lead
    with pytest.raises(ValueError):
        PlannedMotionRuntime(f5_follow_mode="bogus")
