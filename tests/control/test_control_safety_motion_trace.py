"""Motion trace recording and encoder-to-platform conversion tests."""

from __future__ import annotations

import time
from types import SimpleNamespace

import pytest
from control.control_safety_support import claimed, speed_state_with_fake_bus
from control_runtime.state_constants import MOTION_TRACE_READ_ERROR_BACKOFF_SECONDS
from gimbalctl.motion.axis_calibration import TILT_GEAR_REDUCTION_RATIO
from gimbalctl.motion.speed_units import motor_rpm_to_platform_rad_s


def test_speed_command_reports_web_to_pi_can_path_timings() -> None:
    class TimingBus:
        def send_speed(self, node_id: int, **kwargs: object) -> None:
            time.sleep(0.002)

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            time.sleep(0.002)
            return SimpleNamespace(rpm=120)

    state = speed_state_with_fake_bus(TimingBus())
    result = state._set_speed(1, 120, operator_claim=claimed(state))
    timing = result["command_timing"]
    health = state._motion_health_payload()["1"]["command_timing"]

    assert result["status"] == "ok"
    assert timing["verified"] is True
    assert timing["bus_lock_wait_ms"] is not None
    assert timing["can_write_ms"] >= 1.0
    assert timing["speed_readback_ms"] >= 1.0
    assert health["recent_sample_count"] == 1
    assert health["recent_max_total_ms"] >= timing["can_write_ms"]


def test_speed_command_trace_correlates_requested_and_driver_speed() -> None:
    class TraceBus:
        def send_speed(self, node_id: int, **kwargs: object) -> None:
            return None

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(rpm=42)

    state = speed_state_with_fake_bus(TraceBus())
    result = state.set_platform_angular_velocity_rad_s(
        1, motor_rpm_to_platform_rad_s(1, 40), operator_claim=claimed(state), request_id="req-test-motion", client="127.0.0.1"
    )
    trace = state.motion_trace_snapshot(node_id=1)
    command = trace["samples"][-1]

    assert result["status"] == "ok"
    assert command["kind"] == "command"
    assert command["target_rpm"] == 40
    assert command["driver_rpm"] == 42
    assert command["request_id"] == "req-test-motion"
    assert command["client"] == "127.0.0.1"
    assert command["command_timing"]["can_write_ms"] is not None
    assert trace["storage"].startswith("RAM only")
    assert command["target_platform_degrees_per_second"] == 40
    assert command["driver_platform_degrees_per_second"] == 42
    assert command["command_transmitted"] is True
    assert command["command_sent_monotonic"] == result["command_sent_monotonic"]
    assert command["request_monotonic"] <= command["command_sent_monotonic"]
    assert command["command_sent_monotonic"] <= command["response_monotonic"]
    assert command["session_id"] == trace["session_id"]
    assert trace["session_id"]
    assert command["trace_sequence"] == trace["latest_sequence"] == 1


def test_tilt_speed_command_reports_platform_conversion() -> None:
    class TraceBus:
        def send_speed(self, node_id: int, **kwargs: object) -> None:
            return None

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(rpm=42)

    state = speed_state_with_fake_bus(TraceBus())
    result = state.set_platform_angular_velocity_rad_s(
        2, motor_rpm_to_platform_rad_s(2, 40), operator_claim=claimed(state, 2), request_id="req-tilt", client="127.0.0.1"
    )
    trace = state.motion_trace_snapshot(node_id=2)
    command = trace["samples"][-1]

    assert result["status"] == "ok"
    assert result["requested_speed_rpm"] == 40
    assert result["requested_angular_velocity_degrees_per_second"] == 240.0
    assert result["requested_platform_angular_velocity_degrees_per_second"] == pytest.approx(60.0)
    assert trace["platform_scale_configured"] is True
    assert trace["gear_reduction_ratio_motor_rev_per_platform_rev"] == TILT_GEAR_REDUCTION_RATIO
    assert command["target_rpm"] == 40
    assert command["driver_rpm"] == 42
    assert command["target_platform_degrees_per_second"] == pytest.approx(60.0)
    assert command["driver_platform_degrees_per_second"] == pytest.approx(63.0)


def test_motion_trace_encoder_speed_uses_real_sample_interval() -> None:
    class EncoderBus:
        value = 1000

        def read_raw_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(axis=self.value)

    bus = EncoderBus()
    state = speed_state_with_fake_bus(bus)

    state._speed_trace.sample_encoder(1, 6, True, 1.0)
    time.sleep(0.05)
    bus.value += 100
    state._speed_trace.sample_encoder(1, 6, True, 0.8)
    samples = state.motion_trace_snapshot(node_id=1)["samples"]
    measured = samples[-1]

    assert samples[-2]["encoder_rpm"] is None
    assert measured["kind"] == "encoder"
    assert measured["status"] == "ok"
    assert measured["target_rpm"] == 6
    assert measured["encoder_delta_counts"] == 100
    assert measured["encoder_rpm"] == pytest.approx(
        100 * 60 / 16384 / (measured["sample_gap_ms"] / 1000),
        rel=0.002,  # the gap is reported to 0.1 ms, up to 0.1 % of these 50 ms
    )


def test_tilt_motion_trace_converts_encoder_rpm_to_platform_rate() -> None:
    class EncoderBus:
        value = 1000

        def read_raw_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(axis=self.value)

    bus = EncoderBus()
    state = speed_state_with_fake_bus(bus)

    state._speed_trace.sample_encoder(2, 6, True, 1.0)
    time.sleep(0.05)
    bus.value += 100
    state._speed_trace.sample_encoder(2, 6, True, 0.8)
    trace = state.motion_trace_snapshot(node_id=2)
    measured = trace["samples"][-1]

    assert trace["platform_scale_configured"] is True
    assert trace["gear_reduction_ratio_motor_rev_per_platform_rev"] == TILT_GEAR_REDUCTION_RATIO
    assert measured["encoder_rpm"] is not None
    assert measured["platform_degrees_per_second"] == pytest.approx(
        measured["encoder_rpm"] * 6 / TILT_GEAR_REDUCTION_RATIO
    )
    assert measured["target_platform_degrees_per_second"] == pytest.approx(9.0)


def test_motion_trace_backs_off_after_encoder_read_error() -> None:
    class OfflineEncoderBus:
        def read_raw_encoder(self, node_id: int, *, timeout: float) -> object:
            from gimbalctl.can.errors import CanTimeout

            raise CanTimeout("axis temporarily offline")

    state = speed_state_with_fake_bus(OfflineEncoderBus())
    state._set_speed_lease(1, 12)
    state._speed_trace.sample_encoder(1, 12, True, 1.0)

    snapshot = state.motion_trace_snapshot(node_id=1)
    failed_sample = snapshot["samples"][-1]
    assert failed_sample["status"] == "read_error"
    assert snapshot["metrics"]["read_errors"] == 1
    assert state._speed_trace._retry_after[1] >= (
        time.monotonic() + MOTION_TRACE_READ_ERROR_BACKOFF_SECONDS - 0.05
    )
    assert state._speed_trace.targets(time.monotonic()) == []

    state._speed_trace._retry_after[1] = time.monotonic() - 0.01
    assert [target[0] for target in state._speed_trace.targets(time.monotonic())] == [1]
