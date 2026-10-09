"""Steady-speed motion test scenario and rate-of-change analysis."""

from __future__ import annotations

import math
import statistics
import time
from typing import Any

from gimbalctl.motion.axis_calibration import motor_rpm_to_platform_degrees_per_second
from imu_motion.definitions import (
    MAX_ALLOWED_ANGLE_DEG,
    NODE_ID,
    PLATFORM_TEST_SOFT_LIMIT_DEG,
    SAMPLE_GAP_LIMIT_SECONDS,
    STEADY_HEARTBEAT_INTERVAL_SECONDS,
    STEADY_MAX_STATUS_AGE_SECONDS,
    STEADY_TEST_MAX_TRAVEL_DEG,
)
from imu_motion.gimbal_api import GimbalApi
from imu_motion.motion_analysis import YawIntegrator, near_zero_speed
from imu_motion.motion_execution import command_speed, confirm_stopped
from imu_motion.sensor_io import ImuStream


def periodic_rate_summary(samples: list[tuple[float, float]]) -> dict[str, Any]:
    """Find the strongest detrended IMU yaw-rate component in a capture window."""

    if len(samples) < 32:
        return {"sample_count": len(samples), "state": "insufficient_samples"}
    start = samples[0][0]
    times = [timestamp - start for timestamp, _ in samples]
    values = [value for _, value in samples]
    duration = times[-1]
    if duration <= 0:
        return {"sample_count": len(samples), "state": "invalid_timebase"}
    mean_t = statistics.fmean(times)
    mean_value = statistics.fmean(values)
    time_variance = sum((value - mean_t) ** 2 for value in times)
    slope = (
        sum((times[index] - mean_t) * (values[index] - mean_value) for index in range(len(samples)))
        / time_variance
        if time_variance > 0
        else 0.0
    )
    residuals = [
        values[index] - (mean_value + slope * (times[index] - mean_t))
        for index in range(len(samples))
    ]
    rms = math.sqrt(statistics.fmean(value * value for value in residuals))
    sample_intervals = [right - left for left, right in zip(times, times[1:])]
    median_interval = statistics.median(sample_intervals)
    if median_interval <= 0:
        return {"sample_count": len(samples), "state": "invalid_timebase"}
    nyquist = min(20.0, 0.5 / median_interval)
    frequency_step = 1.0 / duration
    first_bin = max(1, math.ceil(0.5 / frequency_step))
    last_bin = math.floor(nyquist / frequency_step)
    strongest: tuple[float, float] | None = None
    for bin_index in range(first_bin, last_bin + 1):
        frequency = bin_index * frequency_step
        cosine = sum(
            residuals[index] * math.cos(2.0 * math.pi * frequency * times[index])
            for index in range(len(samples))
        )
        sine = sum(
            residuals[index] * math.sin(2.0 * math.pi * frequency * times[index])
            for index in range(len(samples))
        )
        amplitude = 2.0 * math.hypot(cosine, sine) / len(samples)
        if strongest is None or amplitude > strongest[1]:
            strongest = (frequency, amplitude)
    return {
        "state": "ok" if strongest is not None else "no_frequency_bins",
        "sample_count": len(samples),
        "duration_seconds": round(duration, 3),
        "sample_rate_hz": round(1.0 / median_interval, 2),
        "detrended_rate_rms_dps": round(rms, 4),
        "dominant_frequency_hz": round(strongest[0], 3) if strongest else None,
        "dominant_component_amplitude_dps": round(strongest[1], 4) if strongest else None,
    }


def steady_speed_test(
    api: GimbalApi,
    stream: ImuStream,
    integrator: YawIntegrator,
    speed_rpm: int,
    duration_seconds: float,
    expected_sequence: int,
) -> tuple[dict[str, Any], int]:
    """Hold one F6 setpoint while renewing its lease without more CAN commands."""

    before = api.status()
    axis = next((item for item in before.get("axes", []) if item.get("node_id") == NODE_ID), {})
    status_age = before.get("status_age_seconds")
    if not isinstance(status_age, (int, float)) or status_age > STEADY_MAX_STATUS_AGE_SECONDS:
        raise RuntimeError(f"Pan status snapshot is stale ({status_age!r} seconds)")
    if before.get("motor_power", {}).get("enabled") is not True:
        raise RuntimeError("GPIO17 motor power is off; steady test will not toggle it")
    if axis.get("online") is not True or axis.get("can_enabled") is not True or not near_zero_speed(axis.get("speed_rpm")):
        raise RuntimeError(f"Pan is not online, CAN-enabled and stopped before steady test: {axis}")
    if before.get("safety", {}).get("axes", {}).get("1", {}).get("active"):
        raise RuntimeError("Pan already has an active speed lease")
    start_angle = axis.get("platform_zero_relative_degrees")
    if not isinstance(start_angle, (int, float)) or not math.isfinite(start_angle):
        raise RuntimeError("fresh absolute platform angle is unavailable")
    if abs(start_angle) >= PLATFORM_TEST_SOFT_LIMIT_DEG:
        raise RuntimeError(f"test begins outside the ±{PLATFORM_TEST_SOFT_LIMIT_DEG:g}° platform guard")

    platform_rate = motor_rpm_to_platform_degrees_per_second(NODE_ID, speed_rpm)
    if platform_rate is None:
        raise RuntimeError("Pan platform scale is not calibrated; refusing a platform-angle safety estimate")
    # Reserve one second for acceleration/deceleration plus 5° for measurement/coast error.
    estimated_travel = abs(platform_rate) * (duration_seconds + 1.0) + 5.0
    if estimated_travel > STEADY_TEST_MAX_TRAVEL_DEG:
        raise ValueError(
            f"test would use up to {estimated_travel:.1f}° including stop reserve; "
            f"limit is {STEADY_TEST_MAX_TRAVEL_DEG:.0f}°"
        )

    trace_before = api.motion_trace()
    trace_sequence = trace_before.get("latest_sequence")
    if not isinstance(trace_sequence, int):
        raise RuntimeError("cannot establish the encoder-trace start sequence")

    command, expected_sequence = command_speed(api, speed_rpm, expected_sequence)
    generation = command.get("lease_generation")
    if not isinstance(generation, int):
        api.speed(0)
        raise RuntimeError(f"steady test did not receive a speed-lease generation: {command}")

    started = time.monotonic()
    deadline = started + duration_seconds
    heartbeat_at = started + STEADY_HEARTBEAT_INTERVAL_SECONDS
    next_guard_check = started
    rate_samples: list[tuple[float, float]] = []
    status_age_samples: list[float] = []
    platform_angle_samples = [float(start_angle)]
    motor_may_be_active = True
    stop_result: dict[str, Any] | None = None
    stop_confirmation: dict[str, Any] = {"confirmed": False}
    try:
        while time.monotonic() < deadline:
            sample = stream.read(timeout=min(SAMPLE_GAP_LIMIT_SECONDS, max(0.05, deadline - time.monotonic())))
            rate = integrator.add(sample)
            rate_samples.append((sample.timestamp, rate))
            if abs(integrator.angle_deg) >= MAX_ALLOWED_ANGLE_DEG:
                raise RuntimeError("85-degree relative IMU guard reached; stopping")

            now = time.monotonic()
            if now >= heartbeat_at:
                api.heartbeat(speed_rpm, generation)
                heartbeat_at = now + STEADY_HEARTBEAT_INTERVAL_SECONDS
            if now >= next_guard_check:
                state = api.status()
                age = state.get("status_age_seconds")
                if not isinstance(age, (int, float)) or age > STEADY_MAX_STATUS_AGE_SECONDS:
                    raise RuntimeError(f"Pan status telemetry became stale during test ({age!r} seconds)")
                status_age_samples.append(float(age))
                if state.get("motor_power", {}).get("enabled") is not True:
                    raise RuntimeError("GPIO17 power became unavailable during test")
                current_axis = next(
                    (item for item in state.get("axes", []) if item.get("node_id") == NODE_ID),
                    {},
                )
                if current_axis.get("online") is not True or current_axis.get("can_enabled") is not True:
                    raise RuntimeError(f"Pan became unavailable during test: {current_axis}")
                angle = current_axis.get("platform_zero_relative_degrees")
                if not isinstance(angle, (int, float)) or not math.isfinite(angle):
                    raise RuntimeError("platform angle telemetry became unavailable")
                platform_angle_samples.append(float(angle))
                if abs(angle) >= PLATFORM_TEST_SOFT_LIMIT_DEG:
                    raise RuntimeError(f"±{PLATFORM_TEST_SOFT_LIMIT_DEG:g}° platform guard reached at {angle:.2f}°")
                motion = state.get("safety", {}).get("motion_health", {}).get("1", {})
                sequence = motion.get("command_sequence")
                if isinstance(sequence, int) and sequence > expected_sequence:
                    raise RuntimeError("another controller replaced the test motion; stopping")
                next_guard_check = now + 0.25

        stop_result, expected_sequence = command_speed(api, 0, expected_sequence)
        stop_confirmation = confirm_stopped(api, stream, integrator, timeout=8.0)
        motor_may_be_active = not stop_confirmation.get("confirmed")
        if motor_may_be_active:
            raise RuntimeError(f"steady-speed stop was not confirmed: {stop_confirmation}")
    except BaseException:
        if motor_may_be_active:
            try:
                stop_result = api.speed(0)
                stop_confirmation = confirm_stopped(api, stream, integrator, timeout=8.0)
                motor_may_be_active = not stop_confirmation.get("confirmed")
            except Exception as stop_error:  # noqa: BLE001
                stop_confirmation = {"confirmed": False, "stop_error": f"{type(stop_error).__name__}: {stop_error}"}
        raise

    trace_after = api.motion_trace()
    final_state = api.status()
    final_axis = next(
        (item for item in final_state.get("axes", []) if item.get("node_id") == NODE_ID),
        {},
    )
    final_status_age = final_state.get("status_age_seconds")
    if not isinstance(final_status_age, (int, float)) or final_status_age > STEADY_MAX_STATUS_AGE_SECONDS:
        raise RuntimeError(f"final Pan status snapshot is stale ({final_status_age!r} seconds)")
    encoder_samples = [
        item for item in trace_after.get("samples", [])
        if isinstance(item, dict)
        and item.get("trace_sequence", 0) > trace_sequence
        and item.get("kind") == "encoder"
        and item.get("node_id") == NODE_ID
        and item.get("target_rpm") == speed_rpm
        and item.get("status") == "ok"
        and isinstance(item.get("encoder_rpm"), (int, float))
    ]
    encoder_rpm = [float(item["encoder_rpm"]) for item in encoder_samples[1:]]
    return {
        "event": "steady_speed_complete",
        "command_rpm": speed_rpm,
        "duration_seconds": duration_seconds,
        "platform_start_degrees": round(float(start_angle), 3),
        "platform_end_degrees": round(float(final_axis.get("platform_zero_relative_degrees", start_angle)), 3),
        "platform_observed_min_degrees": round(min(platform_angle_samples), 3),
        "platform_observed_max_degrees": round(max(platform_angle_samples), 3),
        "api_status_age_max_s": round(max(status_age_samples), 3) if status_age_samples else None,
        "relative_imu_yaw_degrees": round(integrator.angle_deg, 3),
        "imu_max_sample_gap_s": round(integrator.max_gap_seconds, 4),
        "imu_yaw_rate": periodic_rate_summary(rate_samples),
        "encoder_rate": {
            "sample_count": len(encoder_rpm),
            "mean_rpm": round(statistics.fmean(encoder_rpm), 3) if encoder_rpm else None,
            "sigma_rpm": round(statistics.pstdev(encoder_rpm), 3) if len(encoder_rpm) > 1 else None,
            "samples": [round(value, 3) for value in encoder_rpm],
            "trace_metrics": trace_after.get("metrics"),
        },
        "command_readback_rpm": command.get("speed_readback_rpm"),
        "stop_readback_rpm": None if stop_result is None else stop_result.get("speed_readback_rpm"),
        "stop_confirmation": stop_confirmation,
        "gpio17_unchanged": True,
        "motor2_untouched": True,
        "final_motor_power_enabled": final_state.get("motor_power", {}).get("enabled") is True,
        "final_can_enabled": final_axis.get("can_enabled") is True,
        "f6_commands_during_steady_window": 1,
        "lease_heartbeats_sent_no_can": True,
    }, expected_sequence
