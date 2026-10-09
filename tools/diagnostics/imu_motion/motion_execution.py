"""Motor command execution and motion control sequences."""

from __future__ import annotations

import json
import math
import statistics
import time
from typing import Any

from imu_motion.definitions import MAX_ALLOWED_ANGLE_DEG, NODE_ID, SAMPLE_GAP_LIMIT_SECONDS
from imu_motion.gimbal_api import GimbalApi
from imu_motion.motion_analysis import YawIntegrator
from imu_motion.readiness_checks import stop_readbacks_confirmed
from imu_motion.sensor_io import ImuStream


def confirm_stopped(
    api: GimbalApi,
    stream: ImuStream,
    integrator: YawIntegrator,
    *,
    timeout: float = 4.0,
) -> dict[str, Any]:
    """Confirm near-zero speed and a stationary motor encoder over fresh snapshots."""
    deadline = time.monotonic() + timeout
    last_poll = 0.0
    last_snapshot_at = 0.0
    samples: list[dict[str, Any]] = []
    sensor_gap: str | None = None
    while time.monotonic() < deadline:
        try:
            integrator.add(stream.read(timeout=min(SAMPLE_GAP_LIMIT_SECONDS, max(0.05, deadline - time.monotonic()))))
        except TimeoutError as exc:
            sensor_gap = str(exc)
        now = time.monotonic()
        if now - last_poll < 0.15:
            continue
        last_poll = now
        state = api.status()
        age = state.get("status_age_seconds")
        axis = next(axis for axis in state.get("axes", []) if axis.get("node_id") == NODE_ID)
        snapshot_at = now - float(age) if isinstance(age, (int, float)) else None
        if (
            snapshot_at is not None
            and age <= 1.0
            and snapshot_at > last_snapshot_at + 0.2
        ):
            # The API refreshes every 0.8s. Collect only distinct fresh
            # snapshots; polling at 1.1s can alias the cache and miss most
            # updates, leaving too little evidence to confirm a settled stop.
            last_snapshot_at = snapshot_at
            samples.append({
                "age_s": round(float(age), 3),
                "rpm": axis.get("speed_rpm"),
                "encoder_counts": axis.get("encoder_cumulative_counts"),
                "snapshot_monotonic": round(snapshot_at, 3),
            })
        if stop_readbacks_confirmed(samples):
            valid = samples[-2:]
            counts = [sample["encoder_counts"] for sample in valid]
            return {
                # A stationary encoder confirms the motor stopped, but a lost
                # IMU interval makes the integrated angle unsuitable as the
                # target for another movement segment.
                "confirmed": sensor_gap is None,
                "motor_stop_confirmed": True,
                "imu_continuous": sensor_gap is None,
                "samples": valid,
                "encoder_span_counts": max(counts) - min(counts),
                "elapsed_s": round(timeout - max(0.0, deadline - time.monotonic()), 3),
                "yaw_deg": round(integrator.angle_deg, 3),
                "sensor_gap": sensor_gap,
            }
    return {
        "confirmed": False,
        "motor_stop_confirmed": False,
        "imu_continuous": sensor_gap is None,
        "samples": samples,
        "elapsed_s": timeout,
        "yaw_deg": round(integrator.angle_deg, 3),
        "sensor_gap": sensor_gap,
    }


def command_speed(api: GimbalApi, rpm: int, expected_sequence: int) -> tuple[dict[str, Any], int]:
    current = api.status()
    current_sequence = current.get("safety", {}).get("motion_health", {}).get("1", {}).get("command_sequence")
    if not isinstance(current_sequence, int):
        raise RuntimeError("Pan command sequence is unavailable in status snapshot")
    # /api/status is cached: a status sweep already in progress may return
    # the previous sequence after the speed endpoint has acknowledged a newer one.
    # Only a greater value proves that another writer overtook this test.
    if current_sequence > expected_sequence:
        raise RuntimeError(f"another controller changed Pan command sequence ({expected_sequence} -> {current_sequence}); stopped")
    result = api.speed(rpm)
    sequence = result.get("command_sequence")
    if not isinstance(sequence, int) or sequence <= expected_sequence:
        api.speed(0)
        raise RuntimeError(f"Pan command sequence did not advance: {result}")
    timing = result.get("command_timing", {})
    latency = timing.get("total_ms", result.get("_client_elapsed_ms"))
    result["measured_elapsed_ms"] = latency
    return result, sequence


def move_to(
    api: GimbalApi,
    stream: ImuStream,
    integrator: YawIntegrator,
    target_deg: float,
    motor_sign_for_positive_yaw: int,
    rpm: int,
    expected_sequence: int,
) -> tuple[int, list[float], list[float]]:
    start_angle = integrator.angle_deg
    if abs(target_deg) >= MAX_ALLOWED_ANGLE_DEG:
        raise ValueError("target must stay inside the 85-degree hard guard")
    direction = 1 if target_deg > start_angle else -1
    command = direction * motor_sign_for_positive_yaw * rpm
    response, expected_sequence = command_speed(api, command, expected_sequence)
    print(json.dumps({"event": "move_started", "from_deg": round(start_angle, 3), "target_deg": target_deg, "rpm": command, "response": response}, ensure_ascii=False), flush=True)
    sample_rates: list[float] = []
    initial_latency = response.get("measured_elapsed_ms")
    command_latencies: list[float] = [float(initial_latency)] if isinstance(initial_latency, (int, float)) else []
    heartbeat_at = time.monotonic() + 0.35
    last_status_at = time.monotonic()
    try:
        while direction * (target_deg - integrator.angle_deg) > 0:
            sample = stream.read()
            rate = integrator.add(sample)
            sample_rates.append(rate)
            if abs(integrator.angle_deg) >= MAX_ALLOWED_ANGLE_DEG:
                raise RuntimeError(f"85-degree hard guard reached at {integrator.angle_deg:.2f} degrees")
            now = time.monotonic()
            if now >= heartbeat_at:
                response, expected_sequence = command_speed(api, command, expected_sequence)
                latency = response.get("measured_elapsed_ms")
                if isinstance(latency, (int, float)):
                    command_latencies.append(float(latency))
                print(json.dumps({
                    "event": "motion_heartbeat",
                    "yaw_deg": round(integrator.angle_deg, 3),
                    "yaw_rate_dps": round(rate, 3),
                    "speed_readback_rpm": response.get("speed_readback_rpm"),
                    "command_rtt_ms": latency,
                }, ensure_ascii=False), flush=True)
                heartbeat_at = time.monotonic() + 0.35
            elif now - last_status_at > 1.0:
                current = api.status()
                seq = current.get("safety", {}).get("motion_health", {}).get("1", {}).get("command_sequence")
                if not isinstance(seq, int):
                    raise RuntimeError("Pan command sequence disappeared from status snapshot")
                if seq > expected_sequence:
                    raise RuntimeError(f"another controller changed Pan command sequence ({expected_sequence} -> {seq})")
                last_status_at = now
        stop, expected_sequence = command_speed(api, 0, expected_sequence)
    except BaseException:
        raise
    stop_confirmation = confirm_stopped(api, stream, integrator)
    span = max(sample_rates) - min(sample_rates) if sample_rates else 0.0
    summary = {
        "event": "move_stopped",
        "target_deg": target_deg,
        "actual_deg": round(integrator.angle_deg, 3),
        "overshoot_deg": round(integrator.angle_deg - target_deg, 3),
        "yaw_rate_mean_dps": round(statistics.fmean(sample_rates), 3) if sample_rates else None,
        "yaw_rate_sigma_dps": round(statistics.pstdev(sample_rates), 3) if len(sample_rates) > 1 else None,
        "yaw_rate_range_dps": round(span, 3),
        "max_sample_gap_s": round(integrator.max_gap_seconds, 4),
        "command_rtt_p95_ms": round(sorted(command_latencies)[max(0, math.ceil(0.95 * len(command_latencies)) - 1)], 2) if command_latencies else None,
        "stop_command_readback_received": stop.get("verification") == "verified",
        "stop_speed_readback_rpm": stop.get("speed_readback_rpm"),
        "stop_confirmation": stop_confirmation,
    }
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    if not stop_confirmation["confirmed"]:
        raise RuntimeError(f"zero command was sent but physical stop was not confirmed: {stop_confirmation}")
    return expected_sequence, sample_rates, command_latencies
