#!/usr/bin/env python3
"""Pan-axis diagnostics using the LSM6DS3.

The normal test path is operator-run and guarded: it controls only CAN ID 1,
never toggles GPIO17/CAN enable, and sends a CAN zero-speed command on exit.
``--observe-only`` temporarily configures the IMU and compares it with encoder
readbacks, but sends no motor command. IMU yaw is relative gyro integration,
not an absolute heading measurement.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shlex
import select
import statistics
import subprocess
import sys
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any
from urllib.error import URLError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.motion.axis_calibration import motor_rpm_to_platform_degrees_per_second  # noqa: E402


NODE_ID = 1
MUTATING_API_PATHS = frozenset(
    {
        "/api/motor/speed",
        "/api/motor/speed/heartbeat",
        "/api/motor/stop",
        "/api/motor/zero",
        "/api/motor/enable",
        "/api/power/motor",
        "/api/experiment/sine-matrix",
    }
)
IMU_ADDRESS = "0x6b"
GYRO_SENSITIVITY_DPS_PER_LSB = 0.00875
ACCEL_SENSITIVITY_G_PER_LSB = 0.000061
MAX_ALLOWED_ANGLE_DEG = 85.0
SAMPLE_GAP_LIMIT_SECONDS = 0.2
ENCODER_MOTION_THRESHOLD_COUNTS = 3
IMU_GYRO_CHANGE_THRESHOLD_DPS = 2.0
IMU_GRAVITY_DIRECTION_THRESHOLD_DEG = 3.0
IMU_ACCEL_MAGNITUDE_THRESHOLD_G = 0.12
PLATFORM_TEST_SOFT_LIMIT_DEG = 80.0
STEADY_TEST_MAX_TRAVEL_DEG = 60.0
STEADY_HEARTBEAT_INTERVAL_SECONDS = 0.35
STEADY_MAX_STATUS_AGE_SECONDS = 2.5


@dataclass(frozen=True)
class Sample:
    timestamp: float
    gyro_dps: tuple[float, float, float]
    accel_g: tuple[float, float, float]


def decode_sensor_bytes(line: str, timestamp: float) -> Sample:
    values = re.findall(r"0x([0-9a-fA-F]{2})", line)
    if len(values) != 12:
        raise ValueError(f"expected 12 IMU bytes, got {len(values)}: {line!r}")
    data = bytes(int(value, 16) for value in values)
    words = [int.from_bytes(data[i : i + 2], "little", signed=True) for i in range(0, 12, 2)]
    gyro = tuple(value * GYRO_SENSITIVITY_DPS_PER_LSB for value in words[:3])
    accel = tuple(value * ACCEL_SENSITIVITY_G_PER_LSB for value in words[3:])
    return Sample(timestamp, gyro, accel)


def estimate_stationary(samples: list[Sample]) -> tuple[tuple[float, ...], tuple[float, ...]]:
    if len(samples) < 30:
        raise ValueError(f"too few stationary IMU samples: {len(samples)}")
    gyro_bias = tuple(statistics.fmean(sample.gyro_dps[i] for sample in samples) for i in range(3))
    accel_mean = tuple(statistics.fmean(sample.accel_g[i] for sample in samples) for i in range(3))
    gravity_magnitude = math.sqrt(sum(value * value for value in accel_mean))
    if not 0.8 <= gravity_magnitude <= 1.2:
        raise ValueError(f"IMU gravity magnitude is implausible: {gravity_magnitude:.3f} g")
    gravity_axis = tuple(value / gravity_magnitude for value in accel_mean)
    per_axis_sigma = tuple(
        statistics.pstdev(sample.gyro_dps[i] for sample in samples) for i in range(3)
    )
    if max(per_axis_sigma) > 1.5:
        raise ValueError(f"IMU is not stationary/noisy during calibration: sigma={per_axis_sigma}")
    return gyro_bias, gravity_axis


class GimbalApi:
    def __init__(self, base_url: str, timeout: float = 2.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout
        self.control_owner_id: str | None = None
        self.control_owner_server_clock_offset_ms: float | None = None

    @staticmethod
    def _base36(value: int) -> str:
        digits = "0123456789abcdefghijklmnopqrstuvwxyz"
        encoded = ""
        while value:
            value, remainder = divmod(value, 36)
            encoded = digits[remainder] + encoded
        return encoded or "0"

    def _new_mutation_key(self) -> str:
        if self.control_owner_id is None or self.control_owner_server_clock_offset_ms is None:
            self.status()
        if self.control_owner_id is None or self.control_owner_server_clock_offset_ms is None:
            raise RuntimeError("control owner identity/time is unavailable; refusing mutation")
        timestamp_ms = round(time.time_ns() / 1_000_000 + self.control_owner_server_clock_offset_ms)
        return f"{self.control_owner_id}.{self._base36(timestamp_ms)}.{uuid.uuid4().hex}"

    def _record_status_clock(self, result: dict[str, Any], elapsed_ms: float) -> None:
        gimbal = result.get("gimbal")
        if not isinstance(gimbal, dict):
            self.control_owner_id = None
            self.control_owner_server_clock_offset_ms = None
            return
        owner_id = gimbal.get("control_owner_instance_id")
        server_time_ms = gimbal.get("control_owner_time_unix_ms")
        if (
            not isinstance(owner_id, str)
            or re.fullmatch(r"[a-f0-9]{32}", owner_id) is None
            or isinstance(server_time_ms, bool)
            or not isinstance(server_time_ms, (int, float))
        ):
            self.control_owner_id = None
            self.control_owner_server_clock_offset_ms = None
            return
        self.control_owner_id = owner_id
        self.control_owner_server_clock_offset_ms = server_time_ms - (
            time.time_ns() / 1_000_000 - max(0.0, elapsed_ms) / 2
        )

    def _request(self, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        body = None if payload is None else json.dumps(payload).encode()
        headers = {"Content-Type": "application/json"} if body is not None else {}
        if body is not None and path in MUTATING_API_PATHS:
            headers["Idempotency-Key"] = self._new_mutation_key()
        request = Request(
            self.base_url + path,
            data=body,
            headers=headers,
            method="POST" if body is not None else "GET",
        )
        started = time.monotonic()
        try:
            with urlopen(request, timeout=self.timeout) as response:
                result = json.loads(response.read())
        except (OSError, URLError, TimeoutError) as exc:
            raise RuntimeError(f"gimbal API {path} failed: {exc}") from exc
        elapsed_ms = (time.monotonic() - started) * 1000.0
        result["_client_elapsed_ms"] = elapsed_ms
        if path == "/api/status":
            self._record_status_clock(result, elapsed_ms)
        return result

    def status(self) -> dict[str, Any]:
        result = self._request("/api/status")
        return result["gimbal"]

    def speed(self, speed_rpm: int) -> dict[str, Any]:
        result = self._request("/api/motor/speed", {"node_id": NODE_ID, "speed_rpm": speed_rpm})
        if result.get("status") != "ok" or result.get("verification") != "verified":
            raise RuntimeError(f"speed command not verified: {result}")
        return result

    def heartbeat(self, speed_rpm: int, lease_generation: int) -> dict[str, Any]:
        result = self._request(
            "/api/motor/speed/heartbeat",
            {
                "node_id": NODE_ID,
                "speed_rpm": speed_rpm,
                "lease_generation": lease_generation,
            },
        )
        if result.get("status") != "renewed" or result.get("can_command_sent") is not False:
            raise RuntimeError(f"speed lease heartbeat was not a no-CAN renewal: {result}")
        return result

    def motion_trace(self) -> dict[str, Any]:
        return self._request("/api/motion-trace?axis=1&limit=4096")


def ssh(host: str, remote: str, timeout: float = 5.0) -> str:
    result = subprocess.run(
        ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4", host, remote],
        check=True,
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    return result.stdout.strip()


class ImuStream:
    def __init__(self, host: str) -> None:
        self.host = host
        setup = ssh(
            host,
            "sudo -n sh -c 'set -eu; "
            "who=$(i2cget -y 1 0x6b 0x0f); "
            "a=$(i2cget -y 1 0x6b 0x10); "
            "g=$(i2cget -y 1 0x6b 0x11); "
            "c=$(i2cget -y 1 0x6b 0x12); "
            "printf \"%s %s %s %s\\n\" \"$who\" \"$a\" \"$g\" \"$c\"; "
            "i2cset -y 1 0x6b 0x10 0x30; "
            "i2cset -y 1 0x6b 0x11 0x30; "
            "i2cset -y 1 0x6b 0x12 0x44; "
            "printf \"%s %s %s %s\\n\" "
            "$(i2cget -y 1 0x6b 0x0f) "
            "$(i2cget -y 1 0x6b 0x10) "
            "$(i2cget -y 1 0x6b 0x11) "
            "$(i2cget -y 1 0x6b 0x12)'",
        )
        rows = [line.split() for line in setup.splitlines()]
        if len(rows) != 2 or rows[0][0].lower() != "0x69" or rows[1] != ["0x69", "0x30", "0x30", "0x44"]:
            raise RuntimeError(f"unexpected IMU identity/register configuration: {setup!r}")
        self.original = {0x10: int(rows[0][1], 16), 0x11: int(rows[0][2], 16), 0x12: int(rows[0][3], 16)}
        try:
            time.sleep(0.15)
            remote_stream_code = r"""
import importlib.util, json, signal, sys, time
from pathlib import Path

path = "/usr/local/libexec/pan-tilt-gimbal-imu-observer.py"
spec = importlib.util.spec_from_file_location("gimbal_imu_observer_stream", path)
if spec is None or spec.loader is None:
    raise RuntimeError("cannot load the deployed IMU reader")
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)
device = module.I2CDevice()
sensor = module.LSM6DS3(device, Path("/run/pan-tilt-gimbal-imu-observer"))
running = True
def stop(_signum, _frame):
    global running
    running = False
signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
latest_accel = None
try:
    while running:
        sample = sensor.read_sample()
        if sample is not None:
            if sample.accel_g is not None:
                latest_accel = sample.accel_g
            if sample.gyro_dps is not None and latest_accel is not None:
                print(json.dumps({
                    "timestamp": sample.gyro_monotonic,
                    "gyro_dps": sample.gyro_dps,
                    "accel_g": latest_accel,
                }, separators=(",", ":")), flush=True)
        else:
            time.sleep(module.SAMPLE_POLL_SECONDS)
finally:
    device.close()
"""
            remote_stream = (
                "sudo -n timeout 60s /usr/bin/python3 -u -c "
                + shlex.quote(remote_stream_code)
            )
            self.process = subprocess.Popen(
                ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4", host, remote_stream],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                bufsize=0,
            )
            self.read_buffer = bytearray()
        except BaseException:
            restore = "; ".join(
                f"i2cset -y 1 0x6b 0x{reg:02x} 0x{value:02x}"
                for reg, value in self.original.items()
            )
            ssh(self.host, f"sudo -n sh -c 'set -eu; {restore}'")
            raise

    def read(self, timeout: float = SAMPLE_GAP_LIMIT_SECONDS) -> Sample:
        if self.process.stdout is None:
            raise RuntimeError("IMU stream has no output")
        fd = self.process.stdout.fileno()
        deadline = time.monotonic() + timeout
        while b"\n" not in self.read_buffer:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("IMU sample stream stalled; issuing motor stop")
            ready, _, _ = select.select([fd], [], [], remaining)
            if not ready:
                raise TimeoutError("IMU sample stream stalled; issuing motor stop")
            chunk = os.read(fd, 4096)
            if not chunk:
                raise RuntimeError(f"IMU SSH stream ended (exit={self.process.poll()})")
            self.read_buffer.extend(chunk)
        line, _, rest = self.read_buffer.partition(b"\n")
        self.read_buffer = bytearray(rest)
        record = json.loads(line)
        timestamp = float(record["timestamp"])
        gyro = tuple(float(value) for value in record["gyro_dps"])
        accel = tuple(float(value) for value in record["accel_g"])
        if len(gyro) != 3 or len(accel) != 3 or not math.isfinite(timestamp):
            raise ValueError(f"invalid IMU stream record: {record!r}")
        return Sample(timestamp, gyro, accel)

    def close(self) -> None:
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
        restore = "; ".join(f"i2cset -y 1 0x6b 0x{reg:02x} 0x{value:02x}" for reg, value in self.original.items())
        ssh(self.host, f"sudo -n sh -c 'set -eu; {restore}'")


class YawIntegrator:
    def __init__(self, bias: tuple[float, ...], axis: tuple[float, ...]) -> None:
        self.bias = bias
        self.axis = axis
        self.angle_deg = 0.0
        self.previous: tuple[float, float] | None = None
        self.rates: list[float] = []
        self.max_gap_seconds = 0.0

    def add(self, sample: Sample) -> float:
        rate = sum((sample.gyro_dps[i] - self.bias[i]) * self.axis[i] for i in range(3))
        if abs(rate) > 245.0:
            raise RuntimeError(f"IMU gyro saturated/implausible: {rate:.1f} deg/s")
        self.rates.append(rate)
        if self.previous is not None:
            previous_time, previous_rate = self.previous
            dt = sample.timestamp - previous_time
            self.max_gap_seconds = max(self.max_gap_seconds, dt)
            if dt <= 0 or dt > SAMPLE_GAP_LIMIT_SECONDS:
                raise TimeoutError(f"IMU sample gap {dt:.3f}s; issuing motor stop")
            self.angle_deg += (previous_rate + rate) * 0.5 * dt
        self.previous = (sample.timestamp, rate)
        return rate


def preflight(api: GimbalApi) -> tuple[dict[str, Any], int]:
    gimbal = api.status()
    if not gimbal.get("motor_power", {}).get("enabled"):
        raise RuntimeError("GPIO17 motor power is off; test will not toggle it")
    axes = {axis.get("node_id"): axis for axis in gimbal.get("axes", [])}
    pan = axes.get(NODE_ID, {})
    if not pan.get("online") or pan.get("can_enabled") is not True or not near_zero_speed(pan.get("speed_rpm")):
        raise RuntimeError(f"Pan must be online, CAN-enabled and stopped: {pan}")
    safety_axis = gimbal.get("safety", {}).get("axes", {}).get("1", {})
    if safety_axis.get("active"):
        raise RuntimeError("Pan already has an active speed lease")
    motion = gimbal.get("safety", {}).get("motion_health", {}).get("1", {})
    sequence = motion.get("command_sequence")
    if not isinstance(sequence, int):
        raise RuntimeError("cannot establish Pan command sequence for conflict detection")
    return gimbal, sequence


def near_zero_speed(speed_rpm: Any) -> bool:
    """The 0x32 signed integer readback flickers by one RPM while stationary."""
    return isinstance(speed_rpm, int) and abs(speed_rpm) <= 1


def stop_readbacks_confirmed(samples: list[dict[str, Any]]) -> bool:
    """Require a near-zero latest speed and a stable encoder across two reads.

    During deceleration, the previous 0x32 sample can lag by a few RPM even
    after the encoder has stopped changing. The final sample must be near zero
    and both encoder readings must agree; a stale speed value alone is never
    accepted as proof of a stop.
    """
    if len(samples) < 2:
        return False
    previous, latest = samples[-2:]
    previous_rpm = previous.get("rpm")
    latest_rpm = latest.get("rpm")
    previous_count = previous.get("encoder_counts")
    latest_count = latest.get("encoder_counts")
    return (
        isinstance(previous_rpm, int)
        and abs(previous_rpm) <= 3
        and near_zero_speed(latest_rpm)
        and isinstance(previous_count, int)
        and isinstance(latest_count, int)
        and abs(latest_count - previous_count) <= 3
    )


def verify_quiescent(api: GimbalApi, initial: dict[str, Any], expected_sequence: int) -> None:
    axes = {axis.get("node_id"): axis for axis in initial.get("axes", [])}
    first_count = axes[NODE_ID].get("encoder_cumulative_counts")
    counts: list[int] = []
    for _ in range(3):
        time.sleep(0.45)
        state = api.status()
        axis = next(axis for axis in state.get("axes", []) if axis.get("node_id") == NODE_ID)
        if not axis.get("online") or axis.get("can_enabled") is not True or not near_zero_speed(axis.get("speed_rpm")):
            raise RuntimeError(f"Pan is not stationary before test: {axis}")
        motion = state.get("safety", {}).get("motion_health", {}).get("1", {})
        sequence = motion.get("command_sequence")
        if isinstance(sequence, int) and sequence > expected_sequence:
            raise RuntimeError(f"a newer Pan command appeared before the test ({expected_sequence} -> {sequence})")
        count = axis.get("encoder_cumulative_counts")
        if not isinstance(count, int):
            raise RuntimeError("Pan encoder count is unavailable for stationary check")
        counts.append(count)
    if not isinstance(first_count, int) or max([first_count, *counts]) - min([first_count, *counts]) > 3:
        raise RuntimeError(f"Pan encoder moved during stationary check: {[first_count, *counts]}")
    print(json.dumps({"event": "stationary_check_passed", "encoder_counts": [first_count, *counts], "allowed_span_counts": 3}, ensure_ascii=False), flush=True)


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


def collect(integrator: YawIntegrator, stream: ImuStream, duration: float) -> list[float]:
    end = time.monotonic() + duration
    collected: list[float] = []
    while time.monotonic() < end:
        sample = stream.read()
        collected.append(integrator.add(sample))
    return collected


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


def mean_vector(vectors: list[tuple[float, float, float]]) -> tuple[float, float, float] | None:
    if not vectors:
        return None
    return tuple(statistics.fmean(vector[axis] for vector in vectors) for axis in range(3))


def vector_magnitude(vector: tuple[float, float, float] | None) -> float | None:
    if vector is None:
        return None
    return math.sqrt(sum(value * value for value in vector))


def vector_angle_degrees(
    first: tuple[float, float, float] | None,
    second: tuple[float, float, float] | None,
) -> float | None:
    if first is None or second is None:
        return None
    first_norm = vector_magnitude(first)
    second_norm = vector_magnitude(second)
    if first_norm is None or second_norm is None or first_norm == 0 or second_norm == 0:
        return None
    cosine = sum(first[i] * second[i] for i in range(3)) / (first_norm * second_norm)
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def classify_motion_evidence(
    *,
    encoder_span_counts: int | None,
    encoder_motion_threshold_counts: int,
    imu_baseline_valid: bool,
    gyro_change_peak_dps: float | None,
    gravity_direction_change_deg: float | None,
    accel_magnitude_deviation_g: float | None,
) -> str:
    """Classify only observed evidence; never infer who caused movement.

    The accelerometer can reveal a change in gravity direction (tilt), but it
    cannot provide absolute yaw. Gyro changes are relative to this capture's
    initial baseline, so a constant rate at capture start remains ambiguous.
    """
    encoder_motion = (
        encoder_span_counts is not None
        and encoder_span_counts > encoder_motion_threshold_counts
    )
    imu_activity = (
        (gyro_change_peak_dps is not None and gyro_change_peak_dps > IMU_GYRO_CHANGE_THRESHOLD_DPS)
        or (
            gravity_direction_change_deg is not None
            and gravity_direction_change_deg > IMU_GRAVITY_DIRECTION_THRESHOLD_DEG
        )
        or (
            accel_magnitude_deviation_g is not None
            and accel_magnitude_deviation_g > IMU_ACCEL_MAGNITUDE_THRESHOLD_G
        )
    )
    if encoder_span_counts is None:
        return "encoder_unavailable_imu_only"
    if not imu_baseline_valid:
        if encoder_motion:
            return "encoder_activity_imu_unreliable"
        return "imu_baseline_unreliable"
    if encoder_motion and imu_activity:
        return "encoder_and_imu_activity"
    if encoder_motion:
        return "encoder_activity_only"
    if imu_activity:
        return "imu_activity_without_encoder_change"
    return "no_motion_signal_during_capture"


def observe_only(api: GimbalApi, host: str, duration: float) -> int:
    """Temporarily sample the IMU and encoder without sending motor commands."""
    initial = api.status()
    initial_axes = {axis.get("node_id"): axis for axis in initial.get("axes", [])}
    initial_pan = initial_axes.get(NODE_ID, {})
    initial_count = initial_pan.get("encoder_cumulative_counts")
    initial_speed = initial_pan.get("speed_rpm")
    initial_lease = initial.get("safety", {}).get("axes", {}).get("1", {}).get("active")
    print(json.dumps({
        "event": "observation_started",
        "mode": "read_only_no_motor_commands",
        "duration_seconds": duration,
        "gpio17": "untouched",
        "motor_commands": "none",
        "pan_initial_encoder_counts": initial_count,
        "pan_initial_speed_rpm": initial_speed,
        "pan_initial_lease_active": initial_lease,
    }, ensure_ascii=False), flush=True)

    stream = ImuStream(host)
    sensor_config_restored = False
    try:
        baseline: list[Sample] = []
        while len(baseline) < 120:
            baseline.append(stream.read(timeout=1.0))

        bias: tuple[float, ...] | None = None
        gravity_axis: tuple[float, ...] | None = None
        baseline_error: str | None = None
        try:
            bias, gravity_axis = estimate_stationary(baseline)
        except ValueError as exc:
            baseline_error = str(exc)

        baseline_gimbal = api.status()
        baseline_pan = next(
            (axis for axis in baseline_gimbal.get("axes", []) if axis.get("node_id") == NODE_ID),
            {},
        )
        baseline_count = baseline_pan.get("encoder_cumulative_counts")
        baseline_age = baseline_gimbal.get("status_age_seconds")
        initial_stopped = (
            near_zero_speed(initial_speed)
            and initial_lease is False
            and isinstance(initial_count, int)
            and isinstance(baseline_count, int)
            and abs(baseline_count - initial_count) <= ENCODER_MOTION_THRESHOLD_COUNTS
            and baseline_pan.get("online") is True
            and isinstance(baseline_age, (int, float))
            and baseline_age <= 1.2
        )
        baseline_gravity_delta = vector_angle_degrees(
            mean_vector([sample.accel_g for sample in baseline[:40]]),
            mean_vector([sample.accel_g for sample in baseline[-40:]]),
        )
        baseline_valid = (
            bias is not None
            and initial_stopped
            and baseline_gravity_delta is not None
            and baseline_gravity_delta <= IMU_GRAVITY_DIRECTION_THRESHOLD_DEG
        )

        integrator = YawIntegrator(bias, gravity_axis) if baseline_valid and bias is not None and gravity_axis is not None else None
        observed: list[Sample] = []
        encoder_samples: list[dict[str, Any]] = []
        if isinstance(initial_count, int):
            encoder_samples.append({"count": initial_count, "speed_rpm": initial_speed})
        if isinstance(baseline_count, int) and baseline_pan.get("online") is True and isinstance(baseline_age, (int, float)) and baseline_age <= 1.2:
            encoder_samples.append({"count": baseline_count, "speed_rpm": baseline_pan.get("speed_rpm")})

        start = time.monotonic()
        end = start + duration
        next_status = start
        integrator_error: str | None = None
        while time.monotonic() < end:
            sample = stream.read(timeout=min(SAMPLE_GAP_LIMIT_SECONDS, max(0.05, end - time.monotonic())))
            observed.append(sample)
            if integrator is not None and integrator_error is None:
                try:
                    integrator.add(sample)
                except (RuntimeError, TimeoutError) as exc:
                    integrator_error = str(exc)
            if time.monotonic() >= next_status:
                gimbal = api.status()
                age = gimbal.get("status_age_seconds")
                axis = next(
                    (item for item in gimbal.get("axes", []) if item.get("node_id") == NODE_ID),
                    {},
                )
                count = axis.get("encoder_cumulative_counts")
                if axis.get("online") is True and isinstance(count, int) and isinstance(age, (int, float)) and age <= 1.2:
                    encoder_samples.append({"count": count, "speed_rpm": axis.get("speed_rpm")})
                next_status = time.monotonic() + 0.7

        final_gimbal = api.status()
        final_pan = next(
            (axis for axis in final_gimbal.get("axes", []) if axis.get("node_id") == NODE_ID),
            {},
        )
        final_count = final_pan.get("encoder_cumulative_counts")
        final_age = final_gimbal.get("status_age_seconds")
        if final_pan.get("online") is True and isinstance(final_count, int) and isinstance(final_age, (int, float)) and final_age <= 1.2:
            encoder_samples.append({"count": final_count, "speed_rpm": final_pan.get("speed_rpm")})

        counts = [item["count"] for item in encoder_samples if isinstance(item.get("count"), int)]
        encoder_span = max(counts) - min(counts) if counts else None
        encoder_motion = encoder_span is not None and encoder_span > ENCODER_MOTION_THRESHOLD_COUNTS
        baseline_gyro = mean_vector([sample.gyro_dps for sample in baseline])
        final_gyro = mean_vector([sample.gyro_dps for sample in observed[-min(40, len(observed)):]])
        gyro_change_peak = None
        gyro_mean_shift = vector_magnitude(
            tuple(final_gyro[i] - baseline_gyro[i] for i in range(3))
            if final_gyro is not None and baseline_gyro is not None
            else None
        )
        if baseline_gyro is not None and observed:
            gyro_change_peak = max(
                vector_magnitude(tuple(sample.gyro_dps[i] - baseline_gyro[i] for i in range(3))) or 0.0
                for sample in observed
            )
        gravity_change = vector_angle_degrees(
            mean_vector([sample.accel_g for sample in baseline[-40:]]),
            mean_vector([sample.accel_g for sample in observed[-min(40, len(observed)):]]),
        )
        baseline_accel_magnitude = vector_magnitude(mean_vector([sample.accel_g for sample in baseline]))
        accel_deviation = None
        if baseline_accel_magnitude is not None and observed:
            accel_deviation = max(
                abs((vector_magnitude(sample.accel_g) or 0.0) - baseline_accel_magnitude)
                for sample in observed
            )
        raw_gyro_peak = max((vector_magnitude(sample.gyro_dps) or 0.0 for sample in observed), default=None)
        relative_yaw = integrator.angle_deg if integrator is not None else None

        # A non-zero gyro baseline is exposed, never silently called motion or
        # drift: a constant yaw rate and a gyro zero-rate offset are not
        # separable from a single capture without an independent yaw reference.
        classification = classify_motion_evidence(
            encoder_span_counts=encoder_span,
            encoder_motion_threshold_counts=ENCODER_MOTION_THRESHOLD_COUNTS,
            imu_baseline_valid=baseline_valid and integrator_error is None,
            gyro_change_peak_dps=gyro_change_peak,
            gravity_direction_change_deg=gravity_change,
            accel_magnitude_deviation_g=accel_deviation,
        )
        stream.close()
        sensor_config_restored = True
        print(json.dumps({
            "event": "observation_complete",
            "sensor": "LSM6DS3_WHO_AM_I_0x69",
            "sensor_config_restored_on_exit": sensor_config_restored,
            "motor_commands": "none",
            "gpio17": "untouched",
            "samples": {"baseline": len(baseline), "observed": len(observed)},
            "baseline_valid_for_relative_comparison": baseline_valid and integrator_error is None,
            "baseline_error": baseline_error,
            "baseline_pan_stopped_and_encoder_stable": initial_stopped,
            "baseline_gravity_direction_change_deg": round(baseline_gravity_delta, 3) if baseline_gravity_delta is not None else None,
            "gyro_mean_baseline_dps": [round(value, 3) for value in baseline_gyro] if baseline_gyro is not None else None,
            "gyro_mean_shift_dps": round(gyro_mean_shift, 3) if gyro_mean_shift is not None else None,
            "gyro_peak_change_from_baseline_dps": round(gyro_change_peak, 3) if gyro_change_peak is not None else None,
            "gyro_raw_peak_magnitude_dps": round(raw_gyro_peak, 3) if raw_gyro_peak is not None else None,
            "relative_gyro_integral_yaw_deg_not_absolute": round(relative_yaw, 3) if relative_yaw is not None else None,
            "gravity_direction_change_deg_tilt_only_not_yaw": round(gravity_change, 3) if gravity_change is not None else None,
            "accel_magnitude_max_deviation_g": round(accel_deviation, 4) if accel_deviation is not None else None,
            "pan_encoder_samples": encoder_samples,
            "pan_encoder_span_counts": encoder_span,
            "pan_encoder_span_motor_shaft_degrees": round(encoder_span * 360.0 / 16384.0, 3) if encoder_span is not None else None,
            "pan_encoder_motion_observed": encoder_motion if encoder_span is not None else None,
            "classification": classification,
            "imu_stream_error": integrator_error,
            "limits": [
                "only this capture window is assessed; it cannot reconstruct an earlier unlogged event",
                "a constant yaw rate and gyro zero-rate offset are ambiguous without independent yaw reference",
                "encoder movement does not prove whether it was human, motor, or coupling motion",
            ],
        }, ensure_ascii=False), flush=True)
        return 0
    finally:
        if not sensor_config_restored:
            stream.close()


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


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--api", default="http://100.99.30.38:8765")
    parser.add_argument("--ssh-host", default="chenliangyu@100.99.30.38")
    parser.add_argument("--rpm", type=int, default=5, help="low-speed test command; defaults to 5 RPM")
    parser.add_argument("--target-deg", type=float, default=30.0, help="relative sweep target; defaults to +/-30 degrees")
    parser.add_argument("--single-pulse-rpm", type=int, help="send one signed low-speed command, then stop (no heartbeat refresh)")
    parser.add_argument("--single-pulse-seconds", type=float, help="duration for --single-pulse-rpm; limited to 0.75 seconds")
    parser.add_argument("--steady-speed-rpm", type=int, help="hold one verified F6 target, renewing lease without resending CAN")
    parser.add_argument("--steady-seconds", type=float, help="steady capture duration; limited by the platform travel guard")
    parser.add_argument("--calibrate-only", action="store_true", help="check IMU and CAN readiness without moving the platform")
    parser.add_argument("--observe-only", action="store_true", help="compare temporary IMU readings with the Pan encoder; sends no motor commands")
    parser.add_argument("--observe-seconds", type=float, default=15.0, help="observation window for --observe-only (5..45 seconds)")
    args = parser.parse_args()
    if not 1 <= args.rpm <= 20:
        parser.error("--rpm must be between 1 and 20 for this guarded test")
    if not 5 <= args.target_deg <= 70:
        parser.error("--target-deg must be between 5 and 70, inside the 85-degree hard guard")
    if (args.single_pulse_rpm is None) != (args.single_pulse_seconds is None):
        parser.error("--single-pulse-rpm and --single-pulse-seconds must be provided together")
    if args.single_pulse_rpm is not None and (not 1 <= abs(args.single_pulse_rpm) <= 5 or not 0 < args.single_pulse_seconds <= 0.75):
        parser.error("single-pulse test is limited to 1..5 RPM and 0..0.75 seconds")
    if (args.steady_speed_rpm is None) != (args.steady_seconds is None):
        parser.error("--steady-speed-rpm and --steady-seconds must be provided together")
    if args.steady_speed_rpm is not None:
        if not 1 <= abs(args.steady_speed_rpm) <= 30 or not 1.0 <= args.steady_seconds <= 8.0:
            parser.error("steady tests are limited to 1..30 RPM and 1..8 seconds")
        if abs(args.steady_speed_rpm) * (args.steady_seconds + 1.0) + 5.0 > STEADY_TEST_MAX_TRAVEL_DEG:
            parser.error("steady test exceeds the 60-degree travel budget including stop reserve")
    if args.steady_speed_rpm is not None and args.single_pulse_rpm is not None:
        parser.error("steady-speed and single-pulse modes are mutually exclusive")
    if not 5.0 <= args.observe_seconds <= 45.0:
        parser.error("--observe-seconds must be between 5 and 45 seconds")

    api = GimbalApi(args.api)
    if args.observe_only:
        try:
            return observe_only(api, args.ssh_host, args.observe_seconds)
        except Exception as exc:  # noqa: BLE001
            print(json.dumps({"event": "observation_failed", "error": str(exc), "motor_commands": "none", "gpio17": "untouched"}, ensure_ascii=False), file=sys.stderr, flush=True)
            return 2
    gimbal, sequence = preflight(api)
    print(json.dumps({
        "event": "preflight_passed",
        "pan_encoder_deg_motor_shaft": gimbal["axes"][0].get("encoder_cumulative_degrees"),
        "pan_can_enabled": True,
        "gpio17": "left unchanged",
        "motor2": "untouched",
        "command_sequence": sequence,
        "rpm_limit": args.rpm,
        "angle_limit_deg": MAX_ALLOWED_ANGLE_DEG,
    }, ensure_ascii=False), flush=True)
    try:
        verify_quiescent(api, gimbal, sequence)
    except Exception as exc:  # noqa: BLE001
        print(json.dumps({"event": "test_aborted", "error": str(exc), "motion": "not started"}, ensure_ascii=False), file=sys.stderr, flush=True)
        return 2

    stream: ImuStream | None = None
    motion_may_be_active = False
    zero_verified = False
    try:
        stream = ImuStream(args.ssh_host)
        calibration: list[Sample] = []
        while len(calibration) < 120:
            calibration.append(stream.read(timeout=1.0))
        bias, gravity_axis = estimate_stationary(calibration)
        integrator = YawIntegrator(bias, gravity_axis)
        quiet = collect(integrator, stream, 0.5)
        quiet_peak = max((abs(rate) for rate in quiet), default=0.0)
        if abs(integrator.angle_deg) > 2.0 or quiet_peak > 8.0:
            raise RuntimeError(f"IMU baseline unstable; no movement attempted (drift={integrator.angle_deg:.2f}°, peak={quiet_peak:.2f}°/s)")
        print(json.dumps({
            "event": "imu_calibrated",
            "samples": len(calibration),
            "gyro_bias_dps": [round(value, 3) for value in bias],
            "gravity_axis": [round(value, 4) for value in gravity_axis],
            "quiet_drift_deg": round(integrator.angle_deg, 3),
            "quiet_peak_yaw_rate_dps": round(quiet_peak, 3),
        }, ensure_ascii=False), flush=True)
        if args.calibrate_only:
            print(json.dumps({"event": "calibration_complete", "motion": "not requested"}, ensure_ascii=False), flush=True)
            return 0

        if args.steady_speed_rpm is not None:
            motion_may_be_active = True
            summary, sequence = steady_speed_test(
                api,
                stream,
                integrator,
                args.steady_speed_rpm,
                args.steady_seconds,
                sequence,
            )
            motion_may_be_active = False
            print(json.dumps(summary, ensure_ascii=False), flush=True)
            return 0

        if args.single_pulse_rpm is not None:
            motion_may_be_active = True
            response, sequence = command_speed(api, args.single_pulse_rpm, sequence)
            rates = collect(integrator, stream, args.single_pulse_seconds)
            if abs(integrator.angle_deg) >= MAX_ALLOWED_ANGLE_DEG:
                raise RuntimeError(f"85-degree hard guard reached at {integrator.angle_deg:.2f} degrees")
            stop, sequence = command_speed(api, 0, sequence)
            stop_confirmation = confirm_stopped(api, stream, integrator, timeout=6.0)
            zero_verified = bool(stop_confirmation["confirmed"])
            motion_may_be_active = not zero_verified
            if not zero_verified:
                raise RuntimeError(f"single-pulse stop or IMU continuity not confirmed: {stop_confirmation}")
            motion_may_be_active = False
            final = api.status()
            axis = next(axis for axis in final["axes"] if axis.get("node_id") == NODE_ID)
            print(json.dumps({
                "event": "single_pulse_complete",
                "command_rpm": args.single_pulse_rpm,
                "duration_s": args.single_pulse_seconds,
                "relative_yaw_deg": round(integrator.angle_deg, 3),
                "yaw_rate_mean_dps": round(statistics.fmean(rates), 3) if rates else None,
                "yaw_rate_sigma_dps": round(statistics.pstdev(rates), 3) if len(rates) > 1 else None,
                "yaw_rate_range_dps": round(max(rates) - min(rates), 3) if rates else None,
                "max_sample_gap_s": round(integrator.max_gap_seconds, 4),
                "start_command_rtt_ms": response.get("measured_elapsed_ms"),
                "stop_speed_readback_rpm": stop.get("speed_readback_rpm"),
                "stop_confirmation": stop_confirmation,
                "pan_speed_rpm": axis.get("speed_rpm"),
                "motor_power_unchanged": final.get("motor_power", {}).get("enabled") is True,
                "motor2": "untouched",
            }, ensure_ascii=False), flush=True)
            return 0

        # A short, bounded positive pulse reveals how the motor direction maps
        # onto actual platform yaw; it is stopped before the guarded sweep.
        motion_may_be_active = True
        response, sequence = command_speed(api, args.rpm, sequence)
        pilot_rates = collect(integrator, stream, 0.25)
        pilot_delta = integrator.angle_deg
        print(json.dumps({
            "event": "direction_pulse_observed",
            "command_rpm": args.rpm,
            "actual_yaw_deg": round(pilot_delta, 3),
            "yaw_rate_mean_dps": round(statistics.fmean(pilot_rates), 3),
            "speed_readback_rpm": response.get("speed_readback_rpm"),
        }, ensure_ascii=False), flush=True)
        stop, sequence = command_speed(api, 0, sequence)
        stop_confirmation = confirm_stopped(api, stream, integrator)
        zero_verified = bool(stop_confirmation["confirmed"])
        motion_may_be_active = not zero_verified
        if not zero_verified:
            raise RuntimeError(f"pilot stop or IMU continuity not confirmed: {stop_confirmation}")
        if abs(pilot_delta) < 0.5:
            raise RuntimeError(f"Pan motor/IMU direction cannot be resolved safely: 0.25s at {args.rpm} RPM produced {pilot_delta:.3f}°; stopped")
        motor_sign_for_positive_yaw = 1 if pilot_delta > 0 else -1
        print(json.dumps({
            "event": "direction_pulse_stopped",
            "command_rpm": args.rpm,
            "actual_yaw_deg": round(pilot_delta, 3),
            "yaw_rate_mean_dps": round(statistics.fmean(pilot_rates), 3),
            "speed_readback_rpm": response.get("speed_readback_rpm"),
            "stop_verified": zero_verified,
            "stop_speed_readback_rpm": stop.get("speed_readback_rpm"),
            "stop_confirmation": stop_confirmation,
            "motor_sign_for_positive_yaw": motor_sign_for_positive_yaw,
        }, ensure_ascii=False), flush=True)

        motion_may_be_active = True
        sequence, _, _ = move_to(api, stream, integrator, args.target_deg, motor_sign_for_positive_yaw, args.rpm, sequence)
        motion_may_be_active = False
        motion_may_be_active = True
        sequence, _, _ = move_to(api, stream, integrator, -args.target_deg, motor_sign_for_positive_yaw, args.rpm, sequence)
        motion_may_be_active = False
        motion_may_be_active = True
        sequence, _, _ = move_to(api, stream, integrator, 0.0, motor_sign_for_positive_yaw, args.rpm, sequence)
        motion_may_be_active = False
        final = api.status()
        axis = next(axis for axis in final["axes"] if axis.get("node_id") == NODE_ID)
        if not near_zero_speed(axis.get("speed_rpm")):
            raise RuntimeError(f"final Pan stop not reflected in status: {axis}")
        print(json.dumps({
            "event": "test_complete",
            "final_relative_yaw_deg": round(integrator.angle_deg, 3),
            "pan_speed_rpm": axis.get("speed_rpm"),
            "pan_encoder_cumulative_degrees_motor_shaft": axis.get("encoder_cumulative_degrees"),
            "pan_encoder_delta_degrees_motor_shaft": round(
                (axis["encoder_cumulative_counts"] - next(item for item in gimbal["axes"] if item.get("node_id") == NODE_ID)["encoder_cumulative_counts"])
                * 360.0 / 16384.0,
                3,
            ),
            "gpio17": final.get("motor_power"),
        }, ensure_ascii=False), flush=True)
        return 0
    except BaseException as exc:
        if motion_may_be_active:
            try:
                stop = api.speed(0)
                stop_confirmation = confirm_stopped(api, stream, integrator) if stream is not None and "integrator" in locals() else {"confirmed": False}
                zero_verified = bool(stop_confirmation["confirmed"])
                motion_may_be_active = False  # stop command accepted; never restart motion on exit
                print(json.dumps({"event": "emergency_stop_confirmation", "speed_readback_rpm": stop.get("speed_readback_rpm"), **stop_confirmation}, ensure_ascii=False), flush=True)
            except Exception as stop_error:  # noqa: BLE001
                print(f"STOP COMMAND FAILED (GPIO17 intentionally left on): {stop_error}", file=sys.stderr, flush=True)
        print(json.dumps({"event": "test_aborted", "error": str(exc), "zero_verified": zero_verified, "yaw_deg": round(integrator.angle_deg, 3) if "integrator" in locals() else None}, ensure_ascii=False), file=sys.stderr, flush=True)
        return 2
    finally:
        if motion_may_be_active:
            try:
                api.speed(0)
            except Exception as stop_error:  # noqa: BLE001
                print(f"FINAL STOP COMMAND FAILED (GPIO17 intentionally left on): {stop_error}", file=sys.stderr, flush=True)
        if stream is not None:
            try:
                stream.close()
            except Exception as restore_error:  # noqa: BLE001
                print(f"IMU register restore failed: {restore_error}", file=sys.stderr, flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
