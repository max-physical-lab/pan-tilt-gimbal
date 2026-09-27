#!/usr/bin/env python3
"""Continuous, non-actuating IMU/encoder observer for the Pan-Tilt Gimbal.

This process owns only the LSM6DS3 I2C sensor and performs GET requests to the
gimbal API for encoder context. It never opens CAN, writes motor commands, or
changes GPIO. The sensor is sampled at its configured 52 Hz output rate; only
motion transitions and a low-rate health heartbeat are persisted.
"""

from __future__ import annotations

import argparse
import ctypes
import errno
import json
import hashlib
import math
import os
import re
import signal
import statistics
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any
from urllib.error import URLError
from urllib.request import Request, urlopen


SOURCE_ROOT = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SOURCE_ROOT))
from gimbalctl.release_identity import runtime_release_identity  # noqa: E402


I2C_RDWR = 0x0707
I2C_M_RD = 0x0001
I2C_ADDRESS = 0x6B
WHO_AM_I_REGISTER = 0x0F
CTRL1_XL = 0x10
CTRL2_G = 0x11
CTRL3_C = 0x12
STATUS_REGISTER = 0x1E
OUTX_L_G = 0x22
OUTX_L_XL = 0x28
WHO_AM_I_LSM6DS3 = 0x69
IMU_CONFIGURATION = {CTRL1_XL: 0x30, CTRL2_G: 0x30, CTRL3_C: 0x44}
GYRO_DPS_PER_LSB = 0.00875
ACCEL_G_PER_LSB = 0.000061
SAMPLE_POLL_SECONDS = 0.01
SUMMARY_PERIOD_SECONDS = 1.0
SENSOR_STARTUP_SETTLE_SECONDS = 0.2
API_POLL_SECONDS = 0.8
API_TIMEOUT_SECONDS = 1.5
CAPTURE_OWNER_MAX_AGE_SECONDS = 3.0
BASELINE_WINDOW_SECONDS = 5.0
BASELINE_MIN_SAMPLES = 150
BASELINE_GYRO_RATE_AMBIGUITY_DPS = 3.0
ENCODER_MOTION_COUNTS = 3
GYRO_ACTIVITY_DPS = 2.0
TILT_ACTIVITY_DEGREES = 3.0
ACCEL_ACTIVITY_G = 0.12
UNBASELINED_GYRO_VARIATION_DPS = 1.5
EVENT_QUIET_SECONDS = 2.0
MIN_FRESH_SAMPLES_PER_WINDOW = 20
MAX_SAMPLE_AGE_SECONDS = 0.15
HEARTBEAT_SECONDS = 60.0
JOURNAL_MAX_BYTES = 4 * 1024 * 1024
JOURNAL_KEEP_RECORDS = 256


class I2CMessage(ctypes.Structure):
    _fields_ = [
        ("addr", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("length", ctypes.c_uint16),
        ("buffer", ctypes.POINTER(ctypes.c_uint8)),
    ]


class I2CRdwrData(ctypes.Structure):
    _fields_ = [("messages", ctypes.POINTER(I2CMessage)), ("count", ctypes.c_uint32)]


_LIBC = ctypes.CDLL(None, use_errno=True)
_LIBC.ioctl.argtypes = [ctypes.c_int, ctypes.c_ulong, ctypes.c_void_p]
_LIBC.ioctl.restype = ctypes.c_int


class I2CDevice:
    """Minimal I2C_RDWR access, using only Python's standard library."""

    def __init__(self, path: str = "/dev/i2c-1", address: int = I2C_ADDRESS) -> None:
        self.path = path
        self.address = address
        self.fd = os.open(path, os.O_RDWR | os.O_CLOEXEC)

    def _transfer(self, messages: Any) -> None:
        request = I2CRdwrData(messages, len(messages))
        result = _LIBC.ioctl(self.fd, I2C_RDWR, ctypes.byref(request))
        if result < 0:
            error = ctypes.get_errno()
            raise OSError(error, os.strerror(error), self.path)
        if result != len(messages):
            raise OSError(errno.EIO, f"short I2C transfer: {result}/{len(messages)}", self.path)

    def read_registers(self, register: int, length: int) -> bytes:
        address_buffer = (ctypes.c_uint8 * 1)(register)
        read_buffer = (ctypes.c_uint8 * length)()
        messages = (I2CMessage * 2)(
            I2CMessage(self.address, 0, 1, address_buffer),
            I2CMessage(self.address, I2C_M_RD, length, read_buffer),
        )
        self._transfer(messages)
        return bytes(read_buffer)

    def write_register(self, register: int, value: int) -> None:
        write_buffer = (ctypes.c_uint8 * 2)(register, value)
        messages = (I2CMessage * 1)(I2CMessage(self.address, 0, 2, write_buffer))
        self._transfer(messages)

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


@dataclass(frozen=True)
class ImuSample:
    monotonic: float
    gyro_dps: tuple[float, float, float] | None
    accel_g: tuple[float, float, float] | None
    gyro_monotonic: float | None = None
    accel_monotonic: float | None = None
    i2c_read_seconds: float = 0.0
    gyro_raw: tuple[int, int, int] | None = None
    accel_raw: tuple[int, int, int] | None = None


def _signed_word(low: int, high: int) -> int:
    value = low | (high << 8)
    return value - 65536 if value & 0x8000 else value


def _decode_raw_vector(block: bytes, label: str) -> tuple[int, int, int]:
    if len(block) != 6:
        raise ValueError(f"expected 6 bytes for {label}, got {len(block)}")
    return tuple(_signed_word(block[index], block[index + 1]) for index in range(0, 6, 2))


def decode_ready_sample(
    status: int,
    gyro_block: bytes | None,
    accel_block: bytes | None,
    *,
    gyro_monotonic: float | None,
    accel_monotonic: float | None,
    i2c_read_seconds: float = 0.0,
) -> ImuSample | None:
    """Decode only channels whose independent data-ready flag was set."""
    gyro_ready = bool(status & 0x02)
    accel_ready = bool(status & 0x01)
    if not gyro_ready and not accel_ready:
        if gyro_block is not None or accel_block is not None:
            raise ValueError("output bytes supplied while no sensor data-ready flag was set")
        return None
    if gyro_ready != (gyro_block is not None):
        raise ValueError("gyro data block does not match GDA flag")
    if accel_ready != (accel_block is not None):
        raise ValueError("accelerometer data block does not match XLDA flag")
    if gyro_ready != (gyro_monotonic is not None):
        raise ValueError("gyro timestamp does not match GDA flag")
    if accel_ready != (accel_monotonic is not None):
        raise ValueError("accelerometer timestamp does not match XLDA flag")

    gyro_raw = _decode_raw_vector(gyro_block, "gyro") if gyro_block is not None else None
    accel_raw = _decode_raw_vector(accel_block, "accelerometer") if accel_block is not None else None
    gyro = tuple(value * GYRO_DPS_PER_LSB for value in gyro_raw) if gyro_raw is not None else None
    accel = tuple(value * ACCEL_G_PER_LSB for value in accel_raw) if accel_raw is not None else None
    channel_times = [value for value in (gyro_monotonic, accel_monotonic) if value is not None]
    return ImuSample(
        monotonic=max(channel_times),
        gyro_dps=gyro,
        accel_g=accel,
        gyro_monotonic=gyro_monotonic,
        accel_monotonic=accel_monotonic,
        i2c_read_seconds=i2c_read_seconds,
        gyro_raw=gyro_raw,
        accel_raw=accel_raw,
    )


def mean_vector(vectors: list[tuple[float, float, float]]) -> tuple[float, float, float] | None:
    if not vectors:
        return None
    return tuple(statistics.fmean(vector[axis] for vector in vectors) for axis in range(3))


def vector_norm(vector: tuple[float, float, float] | None) -> float | None:
    if vector is None:
        return None
    return math.sqrt(sum(value * value for value in vector))


def angle_between_degrees(
    first: tuple[float, float, float] | None,
    second: tuple[float, float, float] | None,
) -> float | None:
    first_norm = vector_norm(first)
    second_norm = vector_norm(second)
    if first is None or second is None or not first_norm or not second_norm:
        return None
    cosine = sum(first[i] * second[i] for i in range(3)) / (first_norm * second_norm)
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def perpendicular_component(
    vector: tuple[float, float, float],
    axis: tuple[float, float, float],
) -> tuple[float, float, float] | None:
    """Return vector with its component along a reference axis removed."""
    axis_norm = vector_norm(axis)
    if axis_norm is None or axis_norm == 0:
        return None
    unit_axis = tuple(value / axis_norm for value in axis)
    parallel = sum(vector[index] * unit_axis[index] for index in range(3))
    return tuple(vector[index] - parallel * unit_axis[index] for index in range(3))


def _sample_timing(timestamps: list[float]) -> dict[str, float | None]:
    intervals = [
        timestamps[index] - timestamps[index - 1]
        for index in range(1, len(timestamps))
        if timestamps[index] > timestamps[index - 1]
    ]
    span = timestamps[-1] - timestamps[0] if len(timestamps) > 1 else 0.0
    return {
        "rate_hz": round((len(timestamps) - 1) / span, 2) if span > 0 else None,
        "max_gap_seconds": round(max(intervals), 4) if intervals else None,
    }


def summarize_window(
    samples: list[ImuSample],
    *,
    baseline_gyro_dps: tuple[float, float, float] | None,
    baseline_gravity_g: tuple[float, float, float] | None,
) -> dict[str, Any]:
    gyro_samples = [sample for sample in samples if sample.gyro_dps is not None]
    accel_samples = [sample for sample in samples if sample.accel_g is not None]
    gyros = [sample.gyro_dps for sample in gyro_samples if sample.gyro_dps is not None]
    accels = [sample.accel_g for sample in accel_samples if sample.accel_g is not None]
    gyro_times = [
        sample.gyro_monotonic if sample.gyro_monotonic is not None else sample.monotonic
        for sample in gyro_samples
    ]
    accel_times = [
        sample.accel_monotonic if sample.accel_monotonic is not None else sample.monotonic
        for sample in accel_samples
    ]
    gyro_timing = _sample_timing(gyro_times)
    accel_timing = _sample_timing(accel_times)
    i2c_read_ms = [sample.i2c_read_seconds * 1000.0 for sample in samples]
    gyro_mean = mean_vector(gyros)
    accel_mean = mean_vector(accels)
    gyro_sigma = (
        tuple(statistics.pstdev(value[axis] for value in gyros) for axis in range(3))
        if len(gyros) > 1 else None
    )
    gyro_change_peak = None
    gyro_tilt_change_peak = None
    gyro_tilt_variation_peak = None
    if baseline_gyro_dps is not None and gyros:
        gyro_change_peak = max(
            vector_norm(tuple(value[i] - baseline_gyro_dps[i] for i in range(3))) or 0.0
            for value in gyros
        )
    gyro_reference = baseline_gyro_dps if baseline_gyro_dps is not None else gyro_mean
    gravity_reference = baseline_gravity_g if baseline_gravity_g is not None else accel_mean
    if gyro_reference is not None and vector_norm(gravity_reference) and gyros:
        # The IMU rotates with Pan. Remove angular velocity along gravity; this
        # rejects Pan yaw only when the mechanical Pan axis is near vertical.
        gyro_tilt_variation_peak = max(
            vector_norm(perpendicular_component(
                tuple(value[index] - gyro_reference[index] for index in range(3)),
                gravity_reference,
            )) or 0.0
            for value in gyros
        )
        if baseline_gyro_dps is not None:
            gyro_tilt_change_peak = gyro_tilt_variation_peak
    accel_baseline_norm = vector_norm(baseline_gravity_g)
    accel_deviation = None
    if accel_baseline_norm is not None and accels:
        accel_deviation = max(
            abs((vector_norm(value) or 0.0) - accel_baseline_norm)
            for value in accels
        )
    gravity_direction_change_peak = (
        max(
            angle_between_degrees(baseline_gravity_g, value) or 0.0
            for value in accels
        )
        if baseline_gravity_g is not None and accels
        else None
    )
    gaps = [
        gap
        for gap in (gyro_timing["max_gap_seconds"], accel_timing["max_gap_seconds"])
        if gap is not None
    ]
    return {
        "sample_count": len(samples),
        "gyro_sample_count": len(gyro_samples),
        "accel_sample_count": len(accel_samples),
        "observed_sample_rate_hz": gyro_timing["rate_hz"],
        "gyro_sample_rate_hz": gyro_timing["rate_hz"],
        "accel_sample_rate_hz": accel_timing["rate_hz"],
        "max_sample_gap_seconds": max(gaps) if gaps else None,
        "gyro_max_sample_gap_seconds": gyro_timing["max_gap_seconds"],
        "accel_max_sample_gap_seconds": accel_timing["max_gap_seconds"],
        "mean_i2c_read_ms": round(statistics.fmean(i2c_read_ms), 3) if i2c_read_ms else None,
        "max_i2c_read_ms": round(max(i2c_read_ms), 3) if i2c_read_ms else None,
        "gyro_mean_dps": gyro_mean,
        "gyro_sigma_dps": gyro_sigma,
        "gyro_baseline_mean_dps": baseline_gyro_dps,
        "gyro_change_peak_dps": gyro_change_peak,
        "gyro_tilt_change_peak_dps": gyro_tilt_change_peak,
        "gyro_tilt_variation_peak_dps": gyro_tilt_variation_peak,
        "gyro_raw_peak_dps": max((vector_norm(value) or 0.0 for value in gyros), default=None),
        "accel_mean_g": accel_mean,
        "accel_mean_magnitude_g": vector_norm(accel_mean),
        "accel_deviation_from_baseline_g": accel_deviation,
        "gravity_direction_change_degrees": angle_between_degrees(baseline_gravity_g, accel_mean),
        "gravity_direction_change_peak_degrees": gravity_direction_change_peak,
        "gyro_sigma_norm_dps": vector_norm(gyro_sigma),
    }


def classify_evidence(
    *,
    encoder_delta_counts: int | None,
    speed_rpm: int | None,
    imu_baseline_valid: bool,
    gyro_data_fresh: bool = True,
    accel_data_fresh: bool = True,
    metrics: dict[str, Any],
) -> tuple[str, bool, bool]:
    imu_data_fresh = gyro_data_fresh and accel_data_fresh
    encoder_motion = (
        (encoder_delta_counts is not None and abs(encoder_delta_counts) > ENCODER_MOTION_COUNTS)
        or (speed_rpm is not None and abs(speed_rpm) > 1)
    )
    gyro_tilt_peak = metrics.get(
        "gyro_tilt_change_peak_dps" if imu_baseline_valid else "gyro_tilt_variation_peak_dps"
    )
    gyro_tilt_motion = (
        gyro_data_fresh
        and isinstance(gyro_tilt_peak, (int, float))
        and gyro_tilt_peak > (GYRO_ACTIVITY_DPS if imu_baseline_valid else UNBASELINED_GYRO_VARIATION_DPS)
    )
    if imu_baseline_valid:
        gravity_peak = metrics.get("gravity_direction_change_peak_degrees")
        gravity_motion = (
            accel_data_fresh
            and isinstance(gravity_peak, (int, float))
            and gravity_peak > TILT_ACTIVITY_DEGREES
        )
        accel_magnitude = metrics.get("accel_deviation_from_baseline_g")
        accel_motion = (
            accel_data_fresh
            and isinstance(accel_magnitude, (int, float))
            and accel_magnitude > ACCEL_ACTIVITY_G
        )
        imu_motion = gyro_tilt_motion or gravity_motion or accel_motion
    else:
        # Without a stationary reference, classify only within-window tilt-rate
        # variation. Raw gyro magnitude includes Pan yaw and is not a valid proxy.
        imu_motion = gyro_tilt_motion
    if not imu_data_fresh:
        if not gyro_data_fresh and not accel_data_fresh and encoder_motion:
            classification = "encoder_activity_imu_data_stale"
        elif not gyro_data_fresh and not accel_data_fresh and encoder_delta_counts is None and speed_rpm is None:
            classification = "imu_and_encoder_unavailable"
        elif not gyro_data_fresh and not accel_data_fresh:
            classification = "imu_data_stale"
        elif encoder_motion and imu_motion:
            classification = "encoder_and_partial_imu_activity"
        elif encoder_motion:
            classification = "encoder_activity_with_partial_imu"
        elif imu_motion and imu_baseline_valid:
            classification = "partial_imu_activity_without_encoder_change"
        elif not imu_baseline_valid:
            classification = "imu_partial_data_baseline_unavailable"
        else:
            classification = "imu_partial_data_no_activity"
    elif encoder_delta_counts is None and speed_rpm is None:
        classification = "encoder_unavailable"
    elif encoder_motion and imu_motion:
        classification = "encoder_and_imu_activity"
    elif encoder_motion:
        classification = "encoder_activity_only"
    elif imu_motion and imu_baseline_valid:
        classification = "imu_activity_without_encoder_change"
    elif imu_motion:
        classification = "imu_activity_baseline_unavailable"
    elif not imu_baseline_valid:
        classification = "imu_baseline_unavailable"
    else:
        classification = "no_motion_signal_in_window"
    return classification, encoder_motion, imu_motion


def imu_channel_is_fresh(
    samples: list[ImuSample],
    *,
    channel: str,
    now: float,
    last_sample_monotonic: float | None,
) -> bool:
    channel_samples = [sample for sample in samples if getattr(sample, channel) is not None]
    if len(channel_samples) < MIN_FRESH_SAMPLES_PER_WINDOW or last_sample_monotonic is None:
        return False
    age = now - last_sample_monotonic
    return 0.0 <= age <= MAX_SAMPLE_AGE_SECONDS


class LSM6DS3:
    def __init__(self, i2c: I2CDevice, runtime_dir: Path) -> None:
        self.i2c = i2c
        self.runtime_dir = runtime_dir
        self.state_path = runtime_dir / "saved-registers.json"
        self.original_registers: dict[int, int] = {}
        self.identity: int | None = None
        self.configured = False

    def configure(self) -> None:
        self.identity = self.i2c.read_registers(WHO_AM_I_REGISTER, 1)[0]
        if self.identity != WHO_AM_I_LSM6DS3:
            raise RuntimeError(f"unexpected LSM6DS3 WHO_AM_I: 0x{self.identity:02x}")
        self.runtime_dir.mkdir(parents=True, exist_ok=True)
        if self.state_path.exists():
            saved = json.loads(self.state_path.read_text(encoding="utf-8"))
            if saved.get("who_am_i") != WHO_AM_I_LSM6DS3:
                raise RuntimeError("saved IMU register state has a different sensor identity")
            self.original_registers = {
                int(register): int(value) for register, value in saved["registers"].items()
            }
        else:
            self.original_registers = {
                register: self.i2c.read_registers(register, 1)[0]
                for register in IMU_CONFIGURATION
            }
            temporary = self.state_path.with_suffix(".tmp")
            temporary.write_text(
                json.dumps({
                    "who_am_i": self.identity,
                    "registers": {str(key): value for key, value in self.original_registers.items()},
                }) + "\n",
                encoding="utf-8",
            )
            temporary.replace(self.state_path)
        # Enable block-data-update and address auto-increment, then 52 Hz
        # accelerometer (±2 g) and gyroscope (±245 dps) sampling.
        for register in (CTRL3_C, CTRL1_XL, CTRL2_G):
            self.i2c.write_register(register, IMU_CONFIGURATION[register])
        actual = {
            register: self.i2c.read_registers(register, 1)[0]
            for register in IMU_CONFIGURATION
        }
        if actual != IMU_CONFIGURATION:
            raise RuntimeError(f"IMU configuration readback mismatch: {actual}")
        self.configured = True

    def read_sample(self) -> ImuSample | None:
        started = time.monotonic()
        status = self.i2c.read_registers(STATUS_REGISTER, 1)[0]
        gyro_block = self.i2c.read_registers(OUTX_L_G, 6) if status & 0x02 else None
        gyro_time = time.monotonic() if gyro_block is not None else None
        accel_block = self.i2c.read_registers(OUTX_L_XL, 6) if status & 0x01 else None
        accel_time = time.monotonic() if accel_block is not None else None
        finished = time.monotonic()
        return decode_ready_sample(
            status,
            gyro_block,
            accel_block,
            gyro_monotonic=gyro_time,
            accel_monotonic=accel_time,
            i2c_read_seconds=finished - started,
        )

    def restore(self) -> None:
        if not self.original_registers:
            return
        # Stop new measurements before returning CTRL3_C to its original mode.
        for register in (CTRL1_XL, CTRL2_G, CTRL3_C):
            if register in self.original_registers:
                self.i2c.write_register(register, self.original_registers[register])
        self.state_path.unlink(missing_ok=True)
        self.configured = False


class ApiStatusPoller:
    """Independent, low-rate read-only poller; never blocks IMU sampling."""

    def __init__(self, url: str, stop_event: threading.Event) -> None:
        self.url = url
        self.stop_event = stop_event
        self.lock = threading.Lock()
        self.latest: dict[str, Any] | None = None
        self.history: deque[dict[str, Any]] = deque(maxlen=32)
        self.error: str | None = None
        self.thread = threading.Thread(target=self._run, name="imu-api-readback", daemon=True)

    def start(self) -> None:
        self.thread.start()

    def _run(self) -> None:
        while not self.stop_event.is_set():
            try:
                request = Request(self.url, headers={"Cache-Control": "no-cache"}, method="GET")
                with urlopen(request, timeout=API_TIMEOUT_SECONDS) as response:
                    payload = json.loads(response.read())
                gimbal = payload.get("gimbal")
                if payload.get("status") != "ok" or not isinstance(gimbal, dict):
                    raise ValueError("gimbal API returned an invalid status document")
                observation = {"received_monotonic": time.monotonic(), "gimbal": gimbal}
                with self.lock:
                    self.latest = observation
                    self.history.append(observation)
                    self.error = None
            except (OSError, URLError, TimeoutError, ValueError, json.JSONDecodeError) as exc:
                with self.lock:
                    self.error = f"{type(exc).__name__}: {exc}"
            self.stop_event.wait(API_POLL_SECONDS)

    def snapshot(self) -> tuple[dict[str, Any] | None, list[dict[str, Any]], str | None]:
        with self.lock:
            return self.latest, list(self.history), self.error


class EventJournal:
    def __init__(self, path: Path) -> None:
        self.path = path
        self.lock = threading.Lock()

    def append(self, event: str, details: dict[str, Any]) -> dict[str, Any]:
        record = {
            "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "monotonic": round(time.monotonic(), 6),
            "event": event,
            "source": "gimbal_imu_observer",
            "details": details,
        }
        encoded = json.dumps(record, ensure_ascii=False, separators=(",", ":"))
        with self.lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open("a", encoding="utf-8") as handle:
                handle.write(encoded + "\n")
            if self.path.stat().st_size > JOURNAL_MAX_BYTES:
                lines = self.path.read_text(encoding="utf-8").splitlines()
                retained: list[str] = []
                retained_bytes = 0
                for line in reversed(lines):
                    line_bytes = len(line.encode("utf-8")) + 1
                    if retained and (
                        retained_bytes + line_bytes > JOURNAL_MAX_BYTES
                        or len(retained) >= JOURNAL_KEEP_RECORDS
                    ):
                        break
                    retained.append(line)
                    retained_bytes += line_bytes
                temporary = self.path.with_suffix(".jsonl.tmp")
                temporary.write_text("\n".join(reversed(retained)) + "\n", encoding="utf-8")
                temporary.replace(self.path)
        print(f"[gimbal-imu] {encoded}", file=sys.stdout, flush=True)
        return record


def _fresh_gimbal(observation: dict[str, Any] | None, *, max_age: float = 1.5) -> dict[str, Any] | None:
    if observation is None:
        return None
    gimbal = observation.get("gimbal")
    received = observation.get("received_monotonic")
    api_age = gimbal.get("status_age_seconds") if isinstance(gimbal, dict) else None
    receive_age = time.monotonic() - received if isinstance(received, (int, float)) else None
    if not isinstance(receive_age, (int, float)) or not 0 <= receive_age <= max_age:
        return None
    if not isinstance(api_age, (int, float)) or not 0 <= api_age or receive_age + api_age > max_age:
        return None
    return gimbal


def _fresh_at_capture(observation: dict[str, Any], *, max_age: float = 1.5) -> bool:
    """Validate a stored API sample using the server age recorded at receipt.

    Historical poller entries naturally become old in wall time. They are
    still valid evidence for a past baseline if the API snapshot itself was
    fresh when captured.
    """
    gimbal = observation.get("gimbal")
    api_age = gimbal.get("status_age_seconds") if isinstance(gimbal, dict) else None
    return isinstance(api_age, (int, float)) and 0 <= api_age <= max_age


def _pan(gimbal: dict[str, Any] | None) -> dict[str, Any] | None:
    if gimbal is None:
        return None
    return next((axis for axis in gimbal.get("axes", []) if axis.get("node_id") == 1), None)


def _actuator_context(
    gimbal: dict[str, Any] | None,
    axis: dict[str, Any] | None,
) -> dict[str, Any] | None:
    if gimbal is None:
        return None
    safety_axis = gimbal.get("safety", {}).get("axes", {}).get("1", {})
    motion_health = gimbal.get("safety", {}).get("motion_health", {}).get("1", {})
    return {
        "can_enabled": axis.get("can_enabled") if axis else None,
        "speed_rpm": axis.get("speed_rpm") if axis else None,
        "gpio17_motor_power_enabled": gimbal.get("motor_power", {}).get("enabled"),
        "last_speed_command_age_seconds": safety_axis.get("last_command_age_seconds"),
        "motion_command_sequence": motion_health.get("command_sequence"),
        "last_requested_speed_rpm": motion_health.get("last_requested_speed_rpm"),
        "last_request_id": motion_health.get("last_request_id"),
        "can_transport_state": gimbal.get("can_transport", {}).get("state"),
    }


def _stationary_baseline(
    samples: list[ImuSample],
    api_history: list[dict[str, Any]],
) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
    gyro_samples = [sample for sample in samples if sample.gyro_dps is not None]
    accel_samples = [sample for sample in samples if sample.accel_g is not None]
    if len(gyro_samples) < BASELINE_MIN_SAMPLES or len(accel_samples) < BASELINE_MIN_SAMPLES:
        return None
    sample_start = samples[0].monotonic
    sample_end = samples[-1].monotonic
    recent_api = [
        item
        for item in api_history
        if isinstance(item.get("received_monotonic"), (int, float))
        and sample_start - API_POLL_SECONDS <= item["received_monotonic"] <= sample_end + API_POLL_SECONDS
        and _fresh_at_capture(item)
    ]
    if len(recent_api) < 4:
        return None
    stationary_axes: dict[int, list[dict[str, Any]]] = {1: [], 2: []}
    for item in recent_api:
        gimbal = item["gimbal"]
        by_id = {axis.get("node_id"): axis for axis in gimbal.get("axes", [])}
        if any(
            by_id.get(node_id) is None
            or by_id[node_id].get("online") is not True
            or not isinstance(by_id[node_id].get("speed_rpm"), int)
            or abs(by_id[node_id]["speed_rpm"]) > 1
            or gimbal.get("safety", {}).get("axes", {}).get(str(node_id), {}).get("active")
            for node_id in (1, 2)
        ):
            return None
        for node_id in (1, 2):
            stationary_axes[node_id].append(by_id[node_id])
    for node_id, axes in stationary_axes.items():
        counts = [axis.get("encoder_cumulative_counts") for axis in axes]
        if not all(isinstance(value, int) for value in counts):
            return None
        if max(counts) - min(counts) > ENCODER_MOTION_COUNTS:
            return None
    span = samples[-1].monotonic - samples[0].monotonic
    if span < BASELINE_WINDOW_SECONDS * 0.8:
        return None
    gyro_sigma = [
        statistics.pstdev(sample.gyro_dps[index] for sample in gyro_samples if sample.gyro_dps is not None)
        for index in range(3)
    ]
    if max(gyro_sigma) > 1.5:
        return None
    gravity_start = mean_vector([
        sample.accel_g for sample in accel_samples[: min(40, len(accel_samples))]
        if sample.accel_g is not None
    ])
    gravity_end = mean_vector([
        sample.accel_g for sample in accel_samples[-min(40, len(accel_samples)):]
        if sample.accel_g is not None
    ])
    tilt = angle_between_degrees(gravity_start, gravity_end)
    if tilt is None or tilt > TILT_ACTIVITY_DEGREES:
        return None
    gyro_mean = mean_vector([sample.gyro_dps for sample in gyro_samples if sample.gyro_dps is not None])
    gravity_mean = mean_vector([sample.accel_g for sample in accel_samples if sample.accel_g is not None])
    if gyro_mean is None or gravity_mean is None:
        return None
    return gyro_mean, gravity_mean


class Observer:
    def __init__(
        self,
        *,
        api_url: str,
        journal_path: Path,
        runtime_dir: Path,
        status_path: Path,
        experiment_root: Path | None = None,
        runtime_identity: dict[str, Any] | None = None,
    ) -> None:
        self.api_url = api_url
        self.journal = EventJournal(journal_path)
        self.runtime_dir = runtime_dir
        self.status_path = status_path
        self.experiment_root = experiment_root or Path("/var/lib/pan-tilt-gimbal-imu-observer/experiments")
        self.runtime_identity = dict(runtime_identity or {})
        self.capture_request_path = runtime_dir / "experiment-capture-request.json"
        self.capture_status_path = runtime_dir / "experiment-capture-status.json"
        self._capture_request_id: str | None = None
        self._capture_pending_request_id: str | None = None
        self._capture_pending_status_at = 0.0
        self._capture_run_id: str | None = None
        self._capture_session_id: str | None = None
        self._capture_path: Path | None = None
        self._capture_file = None
        self._capture_samples = 0
        self._capture_buffered_samples = 0
        self._capture_error: str | None = None
        self.stop_event = threading.Event()
        self.api = ApiStatusPoller(api_url, self.stop_event)
        self.baseline_gyro: tuple[float, float, float] | None = None
        self.baseline_gravity: tuple[float, float, float] | None = None
        self.recent_raw: deque[ImuSample] = deque(maxlen=104)
        self.last_sample_monotonic: float | None = None
        self.last_gyro_sample_monotonic: float | None = None
        self.last_accel_sample_monotonic: float | None = None
        self.previous_encoder: int | None = None
        self.encoder_active_since: float | None = None
        self.encoder_start_count: int | None = None
        self.encoder_observation_gap_open = False
        self.imu_active_since: float | None = None
        self.encoder_quiet_since: float | None = None
        self.imu_quiet_since: float | None = None
        self.last_heartbeat_at = 0.0
        self.latest_summary: dict[str, Any] | None = None
        self.latest_classification = "warming_up"
        self.api_error: str | None = None
        self.sensor_state = "starting"
        self.imu_data_fresh: bool | None = None
        self.imu_data_quality: tuple[bool, bool] | None = None

    def request_stop(self, *_: Any) -> None:
        self.stop_event.set()

    def _write_status(self, details: dict[str, Any]) -> None:
        self.status_path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.status_path.with_suffix(".tmp")
        payload = {
            **details,
            "status_monotonic": time.monotonic(),
            "runtime_release": self.runtime_identity,
        }
        temporary.write_text(json.dumps(payload, ensure_ascii=False) + "\n", encoding="utf-8")
        temporary.replace(self.status_path)

    def _write_capture_status(self, state: str, **details: Any) -> None:
        self.capture_status_path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.capture_status_path.with_name(
            f".{self.capture_status_path.name}.{os.getpid()}.tmp"
        )
        payload = {
            "state": state,
            "request_id": self._capture_request_id,
            "run_id": self._capture_run_id,
            "session_id": self._capture_session_id,
            "sample_count": self._capture_samples,
            "path": str(self._capture_path) if self._capture_path else None,
            "status_monotonic": time.monotonic(),
            **details,
        }
        temporary.write_text(json.dumps(payload, ensure_ascii=False) + "\n", encoding="utf-8")
        temporary.replace(self.capture_status_path)

    @staticmethod
    def _valid_capture_run_id(value: object) -> bool:
        return isinstance(value, str) and re.fullmatch(r"[0-9a-f]{8}-[0-9a-f]{4}-[1-8][0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}", value) is not None

    @staticmethod
    def _valid_capture_request_id(value: object) -> bool:
        return isinstance(value, str) and re.fullmatch(r"[0-9a-f]{8}-[0-9a-f]{4}-[1-8][0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}", value) is not None

    def _capture_owner_state(self, session_id: str) -> tuple[str, str]:
        latest, _history, error = self.api.snapshot()
        if not isinstance(latest, dict):
            return "unknown", error or "gimbal API has not produced a status sample"
        received = latest.get("received_monotonic")
        age = time.monotonic() - received if isinstance(received, (int, float)) else math.inf
        if not math.isfinite(age) or age < 0 or age > CAPTURE_OWNER_MAX_AGE_SECONDS:
            return "unknown", "gimbal API session status is stale"
        gimbal = latest.get("gimbal")
        experiment = gimbal.get("experiment") if isinstance(gimbal, dict) else None
        if not isinstance(experiment, dict):
            return "unknown", "gimbal API has not yet published experiment ownership"
        if experiment.get("session_id") != session_id:
            if experiment.get("state") in {"preflight", "calibrating", "running", "stopping"}:
                return "inactive", "another experiment session owns the active capture channel"
            return "unknown", "gimbal API has not yet observed the requested experiment session"
        if experiment.get("state") not in {"preflight", "calibrating", "running", "stopping"}:
            return "inactive", f"experiment is not active: {experiment.get('state')}"
        return "active", ""

    def _read_capture_request(self) -> dict[str, Any] | None:
        try:
            if self.capture_request_path.stat().st_size > 4096:
                raise ValueError("experiment capture request exceeds size limit")
            request = json.loads(self.capture_request_path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return None
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            self._write_capture_status("error", error=f"invalid_request: {type(exc).__name__}: {exc}")
            return None
        return request if isinstance(request, dict) else None

    def _handle_capture_request(self) -> None:
        request = self._read_capture_request()
        if request is None:
            return
        request_id = request.get("request_id")
        if not self._valid_capture_request_id(request_id) or request_id == self._capture_request_id:
            return
        action = request.get("action")
        run_id = request.get("run_id")
        session_id = request.get("session_id")
        if action not in {"start", "stop"}:
            self._capture_request_id = request_id
            self._write_capture_status("error", request_id=request_id, error="unsupported_action")
            return
        if not self._valid_capture_run_id(run_id):
            self._capture_request_id = request_id
            self._write_capture_status("error", request_id=request_id, error="invalid_run_id")
            return
        if not self._valid_capture_run_id(session_id):
            self._capture_request_id = request_id
            self._write_capture_status("error", request_id=request_id, error="invalid_session_id")
            return
        if action == "start":
            if self._capture_file is not None:
                self._capture_request_id = request_id
                self._write_capture_status(
                    "error",
                    request_id=request_id,
                    requested_run_id=run_id,
                    error="another_capture_is_active",
                )
                return
            owner_state, owner_reason = self._capture_owner_state(session_id)
            if owner_state == "unknown":
                now = time.monotonic()
                if (
                    self._capture_pending_request_id != request_id
                    or now - self._capture_pending_status_at >= 0.5
                ):
                    self._capture_pending_request_id = request_id
                    self._capture_pending_status_at = now
                    self._write_capture_status(
                        "waiting_for_api_status",
                        request_id=request_id,
                        requested_run_id=run_id,
                        session_id=session_id,
                        error=owner_reason,
                    )
                return
            if owner_state != "active":
                self._capture_request_id = request_id
                self._capture_pending_request_id = None
                self._write_capture_status(
                    "error",
                    request_id=request_id,
                    requested_run_id=run_id,
                    session_id=session_id,
                    error=f"capture_owner_inactive: {owner_reason}",
                )
                return
            self._capture_request_id = request_id
            self._capture_pending_request_id = None
            self.experiment_root.mkdir(parents=True, exist_ok=True)
            run_dir = self.experiment_root / run_id
            try:
                run_dir.mkdir(mode=0o700, parents=False, exist_ok=False)
                (run_dir / "request.json").write_text(
                    json.dumps(request, ensure_ascii=False, sort_keys=True) + "\n",
                    encoding="utf-8",
                )
                self._capture_file = (run_dir / "imu.jsonl").open("xb")
            except OSError as exc:
                self._write_capture_status(
                    "error",
                    requested_run_id=run_id,
                    error=f"capture_open_failed: {type(exc).__name__}: {exc}",
                )
                return
            self._capture_run_id = run_id
            self._capture_session_id = session_id
            self._capture_path = run_dir / "imu.jsonl"
            self._capture_samples = 0
            self._capture_buffered_samples = 0
            self._capture_error = None
            self._write_capture_status(
                "capturing",
                request_id=request_id,
                started_at_utc=datetime.now(timezone.utc).isoformat(),
            )
            return
        if action == "stop":
            self._capture_request_id = request_id
            self._capture_pending_request_id = None
            if (
                self._capture_file is None
                or self._capture_run_id != run_id
                or self._capture_session_id != session_id
            ):
                self._write_capture_status(
                    "error",
                    request_id=request_id,
                    requested_run_id=run_id,
                    session_id=session_id,
                    error="capture_run_or_session_not_active",
                )
                return
            self._finalize_capture("complete")
            return

    def _close_orphaned_capture_if_needed(self) -> None:
        if self._capture_file is None or self._capture_session_id is None:
            return
        owner_state, reason = self._capture_owner_state(self._capture_session_id)
        if owner_state != "active":
            self._finalize_capture("orphaned", error=f"capture owner is no longer live: {reason}")

    def _capture_imu_sample(self, sample: ImuSample) -> None:
        if self._capture_file is None:
            return
        record = {
            "monotonic": sample.monotonic,
            "gyro_monotonic": sample.gyro_monotonic,
            "gyro_raw": sample.gyro_raw,
            "gyro_dps": sample.gyro_dps,
            "accel_monotonic": sample.accel_monotonic,
            "accel_raw": sample.accel_raw,
            "accel_g": sample.accel_g,
            "i2c_read_seconds": sample.i2c_read_seconds,
        }
        try:
            self._capture_file.write(
                (json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n").encode("utf-8")
            )
            self._capture_samples += 1
            self._capture_buffered_samples += 1
            if self._capture_buffered_samples >= 52:
                self._capture_file.flush()
                self._capture_buffered_samples = 0
                self._write_capture_status("capturing")
        except (OSError, ValueError) as exc:
            self._capture_error = f"capture_write_failed: {type(exc).__name__}: {exc}"
            self._finalize_capture("error")

    def _finalize_capture(self, state: str, *, error: str | None = None) -> None:
        capture_file = self._capture_file
        capture_path = self._capture_path
        self._capture_file = None
        self._capture_path = None
        error = self._capture_error or error
        digest = None
        try:
            if capture_file is not None:
                capture_file.flush()
                os.fsync(capture_file.fileno())
                capture_file.close()
            if capture_path is not None and capture_path.exists():
                digest = hashlib.sha256(capture_path.read_bytes()).hexdigest()
        except OSError as exc:
            state = "error"
            error = f"capture_finalize_failed: {type(exc).__name__}: {exc}"
        self._write_capture_status(
            state,
            path=str(capture_path) if capture_path else None,
            ended_at_utc=datetime.now(timezone.utc).isoformat(),
            sha256=digest,
            error=error,
        )
        self._capture_run_id = None
        self._capture_session_id = None
        self._capture_samples = 0
        self._capture_buffered_samples = 0
        self._capture_error = None

    def _current_pan_context(self) -> tuple[dict[str, Any] | None, dict[str, Any] | None, int | None]:
        latest, _history, error = self.api.snapshot()
        gimbal = _fresh_gimbal(latest)
        axis = _pan(gimbal)
        if gimbal is None:
            self.api_error = error or "encoder status is stale"
            return None, None, None
        self.api_error = None
        count = axis.get("encoder_cumulative_counts") if axis else None
        return gimbal, axis, count if isinstance(count, int) else None

    def _record_motion_start(
        self,
        event: str,
        details: dict[str, Any],
    ) -> None:
        details = {
            **details,
            "gpio17": "not touched by observer",
            "motor_commands": "none",
            "recent_imu_samples": [
                {
                    "t": round(sample.monotonic, 6),
                    "gyro_dps": [round(value, 3) for value in sample.gyro_dps]
                    if sample.gyro_dps is not None else None,
                    "accel_g": [round(value, 4) for value in sample.accel_g]
                    if sample.accel_g is not None else None,
                }
                for sample in self.recent_raw
            ],
        }
        self.journal.append(event, details)

    def _observe_window(
        self,
        now: float,
        window: list[ImuSample],
        baseline_window: list[ImuSample],
    ) -> None:
        latest, api_history, error = self.api.snapshot()
        gimbal = _fresh_gimbal(latest)
        axis = _pan(gimbal)
        if axis is None or axis.get("online") is not True:
            axis = None
        current_count = axis.get("encoder_cumulative_counts") if axis else None
        current_count = current_count if isinstance(current_count, int) else None
        current_speed = axis.get("speed_rpm") if axis else None
        current_speed = current_speed if isinstance(current_speed, int) else None
        previous_encoder = self.previous_encoder
        encoder_delta = (
            current_count - previous_encoder
            if current_count is not None and previous_encoder is not None
            else None
        )
        if current_count is not None:
            self.previous_encoder = current_count

        if self.baseline_gyro is None or self.baseline_gravity is None:
            candidate = _stationary_baseline(baseline_window, api_history)
            if candidate is not None:
                self.baseline_gyro, self.baseline_gravity = candidate
                self.journal.append(
                    "imu_stationary_baseline_candidate",
                    {
                        "gyro_mean_dps_not_proven_bias": [round(value, 3) for value in self.baseline_gyro],
                        "gyro_mean_magnitude_dps": round(vector_norm(self.baseline_gyro) or 0.0, 3),
                        "yaw_reference_confidence": (
                            "ambiguous_bias_or_steady_yaw"
                            if (vector_norm(self.baseline_gyro) or 0.0) > BASELINE_GYRO_RATE_AMBIGUITY_DPS
                            else "low_rate_candidate_not_proven_bias"
                        ),
                        "gravity_vector_g": [round(value, 4) for value in self.baseline_gravity],
                        "encoder_counts": current_count,
                        "interpretation": "encoder and gravity were stable across the sample window; without an external yaw reference a constant gyro offset cannot be proven to be sensor bias",
                    },
                )

        metrics = summarize_window(
            window,
            baseline_gyro_dps=self.baseline_gyro,
            baseline_gravity_g=self.baseline_gravity,
        )
        gyro_data_fresh = imu_channel_is_fresh(
            window,
            channel="gyro_dps",
            now=now,
            last_sample_monotonic=self.last_gyro_sample_monotonic,
        )
        accel_data_fresh = imu_channel_is_fresh(
            window,
            channel="accel_g",
            now=now,
            last_sample_monotonic=self.last_accel_sample_monotonic,
        )
        imu_data_fresh = gyro_data_fresh and accel_data_fresh
        gyro_sample_age = (
            max(0.0, now - self.last_gyro_sample_monotonic)
            if self.last_gyro_sample_monotonic is not None else None
        )
        accel_sample_age = (
            max(0.0, now - self.last_accel_sample_monotonic)
            if self.last_accel_sample_monotonic is not None else None
        )
        sample_age = max(
            (age for age in (gyro_sample_age, accel_sample_age) if age is not None),
            default=None,
        )
        data_quality = (gyro_data_fresh, accel_data_fresh)
        if self.imu_data_quality != data_quality:
            if self.imu_data_quality is not None:
                event = "imu_data_quality_recovered" if imu_data_fresh else "imu_data_quality_degraded"
            else:
                event = "imu_data_quality_degraded_at_start" if not imu_data_fresh else None
            if event is not None:
                self.journal.append(
                    event,
                    {
                        "gyro_data_fresh": gyro_data_fresh,
                        "accel_data_fresh": accel_data_fresh,
                        "gyro_samples_1s": metrics["gyro_sample_count"],
                        "accel_samples_1s": metrics["accel_sample_count"],
                        "gyro_sample_age_seconds": round(gyro_sample_age, 3) if gyro_sample_age is not None else None,
                        "accel_sample_age_seconds": round(accel_sample_age, 3) if accel_sample_age is not None else None,
                        "cause": "not_inferred",
                    },
                )
            self.imu_data_quality = data_quality
            self.imu_data_fresh = imu_data_fresh
        classification, encoder_motion, imu_motion = classify_evidence(
            encoder_delta_counts=encoder_delta,
            speed_rpm=current_speed,
            imu_baseline_valid=self.baseline_gyro is not None,
            gyro_data_fresh=gyro_data_fresh,
            accel_data_fresh=accel_data_fresh,
            metrics=metrics,
        )
        self.latest_summary = {
            "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "sample_window_seconds": SUMMARY_PERIOD_SECONDS,
            "metrics": metrics,
            "pan": {
                "online": axis.get("online") if axis else None,
                "speed_rpm": current_speed,
                "encoder_cumulative_counts": current_count,
                "encoder_delta_counts": encoder_delta,
                "encoder_delta_motor_degrees": round(encoder_delta * 360 / 16384, 3) if encoder_delta is not None else None,
                "status_age_seconds": gimbal.get("status_age_seconds") if gimbal else None,
            },
            "actuator": _actuator_context(gimbal, axis),
            "baseline_valid": self.baseline_gyro is not None,
            "imu_data_fresh": imu_data_fresh,
            "gyro_data_fresh": gyro_data_fresh,
            "accel_data_fresh": accel_data_fresh,
            "sample_age_seconds": round(sample_age, 3) if sample_age is not None else None,
            "gyro_sample_age_seconds": round(gyro_sample_age, 3) if gyro_sample_age is not None else None,
            "accel_sample_age_seconds": round(accel_sample_age, 3) if accel_sample_age is not None else None,
            "classification": classification,
            "api_error": error or self.api_error,
        }
        self.latest_classification = classification

        if encoder_motion:
            self.encoder_quiet_since = None
            self.encoder_observation_gap_open = False
            motion_started = False
            if self.encoder_active_since is None:
                self.encoder_active_since = now
                motion_started = True
                # Include the first encoder delta that triggered detection;
                # using current_count here would silently drop that movement.
                self.encoder_start_count = (
                    previous_encoder if previous_encoder is not None else current_count
                )
                self._record_motion_start(
                    "encoder_motion_observed",
                    {
                        "classification": classification,
                        "pan": self.latest_summary["pan"],
                        "start_encoder_counts": self.encoder_start_count,
                        "trigger_encoder_delta_counts": encoder_delta,
                        "actuator": self.latest_summary["actuator"],
                        "imu_metrics": metrics,
                        "axis_name": axis.get("name") if axis else None,
                        "cause": "not_inferred",
                    },
                )
            if not motion_started:
                self.journal.append(
                    "encoder_motion_sample",
                    {
                        "classification": classification,
                        "motion_detected_this_window": True,
                        "pan": self.latest_summary["pan"],
                        "actuator": self.latest_summary["actuator"],
                        "imu_metrics": metrics,
                    },
                )
        elif self.encoder_active_since is not None:
            if axis is None:
                # Missing/offline/stale encoder data cannot establish that
                # movement stopped, so keep the event open across the gap.
                if not self.encoder_observation_gap_open:
                    self.journal.append(
                        "encoder_observation_gap",
                        {
                            "duration_seconds": round(now - self.encoder_active_since, 3),
                            "classification": classification,
                            "cause": "encoder_observation_unavailable; event remains open",
                        },
                    )
                    self.encoder_observation_gap_open = True
                self.encoder_quiet_since = None
            else:
                if self.encoder_observation_gap_open:
                    self.journal.append(
                        "encoder_observation_recovered",
                        {
                            "duration_seconds": round(now - self.encoder_active_since, 3),
                            "encoder_counts": current_count,
                            "encoder_delta_counts": encoder_delta,
                        },
                    )
                    self.encoder_observation_gap_open = False
                self.journal.append(
                    "encoder_motion_sample",
                    {
                        "classification": classification,
                        "motion_detected_this_window": False,
                        "pan": self.latest_summary["pan"],
                        "actuator": self.latest_summary["actuator"],
                        "imu_metrics": metrics,
                    },
                )
                if self.encoder_quiet_since is None:
                    self.encoder_quiet_since = now
                elif now - self.encoder_quiet_since >= EVENT_QUIET_SECONDS:
                    self.journal.append(
                        "encoder_motion_window_ended",
                        {
                            "duration_seconds": round(now - self.encoder_active_since, 3),
                            "start_encoder_counts": self.encoder_start_count,
                            "final_encoder_counts": current_count,
                            "net_encoder_delta_counts": (
                                current_count - self.encoder_start_count
                                if current_count is not None and self.encoder_start_count is not None
                                else None
                            ),
                            "net_motor_degrees": (
                                round((current_count - self.encoder_start_count) * 360 / 16384, 3)
                                if current_count is not None and self.encoder_start_count is not None
                                else None
                            ),
                            "actuator": _actuator_context(gimbal, axis),
                        },
                    )
                    self.encoder_active_since = None
                    self.encoder_start_count = None
                    self.encoder_quiet_since = None
                    self.encoder_observation_gap_open = False

        if (gyro_data_fresh or accel_data_fresh) and imu_motion:
            self.imu_quiet_since = None
            if self.imu_active_since is None:
                self.imu_active_since = now
                self._record_motion_start(
                    "imu_activity_observed",
                    {
                        "classification": classification,
                        "pan": self.latest_summary["pan"],
                        "imu_metrics": metrics,
                        "cause": "sensor movement, vibration, mount movement, or unmeasured yaw are not distinguishable from this signal alone",
                    },
                )
        elif (gyro_data_fresh or accel_data_fresh) and self.imu_active_since is not None:
            if self.imu_quiet_since is None:
                self.imu_quiet_since = now
            elif now - self.imu_quiet_since >= EVENT_QUIET_SECONDS:
                self.journal.append(
                    "imu_activity_window_ended",
                    {"duration_seconds": round(now - self.imu_active_since, 3), "classification": classification},
                )
                self.imu_active_since = None
                self.imu_quiet_since = None

        if now - self.last_heartbeat_at >= HEARTBEAT_SECONDS:
            self.journal.append(
                "imu_observer_heartbeat",
                {
                    "sensor_state": self.sensor_state,
                    "baseline_valid": self.baseline_gyro is not None,
                    "baseline_gyro_mean_dps_not_proven_bias": self.baseline_gyro,
                    "baseline_gravity_g": self.baseline_gravity,
                    "classification": classification,
                    "latest": self.latest_summary,
                },
            )
            self.last_heartbeat_at = now

    def run(self) -> int:
        self.api.start()
        sensor: LSM6DS3 | None = None
        self._write_status({
            "state": self.sensor_state,
            "motor_commands": "none",
            "gpio17": "untouched",
        })
        try:
            while not self.stop_event.is_set():
                try:
                    i2c = I2CDevice()
                    try:
                        sensor = LSM6DS3(i2c, self.runtime_dir)
                    except Exception:
                        i2c.close()
                        raise
                    sensor.configure()
                    self.sensor_state = "warming_up"
                    self._write_status({
                        "state": self.sensor_state,
                        "startup_settle_seconds": SENSOR_STARTUP_SETTLE_SECONDS,
                        "motor_commands": "none",
                        "gpio17": "untouched",
                    })
                    if self.stop_event.wait(SENSOR_STARTUP_SETTLE_SECONDS):
                        sensor.restore()
                        sensor.i2c.close()
                        sensor = None
                        break
                    self.sensor_state = "sampling_52hz"
                    self.journal.append(
                        "imu_sensor_ready",
                        {
                            "who_am_i": f"0x{sensor.identity:02x}",
                            "sensor_configuration": {f"0x{key:02x}": f"0x{value:02x}" for key, value in IMU_CONFIGURATION.items()},
                            "sampling": "independent data-ready reads; configured accelerometer and gyro ODR=52Hz",
                            "startup_settle_seconds": SENSOR_STARTUP_SETTLE_SECONDS,
                            "api_url": self.api_url,
                            "motor_commands": "none",
                        },
                    )
                    self._sample_loop(sensor)
                    sensor.restore()
                    sensor.i2c.close()
                    sensor = None
                except Exception as exc:  # noqa: BLE001
                    self.sensor_state = "unavailable"
                    self.journal.append(
                        "imu_sensor_unavailable",
                        {"error": f"{type(exc).__name__}: {exc}", "retry_seconds": 5},
                    )
                    self._write_status({
                        "state": self.sensor_state,
                        "error": f"{type(exc).__name__}: {exc}",
                        "retry_seconds": 5,
                        "motor_commands": "none",
                        "gpio17": "untouched",
                    })
                    if sensor is not None:
                        try:
                            sensor.restore()
                        except Exception as restore_error:  # noqa: BLE001
                            print(f"[gimbal-imu] restore failed: {type(restore_error).__name__}: {restore_error}", file=sys.stderr, flush=True)
                        finally:
                            sensor.i2c.close()
                        sensor = None
                    if not self.stop_event.wait(5.0):
                        continue
            return 0
        finally:
            self.stop_event.set()
            self.api.thread.join(timeout=2.0)
            if self._capture_file is not None:
                self._finalize_capture("interrupted")
            if sensor is not None:
                try:
                    sensor.restore()
                finally:
                    sensor.i2c.close()
            self.sensor_state = "stopped"
            self._write_status({"state": "stopped", "motor_commands": "none", "gpio17": "untouched"})

    def _sample_loop(self, sensor: LSM6DS3) -> None:
        window_start = time.monotonic()
        latest_1s: deque[ImuSample] = deque(maxlen=104)
        baseline_window: deque[ImuSample] = deque(maxlen=520)
        next_sample = time.monotonic()
        while not self.stop_event.is_set():
            self._handle_capture_request()
            self._close_orphaned_capture_if_needed()
            sample = sensor.read_sample()
            now = time.monotonic()
            if sample is not None:
                self.recent_raw.append(sample)
                self._capture_imu_sample(sample)
                latest_1s.append(sample)
                baseline_window.append(sample)
                self.last_sample_monotonic = sample.monotonic
                if sample.gyro_monotonic is not None:
                    self.last_gyro_sample_monotonic = sample.gyro_monotonic
                if sample.accel_monotonic is not None:
                    self.last_accel_sample_monotonic = sample.accel_monotonic
            if now >= window_start + SUMMARY_PERIOD_SECONDS:
                self._observe_window(now, list(latest_1s), list(baseline_window))
                self._write_status({
                    "state": self.sensor_state,
                    "latest": self.latest_summary,
                    "latest_classification": self.latest_classification,
                    "baseline_valid": self.baseline_gyro is not None,
                    "baseline_gyro_mean_dps_not_proven_bias": self.baseline_gyro,
                    "yaw_reference_confidence": (
                        "ambiguous_bias_or_steady_yaw"
                        if self.baseline_gyro is not None
                        and (vector_norm(self.baseline_gyro) or 0.0) > BASELINE_GYRO_RATE_AMBIGUITY_DPS
                        else "low_rate_candidate_not_proven_bias"
                        if self.baseline_gyro is not None
                        else "unavailable"
                    ),
                    "sample_age_seconds": round(max(0.0, now - self.last_sample_monotonic), 3)
                    if self.last_sample_monotonic is not None else None,
                    "gyro_sample_age_seconds": round(max(0.0, now - self.last_gyro_sample_monotonic), 3)
                    if self.last_gyro_sample_monotonic is not None else None,
                    "accel_sample_age_seconds": round(max(0.0, now - self.last_accel_sample_monotonic), 3)
                    if self.last_accel_sample_monotonic is not None else None,
                    "imu_data_fresh": self.imu_data_fresh,
                    "gyro_data_fresh": self.latest_summary.get("gyro_data_fresh") if self.latest_summary else None,
                    "accel_data_fresh": self.latest_summary.get("accel_data_fresh") if self.latest_summary else None,
                    "motor_commands": "none",
                    "gpio17": "untouched",
                })
                latest_1s.clear()
                baseline_window = deque(
                    (item for item in baseline_window if now - item.monotonic <= BASELINE_WINDOW_SECONDS),
                    maxlen=520,
                )
                window_start = now
            next_sample += SAMPLE_POLL_SECONDS
            delay = next_sample - time.monotonic()
            if delay > 0:
                self.stop_event.wait(delay)
            else:
                next_sample = time.monotonic()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--api-url", default="http://100.99.30.38:8765/api/status")
    parser.add_argument("--journal", type=Path, default=Path(__file__).resolve().parents[1] / "var" / "imu-observer-events.jsonl")
    parser.add_argument("--runtime-dir", type=Path, default=Path("/run/pan-tilt-gimbal-imu-observer"))
    parser.add_argument("--status-file", type=Path, default=Path("/run/pan-tilt-gimbal-imu-observer/status.json"))
    parser.add_argument("--experiment-root", type=Path, default=Path("/var/lib/pan-tilt-gimbal-imu-observer/experiments"))
    args = parser.parse_args()
    package_files = sorted((SOURCE_ROOT / "gimbalctl").glob("*.py"))
    runtime_identity = runtime_release_identity(
        Path(__file__), component="imu-observer", artifact_paths=package_files
    )
    print(
        "Pan-Tilt Gimbal IMU observer "
        f"runtime={json.dumps(runtime_identity, sort_keys=True, separators=(',', ':'))}",
        flush=True,
    )
    observer = Observer(
        api_url=args.api_url,
        journal_path=args.journal,
        runtime_dir=args.runtime_dir,
        status_path=args.status_file,
        experiment_root=args.experiment_root,
        runtime_identity=runtime_identity,
    )
    signal.signal(signal.SIGTERM, observer.request_stop)
    signal.signal(signal.SIGINT, observer.request_stop)
    return observer.run()


if __name__ == "__main__":
    raise SystemExit(main())
