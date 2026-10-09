"""Motion state tracking, sensor calibration, and vector mathematics."""

from __future__ import annotations

import math
import re
import statistics
from typing import Any

from imu_motion.definitions import (
    ACCEL_SENSITIVITY_G_PER_LSB,
    GYRO_SENSITIVITY_DPS_PER_LSB,
    IMU_ACCEL_MAGNITUDE_THRESHOLD_G,
    IMU_GRAVITY_DIRECTION_THRESHOLD_DEG,
    IMU_GYRO_CHANGE_THRESHOLD_DPS,
    SAMPLE_GAP_LIMIT_SECONDS,
    Sample,
)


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


def near_zero_speed(speed_rpm: Any) -> bool:
    """The 0x32 signed integer readback flickers by one RPM while stationary."""
    return isinstance(speed_rpm, int) and abs(speed_rpm) <= 1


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
