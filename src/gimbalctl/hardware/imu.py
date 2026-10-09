"""Hardware-independent IMU sample decoding and motion classification.

This module contains the reusable domain logic for LSM6DS3 observations. It
deliberately has no I2C, GPIO, CAN, filesystem, or network dependencies so it
can be tested and reused without starting a hardware owner.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Any


GYRO_DPS_PER_LSB = 0.00875
ACCEL_G_PER_LSB = 0.000061
IMU_ODR_HZ = 52
IMU_SAMPLE_PERIOD_SECONDS = 1.0 / IMU_ODR_HZ
ENCODER_MOTION_COUNTS = 3
GYRO_ACTIVITY_DPS = 2.0
TILT_ACTIVITY_DEGREES = 3.0
ACCEL_ACTIVITY_G = 0.12
UNBASELINED_GYRO_VARIATION_DPS = 1.5
MIN_FRESH_SAMPLES_PER_WINDOW = 20
MAX_SAMPLE_AGE_SECONDS = 0.15


@dataclass(frozen=True)
class ImuSample:
    """One observation with independent gyro and accelerometer timestamps."""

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
    """Summarize sensor freshness, motion, and vibration for one time window."""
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
    """Classify encoder and IMU evidence without inferring the physical cause."""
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


__all__ = [
    "ACCEL_G_PER_LSB",
    "ACCEL_ACTIVITY_G",
    "ENCODER_MOTION_COUNTS",
    "GYRO_ACTIVITY_DPS",
    "GYRO_DPS_PER_LSB",
    "MAX_SAMPLE_AGE_SECONDS",
    "MIN_FRESH_SAMPLES_PER_WINDOW",
    "TILT_ACTIVITY_DEGREES",
    "UNBASELINED_GYRO_VARIATION_DPS",
    "ImuSample",
    "angle_between_degrees",
    "classify_evidence",
    "decode_ready_sample",
    "imu_channel_is_fresh",
    "mean_vector",
    "perpendicular_component",
    "summarize_window",
    "vector_norm",
]
