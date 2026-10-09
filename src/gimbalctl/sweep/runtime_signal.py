"""Sweep signal math: quantiles, unit vectors and the stationary IMU baseline."""

from __future__ import annotations

import math
import statistics
from typing import Any

from gimbalctl.sweep.runtime_limits import MAX_IMU_BASELINE_GYRO_SIGMA_DPS, MIN_IMU_BASELINE_SAMPLES
from gimbalctl.sweep.runtime_records import SweepRuntimeError


def _quantile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = (len(ordered) - 1) * fraction
    lower = math.floor(index)
    upper = math.ceil(index)
    if lower == upper:
        return ordered[lower]
    weight = index - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def _unit_vector(vector: tuple[float, float, float]) -> tuple[float, float, float]:
    magnitude = math.sqrt(sum(value * value for value in vector))
    if magnitude <= 1e-9:
        raise SweepRuntimeError("IMU stationary gravity vector is zero")
    return tuple(value / magnitude for value in vector)


def _estimate_stationary_baseline(
    records: list[dict[str, Any]],
    *,
    start_monotonic: float,
    end_monotonic: float,
) -> dict[str, Any]:
    selected = [
        row for row in records
        if start_monotonic <= row.get("monotonic", -1.0) <= end_monotonic
        and isinstance(row.get("gyro_dps"), list)
        and isinstance(row.get("accel_g"), list)
    ]
    if len(selected) < MIN_IMU_BASELINE_SAMPLES:
        raise SweepRuntimeError(
            f"stationary IMU baseline too short: {len(selected)} samples, "
            f"need {MIN_IMU_BASELINE_SAMPLES}"
        )
    times = [float(row["gyro_monotonic"]) for row in selected if isinstance(row.get("gyro_monotonic"), (int, float))]
    if len(times) != len(selected) or max(times) - min(times) < 1.5:
        raise SweepRuntimeError("stationary IMU baseline span is shorter than 1.5 seconds")
    gaps = [right - left for left, right in zip(times, times[1:])]
    if not gaps or max(gaps) > 0.1:
        raise SweepRuntimeError(f"stationary IMU baseline has a sample gap over 100 ms: {max(gaps, default=0.0):.3f}s")
    gyro_mean = tuple(statistics.fmean(float(row["gyro_dps"][axis]) for row in selected) for axis in range(3))
    gyro_sigma = tuple(statistics.pstdev(float(row["gyro_dps"][axis]) for row in selected) for axis in range(3))
    if max(gyro_sigma) > MAX_IMU_BASELINE_GYRO_SIGMA_DPS:
        raise SweepRuntimeError(f"stationary gyro variation too high: {max(gyro_sigma):.3f} dps")
    accel_mean = tuple(statistics.fmean(float(row["accel_g"][axis]) for row in selected) for axis in range(3))
    gravity_magnitude = math.sqrt(sum(value * value for value in accel_mean))
    if not 0.9 <= gravity_magnitude <= 1.1:
        raise SweepRuntimeError(f"stationary accelerometer magnitude is implausible: {gravity_magnitude:.3f} g")
    return {
        "sample_count": len(selected),
        "start_monotonic": min(times),
        "end_monotonic": max(times),
        "gyro_mean_dps_not_proven_bias": gyro_mean,
        "gyro_sigma_dps": gyro_sigma,
        "gravity_mean_g": accel_mean,
        "gravity_axis_unit": _unit_vector(accel_mean),
        "gravity_magnitude_g": gravity_magnitude,
        "max_gyro_sample_gap_seconds": max(gaps),
    }


def _projected_gyro_rate(row: dict[str, Any], baseline: dict[str, Any], imu_direction: int) -> float | None:
    vector = row.get("gyro_dps")
    if not isinstance(vector, list) or len(vector) != 3:
        return None
    mean = baseline["gyro_mean_dps_not_proven_bias"]
    axis = baseline["gravity_axis_unit"]
    return imu_direction * sum((float(vector[index]) - mean[index]) * axis[index] for index in range(3))
