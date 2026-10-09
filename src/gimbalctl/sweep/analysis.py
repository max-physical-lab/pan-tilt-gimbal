"""Experiment definitions and signal analysis for a Pan-axis sine sweep.

This module has no hardware or file-system side effects. The API process owns
CAN and the IMU observer owns I2C; this module only defines the experiment
math and deterministic analysis helpers shared by those processes.
"""

from __future__ import annotations

import itertools
import math
import random
from dataclasses import dataclass
from typing import Iterable


AMPLITUDES_DEG = (5.0, 15.0, 30.0)
ANGULAR_FREQUENCIES_RAD_S = (0.5, 1.0, 2.0, 4.0)
COMMAND_UPDATE_RATES_HZ = (50, 100, 200, 500)
REPEAT_COUNT = 2
MAX_SPEED_RPM = 1500
ENCODER_COUNTS_PER_MOTOR_REVOLUTION = 16_384
RAMP_CYCLES = 1.0
STEADY_CYCLES = 3.0
TOTAL_CYCLES = 2 * RAMP_CYCLES + STEADY_CYCLES


@dataclass(frozen=True, slots=True)
class SweepCell:
    amplitude_deg: float
    omega_rad_s: float
    update_rate_hz: int
    repeat: int

    def __post_init__(self) -> None:
        if self.amplitude_deg not in AMPLITUDES_DEG:
            raise ValueError(f"unsupported platform amplitude: {self.amplitude_deg}")
        if self.omega_rad_s not in ANGULAR_FREQUENCIES_RAD_S:
            raise ValueError(f"unsupported angular frequency: {self.omega_rad_s}")
        if self.update_rate_hz not in COMMAND_UPDATE_RATES_HZ:
            raise ValueError(f"unsupported command update rate: {self.update_rate_hz}")
        if self.repeat not in range(1, REPEAT_COUNT + 1):
            raise ValueError(f"repeat must be 1..{REPEAT_COUNT}")

    @property
    def period_seconds(self) -> float:
        return 2.0 * math.pi / self.omega_rad_s

    @property
    def duration_seconds(self) -> float:
        return TOTAL_CYCLES * self.period_seconds

    @property
    def frequency_hz(self) -> float:
        return self.omega_rad_s / (2.0 * math.pi)


def make_sweep_plan(seed: int) -> list[SweepCell]:
    """Return the complete, repeat-balanced matrix in seeded random order."""

    cells = [
        SweepCell(amplitude, omega, rate, repeat)
        for amplitude, omega, rate, repeat in itertools.product(
            AMPLITUDES_DEG,
            ANGULAR_FREQUENCIES_RAD_S,
            COMMAND_UPDATE_RATES_HZ,
            range(1, REPEAT_COUNT + 1),
        )
    ]
    random.Random(seed).shuffle(cells)
    return cells


def _quintic_smoothstep(progress: float) -> tuple[float, float]:
    """Return smoothstep value and derivative with respect to progress."""

    value = min(1.0, max(0.0, progress))
    if value in (0.0, 1.0):
        return value, 0.0
    value2 = value * value
    value3 = value2 * value
    value4 = value3 * value
    value5 = value4 * value
    smooth = 10.0 * value3 - 15.0 * value4 + 6.0 * value5
    derivative = 30.0 * value2 * (1.0 - value) ** 2
    return smooth, derivative


def sine_position_and_velocity(cell: SweepCell, elapsed_seconds: float) -> tuple[float, float]:
    """Return platform degrees and deg/s for a bounded five-cycle sine.

    The amplitude envelope is one-cycle quintic fade-in, three steady cycles,
    then one-cycle quintic fade-out. Velocity is the analytic derivative of
    the enveloped position, so the command remains continuous at phase edges.
    """

    if not math.isfinite(elapsed_seconds):
        raise ValueError("elapsed time must be finite")
    if elapsed_seconds <= 0.0 or elapsed_seconds >= cell.duration_seconds:
        return 0.0, 0.0

    cycle = elapsed_seconds / cell.period_seconds
    if cycle < RAMP_CYCLES:
        envelope, envelope_derivative_by_cycle = _quintic_smoothstep(cycle / RAMP_CYCLES)
        envelope_rate = envelope_derivative_by_cycle / (RAMP_CYCLES * cell.period_seconds)
    elif cycle < RAMP_CYCLES + STEADY_CYCLES:
        envelope = 1.0
        envelope_rate = 0.0
    else:
        fade_progress = (cycle - RAMP_CYCLES - STEADY_CYCLES) / RAMP_CYCLES
        fade, fade_derivative_by_progress = _quintic_smoothstep(fade_progress)
        envelope = 1.0 - fade
        envelope_rate = -fade_derivative_by_progress / (RAMP_CYCLES * cell.period_seconds)

    phase = cell.omega_rad_s * elapsed_seconds
    sine = math.sin(phase)
    cosine = math.cos(phase)
    position = cell.amplitude_deg * envelope * sine
    velocity = cell.amplitude_deg * (envelope_rate * sine + envelope * cell.omega_rad_s * cosine)
    return position, velocity


def command_rpm_for_platform_velocity(
    platform_degrees_per_second: float,
    *,
    gear_reduction_ratio: float = 6.0,
    motor_direction: int = 1,
) -> int:
    """Convert platform deg/s to motor RPM using motor-rev/platform-rev ratio."""

    if not math.isfinite(platform_degrees_per_second):
        raise ValueError("platform velocity must be finite")
    if not math.isfinite(gear_reduction_ratio) or gear_reduction_ratio <= 0:
        raise ValueError("gear ratio must be positive and finite")
    if motor_direction not in (-1, 1):
        raise ValueError("motor direction must be -1 or 1")
    motor_rpm = platform_degrees_per_second * gear_reduction_ratio / 6.0
    return motor_direction * round(motor_rpm)


def platform_position_offset_to_encoder_counts(
    platform_degrees: float,
    *,
    gear_reduction_ratio: float = 6.0,
) -> int:
    """Convert a platform-angle offset to signed SERVO42D axis counts."""

    if not math.isfinite(platform_degrees):
        raise ValueError("platform position must be finite")
    if not math.isfinite(gear_reduction_ratio) or gear_reduction_ratio <= 0:
        raise ValueError("gear ratio must be positive and finite")
    counts_per_platform_degree = (
        ENCODER_COUNTS_PER_MOTOR_REVOLUTION * gear_reduction_ratio / 360.0
    )
    return round(platform_degrees * counts_per_platform_degree)


def position_speed_limit_for_cell(
    cell: SweepCell,
    *,
    gear_reduction_ratio: float = 6.0,
    headroom_ratio: float = 1.5,
    minimum_rpm: int = 5,
) -> int:
    """Bound F5's maximum speed above the full enveloped sine's peak rate.

    The one-cycle quintic envelope can briefly add up to 1.875/T to the sine
    derivative.  Its conservative vector-sum bound is used here, then padded
    for tracking error.  Unlike F6, F5 carries position in encoder counts, so
    the requested trajectory is not reduced to whole-RPM steps.
    """

    if not math.isfinite(gear_reduction_ratio) or gear_reduction_ratio <= 0:
        raise ValueError("gear ratio must be positive and finite")
    if not math.isfinite(headroom_ratio) or headroom_ratio < 1.0:
        raise ValueError("headroom ratio must be finite and at least 1")
    if isinstance(minimum_rpm, bool) or not isinstance(minimum_rpm, int) or minimum_rpm < 1:
        raise ValueError("minimum RPM must be a positive integer")
    envelope_velocity_factor = 1.0 + 1.875 / (2.0 * math.pi)
    peak_platform_dps_bound = (
        cell.amplitude_deg * cell.omega_rad_s * envelope_velocity_factor
    )
    peak_motor_rpm_bound = peak_platform_dps_bound * gear_reduction_ratio / 6.0
    return min(
        MAX_SPEED_RPM,
        max(minimum_rpm, math.ceil(peak_motor_rpm_bound * headroom_ratio + 2.0)),
    )


def _solve_linear_system(matrix: list[list[float]], vector: list[float]) -> list[float]:
    """Solve a small dense system with pivoted Gaussian elimination."""

    size = len(vector)
    augmented = [row[:] + [value] for row, value in zip(matrix, vector, strict=True)]
    for pivot_index in range(size):
        pivot_row = max(range(pivot_index, size), key=lambda row: abs(augmented[row][pivot_index]))
        if abs(augmented[pivot_row][pivot_index]) < 1e-12:
            raise ValueError("singular least-squares design matrix")
        augmented[pivot_index], augmented[pivot_row] = augmented[pivot_row], augmented[pivot_index]
        pivot = augmented[pivot_index][pivot_index]
        for column in range(pivot_index, size + 1):
            augmented[pivot_index][column] /= pivot
        for row in range(size):
            if row == pivot_index:
                continue
            scale = augmented[row][pivot_index]
            for column in range(pivot_index, size + 1):
                augmented[row][column] -= scale * augmented[pivot_index][column]
    return [augmented[index][size] for index in range(size)]


def fit_gyro_sine(
    samples: Iterable[tuple[float, float]],
    *,
    expected_omega_rad_s: float,
    expected_velocity_peak_dps: float,
    phase_origin_seconds: float = 0.0,
) -> dict[str, float | int | str]:
    """Fit a measured Pan-axis gyro waveform to a sinusoid plus linear drift.

    Input timestamps use the same monotonic clock as ``phase_origin_seconds``;
    input gyro values are already projected onto the calibrated Pan axis and
    have the run's stationary mean removed. The caller should pass steady
    cycles only, not fade-in/fade-out samples.
    """

    if not math.isfinite(expected_omega_rad_s) or expected_omega_rad_s <= 0:
        raise ValueError("expected angular frequency must be positive and finite")
    if not math.isfinite(expected_velocity_peak_dps) or expected_velocity_peak_dps <= 0:
        raise ValueError("expected velocity peak must be positive and finite")
    if not math.isfinite(phase_origin_seconds):
        raise ValueError("phase origin must be finite")
    values = [(float(timestamp), float(rate)) for timestamp, rate in samples]
    if len(values) < 12:
        return {"state": "insufficient_samples", "sample_count": len(values)}
    if any(not math.isfinite(t) or not math.isfinite(rate) for t, rate in values):
        return {"state": "non_finite_sample", "sample_count": len(values)}
    values.sort(key=lambda item: item[0])
    if any(right[0] <= left[0] for left, right in zip(values, values[1:])):
        return {"state": "non_increasing_timestamps", "sample_count": len(values)}
    observed_cycles = (values[-1][0] - values[0][0]) * expected_omega_rad_s / (2.0 * math.pi)
    if observed_cycles < 2.0:
        return {"state": "insufficient_cycles", "sample_count": len(values)}

    origin = values[0][0]
    design = []
    response = []
    for timestamp, measured_rate in values:
        trend_time = timestamp - origin
        phase = expected_omega_rad_s * (timestamp - phase_origin_seconds)
        design.append([1.0, trend_time, math.cos(phase), math.sin(phase)])
        response.append(measured_rate)

    columns = len(design[0])
    normal = [[0.0] * columns for _ in range(columns)]
    projected = [0.0] * columns
    for row, measured_rate in zip(design, response, strict=True):
        for left in range(columns):
            projected[left] += row[left] * measured_rate
            for right in range(columns):
                normal[left][right] += row[left] * row[right]
    try:
        intercept, slope, cosine, sine = _solve_linear_system(normal, projected)
    except ValueError:
        return {"state": "singular_fit", "sample_count": len(values)}

    residuals = [
        measured - (intercept + slope * row[1] + cosine * row[2] + sine * row[3])
        for row, measured in zip(design, response, strict=True)
    ]
    residual_rms = math.sqrt(sum(value * value for value in residuals) / len(residuals))
    measured_peak = math.hypot(cosine, sine)
    residual_floor = max(residual_rms, expected_velocity_peak_dps * 1e-6)
    phase_lag = math.atan2(sine, cosine)
    return {
        "state": "ok",
        "sample_count": len(values),
        "measured_velocity_peak_dps": measured_peak,
        "expected_velocity_peak_dps": expected_velocity_peak_dps,
        "amplitude_ratio": measured_peak / expected_velocity_peak_dps,
        "tracking_signal_to_residual_ratio": measured_peak / residual_floor,
        "phase_lag_rad": phase_lag,
        "phase_lag_degrees": math.degrees(phase_lag),
        "tracking_residual_rms_dps": residual_rms,
        "linear_drift_dps_per_second": slope,
    }
