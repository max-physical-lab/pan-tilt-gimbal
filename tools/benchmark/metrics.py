"""Smoothness and tracking metrics from recorded encoder samples.

Conventions: angles are platform degrees, times are seconds, and the reference clock starts at 0 when the
motion command was issued. Position-domain residuals lead, because differentiating a quantised encoder
amplifies its noise (the jerk quantisation floor is reported so a "jerk" number can be read against it).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from benchmark.trajectories import Reference

HIGH_PASS_HZ = 8.0  # residual above this is judged "roughness", below it "tracking"
BAND_HZ = (10.0, 40.0)
KINEMATICS_BAND_HZ = (0.3, 40.0)


@dataclass(frozen=True)
class TimingStats:
    samples: int
    median_gap_ms: float
    p90_gap_ms: float
    max_gap_ms: float
    holes: int  # gaps of at least 1.5x the median


def timing_stats(t: np.ndarray) -> TimingStats:
    gaps = np.diff(np.asarray(t, dtype=float))
    if gaps.size == 0:
        return TimingStats(int(np.size(t)), math.nan, math.nan, math.nan, 0)
    median = float(np.median(gaps))
    return TimingStats(
        int(np.size(t)), median * 1e3, float(np.percentile(gaps, 90)) * 1e3, float(np.max(gaps)) * 1e3,
        int(np.sum(gaps >= 1.5 * median)),
    )


def resample(t: np.ndarray, x: np.ndarray, rate_hz: float) -> tuple[np.ndarray, np.ndarray]:
    """Linear resampling onto a uniform grid (the encoder's own timestamps are irregular)."""
    t = np.asarray(t, dtype=float)
    grid = np.arange(math.ceil(t[0] * rate_hz), math.floor(t[-1] * rate_hz) + 1) / rate_hz
    return grid, np.interp(grid, t, np.asarray(x, dtype=float))


def _spectral(x: np.ndarray, dt: float, transfer) -> np.ndarray:
    """Apply a frequency response without edge leakage.

    Remove the straight line joining the ends, extend the remainder by *odd* reflection (value and slope stay
    continuous at both junctions, so a settled move or a drifting window does not ring), FFT, restore the line.
    """
    n = x.size
    ramp = np.linspace(x[0], x[-1], n)
    body = x - ramp
    extended = np.concatenate([body, -body[-2:0:-1]])  # odd about the end samples themselves (period 2n-2)
    spectrum = np.fft.rfft(extended)
    freqs = np.fft.rfftfreq(extended.size, dt)
    return np.fft.irfft(spectrum * transfer(freqs), extended.size)[:n], ramp


def highpass(x: np.ndarray, dt: float, f_lo: float) -> np.ndarray:
    filtered, _ = _spectral(np.asarray(x, dtype=float), dt, lambda f: (f >= f_lo).astype(float))
    return filtered


def bandpass(x: np.ndarray, dt: float, f_lo: float, f_hi: float) -> np.ndarray:
    filtered, _ = _spectral(np.asarray(x, dtype=float), dt, lambda f: ((f >= f_lo) & (f <= f_hi)).astype(float))
    return filtered


def band_derivative(x: np.ndarray, dt: float, order: int, f_lo: float, f_hi: float) -> np.ndarray:
    """``order``-th derivative of the f_lo..f_hi part of x (the trend contributes only to order 1)."""
    x = np.asarray(x, dtype=float)
    filtered, ramp = _spectral(x, dt, lambda f: np.where((f >= f_lo) & (f <= f_hi), (2j * np.pi * f) ** order, 0))
    if order == 1 and x.size > 1:
        filtered = filtered + (x[-1] - x[0]) / (dt * (x.size - 1))
    return filtered


def jerk_quantisation_floor(resolution_deg: float, rate_hz: float, band: tuple[float, float] = KINEMATICS_BAND_HZ) -> float:
    """RMS jerk (deg/s^3) that pure encoder quantisation noise produces inside ``band``; anything near it is noise."""
    sigma2 = resolution_deg**2 / 12.0
    dt = 1.0 / rate_hz
    lo, hi = band
    return math.sqrt((2 * math.pi) ** 6 * 2 * sigma2 * dt * (hi**7 - lo**7) / 7.0)


@dataclass(frozen=True)
class Kinematics:
    peak_velocity_dps: float
    peak_acceleration_dps2: float
    peak_jerk_dps3: float
    jerk_rms_dps3: float
    jerk_cost: float  # integral of jerk^2 dt; the quantity a minimum-jerk path minimises


def kinematics(t: np.ndarray, x: np.ndarray, *, rate_hz: float = 500.0, band: tuple[float, float] = KINEMATICS_BAND_HZ) -> Kinematics:
    grid, values = resample(t, x, rate_hz)
    dt = 1.0 / rate_hz
    v = band_derivative(values, dt, 1, *band)
    a = band_derivative(values, dt, 2, *band)
    j = band_derivative(values, dt, 3, *band)
    return Kinematics(
        float(np.max(np.abs(v))), float(np.max(np.abs(a))), float(np.max(np.abs(j))),
        float(math.sqrt(np.mean(j**2))), float(np.sum(j**2) * dt),
    )


@dataclass(frozen=True)
class TrackingResult:
    lag_ms: float
    gain: float
    offset_deg: float
    rms_mdeg: float  # whole aligned residual
    max_mdeg: float
    hp8_rms_mdeg: float  # residual above 8 Hz: the primary smoothness number
    band10_40_rms_mdeg: float
    kinematics: Kinematics


def _fit(measured: np.ndarray, ref: np.ndarray) -> tuple[float, float, np.ndarray]:
    design = np.stack([ref, np.ones_like(ref)], axis=1)
    (gain, offset), *_ = np.linalg.lstsq(design, measured, rcond=None)
    return float(gain), float(offset), measured - (gain * ref + offset)


def tracking(reference: Reference, axis: int, t: np.ndarray, measured: np.ndarray, *, rate_hz: float = 500.0, max_lag_s: float = 0.25) -> TrackingResult:
    """Align ``measured`` to the analytic reference on one axis and score the residual.

    The lag is the time shift that minimises the fitted residual (reference evaluated exactly at t - lag), so
    a constant latency is reported as latency instead of being counted as tracking error.
    """
    lo, hi = max(float(t[0]), 0.0), min(float(t[-1]), reference.duration)
    grid, values = resample(np.asarray(t, dtype=float), measured, rate_hz)
    keep = (grid >= lo) & (grid <= hi)
    grid, values = grid[keep], values[keep]
    if grid.size < 16:
        raise ValueError("not enough samples inside the reference window")

    def residual_rms(lag: float) -> float:
        ref = reference(grid - lag).pos[:, axis]
        return float(np.sqrt(np.mean(_fit(values, ref)[2] ** 2)))

    lags = np.linspace(-max_lag_s, max_lag_s, 81)
    costs = np.array([residual_rms(lag) for lag in lags])
    best = int(np.argmin(costs))
    lag = float(lags[best])
    if 0 < best < lags.size - 1:  # parabolic refinement around the coarse minimum
        y0, y1, y2 = costs[best - 1], costs[best], costs[best + 1]
        denominator = y0 - 2 * y1 + y2
        if denominator > 0:
            lag += float(0.5 * (y0 - y2) / denominator * (lags[1] - lags[0]))
    ref = reference(grid - lag).pos[:, axis]
    gain, offset, residual = _fit(values, ref)
    dt = 1.0 / rate_hz
    fast = highpass(residual, dt, HIGH_PASS_HZ)
    band = bandpass(residual, dt, *BAND_HZ)
    return TrackingResult(
        lag * 1e3, gain, offset,
        float(np.sqrt(np.mean(residual**2))) * 1e3, float(np.max(np.abs(residual))) * 1e3,
        float(np.sqrt(np.mean(fast**2))) * 1e3, float(np.sqrt(np.mean(band**2))) * 1e3,
        kinematics(grid, values, rate_hz=rate_hz),
    )


@dataclass(frozen=True)
class StepResult:
    arrived: bool
    arrival_s: float  # from the command until the pose stays within eps of the goal (inf if it never does)
    rise_s: float  # 10 % -> 90 % of the move
    overshoot_deg: float  # furthest excursion past the goal, along the direction of travel
    settle_rms_mdeg: float  # position wobble over the last settle window
    kinematics: Kinematics
    time_efficiency: float  # ideal minimum-jerk time / arrival time; about 1.0 is as fast as the limits allow (slightly above is possible: arrival counts the tolerance band)


def step_response(
    t: np.ndarray, x: np.ndarray, *, start: float, goal: float, command_t: float = 0.0, eps_deg: float = 0.35,
    settle_window_s: float = 0.3, ideal_time_s: float | None = None, rate_hz: float = 500.0,
) -> StepResult:
    """Score one discrete move. ``x`` must keep recording at least ``settle_window_s`` after arrival."""
    grid, values = resample(np.asarray(t, dtype=float), x, rate_hz)
    mask = grid >= command_t
    grid, values = grid[mask], values[mask]
    direction = math.copysign(1.0, goal - start) if goal != start else 1.0
    distance = abs(goal - start)
    outside = np.abs(values - goal) > eps_deg
    last_outside = int(np.max(np.nonzero(outside)[0])) if outside.any() else -1
    arrival_index = last_outside + 1
    arrived = arrival_index < grid.size and (grid[-1] - grid[arrival_index]) >= settle_window_s
    arrival = float(grid[arrival_index] - command_t) if arrived else math.inf
    progress = (values - start) * direction
    rise = math.nan
    if distance > 0 and progress.max() >= 0.9 * distance:
        t10 = grid[int(np.argmax(progress >= 0.1 * distance))]
        t90 = grid[int(np.argmax(progress >= 0.9 * distance))]
        rise = float(t90 - t10)
    tail = values[grid >= grid[-1] - settle_window_s]
    settle = float(np.std(tail)) * 1e3 if arrived else math.nan
    efficiency = (ideal_time_s / arrival) if arrived and ideal_time_s else math.nan
    return StepResult(
        arrived, arrival, rise, float(max(0.0, np.max((values - goal) * direction))), settle,
        kinematics(grid, values, rate_hz=rate_hz), efficiency,
    )
