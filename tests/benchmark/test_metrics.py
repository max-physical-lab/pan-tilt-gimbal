from __future__ import annotations

import math

import numpy as np
import pytest

from benchmark import metrics as mt
from benchmark import trajectories as tj
from benchmark.stats import paired_bootstrap, runs_needed

LIMITS = tj.Limits((300.0, 300.0), (3000.0, 3000.0), (60000.0, 60000.0))


def _plant(ref: tj.Reference, axis: int, *, lag_s=0.0, ripple_deg=0.0, ripple_hz=30.0, noise_deg=0.0, seed=1, rate=400.0):
    t = np.arange(0.0, ref.duration, 1.0 / rate)
    x = ref(t - lag_s).pos[:, axis].copy()
    x += ripple_deg * np.sin(2 * math.pi * ripple_hz * t)
    if noise_deg:
        x += np.random.default_rng(seed).normal(0.0, noise_deg, t.size)
    return t, x


def test_a_perfect_follower_has_no_residual_and_a_constant_delay_is_latency_not_error() -> None:
    ref = tj.smooth_random(2, 4.0, 3.0, 8.0)
    t, x = _plant(ref, 0, lag_s=0.037)
    result = mt.tracking(ref, 0, t, x)
    assert result.lag_ms == pytest.approx(37.0, abs=1.5)
    assert result.gain == pytest.approx(1.0, abs=1e-3)
    assert result.rms_mdeg < 5.0
    assert result.hp8_rms_mdeg < 3.0


def test_high_frequency_ripple_shows_in_hp8_in_proportion() -> None:
    ref = tj.lissajous(20.0, 10.0, 0.5, 0.7, 8.0)
    small = mt.tracking(ref, 0, *_plant(ref, 0, ripple_deg=0.010))
    large = mt.tracking(ref, 0, *_plant(ref, 0, ripple_deg=0.020))
    expected_small = 0.010 / math.sqrt(2) * 1e3
    assert small.hp8_rms_mdeg == pytest.approx(expected_small, rel=0.15)
    assert large.hp8_rms_mdeg == pytest.approx(2 * small.hp8_rms_mdeg, rel=0.1)
    assert large.band10_40_rms_mdeg > small.band10_40_rms_mdeg


def test_slow_tracking_error_does_not_pollute_the_roughness_number() -> None:
    ref = tj.lissajous(20.0, 10.0, 0.5, 0.7, 8.0)
    t, x = _plant(ref, 0)
    smooth_but_off = mt.tracking(ref, 0, t, x * 0.97)  # gain error: slow, smooth
    assert smooth_but_off.gain == pytest.approx(0.97, abs=1e-3)
    assert smooth_but_off.hp8_rms_mdeg < 3.0


def test_jerk_cost_ranks_a_smooth_move_below_a_ripple_corrupted_one() -> None:
    ref = tj.rest_to_rest_tour([(90.0, 0.0)], LIMITS, dwell_s=1.0)
    t, clean = _plant(ref, 0)
    _, rough = _plant(ref, 0, ripple_deg=0.05, ripple_hz=25.0)
    assert mt.kinematics(t, rough).jerk_cost > 5 * mt.kinematics(t, clean).jerk_cost


def test_quantisation_floor_matches_simulated_encoder_noise() -> None:
    rate, resolution = 500.0, 0.00366
    rng = np.random.default_rng(0)
    t = np.arange(0.0, 20.0, 1 / rate)
    x = np.round((10 * np.sin(0.3 * t)) / resolution) * resolution + rng.uniform(-0.2, 0.2, t.size) * resolution * 0
    measured = mt.kinematics(t, x, rate_hz=rate).jerk_rms_dps3
    floor = mt.jerk_quantisation_floor(resolution, rate)
    assert 0.5 * floor < measured < 3.0 * floor


def test_step_response_reports_arrival_overshoot_and_efficiency() -> None:
    ref = tj.rest_to_rest_tour([(90.0, 0.0)], LIMITS, dwell_s=1.0)
    leg_start, leg_end, _, _ = ref.meta["legs"][0]
    ideal = leg_end - leg_start
    t = np.arange(0.0, ref.duration, 1 / 500.0)
    x = ref(t).pos[:, 0]
    exact = mt.step_response(t, x, start=0.0, goal=90.0, command_t=leg_start, ideal_time_s=ideal)
    assert exact.arrived and 0.8 * ideal < exact.arrival_s <= ideal  # enters the tolerance band just before the ideal end
    assert exact.overshoot_deg == pytest.approx(0.0, abs=1e-6)
    assert 1.0 <= exact.time_efficiency < 1.25  # arrival uses a tolerance band, so the ideal move can score slightly above 1

    ring = x + 3.0 * np.exp(-(t - leg_end) / 0.15) * np.sin(2 * math.pi * 6.0 * (t - leg_end)) * (t > leg_end)
    ringing = mt.step_response(t, ring, start=0.0, goal=90.0, command_t=leg_start, ideal_time_s=ideal)
    assert ringing.overshoot_deg > 1.0
    assert ringing.arrival_s > exact.arrival_s + 0.2
    assert ringing.time_efficiency < exact.time_efficiency


def test_a_move_that_never_settles_is_reported_as_not_arrived() -> None:
    t = np.arange(0.0, 2.0, 1 / 500.0)
    result = mt.step_response(t, np.minimum(t * 20.0, 30.0), start=0.0, goal=40.0)
    assert not result.arrived and math.isinf(result.arrival_s) and math.isnan(result.settle_rms_mdeg)


def test_timing_stats_count_holes() -> None:
    t = np.cumsum(np.full(200, 0.005))
    t[100:] += 0.02
    stats = mt.timing_stats(t)
    assert stats.holes == 1 and stats.max_gap_ms == pytest.approx(25.0, abs=0.01)
    assert stats.median_gap_ms == pytest.approx(5.0)


def test_paired_bootstrap_separates_a_real_shift_from_noise() -> None:
    rng = np.random.default_rng(5)
    a = rng.normal(100.0, 5.0, 20)
    better = paired_bootstrap(a, a * 0.8 + rng.normal(0.0, 1.0, 20))
    assert better.significant and better.relative_change == pytest.approx(-0.2, abs=0.05)
    same = paired_bootstrap(a, a + rng.normal(0.0, 1.0, 20))
    assert not same.significant
    with pytest.raises(ValueError):
        paired_bootstrap(a[:2], a[:2])


def test_runs_needed_grows_as_the_effect_shrinks() -> None:
    assert runs_needed(0.1, 0.2) > runs_needed(0.2, 0.2) >= 3


def test_kinematics_of_a_settled_move_matches_the_analytic_jerk() -> None:
    # A step-like window (flat, one septic move, flat) must not ring at its edges: this is how every discrete move is scored.
    t = np.arange(0.0, 2.0, 0.005)
    u = (t - 0.3) / 0.8
    s = tj.smoothstep(u)
    result = mt.kinematics(t, 60.0 * s[0])
    analytic = 60.0 * s[3] / 0.8**3
    assert result.peak_jerk_dps3 == pytest.approx(np.max(np.abs(analytic)), rel=0.02)
    assert result.jerk_rms_dps3 == pytest.approx(float(np.sqrt(np.mean(analytic**2))), rel=0.02)
