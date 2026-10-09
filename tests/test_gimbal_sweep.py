from __future__ import annotations

import math

import pytest

from gimbalctl.sweep.analysis import (
    ANGULAR_FREQUENCIES_RAD_S,
    AMPLITUDES_DEG,
    COMMAND_UPDATE_RATES_HZ,
    SweepCell,
    command_rpm_for_platform_velocity,
    fit_gyro_sine,
    make_sweep_plan,
    platform_position_offset_to_encoder_counts,
    position_speed_limit_for_cell,
    sine_position_and_velocity,
)


def test_plan_has_all_96_factor_combinations_and_is_seed_reproducible() -> None:
    first = make_sweep_plan(seed=20260927)
    second = make_sweep_plan(seed=20260927)

    assert len(first) == 96
    assert first == second
    assert len(set(first)) == 96
    assert {cell.amplitude_deg for cell in first} == set(AMPLITUDES_DEG)
    assert {cell.omega_rad_s for cell in first} == set(ANGULAR_FREQUENCIES_RAD_S)
    assert {cell.update_rate_hz for cell in first} == set(COMMAND_UPDATE_RATES_HZ)
    assert all(sum(cell == candidate for candidate in first) == 1 for cell in first)


@pytest.mark.parametrize(
    "amplitude,omega,rate",
    [(5.0, 0.5, 50), (15.0, 2.0, 200), (30.0, 4.0, 500)],
)
def test_enveloped_sine_starts_and_ends_at_center_at_zero_speed(
    amplitude: float,
    omega: float,
    rate: int,
) -> None:
    cell = SweepCell(amplitude, omega, rate, 1)

    assert sine_position_and_velocity(cell, -0.01) == (0.0, 0.0)
    assert sine_position_and_velocity(cell, 0.0) == (0.0, 0.0)
    assert sine_position_and_velocity(cell, cell.duration_seconds) == (0.0, 0.0)
    assert sine_position_and_velocity(cell, cell.duration_seconds + 0.01) == (0.0, 0.0)


def test_enveloped_sine_matches_analytic_velocity_and_respects_position_amplitude() -> None:
    cell = SweepCell(30.0, 4.0, 500, 1)
    count = 20_001
    step = cell.duration_seconds / (count - 1)
    positions = [sine_position_and_velocity(cell, index * step)[0] for index in range(count)]
    assert max(abs(position) for position in positions) <= cell.amplitude_deg + 1e-9

    for elapsed in (0.1, 0.3, 1.7, 4.8, 6.9):
        epsilon = 1e-6
        before = sine_position_and_velocity(cell, elapsed - epsilon)[0]
        after = sine_position_and_velocity(cell, elapsed + epsilon)[0]
        estimated = (after - before) / (2 * epsilon)
        analytic = sine_position_and_velocity(cell, elapsed)[1]
        assert analytic == pytest.approx(estimated, abs=2e-5)


def test_speed_conversion_uses_platform_to_motor_gear_ratio() -> None:
    assert command_rpm_for_platform_velocity(120.0, gear_reduction_ratio=6.0) == 120
    assert command_rpm_for_platform_velocity(-20.0, gear_reduction_ratio=6.0) == -20
    assert command_rpm_for_platform_velocity(20.0, gear_reduction_ratio=6.0, motor_direction=-1) == -20

    with pytest.raises(ValueError, match="gear ratio"):
        command_rpm_for_platform_velocity(1.0, gear_reduction_ratio=0)
    with pytest.raises(ValueError, match="direction"):
        command_rpm_for_platform_velocity(1.0, motor_direction=0)


def test_f5_position_conversion_preserves_signed_platform_angle_resolution() -> None:
    assert platform_position_offset_to_encoder_counts(1.0) == 273
    assert platform_position_offset_to_encoder_counts(-1.0) == -273
    assert platform_position_offset_to_encoder_counts(90.0) == 24_576
    assert platform_position_offset_to_encoder_counts(-90.0) == -24_576

    with pytest.raises(ValueError, match="finite"):
        platform_position_offset_to_encoder_counts(math.inf)


def test_f5_speed_cap_covers_enveloped_sine_without_approaching_drive_limit() -> None:
    slow = position_speed_limit_for_cell(SweepCell(5.0, 0.5, 50, 1))
    fast = position_speed_limit_for_cell(SweepCell(30.0, 4.0, 500, 1))

    assert slow == 7
    assert fast == 236
    assert slow > 5.0 * 0.5
    assert fast < 1500


def test_gyro_fit_recovers_tracking_gain_phase_and_residual() -> None:
    omega = 2.0
    expected_peak = 15.0 * omega
    phase_lag = 0.18
    samples = [
        (
            index / 52.0,
            0.7
            + 0.02 * index / 52.0
            + expected_peak * 0.84 * math.cos(omega * index / 52.0 - phase_lag)
            + 0.05 * math.sin(4.3 * index),
        )
        for index in range(52 * 10)
    ]

    fit = fit_gyro_sine(
        samples,
        expected_omega_rad_s=omega,
        expected_velocity_peak_dps=expected_peak,
    )

    assert fit["state"] == "ok"
    assert fit["sample_count"] == len(samples)
    assert fit["amplitude_ratio"] == pytest.approx(0.84, abs=0.002)
    assert fit["tracking_signal_to_residual_ratio"] > 100
    assert fit["phase_lag_rad"] == pytest.approx(phase_lag, abs=0.002)
    assert fit["tracking_residual_rms_dps"] == pytest.approx(0.05 / math.sqrt(2), abs=0.004)


def test_gyro_fit_rejects_non_finite_and_too_short_inputs() -> None:
    assert fit_gyro_sine(
        [(index / 52.0, 0.0) for index in range(11)],
        expected_omega_rad_s=1.0,
        expected_velocity_peak_dps=5.0,
    )["state"] == "insufficient_samples"
    assert fit_gyro_sine(
        [(index / 52.0, 0.0) for index in range(52)],
        expected_omega_rad_s=4.0,
        expected_velocity_peak_dps=20.0,
    )["state"] == "insufficient_cycles"


def test_gyro_fit_does_not_treat_a_stationary_axis_as_a_measured_tracking_run() -> None:
    fit = fit_gyro_sine(
        [(index / 52.0, 0.0) for index in range(52 * 14)],
        expected_omega_rad_s=1.0,
        expected_velocity_peak_dps=10.0,
    )

    assert fit["state"] == "ok"
    assert fit["amplitude_ratio"] == pytest.approx(0.0)
    assert fit["tracking_signal_to_residual_ratio"] == pytest.approx(0.0)
