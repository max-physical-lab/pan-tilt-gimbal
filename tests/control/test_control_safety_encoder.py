"""EncoderVelocityEstimator unit tests and motor status reporting tests."""

from __future__ import annotations

import time
from contextlib import contextmanager
from types import SimpleNamespace

import pytest
from control.control_safety_support import bare_state
from control_runtime.state_constants import AXES
from gimbal_control_api import EncoderVelocityEstimator
from gimbalctl.motion.axis_calibration import TILT_GEAR_REDUCTION_RATIO


def test_encoder_velocity_estimator_resolves_sub_integer_rpm_motion() -> None:
    estimator = EncoderVelocityEstimator()

    first = estimator.update(10.0, 0)
    estimate = estimator.update(10.8, 16)

    assert first["state"] == "warming"
    assert estimate["state"] == "valid"
    assert estimate["rpm"] == pytest.approx(0.07324, abs=0.00001)
    assert estimate["degrees_per_second"] == pytest.approx(0.4395, abs=0.0001)
    assert estimate["delta_counts"] == 16


def test_encoder_velocity_estimator_uses_actual_sample_times() -> None:
    estimator = EncoderVelocityEstimator()
    samples = [(1.0, 100), (1.5, 16484), (2.0, 32868)]
    result = None
    for observed_at, counts in samples:
        result = estimator.update(observed_at, counts)

    assert result is not None
    assert result["state"] == "valid"
    assert result["rpm"] == pytest.approx(120.0, abs=0.001)
    assert result["degrees_per_second"] == pytest.approx(720.0, abs=0.01)


def test_encoder_velocity_estimator_restarts_after_stale_or_reversed_time() -> None:
    estimator = EncoderVelocityEstimator(max_gap_seconds=1.0)
    estimator.update(2.0, 100)
    valid = estimator.update(2.5, 110)
    assert valid["state"] == "valid"

    after_gap = estimator.update(4.0, 120)
    assert after_gap["state"] == "warming"
    assert after_gap["sample_count"] == 1

    after_clock_reversal = estimator.update(3.9, 130)
    assert after_clock_reversal["state"] == "warming"
    assert after_clock_reversal["sample_count"] == 1


def test_motor_status_exposes_encoder_velocity_separately_from_drive_speed(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    class StatusBus:
        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            return False

        def read_multi_turn_encoder(self, node_id: int, *, timeout: float) -> object:
            degrees = 0.0 if node_id == 1 else 360.0
            return SimpleNamespace(
                value=0,
                carry=0,
                cumulative_counts=0,
                cumulative_degrees=degrees,
            )

        def read_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(
                axis=0 if node_id == 1 else 16384,
                motor_degrees=0.0 if node_id == 1 else 360.0,
            )

        def read_raw_encoder(self, node_id: int, *, timeout: float) -> object:
            counts = 16 if node_id == 1 else 32
            return SimpleNamespace(
                axis=counts,
                motor_degrees=counts * 360.0 / 16384,
            )

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(rpm=0 if node_id == 1 else 5)

        def read_angle_error(self, node_id: int, *, timeout: float) -> float:
            return 0.0

    state = bare_state()
    state.channel = "fake"
    state._can_enabled_cache = {node_id: None for node_id in AXES}
    baseline_at = 1000.0
    # A frozen clock keeps the 0.8 s velocity window exact on a loaded machine.
    monkeypatch.setattr(time, "monotonic", lambda: baseline_at + 0.8)
    state._encoder_velocity_estimators[1].update(baseline_at, 0)
    state._encoder_velocity_estimators[2].update(baseline_at, 0)

    @contextmanager
    def fake_session():
        yield StatusBus()

    state.bus_session = fake_session
    status = state.motor_status()
    pan = status["axes"][0]
    tilt = status["axes"][1]

    assert pan["speed_rpm"] == 0
    assert pan["platform_scale_configured"] is True
    assert pan["gear_reduction_ratio_motor_rev_per_platform_rev"] == 6.0
    assert pan["encoder_velocity_state"] == "valid"
    assert pan["encoder_velocity_delta_counts"] == 16
    assert pan["encoder_velocity_rpm"] == pytest.approx(0.07324, abs=0.0001)
    assert pan["encoder_angular_velocity_degrees_per_second"] == pytest.approx(
        0.4395, abs=0.001
    )
    assert pan["encoder_platform_angular_velocity_degrees_per_second"] == pytest.approx(
        0.07325, abs=0.001
    )
    assert pan["platform_angular_velocity_degrees_per_second"] == 0.0
    assert pan["platform_angle_degrees"] == 0.0

    assert tilt["speed_rpm"] == 5
    assert tilt["angular_velocity_degrees_per_second"] == 30.0
    assert tilt["encoder_cumulative_degrees"] == 360.0
    assert tilt["raw_encoder_counts"] == 32
    assert tilt["platform_scale_configured"] is True
    assert tilt["gear_reduction_ratio_motor_rev_per_platform_rev"] == TILT_GEAR_REDUCTION_RATIO
    assert tilt["platform_angular_velocity_degrees_per_second"] == pytest.approx(7.5)
    assert tilt["platform_angle_degrees"] == pytest.approx(90.0)
    assert tilt["encoder_platform_angular_velocity_degrees_per_second"] == pytest.approx(0.2197, abs=0.001)
    assert tilt["platform_zero_relative_degrees"] == pytest.approx(90.0)
