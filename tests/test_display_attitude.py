from __future__ import annotations

import math

import pytest

from gimbalctl.display.attitude import RelativeAttitudeEstimator
from gimbalctl.display.sources import PanRateTracker, _valid_sample


def _sample(
    sequence: int,
    timestamp: float,
    *,
    gyro: tuple[float, float, float] = (0.0, 0.0, 0.0),
    accel: tuple[float, float, float] | None = (0.0, 0.0, 1.0),
    source: str = "imu-a",
    dropped: int = 0,
) -> dict[str, object]:
    return {
        "source_id": source,
        "sequence": sequence,
        "gyro_monotonic": timestamp,
        "accel_monotonic": timestamp if accel is not None else None,
        "gyro_dps": gyro,
        "accel_g": accel,
        "dropped_before": dropped,
    }


def test_attitude_requires_a_valid_reference_and_second_sample() -> None:
    estimator = RelativeAttitudeEstimator(pan_direction_sign=1)
    result = estimator.process(_sample(1, 1.0), received_monotonic=1.0, pan_rate_dps=0, pan_direction_verified=True)
    assert result.quality == "uncalibrated"

    estimator.set_reference((0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    result = estimator.process(_sample(2, 2.0), received_monotonic=2.0, pan_rate_dps=0, pan_direction_verified=True)
    assert result.quality == "degraded"
    assert result.reason == "awaiting_second_sample"
    result = estimator.process(_sample(3, 2.02), received_monotonic=2.02, pan_rate_dps=0, pan_direction_verified=True)
    assert result.quality == "fresh"
    assert result.roll_degrees == 0
    assert result.pitch_degrees == 0


def test_pan_rate_is_removed_along_the_calibrated_vertical_axis() -> None:
    estimator = RelativeAttitudeEstimator(pan_direction_sign=1, correction_rate=0)
    estimator.set_reference((0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    for sequence in range(1, 53):
        timestamp = sequence / 52
        result = estimator.process(
            _sample(sequence, timestamp, gyro=(0.0, 0.0, 75.0)),
            received_monotonic=timestamp,
            pan_rate_dps=75.0,
            pan_direction_verified=True,
        )
    assert result.pan_compensated is True
    assert abs(result.roll_degrees or 0) < 1e-6
    assert abs(result.pitch_degrees or 0) < 1e-6


def test_stationary_pan_needs_no_direction_calibration_but_motion_does() -> None:
    estimator = RelativeAttitudeEstimator(correction_rate=0)
    estimator.set_reference((0.0, 0.0, 1.0))
    estimator.process(
        _sample(1, 1.0), received_monotonic=1.0, pan_rate_dps=0.0, pan_direction_verified=False
    )
    result = estimator.process(
        _sample(2, 1.02), received_monotonic=1.02, pan_rate_dps=0.0, pan_direction_verified=False
    )
    assert result.quality == "fresh"
    assert result.pan_compensated is False

    result = estimator.process(
        _sample(3, 1.04, gyro=(0.0, 0.0, 20.0)),
        received_monotonic=1.04,
        pan_rate_dps=20.0,
        pan_direction_verified=False,
    )
    assert result.quality == "degraded"
    assert result.reason == "pan_compensation_unverified"
    assert result.pan_compensated is False


def test_bad_acceleration_and_sample_gaps_are_explicitly_degraded() -> None:
    estimator = RelativeAttitudeEstimator(pan_direction_sign=1)
    estimator.set_reference((0.0, 0.0, 1.0))
    estimator.process(_sample(1, 1.0), received_monotonic=1.0, pan_rate_dps=0, pan_direction_verified=True)
    result = estimator.process(
        _sample(2, 1.02, accel=(0.0, 0.0, 1.6)),
        received_monotonic=1.02,
        pan_rate_dps=0,
        pan_direction_verified=True,
    )
    assert result.quality == "degraded"
    assert result.reason == "acceleration_unreliable"
    result = estimator.process(_sample(12, 1.30), received_monotonic=1.30, pan_rate_dps=0, pan_direction_verified=True)
    assert result.reason == "sample_gap"
    stale = estimator.snapshot(1.50)
    assert stale.quality == "stale"
    assert stale.roll_degrees is None


def test_dropped_imu_sample_reanchors_from_gravity_without_integrating_across_gap() -> None:
    estimator = RelativeAttitudeEstimator(pan_direction_sign=1, correction_rate=0)
    estimator.set_reference((0.0, 0.0, 1.0))
    estimator.process(_sample(1, 1.0), received_monotonic=1.0, pan_rate_dps=0, pan_direction_verified=True)
    estimator.process(_sample(2, 1.02), received_monotonic=1.02, pan_rate_dps=0, pan_direction_verified=True)

    result = estimator.process(
        _sample(5, 1.04, gyro=(0.0, 60.0, 0.0), dropped=3),
        received_monotonic=1.04,
        pan_rate_dps=0,
        pan_direction_verified=True,
    )

    assert result.quality == "degraded"
    assert result.reason == "stream_samples_dropped"
    assert result.dropped_samples == 3
    assert abs(result.roll_degrees or 0) < 1e-6
    assert abs(result.pitch_degrees or 0) < 1e-6


def test_stream_reconnect_resets_integration_and_counts_missing_sequences() -> None:
    estimator = RelativeAttitudeEstimator(pan_direction_sign=1)
    estimator.set_reference((0.0, 0.0, 1.0))
    estimator.process(_sample(1, 1.0), received_monotonic=1.0, pan_rate_dps=0, pan_direction_verified=True)
    result = estimator.process(_sample(3, 1.02, dropped=1), received_monotonic=1.02,
                               pan_rate_dps=0, pan_direction_verified=True)
    assert result.dropped_samples == 1
    result = estimator.process(_sample(4, 1.04, dropped=3), received_monotonic=1.04,
                               pan_rate_dps=0, pan_direction_verified=True)
    assert result.dropped_samples == 3
    result = estimator.process(_sample(1, 0.01, source="imu-b"), received_monotonic=2.0,
                               pan_rate_dps=None, pan_direction_verified=False)
    assert result.reason == "awaiting_second_sample"
    assert estimator.stream_resets == 1


def test_lost_or_changed_reference_invalidates_the_previous_attitude() -> None:
    estimator = RelativeAttitudeEstimator(pan_direction_sign=1)
    estimator.set_reference((0.0, 0.0, 1.0))
    estimator.process(_sample(1, 1.0), received_monotonic=1.0, pan_rate_dps=0, pan_direction_verified=True)
    estimator.process(_sample(2, 1.02), received_monotonic=1.02, pan_rate_dps=0, pan_direction_verified=True)
    estimator.rotation = (0.99, 0.0, 0.0, 0.1)
    estimator.previous_monotonic = 1.02

    estimator.set_reference(None)
    invalid = estimator.snapshot(1.03)
    assert invalid.quality == "uncalibrated"
    assert invalid.roll_degrees is None and invalid.pitch_degrees is None
    assert estimator.previous_monotonic is None

    estimator.set_reference((0.0, 0.1, 0.995))
    assert estimator.rotation == (1.0, 0.0, 0.0, 0.0)
    assert estimator.previous_monotonic is None


def test_stream_reset_invalidates_old_sample_freshness() -> None:
    estimator = RelativeAttitudeEstimator()
    estimator.set_reference((0.0, 0.0, 1.0))
    estimator.process(_sample(1, 1.0), received_monotonic=1.0, pan_rate_dps=0, pan_direction_verified=False)

    estimator.reset_stream("imu-b")

    result = estimator.snapshot(1.01)
    assert result.quality == "stale"
    assert result.roll_degrees is None and result.pitch_degrees is None


def test_pan_rate_tracker_rejects_missing_non_monotonic_and_extreme_data() -> None:
    tracker = PanRateTracker(max_rate_dps=1000)
    assert tracker.update(0, 1.0) is None
    assert tracker.update(3, 1.1) == pytest.approx(30.0)
    assert tracker.current(1.2) == (pytest.approx(30.0), True)
    assert tracker.current(3.0) == (None, False)
    assert tracker.update(4, 1.0) is None
    assert tracker.update(100_000, 2.0) is None
    assert tracker.update(100_200, 2.1) is None
    assert tracker.error == "encoder_rate_out_of_range"


def test_pan_rate_tracker_does_not_call_a_long_gap_stationary() -> None:
    tracker = PanRateTracker(max_sample_interval_seconds=1.0)
    tracker.update(0, 1.0)
    assert tracker.update(300, 3.0) is None
    assert tracker.error == "encoder_sample_gap"
    assert tracker.current(3.1) == (None, False)
    assert tracker.update(302, 3.1) == pytest.approx(20.0)


def test_sse_sample_contract_accepts_missing_accelerometer_channel() -> None:
    event = _sample(1, 1.0, accel=None)
    event["monotonic"] = 1.0
    assert _valid_sample(event)
    event["gyro_dps"] = [float("nan"), 0, 0]
    assert not _valid_sample(event)


def test_known_static_tilt_converges_without_reporting_heading() -> None:
    estimator = RelativeAttitudeEstimator(pan_direction_sign=1)
    estimator.set_reference((0.0, 0.0, 1.0))
    roll = math.radians(12)
    gravity_body = (0.0, math.sin(roll), math.cos(roll))
    result = None
    for sequence in range(1, 53 * 20 + 1):
        timestamp = sequence / 52
        result = estimator.process(
            _sample(sequence, timestamp, accel=gravity_body),
            received_monotonic=timestamp,
            pan_rate_dps=0.0,
            pan_direction_verified=True,
        )
    assert result is not None
    assert result.quality == "fresh"
    assert abs((result.roll_degrees or 0) - 12) < 0.5
    assert result.pitch_degrees is not None
