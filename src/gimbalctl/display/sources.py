"""Read-only IMU SSE transport and encoder-derived Pan-rate tracking."""

from __future__ import annotations

import time
from typing import Any

from gimbalctl.telemetry.imu_sse import ImuSseClient, ImuStreamStatus
from gimbalctl.display.model import finite_number

__all__ = [
    "ImuSseClient", "ImuStreamStatus", "PanRateTracker",
    "process_imu_samples", "refreshed_attitude_snapshot", "wait_for_imu_sample",
]


def process_imu_samples(estimator: Any, stream: Any, tracker: Any, *, pan_direction_verified: bool) -> None:
    """Feed every queued IMU sample to the attitude estimator."""
    configured = estimator.pan_direction_sign in (-1, 1)
    for imu_sample, received in stream.drain():
        gyro_timestamp = imu_sample.get("gyro_monotonic")
        rate, rate_fresh = tracker.current(float(gyro_timestamp)) if (
            tracker is not None and isinstance(gyro_timestamp, (int, float))
        ) else (None, False)
        estimator.process(
            imu_sample,
            received_monotonic=received,
            pan_rate_dps=rate,
            pan_direction_verified=configured and pan_direction_verified and rate_fresh,
        )


def wait_for_imu_sample(stream: Any, timeout: float) -> bool:
    """Block until the stream has a queued sample (or the timeout passes)."""
    queue_ = stream.samples
    with queue_.mutex:
        if not queue_.queue:
            queue_.not_empty.wait(max(0.0, timeout))
        return bool(queue_.queue)


def refreshed_attitude_snapshot(snapshot: dict[str, Any], estimator: Any, stream: Any) -> dict[str, Any] | None:
    """The snapshot with only its attitude brought up to date from the estimator.

    None when the attitude is no longer in the state the snapshot described (quality changed),
    so the next full collect reports it instead.
    """
    imu = snapshot.get("imu")
    previous = imu.get("attitude") if isinstance(imu, dict) else None
    if not isinstance(previous, dict):
        return None
    attitude = estimator.snapshot(time.monotonic())
    if attitude.quality != previous.get("quality"):
        return None
    stream_status = stream.status()
    updated = {
        **previous,
        "roll_degrees": attitude.roll_degrees,
        "pitch_degrees": attitude.pitch_degrees,
        "age_seconds": attitude.age_seconds,
        "sample_rate_hz": attitude.rate_hz,
        "sequence": attitude.sequence,
        "dropped_samples": attitude.dropped_samples,
        "received_samples": stream_status.received_samples,
        "local_queue_drops": stream_status.dropped_local_samples,
        "queue_depth": stream.samples.qsize(),
    }
    return {**snapshot, "imu": {**imu, "attitude": updated}}


class PanRateTracker:
    """Differentiate cumulative encoder angle only across fresh API samples."""

    def __init__(
        self,
        *,
        max_age_seconds: float = 1.5,
        max_sample_interval_seconds: float = 1.5,
        max_rate_dps: float = 20_000.0,
    ) -> None:
        if max_age_seconds <= 0 or max_sample_interval_seconds <= 0 or max_rate_dps <= 0:
            raise ValueError("Pan-rate limits must be positive")
        self.max_age_seconds = max_age_seconds
        self.max_sample_interval_seconds = max_sample_interval_seconds
        self.max_rate_dps = max_rate_dps
        self._previous: tuple[float, float] | None = None
        self.rate_dps: float | None = None
        self.sampled_monotonic: float | None = None
        self.error: str | None = "encoder_unavailable"

    def update(self, angle_degrees: object, sample_monotonic: object) -> float | None:
        angle = finite_number(angle_degrees)
        sampled = finite_number(sample_monotonic)
        if angle is None or sampled is None:
            self._previous = None
            self.rate_dps = None
            self.sampled_monotonic = None
            self.error = "encoder_unavailable"
            return None
        if self._previous is not None:
            prior_angle, prior_time = self._previous
            elapsed = sampled - prior_time
            if elapsed <= 0:
                self._previous = None
                self.rate_dps = None
                self.sampled_monotonic = None
                self.error = "non_monotonic_encoder_sample"
                return None
            if elapsed > self.max_sample_interval_seconds:
                self._previous = angle, sampled
                self.rate_dps = None
                self.sampled_monotonic = sampled
                self.error = "encoder_sample_gap"
                return None
            rate = (angle - prior_angle) / elapsed
            self.rate_dps = rate if abs(rate) <= self.max_rate_dps else None
            self.error = None if self.rate_dps is not None else "encoder_rate_out_of_range"
        self._previous = angle, sampled
        self.sampled_monotonic = sampled
        if self.rate_dps is None and self.error is None:
            self.error = "awaiting_second_encoder_sample"
        return self.rate_dps

    def current(self, now_monotonic: float) -> tuple[float | None, bool]:
        fresh = (
            self.sampled_monotonic is not None
            and 0 <= now_monotonic - self.sampled_monotonic <= self.max_age_seconds
            and self.rate_dps is not None
        )
        return (self.rate_dps if fresh else None), fresh


def _valid_sample(payload: dict[str, object]) -> bool:
    source_id, sequence, monotonic = payload.get("source_id"), payload.get("sequence"), finite_number(payload.get("monotonic"))
    gyro = payload.get("gyro_dps")
    accel = payload.get("accel_g")
    if not isinstance(source_id, str) or not source_id or not isinstance(sequence, int) or sequence < 1 or monotonic is None:
        return False
    return _valid_vector(gyro) and (accel is None or _valid_vector(accel))


def _valid_vector(value: object) -> bool:
    return (
        isinstance(value, (tuple, list))
        and len(value) == 3
        and all(finite_number(component) is not None for component in value)
    )
