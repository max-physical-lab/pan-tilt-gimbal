"""Read-only IMU SSE transport and encoder-derived Pan-rate tracking."""

from __future__ import annotations

import math
from ..telemetry.imu_sse import ImuSseClient, ImuStreamStatus

__all__ = ["ImuSseClient", "ImuStreamStatus", "PanRateTracker"]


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
        angle = _finite(angle_degrees)
        sampled = _finite(sample_monotonic)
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


def _finite(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _valid_sample(payload: dict[str, object]) -> bool:
    source_id, sequence, monotonic = payload.get("source_id"), payload.get("sequence"), _finite(payload.get("monotonic"))
    gyro = payload.get("gyro_dps")
    accel = payload.get("accel_g")
    if not isinstance(source_id, str) or not source_id or not isinstance(sequence, int) or sequence < 1 or monotonic is None:
        return False
    return _valid_vector(gyro) and (accel is None or _valid_vector(accel))


def _valid_vector(value: object) -> bool:
    return (
        isinstance(value, (tuple, list))
        and len(value) == 3
        and all(_finite(component) is not None for component in value)
    )
