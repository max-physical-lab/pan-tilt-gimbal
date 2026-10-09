"""Timestamp-aware, duplicate-safe SERVO42D Encoder velocity estimates."""

from __future__ import annotations

from collections import deque
import copy
import math
from typing import Any

from gimbalctl.can.frames import DEFAULT_ENCODER_COUNTS_PER_REVOLUTION


ENCODER_VELOCITY_WINDOW_SECONDS = 1.6
ENCODER_VELOCITY_MIN_SPAN_SECONDS = 0.25
ENCODER_VELOCITY_MAX_GAP_SECONDS = 2.5
ENCODER_VELOCITY_MAX_SAMPLES = 8


class EncoderVelocityEstimator:
    """Estimate motor-axis speed from timestamped raw encoder positions."""

    def __init__(
        self,
        *,
        window_seconds: float = ENCODER_VELOCITY_WINDOW_SECONDS,
        min_span_seconds: float = ENCODER_VELOCITY_MIN_SPAN_SECONDS,
        max_gap_seconds: float = ENCODER_VELOCITY_MAX_GAP_SECONDS,
        max_samples: int = ENCODER_VELOCITY_MAX_SAMPLES,
    ) -> None:
        if window_seconds <= 0 or min_span_seconds <= 0 or max_gap_seconds <= 0:
            raise ValueError("encoder velocity time bounds must be positive")
        if max_samples < 2:
            raise ValueError("encoder velocity estimator needs at least two samples")
        self.window_seconds = window_seconds
        self.min_span_seconds = min_span_seconds
        self.max_gap_seconds = max_gap_seconds
        self._samples: deque[tuple[float, int]] = deque(maxlen=max_samples)

    def reset(self) -> None:
        self._samples.clear()

    def update(self, observed_at: float, raw_counts: int) -> dict[str, Any]:
        if not math.isfinite(observed_at):
            raise ValueError("encoder sample time must be finite")
        if self._samples:
            previous_at = self._samples[-1][0]
            if observed_at <= previous_at or observed_at - previous_at > self.max_gap_seconds:
                self.reset()
        self._samples.append((observed_at, int(raw_counts)))
        cutoff = observed_at - self.window_seconds
        while len(self._samples) > 2 and self._samples[1][0] < cutoff:
            self._samples.popleft()

        samples = list(self._samples)
        span = samples[-1][0] - samples[0][0] if len(samples) > 1 else 0.0
        if len(samples) < 2 or span < self.min_span_seconds:
            return {
                "state": "warming",
                "sample_count": len(samples),
                "window_seconds": round(span, 3),
                "delta_counts": None,
                "rpm": None,
                "degrees_per_second": None,
            }

        mean_at = sum(sample[0] for sample in samples) / len(samples)
        mean_counts = sum(sample[1] for sample in samples) / len(samples)
        time_variance = sum((sample[0] - mean_at) ** 2 for sample in samples)
        if time_variance <= 0:
            self.reset()
            return {
                "state": "warming",
                "sample_count": 0,
                "window_seconds": 0.0,
                "delta_counts": None,
                "rpm": None,
                "degrees_per_second": None,
            }
        counts_per_second = sum(
            (sample[0] - mean_at) * (sample[1] - mean_counts)
            for sample in samples
        ) / time_variance
        degrees_per_second = (
            counts_per_second * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
        )
        rpm = counts_per_second * 60.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
        return {
            "state": "valid",
            "sample_count": len(samples),
            "window_seconds": round(span, 3),
            "delta_counts": samples[-1][1] - samples[0][1],
            "rpm": round(rpm, 5),
            "degrees_per_second": round(degrees_per_second, 4),
        }


class EncoderVelocityTracker:
    """Deduplicate async samples before adding them to per-axis estimators."""

    def __init__(self, estimators: dict[int, EncoderVelocityEstimator]) -> None:
        self.estimators = estimators
        self._last_sequence: dict[int, int | None] = {node_id: None for node_id in estimators}
        self._last_result: dict[int, dict[str, Any] | None] = {node_id: None for node_id in estimators}

    def reset(self, node_id: int) -> None:
        self.estimators[node_id].reset()
        self._last_sequence[node_id] = None
        self._last_result[node_id] = None

    def latest_result(self, node_id: int) -> dict[str, Any]:
        cached = self._last_result[node_id]
        if cached is not None:
            return copy.deepcopy(cached)
        return {
            "state": "warming",
            "sample_count": 0,
            "window_seconds": 0.0,
            "delta_counts": None,
            "rpm": None,
            "degrees_per_second": None,
        }

    def update_sample(
        self,
        node_id: int,
        *,
        sequence: int,
        observed_at: float,
        raw_counts: int,
    ) -> dict[str, Any]:
        if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 1:
            raise ValueError("encoder sample sequence must be a positive integer")
        if self._last_sequence[node_id] == sequence:
            cached = self._last_result[node_id]
            if cached is not None:
                return copy.deepcopy(cached)
        result = self.estimators[node_id].update(observed_at, raw_counts)
        self._last_sequence[node_id] = sequence
        self._last_result[node_id] = copy.deepcopy(result)
        return result
