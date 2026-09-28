"""Bounded monotonic time series for low-write, non-persistent screen charts."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True, slots=True)
class HistoryPoint:
    monotonic: float
    value: float | None


@dataclass(frozen=True, slots=True)
class HistoryBucket:
    minimum: float | None
    maximum: float | None
    gap: bool


class HistoryBuffer:
    """A fixed-age, fixed-capacity history; None explicitly breaks chart lines."""

    def __init__(self, window_seconds: float = 120.0, max_points: int | None = None) -> None:
        if not math.isfinite(window_seconds) or window_seconds <= 0:
            raise ValueError("window_seconds must be positive and finite")
        capacity = max_points if max_points is not None else max(2, math.ceil(window_seconds) + 1)
        if capacity < 2:
            raise ValueError("max_points must be at least 2")
        self.window_seconds = window_seconds
        self.points: deque[HistoryPoint] = deque(maxlen=capacity)

    def append(self, monotonic: float, value: float | int | None) -> None:
        if not math.isfinite(monotonic):
            raise ValueError("sample time must be finite")
        normalized: float | None
        if value is None:
            normalized = None
        elif isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            normalized = None
        else:
            normalized = float(value)

        if self.points:
            previous = self.points[-1]
            if monotonic < previous.monotonic:
                raise ValueError("sample time must be monotonic")
            if monotonic == previous.monotonic:
                self.points[-1] = HistoryPoint(monotonic, normalized)
                return
        self.points.append(HistoryPoint(monotonic, normalized))
        cutoff = monotonic - self.window_seconds
        while self.points and self.points[0].monotonic < cutoff:
            self.points.popleft()

    def buckets(self, width: int, *, end_monotonic: float | None = None) -> tuple[HistoryBucket, ...]:
        if width < 1:
            raise ValueError("width must be positive")
        end = end_monotonic
        if end is None:
            end = self.points[-1].monotonic if self.points else 0.0
        if not math.isfinite(end):
            raise ValueError("end_monotonic must be finite")
        start = end - self.window_seconds
        values: list[list[float] | None] = [None] * width
        gaps = [False] * width
        for point in self.points:
            if point.monotonic < start or point.monotonic > end:
                continue
            index = min(width - 1, max(0, int((point.monotonic - start) * width / self.window_seconds)))
            if point.value is None:
                gaps[index] = True
                continue
            bucket = values[index]
            if bucket is None:
                values[index] = [point.value, point.value]
            else:
                bucket[0] = min(bucket[0], point.value)
                bucket[1] = max(bucket[1], point.value)
        return tuple(
            HistoryBucket(None, None, gaps[index])
            if bucket is None
            else HistoryBucket(bucket[0], bucket[1], gaps[index])
            for index, bucket in enumerate(values)
        )

    def __len__(self) -> int:
        return len(self.points)
