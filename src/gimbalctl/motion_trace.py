"""Bounded position-send trace storage and pure metrics.

The motion runtime owns synchronization and supplies monotonic timestamps.
This module only stores caller-provided position-write evidence and derives
metrics from those samples; it performs no clock, CAN, or control operations.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field
import math
from typing import Any


POSITION_TIMING_CAPACITY = 256
POSITION_TRACE_CAPACITY = 8192


def samples_after(
    samples: Iterable[dict[str, Any]], *, after_sequence: int, limit: int
) -> list[dict[str, Any]]:
    """Copy a bounded cursor window while preserving sample order."""

    return [
        dict(sample)
        for sample in samples
        if sample["sequence"] > after_sequence
    ][:limit]


def distribution(values: Sequence[float]) -> dict[str, float | int] | None:
    """Return the existing nearest-rank trace distribution schema."""

    if not values:
        return None
    ordered = sorted(values)

    def percentile(fraction: float) -> float:
        index = min(len(ordered) - 1, math.ceil(fraction * len(ordered)) - 1)
        return ordered[max(0, index)]

    return {
        "count": len(ordered),
        "min": round(ordered[0], 3),
        "mean": round(sum(ordered) / len(ordered), 3),
        "p50": round(percentile(0.50), 3),
        "p95": round(percentile(0.95), 3),
        "p99": round(percentile(0.99), 3),
        "max": round(ordered[-1], 3),
    }


@dataclass
class PositionSendTrace:
    """Per-axis position-write ring buffers, cursor, and timing metrics."""

    send_times: deque[float] = field(
        default_factory=lambda: deque(maxlen=POSITION_TIMING_CAPACITY)
    )
    write_durations_ms: deque[float] = field(
        default_factory=lambda: deque(maxlen=POSITION_TIMING_CAPACITY)
    )
    samples: deque[dict[str, Any]] = field(
        default_factory=lambda: deque(maxlen=POSITION_TRACE_CAPACITY)
    )
    sequence: int = 0
    dropped: int = 0

    def reset(self) -> None:
        """Clear position-send evidence at reference-capture boundaries."""

        self.send_times.clear()
        self.write_durations_ms.clear()
        self.samples.clear()
        self.sequence = 0
        self.dropped = 0

    def append(
        self,
        *,
        sent_at: float,
        write_duration_ms: float | None,
        fields: Mapping[str, Any],
    ) -> dict[str, Any]:
        self.send_times.append(sent_at)
        if write_duration_ms is not None:
            self.write_durations_ms.append(write_duration_ms)
        self.sequence += 1
        sample = {
            "sequence": self.sequence,
            "monotonic": round(sent_at, 6),
            "can_write_duration_ms": (
                None if write_duration_ms is None else round(write_duration_ms, 3)
            ),
            **fields,
        }
        if len(self.samples) == self.samples.maxlen:
            self.dropped += 1
        self.samples.append(sample)
        return sample

    def update_metrics(self, now: float) -> tuple[float | None, list[float]]:
        """Calculate recent update rate and intervals from supplied time."""

        recent = [sent_at for sent_at in self.send_times if now - sent_at <= 1.0]
        rate = None
        if len(recent) >= 2 and recent[-1] > recent[0]:
            rate = (len(recent) - 1) / (recent[-1] - recent[0])
        intervals_ms = [
            (second - first) * 1000.0
            for first, second in zip(recent, recent[1:])
        ]
        return rate, intervals_ms
