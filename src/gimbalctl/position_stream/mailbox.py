"""Bounded latest-wins ingress for dual-axis absolute position targets."""

from __future__ import annotations

import math
import threading

from gimbalctl.position_stream.intent import PositionStreamIntent


def _is_finite(value: int | float) -> bool:
    try:
        return math.isfinite(float(value))
    except (OverflowError, ValueError):
        return False


class LatestPositionStreamMailbox:
    """Thread-safe, one-slot mailbox; producers never build a backlog.

    Sequence ordering is checked for consecutive samples from the same source.
    Source arbitration remains the responsibility of an application coordinator:
    a newly submitted source replaces the current source immediately.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._latest: PositionStreamIntent | None = None
        self._reference_id: str | None = None
        self._reference_epoch: int | None = None
        self._last_sampled_at_monotonic_seconds: float | None = None
        self._last_source_id: str | None = None
        self._last_sequence: int | None = None

    def submit(self, intent: PositionStreamIntent, *, now_monotonic_seconds: float) -> bool:
        """Replace the current sample if it is fresh and newer than the slot."""

        intent.validate_fresh(now_monotonic_seconds=now_monotonic_seconds)
        with self._lock:
            if (
                self._last_sampled_at_monotonic_seconds is not None
                and intent.sampled_at_monotonic_seconds <= self._last_sampled_at_monotonic_seconds
            ):
                return False
            if self._reference_epoch is not None:
                if intent.reference_epoch < self._reference_epoch:
                    return False
                if intent.reference_epoch == self._reference_epoch and intent.reference_id != self._reference_id:
                    raise ValueError("reference_id cannot change without incrementing reference_epoch")
            if intent.source_id == self._last_source_id and self._last_sequence is not None:
                if intent.sequence <= self._last_sequence:
                    return False
            self._reference_id = intent.reference_id
            self._reference_epoch = intent.reference_epoch
            self._last_sampled_at_monotonic_seconds = intent.sampled_at_monotonic_seconds
            self._last_source_id = intent.source_id
            self._last_sequence = intent.sequence
            self._latest = intent
            return True

    def latest(self, *, now_monotonic_seconds: float) -> PositionStreamIntent | None:
        """Return the current sample, clearing it once its TTL has elapsed."""

        if (
            isinstance(now_monotonic_seconds, bool)
            or not isinstance(now_monotonic_seconds, (int, float))
            or not _is_finite(now_monotonic_seconds)
        ):
            raise ValueError("now_monotonic_seconds must be finite monotonic time")
        with self._lock:
            if self._latest is None:
                return None
            if self._latest.sampled_at_monotonic_seconds > now_monotonic_seconds:
                raise ValueError("now_monotonic_seconds precedes the latest sample timestamp")
            if now_monotonic_seconds - self._latest.sampled_at_monotonic_seconds > self._latest.ttl_seconds:
                self._latest = None
                return None
            return self._latest
