"""Monotonic clock abstractions and system clock instance."""

from __future__ import annotations

import time
from typing import Protocol


class MonotonicClock(Protocol):
    """Clock interface for deadline-based CAN operations and deterministic tests."""

    def monotonic(self) -> float: ...

    def monotonic_ns(self) -> int: ...


class SystemMonotonicClock:
    """Production implementation backed by Python's system monotonic clocks."""

    @staticmethod
    def monotonic() -> float:
        return time.monotonic()

    @staticmethod
    def monotonic_ns() -> int:
        return time.monotonic_ns()


SYSTEM_MONOTONIC_CLOCK = SystemMonotonicClock()
