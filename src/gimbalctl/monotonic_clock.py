"""Injectable monotonic time boundary for deadline-driven control code."""

from __future__ import annotations

import time
from typing import Protocol


class MonotonicClock(Protocol):
    """Clock surface shared by CAN receive, transmit, and owner scheduling."""

    def monotonic(self) -> float: ...

    def monotonic_ns(self) -> int: ...


class SystemMonotonicClock:
    """Production clock backed by Python's system monotonic clocks."""

    @staticmethod
    def monotonic() -> float:
        return time.monotonic()

    @staticmethod
    def monotonic_ns() -> int:
        return time.monotonic_ns()


SYSTEM_MONOTONIC_CLOCK = SystemMonotonicClock()
