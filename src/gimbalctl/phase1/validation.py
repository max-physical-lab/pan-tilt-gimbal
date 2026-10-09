"""Strict scalar validation shared by the Phase 1 study modules (bool is never an int, NaN is never finite)."""

from __future__ import annotations

import math


def is_int(value: object) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def is_nonnegative_int(value: object) -> bool:
    return is_int(value) and value >= 0  # type: ignore[operator]


def is_positive_int(value: object) -> bool:
    return is_int(value) and value > 0  # type: ignore[operator]


def nonnegative_int_or_none(value: object) -> int | None:
    return value if is_nonnegative_int(value) else None  # type: ignore[return-value]


def nonnegative_int_or_zero(value: object) -> int:
    return value if is_nonnegative_int(value) else 0  # type: ignore[return-value]


def finite_float(name: str, value: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite number")
    return result


def reason_or(reason: str, fallback: str) -> str:
    return reason.strip() if isinstance(reason, str) and reason.strip() else fallback
