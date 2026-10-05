"""Thread-safe owner for per-axis manual-speed lease state.

This module owns only lease bookkeeping. It never sends CAN commands or
changes motor/controller policy.
"""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Iterable
from dataclasses import dataclass


@dataclass(frozen=True)
class SpeedLease:
    generation: int = 0
    # Exact public platform-rate intent, retained across heartbeat validation.
    angular_velocity_rad_s: float = 0.0
    # Signed integer motor-RPM field sent to F6; this is device quantization.
    speed_rpm: int = 0
    expires_at: float = 0.0
    heartbeat_at: float = 0.0
    last_command_at: float = 0.0


class SpeedLeaseRegistry:
    """Own speed command generations, lease deadlines, and heartbeat state."""

    def __init__(
        self,
        axes: Iterable[int],
        *,
        lease_seconds: float,
    ) -> None:
        axis_ids = tuple(axes)
        if not axis_ids or len(set(axis_ids)) != len(axis_ids):
            raise ValueError("axes must be a non-empty collection of unique ids")
        if lease_seconds <= 0:
            raise ValueError("lease duration must be positive")
        self._lease_seconds = float(lease_seconds)
        self._lock = threading.Lock()
        self._axes = {axis: SpeedLease() for axis in axis_ids}

    def _require(self, axis: int) -> SpeedLease:
        try:
            return self._axes[axis]
        except KeyError as exc:
            raise ValueError(f"unknown speed-lease axis: {axis}") from exc

    def claim(self, axis: int) -> int:
        with self._lock:
            state = self._require(axis)
            generation = state.generation + 1
            self._axes[axis] = SpeedLease(
                generation=generation,
                angular_velocity_rad_s=state.angular_velocity_rad_s,
                speed_rpm=state.speed_rpm,
                expires_at=state.expires_at,
                heartbeat_at=state.heartbeat_at,
                last_command_at=state.last_command_at,
            )
            return generation

    def supersede_with_zero(self, axis: int, *, now: float | None = None) -> int:
        """Atomically invalidate the prior target and clear its live lease."""
        timestamp = time.monotonic() if now is None else now
        with self._lock:
            state = self._require(axis)
            generation = state.generation + 1
            self._axes[axis] = SpeedLease(
                generation=generation,
                last_command_at=timestamp,
            )
            return generation

    def supersede_many_with_zero(
        self, axes: Iterable[int], *, now: float | None = None
    ) -> None:
        timestamp = time.monotonic() if now is None else now
        with self._lock:
            for axis in axes:
                state = self._require(axis)
                self._axes[axis] = SpeedLease(
                    generation=state.generation + 1,
                    last_command_at=timestamp,
                )

    def is_current(self, axis: int, generation: int) -> bool:
        with self._lock:
            return self._require(axis).generation == generation

    def set_command(
        self,
        axis: int,
        speed_rpm: int,
        *,
        now: float,
        angular_velocity_rad_s: float,
        lease_seconds: float | None = None,
    ) -> None:
        if isinstance(angular_velocity_rad_s, bool) or not math.isfinite(
            angular_velocity_rad_s
        ):
            raise ValueError("angular_velocity_rad_s must be finite")
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int):
            raise ValueError("speed_rpm must be an integer F6 field")
        if abs(speed_rpm) > 3000:
            raise ValueError("speed_rpm must fit the signed F6 field")
        if bool(speed_rpm) != bool(angular_velocity_rad_s) or (
            speed_rpm and math.copysign(1.0, speed_rpm) != math.copysign(1.0, angular_velocity_rad_s)
        ):
            raise ValueError("requested angular velocity and F6 field must share zero and direction")
        with self._lock:
            state = self._require(axis)
            active = bool(speed_rpm)
            self._axes[axis] = SpeedLease(
                generation=state.generation,
                angular_velocity_rad_s=angular_velocity_rad_s,
                speed_rpm=int(speed_rpm),
                expires_at=now + (self._lease_seconds if lease_seconds is None else lease_seconds)
                if active
                else 0.0,
                heartbeat_at=state.heartbeat_at,
                last_command_at=now,
            )

    def clear(self, axes: Iterable[int]) -> None:
        with self._lock:
            for axis in axes:
                state = self._require(axis)
                self._axes[axis] = SpeedLease(
                    generation=state.generation,
                )

    def clear_if_unchanged(self, axis: int, expected: SpeedLease) -> bool:
        """Clear one lease only if no command/heartbeat changed its snapshot."""
        with self._lock:
            self._require(axis)
            if self._axes[axis] != expected:
                return False
            self._axes[axis] = SpeedLease(generation=expected.generation)
            return True

    def clear_many_if_unchanged(self, expected: dict[int, SpeedLease]) -> bool:
        """Atomically clear a set only when every lease still matches."""
        with self._lock:
            for axis, snapshot in expected.items():
                if self._require(axis) != snapshot:
                    return False
            for axis, snapshot in expected.items():
                self._axes[axis] = SpeedLease(generation=snapshot.generation)
            return True

    def active_axes(self, *, now: float) -> list[int]:
        with self._lock:
            return [axis for axis, state in self._axes.items() if state.expires_at > now]

    def expired_axes(self, *, now: float) -> list[int]:
        with self._lock:
            return [
                axis
                for axis, state in self._axes.items()
                if state.expires_at and state.expires_at <= now
            ]

    def safety_payload(self, *, now: float) -> dict[str, dict[str, object]]:
        with self._lock:
            return {
                str(axis): {
                    "active": state.expires_at > now,
                    "remaining_seconds": round(max(0.0, state.expires_at - now), 3),
                    "last_command_age_seconds": (
                        None
                        if not state.last_command_at
                        else round(max(0.0, now - state.last_command_at), 3)
                    ),
                }
                for axis, state in self._axes.items()
            }

    def renew(
        self,
        axis: int,
        angular_velocity_rad_s: float,
        speed_rpm: int,
        generation: int,
        *,
        now: float,
    ) -> tuple[str, float]:
        """Renew only the exact current, matching, still-live command."""
        if isinstance(angular_velocity_rad_s, bool) or not math.isfinite(
            angular_velocity_rad_s
        ):
            raise ValueError("angular_velocity_rad_s must be finite")
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int):
            raise ValueError("speed_rpm must be an integer F6 field")
        with self._lock:
            state = self._require(axis)
            if state.generation != generation:
                return "stale_generation", 0.0
            if (
                state.angular_velocity_rad_s != angular_velocity_rad_s
                or state.speed_rpm != speed_rpm
            ):
                return "stale_target", 0.0
            if state.expires_at <= now:
                return "expired", 0.0
            expires_at = now + self._lease_seconds
            self._axes[axis] = SpeedLease(
                generation=state.generation,
                angular_velocity_rad_s=state.angular_velocity_rad_s,
                speed_rpm=state.speed_rpm,
                expires_at=expires_at,
                heartbeat_at=now,
                last_command_at=state.last_command_at,
            )
            return "renewed", expires_at - now

    def snapshot(self, axis: int) -> SpeedLease:
        with self._lock:
            return self._require(axis)
