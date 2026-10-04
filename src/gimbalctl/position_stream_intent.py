"""Source-neutral absolute position targets for the two-axis gimbal stream.

The angles are unwrapped software-axis coordinates in degrees. The timestamp
must use the receiving control host's monotonic clock domain; remote adapters
must translate their clocks or stamp the sample at ingress before creating an
intent. This contract does not plan motion, enforce soft limits, or command a
motor.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum


class PositionStreamQuality(StrEnum):
    """Source quality metadata carried with an otherwise valid setpoint.

    Invalid or malformed observations should be dropped before constructing an
    intent. ``DEGRADED`` is accepted and propagated as metadata; this contract
    does not decide whether a downstream controller should act on it.
    """

    VALID = "valid"
    DEGRADED = "degraded"


@dataclass(frozen=True)
class PositionStreamIntent:
    """A dual-axis stream setpoint, distinct from the planner's single-axis intent."""

    pan_angle_deg: float
    tilt_angle_deg: float
    reference_id: str
    reference_epoch: int
    source_id: str
    sequence: int
    sampled_at_monotonic_seconds: float
    ttl_seconds: float
    quality_status: PositionStreamQuality = PositionStreamQuality.VALID

    def __post_init__(self) -> None:
        for name in ("pan_angle_deg", "tilt_angle_deg", "sampled_at_monotonic_seconds", "ttl_seconds"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be a finite number")
            try:
                finite = math.isfinite(float(value))
            except (OverflowError, ValueError):
                finite = False
            if not finite:
                raise ValueError(f"{name} must be a finite number")

        if isinstance(self.reference_epoch, bool) or not isinstance(self.reference_epoch, int):
            raise ValueError("reference_epoch must be a non-negative integer")
        if self.reference_epoch < 0:
            raise ValueError("reference_epoch must be a non-negative integer")
        if isinstance(self.sequence, bool) or not isinstance(self.sequence, int) or self.sequence < 1:
            raise ValueError("sequence must be a positive integer")
        self._validate_identifier("reference_id", self.reference_id)
        self._validate_identifier("source_id", self.source_id)
        if not isinstance(self.quality_status, PositionStreamQuality):
            raise ValueError("quality_status must be a PositionStreamQuality")
        if self.ttl_seconds <= 0:
            raise ValueError("ttl_seconds must be positive")

    @staticmethod
    def _validate_identifier(name: str, value: str) -> None:
        if not isinstance(value, str) or not value or len(value) > 64:
            raise ValueError(f"{name} must contain 1..64 characters")

    def is_fresh(self, *, now_monotonic_seconds: float) -> bool:
        """Return whether this sample is current at ``now`` in the same clock domain."""

        if (
            isinstance(now_monotonic_seconds, bool)
            or not isinstance(now_monotonic_seconds, (int, float))
            or not _is_finite(now_monotonic_seconds)
        ):
            raise ValueError("now_monotonic_seconds must be finite monotonic time")
        age = now_monotonic_seconds - self.sampled_at_monotonic_seconds
        return 0.0 <= age <= self.ttl_seconds

    def validate_fresh(self, *, now_monotonic_seconds: float) -> None:
        """Raise with a specific reason when a sample is future-dated or expired."""

        if (
            isinstance(now_monotonic_seconds, bool)
            or not isinstance(now_monotonic_seconds, (int, float))
            or not _is_finite(now_monotonic_seconds)
        ):
            raise ValueError("now_monotonic_seconds must be finite monotonic time")
        if self.sampled_at_monotonic_seconds > now_monotonic_seconds:
            raise ValueError("position stream sample is future-dated")
        if now_monotonic_seconds - self.sampled_at_monotonic_seconds > self.ttl_seconds:
            raise ValueError("position stream sample has expired")


def _is_finite(value: int | float) -> bool:
    try:
        return math.isfinite(float(value))
    except (OverflowError, ValueError):
        return False
