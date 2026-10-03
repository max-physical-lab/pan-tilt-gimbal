"""Time-based smoothing for source inputs to the absolute position stream."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum

from .position_stream_intent import PositionStreamIntent


def _is_finite(value: int | float) -> bool:
    try:
        return math.isfinite(float(value))
    except (OverflowError, ValueError):
        return False


class FilterResetReason(StrEnum):
    INITIAL = "initial"
    SOURCE_CHANGED = "source_changed"
    REFERENCE_CHANGED = "reference_changed"
    STALE_INPUT_GAP = "stale_input_gap"


@dataclass(frozen=True)
class FilteredPositionStreamSample:
    """Raw source intent plus its filtered angles and timing diagnostics."""

    intent: PositionStreamIntent
    pan_angle_deg: float
    tilt_angle_deg: float
    input_age_seconds: float
    alpha: float
    reset_reason: FilterResetReason | None


class PositionStreamInputFilter:
    """Apply a timestamp-aware first-order low-pass to source target angles.

    The first sample after startup, source handoff, reference change, or an
    expired input gap seeds the filter directly from that sample. This avoids
    blending values expressed by different sources or coordinate references.
    The filter only smooths input values; it is not a planner, safety limit, or
    motor/CAN sink.
    """

    def __init__(self, *, time_constant_seconds: float) -> None:
        if (
            isinstance(time_constant_seconds, bool)
            or not isinstance(time_constant_seconds, (int, float))
            or not _is_finite(time_constant_seconds)
            or time_constant_seconds <= 0
        ):
            raise ValueError("time_constant_seconds must be finite and positive")
        self.time_constant_seconds = float(time_constant_seconds)
        self._previous_intent: PositionStreamIntent | None = None
        self._pan_angle_deg: float | None = None
        self._tilt_angle_deg: float | None = None

    def reset(self) -> None:
        """Forget smoothing history, for example when the stream is stopped."""

        self._previous_intent = None
        self._pan_angle_deg = None
        self._tilt_angle_deg = None

    def update(
        self,
        intent: PositionStreamIntent,
        *,
        now_monotonic_seconds: float,
    ) -> FilteredPositionStreamSample:
        """Validate and filter one source sample using elapsed monotonic time."""

        intent.validate_fresh(now_monotonic_seconds=now_monotonic_seconds)
        previous = self._previous_intent
        reset_reason: FilterResetReason | None = None

        if previous is None:
            reset_reason = FilterResetReason.INITIAL
        else:
            if intent.sampled_at_monotonic_seconds <= previous.sampled_at_monotonic_seconds:
                raise ValueError("position stream timestamp must increase")
            if intent.source_id == previous.source_id and intent.sequence <= previous.sequence:
                raise ValueError("position stream sequence must increase for each source")
            if intent.reference_epoch < previous.reference_epoch:
                raise ValueError("reference_epoch cannot move backwards")
            if intent.reference_epoch == previous.reference_epoch and intent.reference_id != previous.reference_id:
                raise ValueError("reference_id cannot change without incrementing reference_epoch")
            if intent.reference_epoch != previous.reference_epoch:
                reset_reason = FilterResetReason.REFERENCE_CHANGED
            elif intent.source_id != previous.source_id:
                reset_reason = FilterResetReason.SOURCE_CHANGED
            elif now_monotonic_seconds - previous.sampled_at_monotonic_seconds > previous.ttl_seconds:
                reset_reason = FilterResetReason.STALE_INPUT_GAP

        if reset_reason is not None:
            pan = float(intent.pan_angle_deg)
            tilt = float(intent.tilt_angle_deg)
            alpha = 1.0
        else:
            assert previous is not None
            assert self._pan_angle_deg is not None and self._tilt_angle_deg is not None
            dt = intent.sampled_at_monotonic_seconds - previous.sampled_at_monotonic_seconds
            alpha = -math.expm1(-dt / self.time_constant_seconds)
            pan = self._pan_angle_deg + alpha * (intent.pan_angle_deg - self._pan_angle_deg)
            tilt = self._tilt_angle_deg + alpha * (intent.tilt_angle_deg - self._tilt_angle_deg)

        self._previous_intent = intent
        self._pan_angle_deg = pan
        self._tilt_angle_deg = tilt
        return FilteredPositionStreamSample(
            intent=intent,
            pan_angle_deg=pan,
            tilt_angle_deg=tilt,
            input_age_seconds=now_monotonic_seconds - intent.sampled_at_monotonic_seconds,
            alpha=alpha,
            reset_reason=reset_reason,
        )
