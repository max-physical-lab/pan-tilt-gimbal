"""Time-based smoothing for source inputs to the absolute position stream."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum

from gimbalctl.position_stream.intent import PositionStreamIntent, PositionStreamQuality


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


class PositionStreamJumpRejected(ValueError):
    """A configured per-sample input discontinuity bound was exceeded.

    This is a domain-contract rejection, not an actuator or motor safety stop.
    The filter state remains unchanged when this exception is raised.
    """


@dataclass(frozen=True)
class FilteredPositionStreamSample:
    """Raw source intent plus filtered angles and explainable diagnostics.

    ``input_age_seconds`` is the observed age at evaluation time. The response
    fraction is the fraction of the pre-update target/output error traversed
    during the reported interval; the remaining fraction is the residual for
    that interval. These describe the configured first-order filter, not
    sensor/network transport latency or a fixed group delay. A first-order
    filter's group delay depends on frequency; this sample does not claim one
    constant delay. A non-``None`` ``reset_reason`` means this sample seeded
    the output directly; it reports a filter-history reset, not a smooth or
    safe actuator handoff.
    """

    intent: PositionStreamIntent
    pan_angle_deg: float
    tilt_angle_deg: float
    input_age_seconds: float
    alpha: float
    reset_reason: FilterResetReason | None
    quality_status: PositionStreamQuality
    time_constant_seconds: float
    cutoff_frequency_hz: float
    elapsed_since_previous_sample_seconds: float | None
    response_fraction_of_current_error: float | None
    response_remaining_fraction: float | None

    @property
    def step_response_63_percent_seconds(self) -> float:
        """Time for a first-order step response to reach about 63.2%."""

        return self.time_constant_seconds

    @property
    def step_response_95_percent_seconds(self) -> float:
        """Time for a first-order response to reach 95% of one held step.

        This is a filter response measure, not the age of an input or a
        transport/group delay.
        """

        return self.time_constant_seconds * math.log(20.0)


class PositionStreamInputFilter:
    """Apply a timestamp-aware first-order low-pass to source target angles.

    The first sample after startup, source handoff, reference change, or an
    expired input gap seeds the filter directly from that sample. This avoids
    blending values expressed by different sources or coordinate references.
    That seed can be an immediate setpoint step: the reset reason describes
    filter history only and does not guarantee motion smoothness or safety.
    Handoff behavior must be managed by a higher-level motion owner.
    The filter only smooths input values; it is not a planner, safety limit, or
    motor/CAN sink. ``max_input_delta_degrees`` optionally rejects a per-axis
    difference between consecutive raw inputs from the same source and
    reference. It is unset by default. It is an input-contract threshold, not
    a velocity limit or motor safety limit; source/reference changes and stale
    gaps are new baselines and are not compared across that boundary.
    """

    def __init__(
        self,
        *,
        time_constant_seconds: float,
        max_input_delta_degrees: float | None = None,
    ) -> None:
        if (
            isinstance(time_constant_seconds, bool)
            or not isinstance(time_constant_seconds, (int, float))
            or not _is_finite(time_constant_seconds)
            or time_constant_seconds <= 0
        ):
            raise ValueError("time_constant_seconds must be finite and positive")
        if max_input_delta_degrees is not None and (
            isinstance(max_input_delta_degrees, bool)
            or not isinstance(max_input_delta_degrees, (int, float))
            or not _is_finite(max_input_delta_degrees)
            or max_input_delta_degrees <= 0
        ):
            raise ValueError("max_input_delta_degrees must be finite and positive when set")
        self.time_constant_seconds = float(time_constant_seconds)
        self.cutoff_frequency_hz = 1.0 / (2.0 * math.pi * self.time_constant_seconds)
        self.max_input_delta_degrees = (
            None if max_input_delta_degrees is None else float(max_input_delta_degrees)
        )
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
        elapsed_since_previous_sample_seconds: float | None = None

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
            else:
                elapsed_since_previous_sample_seconds = (
                    intent.sampled_at_monotonic_seconds - previous.sampled_at_monotonic_seconds
                )
                if self.max_input_delta_degrees is not None:
                    pan_delta = abs(intent.pan_angle_deg - previous.pan_angle_deg)
                    tilt_delta = abs(intent.tilt_angle_deg - previous.tilt_angle_deg)
                    if max(pan_delta, tilt_delta) > self.max_input_delta_degrees:
                        raise PositionStreamJumpRejected(
                            "same-source input delta exceeds configured "
                            "max_input_delta_degrees"
                        )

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

        response_fraction = None if reset_reason is not None else alpha
        response_remaining = None if response_fraction is None else 1.0 - response_fraction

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
            quality_status=intent.quality_status,
            time_constant_seconds=self.time_constant_seconds,
            cutoff_frequency_hz=self.cutoff_frequency_hz,
            elapsed_since_previous_sample_seconds=elapsed_since_previous_sample_seconds,
            response_fraction_of_current_error=response_fraction,
            response_remaining_fraction=response_remaining,
        )
