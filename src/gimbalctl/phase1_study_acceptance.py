"""Pure evidence criteria for Phase 1 update-rate and motion acceptance.

Inputs are already measured records and summaries. Capture layers define how
rates, percentiles, freshness, and sequence gaps are derived.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import math
from typing import Literal


QUALIFICATION_UPDATE_RATES_HZ = (100, 200, 500)
RATE_TRIALS_PER_LEVEL = 3
MIN_COMMAND_RATE_FRACTION = 0.90
MAX_WRITE_INTERVAL_PERIODS = 1.5
MAX_LATE_INTERVAL_RATIO = 0.01
MIN_ENCODER_RATE_FRACTION = 0.80
MAX_ENCODER_AGE_PERIODS = 2.0
MAX_ENCODER_GAP_PERIODS = 3.0
ENDPOINT_SAMPLE_COUNT = 3
ENDPOINT_MAX_ERROR_DEGREES = 0.35
ENDPOINT_MAX_SPEED_DPS = 0.25
ENDPOINT_MAX_SAMPLE_AGE_SECONDS = 0.5
ENDPOINT_MIN_SAMPLE_SPAN_SECONDS = 0.2
TRACKING_ERROR_FLOOR_DEGREES = 0.35
TRACKING_ERROR_TARGET_FRACTION = 0.10


@dataclass(frozen=True, slots=True)
class RateQualificationEvidence:
    """Precomputed per-axis observations for one update-rate qualification."""

    target_rate_hz: int
    moving_f5_average_rate_hz: float | None
    write_interval_p95_seconds: float | None
    late_interval_ratio: float | None
    encoder_rate_hz: float | None
    encoder_sample_age_p95_seconds: float | None
    maximum_encoder_gap_seconds: float | None

    def __post_init__(self) -> None:
        if (
            isinstance(self.target_rate_hz, bool)
            or not isinstance(self.target_rate_hz, int)
            or self.target_rate_hz not in QUALIFICATION_UPDATE_RATES_HZ
        ):
            raise ValueError("target_rate_hz must be one of the frozen qualification rates")
        for name in (
            "moving_f5_average_rate_hz",
            "write_interval_p95_seconds",
            "late_interval_ratio",
            "encoder_rate_hz",
            "encoder_sample_age_p95_seconds",
            "maximum_encoder_gap_seconds",
        ):
            value = getattr(self, name)
            if value is not None:
                _nonnegative_finite(name, value)
        if self.late_interval_ratio is not None and self.late_interval_ratio > 1.0:
            raise ValueError("late_interval_ratio must be between zero and one")


QualificationVerdict = Literal["qualified", "failed", "insufficient_data", "insufficient_feedback"]


@dataclass(frozen=True, slots=True)
class RateQualificationResult:
    timing_verdict: QualificationVerdict
    timing_missing: tuple[str, ...]
    timing_failed: tuple[str, ...]
    feedback_verdict: QualificationVerdict
    feedback_missing: tuple[str, ...]
    feedback_failed: tuple[str, ...]

    @property
    def qualified(self) -> bool:
        return self.timing_verdict == "qualified" and self.feedback_verdict == "qualified"


def assess_rate_qualification(evidence: RateQualificationEvidence) -> RateQualificationResult:
    """Apply the frozen command-timing and independent Encoder thresholds.

    Metrics and percentile conventions are supplied by the capture layer; this
    function only compares those metrics with the study limits.
    """

    period = 1.0 / evidence.target_rate_hz
    timing_values = {
        "moving_f5_average_rate_hz": evidence.moving_f5_average_rate_hz,
        "write_interval_p95_seconds": evidence.write_interval_p95_seconds,
        "late_interval_ratio": evidence.late_interval_ratio,
    }
    timing_missing = tuple(name for name, value in timing_values.items() if value is None)
    timing_failed = tuple(
        name
        for name, value, passes in (
            (
                "moving_f5_average_rate_hz",
                evidence.moving_f5_average_rate_hz,
                lambda value: value >= evidence.target_rate_hz * MIN_COMMAND_RATE_FRACTION,
            ),
            (
                "write_interval_p95_seconds",
                evidence.write_interval_p95_seconds,
                lambda value: value <= period * MAX_WRITE_INTERVAL_PERIODS,
            ),
            (
                "late_interval_ratio",
                evidence.late_interval_ratio,
                lambda value: value <= MAX_LATE_INTERVAL_RATIO,
            ),
        )
        if value is not None and not passes(value)
    )
    feedback_values = {
        "encoder_rate_hz": evidence.encoder_rate_hz,
        "encoder_sample_age_p95_seconds": evidence.encoder_sample_age_p95_seconds,
        "maximum_encoder_gap_seconds": evidence.maximum_encoder_gap_seconds,
    }
    feedback_missing = tuple(name for name, value in feedback_values.items() if value is None)
    feedback_failed = tuple(
        name
        for name, value, passes in (
            (
                "encoder_rate_hz",
                evidence.encoder_rate_hz,
                lambda value: value >= evidence.target_rate_hz * MIN_ENCODER_RATE_FRACTION,
            ),
            (
                "encoder_sample_age_p95_seconds",
                evidence.encoder_sample_age_p95_seconds,
                lambda value: value <= period * MAX_ENCODER_AGE_PERIODS,
            ),
            (
                "maximum_encoder_gap_seconds",
                evidence.maximum_encoder_gap_seconds,
                lambda value: value <= period * MAX_ENCODER_GAP_PERIODS,
            ),
        )
        if value is not None and not passes(value)
    )
    return RateQualificationResult(
        timing_verdict=_verdict(timing_missing, timing_failed, "insufficient_data"),
        timing_missing=timing_missing,
        timing_failed=timing_failed,
        feedback_verdict=_verdict(feedback_missing, feedback_failed, "insufficient_feedback"),
        feedback_missing=feedback_missing,
        feedback_failed=feedback_failed,
    )


@dataclass(frozen=True, slots=True)
class EndpointSample:
    """One encoder/status sample in capture order for endpoint assessment."""

    read_cycle_id: int
    monotonic_seconds: float
    error_degrees: float
    driver_speed_dps: float
    sample_age_seconds: float
    is_fresh: bool

    def __post_init__(self) -> None:
        if isinstance(self.read_cycle_id, bool) or not isinstance(self.read_cycle_id, int):
            raise ValueError("read_cycle_id must be an integer")
        _finite("monotonic_seconds", self.monotonic_seconds)
        _finite("error_degrees", self.error_degrees)
        _finite("driver_speed_dps", self.driver_speed_dps)
        _nonnegative_finite("sample_age_seconds", self.sample_age_seconds)
        if not isinstance(self.is_fresh, bool):
            raise ValueError("is_fresh must be a boolean")


@dataclass(frozen=True, slots=True)
class EndpointAxisEvidence:
    """Endpoint and tracking evidence for one axis in a candidate session.

    ``maximum_absolute_target_offset_degrees`` is the session-wide maximum
    offset used by the frozen tracking threshold, not the endpoint error.
    """

    maximum_absolute_target_offset_degrees: float
    peak_tracking_error_degrees: float | None
    endpoint_samples: tuple[EndpointSample, ...]

    def __post_init__(self) -> None:
        _nonnegative_finite(
            "maximum_absolute_target_offset_degrees",
            self.maximum_absolute_target_offset_degrees,
        )
        if self.peak_tracking_error_degrees is not None:
            _nonnegative_finite("peak_tracking_error_degrees", self.peak_tracking_error_degrees)
        if any(not isinstance(sample, EndpointSample) for sample in self.endpoint_samples):
            raise ValueError("endpoint_samples must contain EndpointSample values")


@dataclass(frozen=True, slots=True)
class MotionAcceptanceEvidence:
    """Motion-level status plus endpoint evidence for all participating axes."""

    runtime_settled: bool | None
    f5_write_error_count: int | None
    axes: tuple[EndpointAxisEvidence, ...]

    def __post_init__(self) -> None:
        if self.runtime_settled is not None and not isinstance(self.runtime_settled, bool):
            raise ValueError("runtime_settled must be a boolean or None")
        if self.f5_write_error_count is not None and (
            isinstance(self.f5_write_error_count, bool)
            or not isinstance(self.f5_write_error_count, int)
            or self.f5_write_error_count < 0
        ):
            raise ValueError("f5_write_error_count must be a non-negative integer or None")
        if not self.axes or any(not isinstance(axis, EndpointAxisEvidence) for axis in self.axes):
            raise ValueError("axes must contain at least one EndpointAxisEvidence value")


class MotionAcceptanceStatus(StrEnum):
    PASSED = "passed"
    FAILED = "motion_failed"
    INSUFFICIENT_FEEDBACK = "insufficient_feedback"
    INSUFFICIENT_EVIDENCE = "insufficient_evidence"


@dataclass(frozen=True, slots=True)
class MotionAcceptanceResult:
    status: MotionAcceptanceStatus
    motion_failures: tuple[str, ...]
    feedback_gaps: tuple[str, ...]
    evidence_gaps: tuple[str, ...]


def assess_motion_acceptance(evidence: MotionAcceptanceEvidence) -> MotionAcceptanceResult:
    """Apply the frozen path tracking, runtime and three-sample endpoint rules."""

    motion_failures: list[str] = []
    feedback_gaps: list[str] = []
    evidence_gaps: list[str] = []
    if evidence.runtime_settled is None:
        evidence_gaps.append("runtime_settled")
    elif not evidence.runtime_settled:
        motion_failures.append("runtime_not_settled")
    if evidence.f5_write_error_count is None:
        evidence_gaps.append("f5_write_error_count")
    elif evidence.f5_write_error_count > 0:
        motion_failures.append("f5_write_errors")

    for axis_index, axis in enumerate(evidence.axes):
        axis_name = f"axis[{axis_index}]"
        moving = axis.maximum_absolute_target_offset_degrees > 0.0
        if moving:
            if axis.peak_tracking_error_degrees is None:
                feedback_gaps.append(f"{axis_name}.peak_tracking_error_degrees")
            else:
                tracking_limit = max(
                    TRACKING_ERROR_FLOOR_DEGREES,
                    TRACKING_ERROR_TARGET_FRACTION * axis.maximum_absolute_target_offset_degrees,
                )
                if axis.peak_tracking_error_degrees > tracking_limit:
                    motion_failures.append(f"{axis_name}.tracking_error")

        fresh = tuple(sample for sample in axis.endpoint_samples if sample.is_fresh)
        if len(fresh) < ENDPOINT_SAMPLE_COUNT:
            feedback_gaps.append(f"{axis_name}.endpoint_samples")
            continue
        endpoint = fresh[-ENDPOINT_SAMPLE_COUNT:]
        cycles = tuple(sample.read_cycle_id for sample in endpoint)
        if len(set(cycles)) != ENDPOINT_SAMPLE_COUNT:
            feedback_gaps.append(f"{axis_name}.distinct_read_cycles")
            continue
        if any(sample.sample_age_seconds > ENDPOINT_MAX_SAMPLE_AGE_SECONDS for sample in endpoint):
            feedback_gaps.append(f"{axis_name}.sample_age")
            continue
        if max(sample.monotonic_seconds for sample in endpoint) - min(
            sample.monotonic_seconds for sample in endpoint
        ) < ENDPOINT_MIN_SAMPLE_SPAN_SECONDS:
            feedback_gaps.append(f"{axis_name}.endpoint_sample_span")
            continue
        if any(abs(sample.error_degrees) > ENDPOINT_MAX_ERROR_DEGREES for sample in endpoint):
            motion_failures.append(f"{axis_name}.endpoint_error")
        if any(abs(sample.driver_speed_dps) > ENDPOINT_MAX_SPEED_DPS for sample in endpoint):
            motion_failures.append(f"{axis_name}.endpoint_speed")

    if motion_failures:
        status = MotionAcceptanceStatus.FAILED
    elif feedback_gaps:
        status = MotionAcceptanceStatus.INSUFFICIENT_FEEDBACK
    elif evidence_gaps:
        status = MotionAcceptanceStatus.INSUFFICIENT_EVIDENCE
    else:
        status = MotionAcceptanceStatus.PASSED
    return MotionAcceptanceResult(
        status=status,
        motion_failures=tuple(motion_failures),
        feedback_gaps=tuple(feedback_gaps),
        evidence_gaps=tuple(evidence_gaps),
    )


def _verdict(
    missing: tuple[str, ...],
    failed: tuple[str, ...],
    missing_verdict: Literal["insufficient_data", "insufficient_feedback"],
) -> QualificationVerdict:
    if missing:
        return missing_verdict
    return "failed" if failed else "qualified"


def _positive_finite(name: str, value: float) -> float:
    result = _finite(name, value)
    if result <= 0.0:
        raise ValueError(f"{name} must be positive")
    return result


def _nonnegative_finite(name: str, value: float) -> float:
    result = _finite(name, value)
    if result < 0.0:
        raise ValueError(f"{name} must be non-negative")
    return result


def _finite(name: str, value: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite number")
    return result
