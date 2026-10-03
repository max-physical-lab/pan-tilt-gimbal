"""Pure per-motion tracking, endpoint, and settle acceptance for Phase 1."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import math


ENDPOINT_SAMPLE_COUNT = 3
ENDPOINT_MAX_ERROR_DEGREES = 0.35
ENDPOINT_MAX_SPEED_DPS = 0.25
ENDPOINT_MAX_SAMPLE_AGE_SECONDS = 0.5
ENDPOINT_MIN_SAMPLE_SPAN_SECONDS = 0.2
TRACKING_ERROR_FLOOR_DEGREES = 0.35
TRACKING_ERROR_TARGET_FRACTION = 0.10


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


class MotionQualityFailure(StrEnum):
    """Observed path-quality failures eligible to form a T_ref bracket."""

    RUNTIME_NOT_SETTLED = "runtime_not_settled"
    TRACKING_ERROR = "tracking_error"
    ENDPOINT_ERROR = "endpoint_error"
    ENDPOINT_SPEED = "endpoint_speed"


class MotionOperationalFailure(StrEnum):
    """Control/transport failures that must not be treated as motion brackets."""

    F5_WRITE_ERRORS = "f5_write_errors"


@dataclass(frozen=True, slots=True)
class MotionAcceptanceResult:
    motion_failures: tuple[MotionQualityFailure, ...]
    operational_failures: tuple[MotionOperationalFailure, ...]
    feedback_gaps: tuple[str, ...]
    evidence_gaps: tuple[str, ...]

    @property
    def status(self) -> MotionAcceptanceStatus:
        if self.motion_failures or self.operational_failures:
            return MotionAcceptanceStatus.FAILED
        if self.feedback_gaps:
            return MotionAcceptanceStatus.INSUFFICIENT_FEEDBACK
        if self.evidence_gaps:
            return MotionAcceptanceStatus.INSUFFICIENT_EVIDENCE
        return MotionAcceptanceStatus.PASSED

    @property
    def refinement_eligible(self) -> bool:
        """True only for complete evidence of a real motion-quality failure."""

        return bool(self.motion_failures) and not (
            self.operational_failures or self.feedback_gaps or self.evidence_gaps
        )


def assess_motion_acceptance(evidence: MotionAcceptanceEvidence) -> MotionAcceptanceResult:
    """Apply the frozen path tracking, runtime and three-sample endpoint rules."""

    motion_failures: list[MotionQualityFailure] = []
    operational_failures: list[MotionOperationalFailure] = []
    feedback_gaps: list[str] = []
    evidence_gaps: list[str] = []
    if evidence.runtime_settled is None:
        evidence_gaps.append("runtime_settled")
    elif not evidence.runtime_settled:
        motion_failures.append(MotionQualityFailure.RUNTIME_NOT_SETTLED)
    if evidence.f5_write_error_count is None:
        evidence_gaps.append("f5_write_error_count")
    elif evidence.f5_write_error_count > 0:
        operational_failures.append(MotionOperationalFailure.F5_WRITE_ERRORS)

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
                    motion_failures.append(MotionQualityFailure.TRACKING_ERROR)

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
            motion_failures.append(MotionQualityFailure.ENDPOINT_ERROR)
        if any(abs(sample.driver_speed_dps) > ENDPOINT_MAX_SPEED_DPS for sample in endpoint):
            motion_failures.append(MotionQualityFailure.ENDPOINT_SPEED)

    return MotionAcceptanceResult(
        motion_failures=tuple(motion_failures),
        operational_failures=tuple(operational_failures),
        feedback_gaps=tuple(feedback_gaps),
        evidence_gaps=tuple(evidence_gaps),
    )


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
