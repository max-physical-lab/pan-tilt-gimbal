"""Pure candidate and sample-resolution rules for the Phase 1 study."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import math

from gimbalctl.phase1.motion_acceptance import MotionAcceptanceResult, MotionAcceptanceStatus


T_REF_INITIAL_MULTIPLIER = 2.0
T_REF_CANDIDATE_MULTIPLIER = 0.8
MAX_T_REF_CANDIDATES = 10
MIN_SEGMENT_SUCCESSFUL_WRITES = 5
MAX_BINARY_REFINEMENTS = 4
MAX_REFINEMENT_BRACKET_FRACTION = 0.10
SEGMENT_FRACTION_SUM_TOLERANCE = 1e-12


def t_ref_start_seconds(*, planner_minimum_seconds: float, path_length_radians: float) -> float:
    """Return ``2 * pi * T_min / L`` as a conservative initial scale.

    The result is a planning input. It is not a measured motion duration or
    an estimate of physical time-to-target.
    """

    minimum = _positive_finite("planner_minimum_seconds", planner_minimum_seconds)
    length = _positive_finite("path_length_radians", path_length_radians)
    result = T_REF_INITIAL_MULTIPLIER * math.pi * minimum / length
    if not math.isfinite(result):
        raise ValueError("T_ref start is outside the finite numeric range")
    return result


def descending_t_ref_candidates(start_seconds: float) -> tuple[float, ...]:
    """Return the frozen geometric candidate sequence, including its start."""

    current = _positive_finite("start_seconds", start_seconds)
    candidates = [current]
    while len(candidates) < MAX_T_REF_CANDIDATES:
        current *= T_REF_CANDIDATE_MULTIPLIER
        candidates.append(current)
    return tuple(candidates)


class RefinementStopReason(StrEnum):
    AVAILABLE = "candidate_available"
    MAXIMUM_REFINEMENTS = "maximum_refinements_reached"
    BRACKET_CLOSED = "bracket_within_tolerance"


class TRefCandidateFailure(StrEnum):
    """Non-motion outcome classes that cannot form a refinement bracket."""

    UPDATE_RATE_NOT_QUALIFIED = "update_rate_not_qualified"
    TIMING_FAILURE = "timing_failure"
    INSUFFICIENT_FEEDBACK = "insufficient_feedback"
    INSUFFICIENT_DATA = "insufficient_data"
    BLOCKED_BY_SAMPLE_RESOLUTION = "blocked_by_sample_resolution"
    INSUFFICIENT_COMMAND_SAMPLES = "insufficient_command_samples"
    F5_WRITE_FAULT = "f5_write_fault"


@dataclass(frozen=True, slots=True)
class TRefCandidateResult:
    t_ref_seconds: float
    motion_acceptance: MotionAcceptanceResult | None = None
    non_motion_failure: TRefCandidateFailure | None = None

    def __post_init__(self) -> None:
        _positive_finite("t_ref_seconds", self.t_ref_seconds)
        if (self.motion_acceptance is None) == (self.non_motion_failure is None):
            raise ValueError("provide exactly one motion result or non-motion failure category")
        if self.motion_acceptance is not None and not isinstance(
            self.motion_acceptance, MotionAcceptanceResult
        ):
            raise ValueError("motion_acceptance must be a MotionAcceptanceResult")
        if self.non_motion_failure is not None and not isinstance(
            self.non_motion_failure, TRefCandidateFailure
        ):
            raise ValueError("non_motion_failure must be a TRefCandidateFailure")


@dataclass(frozen=True, slots=True)
class RefinementDecision:
    next_t_ref_seconds: float | None
    stop_reason: RefinementStopReason


def binary_refinement_candidate(
    *,
    passing_candidate: TRefCandidateResult,
    failing_candidate: TRefCandidateResult,
    refinements_used: int,
) -> RefinementDecision:
    """Bisect one real-motion-failure bracket, subject to the frozen limits.

    Only an accepted result bracketed above a real motion-acceptance failure is
    eligible. Timing, evidence, feedback, and sample-resolution outcomes cannot
    act as a failing endpoint.
    """

    passing_result = passing_candidate.motion_acceptance
    if passing_result is None or passing_result.status is not MotionAcceptanceStatus.PASSED:
        raise ValueError("passing candidate requires passed motion-accepted evidence")
    failing_result = failing_candidate.motion_acceptance
    if failing_result is None or not failing_result.refinement_eligible:
        raise ValueError("failing candidate must have an eligible real motion-acceptance failure")
    passing = passing_candidate.t_ref_seconds
    failing = failing_candidate.t_ref_seconds
    if failing >= passing:
        raise ValueError("failing T_ref must be below the passing T_ref")
    if (
        isinstance(refinements_used, bool)
        or not isinstance(refinements_used, int)
        or refinements_used < 0
    ):
        raise ValueError("refinements_used must be a non-negative integer")
    if passing - failing <= passing * MAX_REFINEMENT_BRACKET_FRACTION:
        return RefinementDecision(None, RefinementStopReason.BRACKET_CLOSED)
    if refinements_used >= MAX_BINARY_REFINEMENTS:
        return RefinementDecision(None, RefinementStopReason.MAXIMUM_REFINEMENTS)
    return RefinementDecision(
        (passing + failing) / 2.0,
        RefinementStopReason.AVAILABLE,
    )


def t_ref_sample_floor_seconds(
    *,
    path_length_radians: float,
    update_rate_hz: float,
    segment_fractions: tuple[float, ...],
) -> float:
    """Return the minimum scale for five successful writes per planner segment.

    ``segment_fractions`` are planner-supplied fractions ``s_i`` of the
    complete path duration. The planner owns deriving these fractions. Their
    sum check allows only a fixed ``1e-12`` floating-point normalization
    tolerance; this is numeric input validation, not an experiment threshold.
    """

    length = _positive_finite("path_length_radians", path_length_radians)
    rate = _positive_finite("update_rate_hz", update_rate_hz)
    if not segment_fractions:
        raise ValueError("segment_fractions must not be empty")
    fractions = tuple(
        _positive_finite(f"segment_fractions[{index}]", value)
        for index, value in enumerate(segment_fractions)
    )
    if any(fraction > 1.0 for fraction in fractions) or not math.isclose(
        math.fsum(fractions), 1.0, rel_tol=SEGMENT_FRACTION_SUM_TOLERANCE,
        abs_tol=SEGMENT_FRACTION_SUM_TOLERANCE,
    ):
        raise ValueError("segment_fractions must be normalized to a total of one")
    minimum_segment_duration = max(
        MIN_SEGMENT_SUCCESSFUL_WRITES / (fraction * rate)
        for fraction in fractions
    )
    floor = math.pi * minimum_segment_duration / length
    if not math.isfinite(floor):
        raise ValueError("T_ref sample floor is outside the finite numeric range")
    return floor


class SampleResolutionStatus(StrEnum):
    AVAILABLE = "sample_resolution_available"
    BELOW_FLOOR = "blocked_by_sample_resolution"
    INSUFFICIENT_WRITES = "insufficient_command_samples"
    NOT_ASSESSED = "not_assessed"


@dataclass(frozen=True, slots=True)
class SampleResolutionDecision:
    status: SampleResolutionStatus
    floor_seconds: float


def assess_sample_resolution(
    *,
    t_ref_seconds: float,
    floor_seconds: float,
    segment_count: int,
    successful_writes_per_segment: tuple[int, ...] | None = None,
) -> SampleResolutionDecision:
    """Classify the pre-send floor or observed successful writes per segment."""

    t_ref = _positive_finite("t_ref_seconds", t_ref_seconds)
    floor = _positive_finite("floor_seconds", floor_seconds)
    if isinstance(segment_count, bool) or not isinstance(segment_count, int) or segment_count < 1:
        raise ValueError("segment_count must be a positive integer")
    if t_ref < floor:
        return SampleResolutionDecision(SampleResolutionStatus.BELOW_FLOOR, floor)
    if successful_writes_per_segment is None:
        return SampleResolutionDecision(SampleResolutionStatus.NOT_ASSESSED, floor)
    if len(successful_writes_per_segment) != segment_count:
        raise ValueError("successful_writes_per_segment must report every planner segment")
    if any(
        isinstance(count, bool) or not isinstance(count, int) or count < 0
        for count in successful_writes_per_segment
    ):
        raise ValueError("successful write counts must be non-negative integers")
    status = (
        SampleResolutionStatus.INSUFFICIENT_WRITES
        if any(count < MIN_SEGMENT_SUCCESSFUL_WRITES for count in successful_writes_per_segment)
        else SampleResolutionStatus.AVAILABLE
    )
    return SampleResolutionDecision(status, floor)

def _positive_finite(name: str, value: float) -> float:
    result = _finite(name, value)
    if result <= 0.0:
        raise ValueError(f"{name} must be positive")
    return result


def _finite(name: str, value: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite number")
    return result
