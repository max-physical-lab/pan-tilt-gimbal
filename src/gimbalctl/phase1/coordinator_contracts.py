"""Typed ports and results shared by Phase 1 application workflows."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import math
from typing import Mapping, Protocol, TypeAlias

from gimbalctl.phase1.motion_acceptance import (
    MotionAcceptanceEvidence,
    MotionAcceptanceResult,
    MotionAxis,
)
from gimbalctl.phase1.rate.qualification import (
    RateQualificationEvidence,
    RateQualificationResult,
)
from gimbalctl.phase1.search_policy import SampleResolutionDecision
from gimbalctl.phase1.path import CapturedEncoderReference, Phase1StudyPath


class StudyOutcome(StrEnum):
    RATE_QUALIFICATION_COMPLETED = "rate_qualification_completed"
    FASTEST_REPRODUCIBLE_T_REF = "fastest_reproducible_t_ref"
    FASTEST_WITHIN_TESTED_FLOOR = "fastest_within_tested_floor"
    # Ten candidates ended before a tested floor or real-failure bracket. The
    # reproducibility run verifies the best tested T_ref, but this is never a
    # claim that the floor, fastest motion, or a physical limit was found.
    CANDIDATE_LIMIT_REACHED = "candidate_limit_reached"
    NO_QUALIFIED_UPDATE_RATE = "no_qualified_update_rate"
    INSUFFICIENT_FEEDBACK = "insufficient_feedback"
    INSUFFICIENT_DATA = "insufficient_data"
    INSUFFICIENT_COMMAND_SAMPLES = "insufficient_command_samples"
    NO_ACCEPTABLE_CANDIDATE = "no_acceptable_candidate"
    REPRODUCIBILITY_FAILED = "reproducibility_failed"
    CANCELLED = "cancelled"
    FAILED = "failed"


class RateLevelVerdict(StrEnum):
    QUALIFIED = "qualified"
    FAILED = "failed"
    INSUFFICIENT_FEEDBACK = "insufficient_feedback"
    INSUFFICIENT_DATA = "insufficient_data"
    INSUFFICIENT_COMMAND_SAMPLES = "insufficient_command_samples"


class TrialVerdict(StrEnum):
    PASSED = "passed"
    FAILED = "failed"
    CANCELLED = "cancelled"
    MOTION_FAILED = "motion_failed"
    INSUFFICIENT_FEEDBACK = "insufficient_feedback"
    INSUFFICIENT_DATA = "insufficient_data"
    INSUFFICIENT_COMMAND_SAMPLES = "insufficient_command_samples"


class CandidatePurpose(StrEnum):
    DESCENDING_SEARCH = "descending_search"
    BINARY_REFINEMENT = "binary_refinement"
    REPRODUCIBILITY = "reproducibility"


class StudyStage(StrEnum):
    """Explicit endpoint for one Phase 1 study session."""

    RATE_QUALIFICATION_ONLY = "rate_qualification_only"
    RATE_AND_T_REF_SEARCH = "rate_and_t_ref_search"


@dataclass(frozen=True, slots=True)
class Phase1StudyPlan:
    """Planner inputs and the immutable operator-supplied route for one session."""

    planner_minimum_seconds: float
    path_length_radians: float
    segment_fractions: tuple[float, ...]
    path: Phase1StudyPath
    stage: StudyStage = StudyStage.RATE_AND_T_REF_SEARCH

    def __post_init__(self) -> None:
        if not isinstance(self.path, Phase1StudyPath):
            raise ValueError("a reproducible Phase1StudyPath is required")
        if not isinstance(self.stage, StudyStage):
            raise ValueError("stage must be a StudyStage")
        if not isinstance(self.segment_fractions, tuple):
            raise ValueError("segment_fractions must be an immutable tuple")
        expected_segments = 2 * len(self.path.waypoints)
        if len(self.segment_fractions) != expected_segments:
            raise ValueError(
                f"segment_fractions must contain one entry for each of {expected_segments} round-trip segments"
            )


@dataclass(frozen=True, slots=True)
class AxisRateEvidence:
    axis: MotionAxis
    evidence: RateQualificationEvidence

    def __post_init__(self) -> None:
        if not isinstance(self.axis, MotionAxis):
            raise ValueError("axis must identify Pan or Tilt with MotionAxis")
        if not isinstance(self.evidence, RateQualificationEvidence):
            raise ValueError("evidence must be RateQualificationEvidence")


@dataclass(frozen=True, slots=True)
class RateTrialRequest:
    target_rate_hz: int
    t_ref_seconds: float
    trial_number: int
    path: Phase1StudyPath
    path_length_radians: float | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.path, Phase1StudyPath):
            raise ValueError("rate trial requires its session's immutable path")


@dataclass(frozen=True, slots=True)
class RateTrialCompleted:
    """Evidence from one fixed-path reference/forward/reverse/reference trial."""

    axis_evidence: tuple[AxisRateEvidence, ...]
    motion_evidence: MotionAcceptanceEvidence | None
    successful_writes_per_segment: tuple[int, ...] | None
    captured_reference: CapturedEncoderReference
    raw_trace_evidence_by_axis: Mapping[str, object] | None = None
    torque_release_evidence_by_axis: Mapping[str, object] | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.captured_reference, CapturedEncoderReference):
            raise ValueError("completed rate trial must return its actual 0x31 reference")


@dataclass(frozen=True, slots=True)
class RateTrialCancelled:
    reason: str
    successful_writes_per_segment: tuple[int, ...] | None = None
    captured_reference: CapturedEncoderReference | None = None
    raw_trace_evidence_by_axis: Mapping[str, object] | None = None
    torque_release_evidence_by_axis: Mapping[str, object] | None = None

    def __post_init__(self) -> None:
        _validate_optional_capture(self.captured_reference)


@dataclass(frozen=True, slots=True)
class RateTrialFailed:
    reason: str
    successful_writes_per_segment: tuple[int, ...] | None = None
    captured_reference: CapturedEncoderReference | None = None
    raw_trace_evidence_by_axis: Mapping[str, object] | None = None
    torque_release_evidence_by_axis: Mapping[str, object] | None = None

    def __post_init__(self) -> None:
        _validate_optional_capture(self.captured_reference)


RateTrialPortResult: TypeAlias = RateTrialCompleted | RateTrialCancelled | RateTrialFailed


class RateQualificationPort(Protocol):
    """Run one trial through the already-composed controller."""

    def run_rate_trial(self, request: RateTrialRequest) -> RateTrialPortResult: ...


@dataclass(frozen=True, slots=True)
class MotionCandidateRequest:
    update_rate_hz: int
    t_ref_seconds: float
    purpose: CandidatePurpose
    ordinal: int
    path: Phase1StudyPath

    def __post_init__(self) -> None:
        if not isinstance(self.path, Phase1StudyPath):
            raise ValueError("motion candidate requires its session's immutable path")


@dataclass(frozen=True, slots=True)
class MotionCandidateCompleted:
    motion_evidence: MotionAcceptanceEvidence
    successful_writes_per_segment: tuple[int, ...] | None
    captured_reference: CapturedEncoderReference
    axis_rate_evidence: tuple[AxisRateEvidence, ...] | None = None
    raw_trace_evidence_by_axis: Mapping[str, object] | None = None
    torque_release_evidence_by_axis: Mapping[str, object] | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.captured_reference, CapturedEncoderReference):
            raise ValueError("completed motion candidate must return its actual 0x31 reference")


@dataclass(frozen=True, slots=True)
class MotionCandidateCancelled:
    reason: str
    successful_writes_per_segment: tuple[int, ...] | None = None
    captured_reference: CapturedEncoderReference | None = None
    raw_trace_evidence_by_axis: Mapping[str, object] | None = None
    torque_release_evidence_by_axis: Mapping[str, object] | None = None

    def __post_init__(self) -> None:
        _validate_optional_capture(self.captured_reference)


@dataclass(frozen=True, slots=True)
class MotionCandidateFailed:
    reason: str
    successful_writes_per_segment: tuple[int, ...] | None = None
    captured_reference: CapturedEncoderReference | None = None
    raw_trace_evidence_by_axis: Mapping[str, object] | None = None
    torque_release_evidence_by_axis: Mapping[str, object] | None = None

    def __post_init__(self) -> None:
        _validate_optional_capture(self.captured_reference)


MotionCandidatePortResult: TypeAlias = MotionCandidateCompleted | MotionCandidateCancelled | MotionCandidateFailed


def _validate_optional_capture(reference: CapturedEncoderReference | None) -> None:
    if reference is not None and not isinstance(reference, CapturedEncoderReference):
        raise ValueError("captured_reference must be a CapturedEncoderReference")


class MotionCandidatePort(Protocol):
    """Run one candidate and collect evidence; adapters own hardware lifecycle."""

    def run_candidate(self, request: MotionCandidateRequest) -> MotionCandidatePortResult: ...


@dataclass(frozen=True, slots=True)
class AxisRateAssessment:
    axis: MotionAxis
    evidence: RateQualificationEvidence
    result: RateQualificationResult


@dataclass(frozen=True, slots=True)
class RateTrialAssessment:
    target_rate_hz: int
    trial_number: int
    axis_results: tuple[AxisRateAssessment, ...]
    motion_acceptance: MotionAcceptanceResult | None
    sample_resolution: SampleResolutionDecision | None
    verdict: TrialVerdict
    reason: str | None = None
    successful_writes_per_segment: tuple[int, ...] | None = None
    captured_reference: CapturedEncoderReference | None = None


@dataclass(frozen=True, slots=True)
class RateLevelAssessment:
    target_rate_hz: int
    verdict: RateLevelVerdict
    trials: tuple[RateTrialAssessment, ...]
    sample_floor_seconds: float


@dataclass(frozen=True, slots=True)
class RateQualificationRun:
    planner_start_t_ref_seconds: float
    selected_update_rate_hz: int | None
    rate_levels: tuple[RateLevelAssessment, ...]
    sample_floor_seconds: float | None
    terminal_outcome: StudyOutcome | None
    reason: str | None = None


@dataclass(frozen=True, slots=True)
class BaselineRateTrialReference:
    """Self-contained provenance for a selected-rate baseline assessment."""

    target_rate_hz: int
    t_ref_seconds: float
    assessment: RateTrialAssessment

    def __post_init__(self) -> None:
        if (
            isinstance(self.target_rate_hz, bool)
            or not isinstance(self.target_rate_hz, int)
            or self.target_rate_hz <= 0
        ):
            raise ValueError("target_rate_hz must be a positive integer")
        if (
            isinstance(self.t_ref_seconds, bool)
            or not isinstance(self.t_ref_seconds, (int, float))
            or not math.isfinite(self.t_ref_seconds)
            or self.t_ref_seconds <= 0.0
        ):
            raise ValueError("t_ref_seconds must be a positive finite number")
        if not isinstance(self.assessment, RateTrialAssessment):
            raise ValueError("assessment must be a RateTrialAssessment")
        if self.assessment.target_rate_hz != self.target_rate_hz:
            raise ValueError("baseline reference rate must match its source assessment")


@dataclass(frozen=True, slots=True)
class CandidateAttempt:
    """One search or reproducibility result with an explicit evidence source.

    ``request`` is present for trials issued through the candidate port. A
    selected-rate baseline trial reused for reproducibility instead carries a
    self-contained ``baseline_rate_trial`` reference to its original full
    assessment.
    """

    request: MotionCandidateRequest | None
    motion_acceptance: MotionAcceptanceResult | None
    sample_resolution: SampleResolutionDecision | None
    verdict: TrialVerdict
    reason: str | None = None
    baseline_rate_trial: BaselineRateTrialReference | None = None
    axis_rate_results: tuple[AxisRateAssessment, ...] = ()
    successful_writes_per_segment: tuple[int, ...] | None = None
    captured_reference: CapturedEncoderReference | None = None

    def __post_init__(self) -> None:
        if self.request is not None and not isinstance(self.request, MotionCandidateRequest):
            raise ValueError("request must be a MotionCandidateRequest")
        if self.baseline_rate_trial is not None and not isinstance(
            self.baseline_rate_trial, BaselineRateTrialReference
        ):
            raise ValueError("baseline_rate_trial must be a BaselineRateTrialReference")
        if (self.request is None) == (self.baseline_rate_trial is None):
            raise ValueError("candidate attempts require exactly one request or baseline rate-trial reference")
        if any(not isinstance(result, AxisRateAssessment) for result in self.axis_rate_results):
            raise ValueError("axis_rate_results must contain AxisRateAssessment values")
        if self.captured_reference is not None and not isinstance(
            self.captured_reference, CapturedEncoderReference
        ):
            raise ValueError("captured_reference must be a CapturedEncoderReference")
        if len({result.axis for result in self.axis_rate_results}) != len(self.axis_rate_results):
            raise ValueError("axis_rate_results must use distinct axes")
        if self.baseline_rate_trial is None:
            return

        source = self.baseline_rate_trial.assessment
        if self.axis_rate_results is not source.axis_results:
            raise ValueError("baseline axis_rate_results must reference its source assessment")
        if self.motion_acceptance is not source.motion_acceptance:
            raise ValueError("baseline motion_acceptance must reference its source assessment")
        if self.sample_resolution is not source.sample_resolution:
            raise ValueError("baseline sample_resolution must reference its source assessment")
        if self.verdict != source.verdict:
            raise ValueError("baseline verdict must match its source assessment")
        if self.reason != source.reason:
            raise ValueError("baseline reason must match its source assessment")
        if self.successful_writes_per_segment != source.successful_writes_per_segment:
            raise ValueError("baseline successful-write counts must match their source assessment")
        if self.captured_reference != source.captured_reference:
            raise ValueError("baseline captured reference must match its source assessment")


@dataclass(frozen=True, slots=True)
class TRefSearchRun:
    outcome: StudyOutcome
    candidate_attempts: tuple[CandidateAttempt, ...]
    reproducibility_attempts: tuple[CandidateAttempt, ...]
    best_reproducible_t_ref_seconds: float | None
    reason: str | None = None


@dataclass(frozen=True, slots=True)
class Phase1StudyResult:
    outcome: StudyOutcome
    planner_start_t_ref_seconds: float
    selected_update_rate_hz: int | None
    rate_levels: tuple[RateLevelAssessment, ...]
    sample_floor_seconds: float | None
    candidate_attempts: tuple[CandidateAttempt, ...]
    reproducibility_attempts: tuple[CandidateAttempt, ...]
    best_reproducible_t_ref_seconds: float | None
    reason: str | None = None

    @property
    def fastest_reproducible_t_ref_seconds(self) -> float | None:
        """Only expose a fastest claim after bracketing real motion failure."""

        if self.outcome is StudyOutcome.FASTEST_REPRODUCIBLE_T_REF:
            return self.best_reproducible_t_ref_seconds
        return None
