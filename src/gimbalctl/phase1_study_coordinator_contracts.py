"""Typed ports and results shared by Phase 1 application workflows."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol, TypeAlias

from .phase1_study_motion_acceptance import (
    MotionAcceptanceEvidence,
    MotionAcceptanceResult,
    MotionAxis,
)
from .phase1_study_rate_qualification import (
    RateQualificationEvidence,
    RateQualificationResult,
)
from .phase1_study_search_policy import SampleResolutionDecision


class StudyOutcome(StrEnum):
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
    MOTION_FAILED = "motion_failed"
    INSUFFICIENT_FEEDBACK = "insufficient_feedback"
    INSUFFICIENT_DATA = "insufficient_data"
    INSUFFICIENT_COMMAND_SAMPLES = "insufficient_command_samples"


class CandidatePurpose(StrEnum):
    DESCENDING_SEARCH = "descending_search"
    BINARY_REFINEMENT = "binary_refinement"
    REPRODUCIBILITY = "reproducibility"


@dataclass(frozen=True, slots=True)
class Phase1StudyPlan:
    """Planner-supplied minimum time, path length, and normalized segments."""

    planner_minimum_seconds: float
    path_length_radians: float
    segment_fractions: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class AxisRateEvidence:
    axis: MotionAxis
    evidence: RateQualificationEvidence


@dataclass(frozen=True, slots=True)
class RateTrialRequest:
    target_rate_hz: int
    t_ref_seconds: float
    trial_number: int


@dataclass(frozen=True, slots=True)
class RateTrialCompleted:
    """Evidence from one fixed-path reference/forward/reverse/reference trial."""

    axis_evidence: tuple[AxisRateEvidence, ...]
    motion_evidence: MotionAcceptanceEvidence | None
    successful_writes_per_segment: tuple[int, ...] | None


@dataclass(frozen=True, slots=True)
class RateTrialCancelled:
    reason: str


@dataclass(frozen=True, slots=True)
class RateTrialFailed:
    reason: str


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


@dataclass(frozen=True, slots=True)
class MotionCandidateCompleted:
    motion_evidence: MotionAcceptanceEvidence
    successful_writes_per_segment: tuple[int, ...] | None


@dataclass(frozen=True, slots=True)
class MotionCandidateCancelled:
    reason: str


@dataclass(frozen=True, slots=True)
class MotionCandidateFailed:
    reason: str


MotionCandidatePortResult: TypeAlias = MotionCandidateCompleted | MotionCandidateCancelled | MotionCandidateFailed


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
class CandidateAttempt:
    """One search or reproducibility result with an explicit evidence source.

    ``request`` is present for trials issued through the candidate port. A
    selected-rate baseline trial reused for reproducibility has no candidate
    request; ``source_rate_trial_number`` links its original evidence in
    ``RateQualificationRun.rate_levels``.
    """

    request: MotionCandidateRequest | None
    motion_acceptance: MotionAcceptanceResult | None
    sample_resolution: SampleResolutionDecision | None
    verdict: TrialVerdict
    reason: str | None = None
    source_rate_trial_number: int | None = None

    def __post_init__(self) -> None:
        if (self.request is None) != (self.source_rate_trial_number is not None):
            raise ValueError("candidate attempts require a request or a source rate trial number")
        if self.source_rate_trial_number is not None and (
            isinstance(self.source_rate_trial_number, bool)
            or not isinstance(self.source_rate_trial_number, int)
            or self.source_rate_trial_number < 1
        ):
            raise ValueError("source_rate_trial_number must be a positive integer")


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
