"""Search and reproduce Phase 1 ``T_ref`` candidates at one qualified rate."""

from __future__ import annotations

from gimbalctl.phase1.coordinator_contracts import (
    AxisRateAssessment,
    AxisRateEvidence,
    BaselineRateTrialReference,
    CandidateAttempt,
    CandidatePurpose,
    MotionCandidateCancelled,
    MotionCandidateCompleted,
    MotionCandidateFailed,
    MotionCandidatePort,
    MotionCandidateRequest,
    Phase1StudyPlan,
    RateLevelVerdict,
    RateQualificationRun,
    RateTrialAssessment,
    StudyOutcome,
    TRefSearchRun,
    TrialVerdict,
)
from gimbalctl.phase1.motion_acceptance import (
    MotionAcceptanceEvidence,
    MotionAcceptanceResult,
    MotionAcceptanceStatus,
    MotionAxis,
    assess_motion_acceptance,
)
from gimbalctl.phase1.rate.qualification import (
    RATE_TRIALS_PER_LEVEL,
    assess_rate_qualification,
)
from gimbalctl.phase1.search_policy import (
    RefinementStopReason,
    SampleResolutionDecision,
    SampleResolutionStatus,
    TRefCandidateResult,
    assess_sample_resolution,
    binary_refinement_candidate,
    descending_t_ref_candidates,
)
from gimbalctl.phase1.path import CapturedEncoderReference


class Phase1TRefSearchWorkflow:
    """Own candidate ordering, eligible bisection, and final repeat gate."""

    def __init__(
        self,
        *,
        plan: Phase1StudyPlan,
        rate_run: RateQualificationRun,
        port: MotionCandidatePort,
    ) -> None:
        self.plan = plan
        self.rate_run = rate_run
        self.port = port

    def run(self) -> TRefSearchRun:
        rate = self.rate_run.selected_update_rate_hz
        if rate is None or self.rate_run.terminal_outcome is not None:
            return TRefSearchRun(
                StudyOutcome.FAILED,
                (),
                (),
                None,
                "T_ref search requires a completed qualified-rate result",
            )
        start = self.rate_run.planner_start_t_ref_seconds
        floor = self.rate_run.sample_floor_seconds
        baseline_trials = self._qualified_baseline(rate)
        if floor is None or baseline_trials is None:
            return TRefSearchRun(
                StudyOutcome.FAILED,
                (),
                (),
                None,
                "qualified rate is missing its sample floor or baseline motion evidence",
            )

        baseline = baseline_trials[0].motion_acceptance
        assert baseline is not None
        # Reuse the selected rate's actual first trial as the upper bracket; the
        # rate workflow has already retained all three individual baseline rows.
        passing = TRefCandidateResult(start, motion_acceptance=baseline)
        best_t_ref = start
        attempts: list[CandidateAttempt] = []
        ordinal = 0
        stop_reason: str | None = None
        terminal: tuple[StudyOutcome, str] | None = None
        found_motion_boundary = False
        observed_motion_failure_bracket = False
        sequence = descending_t_ref_candidates(start)

        if start == floor:
            stop_reason = "sample_floor_tested"

        for geometric_candidate in () if stop_reason else sequence[1:]:
            candidate_t_ref = geometric_candidate
            if self._preflight(candidate_t_ref, floor).status is SampleResolutionStatus.BELOW_FLOOR:
                # Use this candidate slot to test the actual resolution floor.
                candidate_t_ref = floor
            testing_floor = candidate_t_ref == floor
            ordinal += 1
            attempt, candidate, failure = self._run_candidate(
                rate, candidate_t_ref, CandidatePurpose.DESCENDING_SEARCH, ordinal, floor
            )
            attempts.append(attempt)
            if failure is not None:
                terminal = failure
                break
            assert candidate is not None
            if _passed(candidate):
                passing = candidate
                best_t_ref = candidate_t_ref
                if testing_floor:
                    stop_reason = "sample_floor_tested"
                    break
                continue
            if not _eligible_failure(candidate):
                terminal = (
                    StudyOutcome.NO_ACCEPTABLE_CANDIDATE,
                    "search candidate failed without complete motion-quality evidence",
                )
                break

            observed_motion_failure_bracket = True
            failing = candidate
            refinements_used = 0
            while True:
                decision = binary_refinement_candidate(
                    passing_candidate=passing,
                    failing_candidate=failing,
                    refinements_used=refinements_used,
                )
                if decision.stop_reason is RefinementStopReason.BRACKET_CLOSED:
                    found_motion_boundary = True
                    stop_reason = "motion_failure_bracket_closed"
                    break
                if decision.stop_reason is RefinementStopReason.MAXIMUM_REFINEMENTS:
                    found_motion_boundary = True
                    stop_reason = "maximum_refinements_reached"
                    break
                assert decision.next_t_ref_seconds is not None
                midpoint = decision.next_t_ref_seconds
                if self._preflight(midpoint, floor).status is SampleResolutionStatus.BELOW_FLOOR:
                    midpoint = floor
                testing_floor = midpoint == floor
                ordinal += 1
                attempt, refined, failure = self._run_candidate(
                    rate, midpoint, CandidatePurpose.BINARY_REFINEMENT, ordinal, floor
                )
                attempts.append(attempt)
                if failure is not None:
                    terminal = failure
                    break
                assert refined is not None
                if _passed(refined):
                    passing = refined
                    best_t_ref = midpoint
                    if testing_floor:
                        stop_reason = "sample_floor_tested"
                        break
                elif _eligible_failure(refined):
                    observed_motion_failure_bracket = True
                    failing = refined
                else:
                    terminal = (
                        StudyOutcome.NO_ACCEPTABLE_CANDIDATE,
                        "refinement result cannot form a complete motion-quality bracket",
                    )
                    break
                refinements_used += 1
            if terminal is not None or found_motion_boundary or stop_reason == "sample_floor_tested":
                break
        else:
            if stop_reason is None:
                # The ten-candidate limit is not evidence that the sample floor was tested.
                stop_reason = "candidate_limit_reached"

        if terminal is not None:
            return TRefSearchRun(terminal[0], tuple(attempts), (), None, terminal[1])

        if best_t_ref == start and not observed_motion_failure_bracket:
            # The qualification trials are the frozen initial candidate. Reuse
            # those exact assessments instead of rerunning the same baseline;
            # each attempt retains its original rate-trial number for provenance.
            repeats = [_baseline_attempt(trial, start) for trial in baseline_trials]
        else:
            repeats = []
            for _ in range(RATE_TRIALS_PER_LEVEL):
                ordinal += 1
                attempt, _, failure = self._run_candidate(
                    rate, best_t_ref, CandidatePurpose.REPRODUCIBILITY, ordinal, floor
                )
                repeats.append(attempt)
                if failure is not None:
                    return TRefSearchRun(failure[0], tuple(attempts), tuple(repeats), None, failure[1])

        if not all(attempt.verdict is TrialVerdict.PASSED for attempt in repeats):
            return TRefSearchRun(
                StudyOutcome.REPRODUCIBILITY_FAILED,
                tuple(attempts),
                tuple(repeats),
                None,
                "the selected candidate did not pass all three final repeats",
            )
        if found_motion_boundary:
            outcome = StudyOutcome.FASTEST_REPRODUCIBLE_T_REF
        elif stop_reason == "sample_floor_tested":
            outcome = StudyOutcome.FASTEST_WITHIN_TESTED_FLOOR
        elif stop_reason == "candidate_limit_reached":
            outcome = StudyOutcome.CANDIDATE_LIMIT_REACHED
        else:
            return TRefSearchRun(
                StudyOutcome.FAILED,
                tuple(attempts),
                tuple(repeats),
                None,
                "search ended without a recognized stopping condition",
            )
        return TRefSearchRun(outcome, tuple(attempts), tuple(repeats), best_t_ref, stop_reason)

    def _qualified_baseline(self, rate: int) -> tuple[RateTrialAssessment, ...] | None:
        level = next(
            (level for level in self.rate_run.rate_levels if level.target_rate_hz == rate),
            None,
        )
        if (
            level is None
            or level.verdict is not RateLevelVerdict.QUALIFIED
            or len(level.trials) != RATE_TRIALS_PER_LEVEL
            or any(
                trial.verdict is not TrialVerdict.PASSED
                or trial.motion_acceptance is None
                or trial.motion_acceptance.status is not MotionAcceptanceStatus.PASSED
                or trial.sample_resolution is None
                or trial.sample_resolution.status is not SampleResolutionStatus.AVAILABLE
                for trial in level.trials
            )
        ):
            return None
        return level.trials

    def _run_candidate(
        self,
        rate: int,
        t_ref: float,
        purpose: CandidatePurpose,
        ordinal: int,
        floor: float,
    ) -> tuple[CandidateAttempt, TRefCandidateResult | None, tuple[StudyOutcome, str] | None]:
        request = MotionCandidateRequest(rate, t_ref, purpose, ordinal, self.plan.path)

        def attempt(*args: object, **kwargs: object) -> CandidateAttempt:
            writes = getattr(result, "successful_writes_per_segment", None)
            reference = getattr(result, "captured_reference", None)
            return _attempt(
                *args,
                successful_writes_per_segment=writes,
                captured_reference=reference,
                **kwargs,
            )

        try:
            result = self.port.run_candidate(request)
        except Exception as error:
            reason = f"motion candidate port raised: {type(error).__name__}: {error}"
            return _attempt(request, None, None, TrialVerdict.FAILED, reason), None, (StudyOutcome.FAILED, reason)
        if isinstance(result, MotionCandidateCancelled):
            reason = _reason(result.reason, "motion candidate cancelled")
            return attempt(request, None, None, TrialVerdict.CANCELLED, reason), None, (StudyOutcome.CANCELLED, reason)
        if isinstance(result, MotionCandidateFailed):
            reason = _reason(result.reason, "motion candidate failed")
            return attempt(request, None, None, TrialVerdict.FAILED, reason), None, (StudyOutcome.FAILED, reason)
        if not isinstance(result, MotionCandidateCompleted) or not isinstance(
            result.motion_evidence, MotionAcceptanceEvidence
        ):
            reason = "motion candidate port returned incomplete typed evidence"
            return (
                attempt(request, None, None, TrialVerdict.INSUFFICIENT_DATA, reason),
                None,
                (StudyOutcome.INSUFFICIENT_DATA, reason),
            )
        axis_rate_results, rate_failure = self._assess_axis_rate_evidence(rate, result.axis_rate_evidence)
        motion = assess_motion_acceptance(result.motion_evidence)
        if motion.operational_failures:
            reason = "motion candidate reported an F5 operational failure"
            return (
                attempt(request, motion, None, TrialVerdict.FAILED, reason, axis_rate_results),
                None,
                (StudyOutcome.FAILED, reason),
            )
        axes = {axis.axis for axis in result.motion_evidence.axes}
        if axes != {MotionAxis.PAN, MotionAxis.TILT}:
            reason = "motion candidate must include both Pan and Tilt Encoder evidence"
            return (
                attempt(request, None, None, TrialVerdict.INSUFFICIENT_FEEDBACK, reason),
                None,
                (StudyOutcome.INSUFFICIENT_FEEDBACK, reason),
            )

        if motion.feedback_gaps:
            reason = "motion acceptance could not verify fresh Encoder feedback"
            return (
                attempt(
                    request,
                    motion,
                    None,
                    TrialVerdict.INSUFFICIENT_FEEDBACK,
                    reason,
                    axis_rate_results,
                ),
                None,
                (StudyOutcome.INSUFFICIENT_FEEDBACK, reason),
            )
        if motion.evidence_gaps:
            reason = "motion acceptance evidence is incomplete"
            return (
                attempt(request, motion, None, TrialVerdict.INSUFFICIENT_DATA, reason, axis_rate_results),
                None,
                (StudyOutcome.INSUFFICIENT_DATA, reason),
            )
        try:
            resolution = self._assess_writes(t_ref, floor, result.successful_writes_per_segment)
        except (TypeError, ValueError) as error:
            reason = f"invalid successful-write evidence: {error}"
            return (
                attempt(request, motion, None, TrialVerdict.INSUFFICIENT_DATA, reason, axis_rate_results),
                None,
                (StudyOutcome.INSUFFICIENT_DATA, reason),
            )
        if resolution is None:
            reason = "successful F5 writes per planner segment are missing"
            return (
                attempt(request, motion, None, TrialVerdict.INSUFFICIENT_DATA, reason, axis_rate_results),
                None,
                (StudyOutcome.INSUFFICIENT_DATA, reason),
            )
        if resolution.status in (
            SampleResolutionStatus.BELOW_FLOOR,
            SampleResolutionStatus.INSUFFICIENT_WRITES,
        ):
            reason = "candidate did not provide five successful F5 writes per segment"
            return (
                attempt(
                    request,
                    motion,
                    resolution,
                    TrialVerdict.INSUFFICIENT_COMMAND_SAMPLES,
                    reason,
                    axis_rate_results,
                ),
                None,
                (StudyOutcome.INSUFFICIENT_COMMAND_SAMPLES, reason),
            )
        if rate_failure is not None:
            outcome, reason = rate_failure
            verdict = (
                TrialVerdict.INSUFFICIENT_FEEDBACK
                if outcome is StudyOutcome.INSUFFICIENT_FEEDBACK
                else TrialVerdict.INSUFFICIENT_DATA
                if outcome is StudyOutcome.INSUFFICIENT_DATA
                else TrialVerdict.FAILED
            )
            return attempt(request, motion, resolution, verdict, reason, axis_rate_results), None, (outcome, reason)
        candidate = TRefCandidateResult(t_ref, motion_acceptance=motion)
        if motion.status is MotionAcceptanceStatus.PASSED:
            return (
                attempt(request, motion, resolution, TrialVerdict.PASSED, axis_rate_results=axis_rate_results),
                candidate,
                None,
            )
        if motion.refinement_eligible:
            return (
                attempt(
                    request,
                    motion,
                    resolution,
                    TrialVerdict.MOTION_FAILED,
                    "complete evidence shows a real motion-quality failure",
                    axis_rate_results,
                ),
                candidate,
                None,
            )
        reason = "motion result is not eligible for T_ref refinement"
        return (
            attempt(request, motion, resolution, TrialVerdict.FAILED, reason, axis_rate_results),
            None,
            (StudyOutcome.FAILED, reason),
        )

    def _assess_axis_rate_evidence(
        self,
        target_rate_hz: int,
        evidence: tuple[AxisRateEvidence, ...] | None,
    ) -> tuple[tuple[AxisRateAssessment, ...], tuple[StudyOutcome, str] | None]:
        if not isinstance(evidence, tuple) or any(not isinstance(item, AxisRateEvidence) for item in evidence):
            return (), (StudyOutcome.INSUFFICIENT_DATA, "candidate F5 cadence evidence is missing or untyped")
        by_axis = {item.axis: item.evidence for item in evidence}
        if set(by_axis) != {MotionAxis.PAN, MotionAxis.TILT} or len(by_axis) != len(evidence):
            return (), (StudyOutcome.INSUFFICIENT_DATA, "candidate F5 cadence requires one result per axis")
        if any(item.target_rate_hz != target_rate_hz for item in by_axis.values()):
            return (), (StudyOutcome.INSUFFICIENT_DATA, "candidate cadence evidence uses a different update rate")

        assessments = tuple(
            AxisRateAssessment(axis, by_axis[axis], assess_rate_qualification(by_axis[axis]))
            for axis in (MotionAxis.PAN, MotionAxis.TILT)
        )
        if any(item.result.feedback_verdict != "qualified" for item in assessments):
            return assessments, (
                StudyOutcome.INSUFFICIENT_FEEDBACK,
                "candidate Encoder rate, age, or gap evidence is insufficient",
            )
        if any(item.result.timing_missing for item in assessments):
            return assessments, (StudyOutcome.INSUFFICIENT_DATA, "candidate F5 cadence metrics are incomplete")
        if any(item.result.timing_failed for item in assessments):
            return assessments, (StudyOutcome.FAILED, "candidate F5 cadence did not meet the selected-rate limits")
        return assessments, None

    def _assess_writes(
        self,
        t_ref: float,
        floor: float,
        writes: tuple[int, ...] | None,
    ) -> SampleResolutionDecision | None:
        if writes is None:
            return None
        return assess_sample_resolution(
            t_ref_seconds=t_ref,
            floor_seconds=floor,
            segment_count=len(self.plan.segment_fractions),
            successful_writes_per_segment=writes,
        )

    def _preflight(self, t_ref: float, floor: float) -> SampleResolutionDecision:
        return assess_sample_resolution(
            t_ref_seconds=t_ref,
            floor_seconds=floor,
            segment_count=len(self.plan.segment_fractions),
        )


def _passed(result: TRefCandidateResult) -> bool:
    return result.motion_acceptance is not None and result.motion_acceptance.status is MotionAcceptanceStatus.PASSED


def _eligible_failure(result: TRefCandidateResult) -> bool:
    return result.motion_acceptance is not None and result.motion_acceptance.refinement_eligible


def _attempt(
    request: MotionCandidateRequest,
    motion: MotionAcceptanceResult | None,
    resolution: SampleResolutionDecision | None,
    verdict: TrialVerdict,
    reason: str | None = None,
    axis_rate_results: tuple[AxisRateAssessment, ...] = (),
    *,
    successful_writes_per_segment: tuple[int, ...] | None = None,
    captured_reference: CapturedEncoderReference | None = None,
) -> CandidateAttempt:
    return CandidateAttempt(
        request=request,
        motion_acceptance=motion,
        sample_resolution=resolution,
        verdict=verdict,
        reason=reason,
        axis_rate_results=axis_rate_results,
        successful_writes_per_segment=successful_writes_per_segment,
        captured_reference=captured_reference,
    )


def _baseline_attempt(trial: RateTrialAssessment, t_ref: float) -> CandidateAttempt:
    """Reference one actual assessment with all standalone provenance attached."""

    return CandidateAttempt(
        request=None,
        motion_acceptance=trial.motion_acceptance,
        sample_resolution=trial.sample_resolution,
        verdict=trial.verdict,
        reason=trial.reason,
        baseline_rate_trial=BaselineRateTrialReference(trial.target_rate_hz, t_ref, trial),
        axis_rate_results=trial.axis_results,
        successful_writes_per_segment=trial.successful_writes_per_segment,
        captured_reference=trial.captured_reference,
    )


def _reason(reason: str, fallback: str) -> str:
    return reason.strip() if isinstance(reason, str) and reason.strip() else fallback
