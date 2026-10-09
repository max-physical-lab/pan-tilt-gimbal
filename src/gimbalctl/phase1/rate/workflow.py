"""Qualify the fixed 100/200/500 Hz ladder using typed trial evidence."""

from __future__ import annotations

from gimbalctl.phase1.coordinator_contracts import (
    AxisRateAssessment,
    AxisRateEvidence,
    RateLevelAssessment,
    RateLevelVerdict,
    RateQualificationPort,
    RateQualificationRun,
    RateTrialAssessment,
    RateTrialCancelled,
    RateTrialCompleted,
    RateTrialFailed,
    RateTrialRequest,
    StudyOutcome,
    TrialVerdict,
    Phase1StudyPlan,
)
from gimbalctl.phase1.motion_acceptance import (
    MotionAcceptanceEvidence,
    MotionAcceptanceResult,
    MotionAcceptanceStatus,
    MotionAxis,
    assess_motion_acceptance,
)
from gimbalctl.phase1.rate.qualification import (
    QUALIFICATION_UPDATE_RATES_HZ,
    RATE_TRIALS_PER_LEVEL,
    RateQualificationEvidence,
    assess_rate_qualification,
    assess_rate_qualification_trials,
)
from gimbalctl.phase1.search_policy import (
    SampleResolutionDecision,
    SampleResolutionStatus,
    assess_sample_resolution,
    t_ref_sample_floor_seconds,
    t_ref_start_seconds,
)
from gimbalctl.phase1.path import CapturedEncoderReference


class Phase1RateQualificationWorkflow:
    """Run each rate in order; only feedback loss blocks further upgrades."""

    def __init__(self, *, plan: Phase1StudyPlan, port: RateQualificationPort) -> None:
        self.plan = plan
        self.port = port

    def run(self) -> RateQualificationRun:
        start_t_ref = t_ref_start_seconds(
            planner_minimum_seconds=self.plan.planner_minimum_seconds,
            path_length_radians=self.plan.path_length_radians,
        )
        self._validate_plan()
        levels: list[RateLevelAssessment] = []
        selected_rate: int | None = None

        for rate in QUALIFICATION_UPDATE_RATES_HZ:
            floor = self._sample_floor(rate)
            preflight = self._sample_resolution(start_t_ref, floor)
            if preflight.status is SampleResolutionStatus.BELOW_FLOOR:
                levels.append(RateLevelAssessment(rate, RateLevelVerdict.INSUFFICIENT_COMMAND_SAMPLES, (), floor))
                continue

            trials: list[RateTrialAssessment] = []
            terminal_outcome: StudyOutcome | None = None
            terminal_reason: str | None = None
            for number in range(1, RATE_TRIALS_PER_LEVEL + 1):
                request = RateTrialRequest(
                    rate, start_t_ref, number, self.plan.path, self.plan.path_length_radians
                )
                try:
                    result = self.port.run_rate_trial(request)
                except Exception as error:
                    terminal_outcome = StudyOutcome.FAILED
                    terminal_reason = _exception_reason("rate trial port raised", error)
                    break
                if isinstance(result, RateTrialCancelled):
                    terminal_outcome = StudyOutcome.CANCELLED
                    terminal_reason = _reason(result.reason, "rate trial cancelled")
                    break
                if isinstance(result, RateTrialFailed):
                    terminal_outcome = StudyOutcome.FAILED
                    terminal_reason = _reason(result.reason, "rate trial failed")
                    break
                if not isinstance(result, RateTrialCompleted):
                    terminal_outcome = StudyOutcome.FAILED
                    terminal_reason = "rate trial port returned an unsupported result"
                    break

                try:
                    trial = self._assess_trial(request, result, floor)
                except (AttributeError, TypeError, ValueError) as error:
                    trial = _trial(
                        request,
                        (),
                        None,
                        None,
                        TrialVerdict.INSUFFICIENT_DATA,
                        f"invalid rate trial evidence: {error}",
                    )
                trials.append(trial)
                if trial.motion_acceptance is not None and trial.motion_acceptance.operational_failures:
                    terminal_outcome = StudyOutcome.FAILED
                    terminal_reason = "rate trial reported a typed F5 operational failure"
                    break
                if trial.verdict is TrialVerdict.INSUFFICIENT_FEEDBACK:
                    terminal_outcome = StudyOutcome.INSUFFICIENT_FEEDBACK
                    terminal_reason = trial.reason or "Encoder feedback was insufficient"
                    break

            if terminal_outcome is not None:
                verdict = (
                    RateLevelVerdict.INSUFFICIENT_FEEDBACK
                    if terminal_outcome is StudyOutcome.INSUFFICIENT_FEEDBACK
                    else RateLevelVerdict.INSUFFICIENT_DATA
                )
                levels.append(RateLevelAssessment(rate, verdict, tuple(trials), floor))
                return self._result(start_t_ref, selected_rate, levels, terminal_outcome, terminal_reason)

            verdict = _level_verdict(rate, trials)
            levels.append(RateLevelAssessment(rate, verdict, tuple(trials), floor))
            if verdict is RateLevelVerdict.QUALIFIED:
                selected_rate = rate

        if selected_rate is not None:
            return self._result(start_t_ref, selected_rate, levels)
        if levels and all(level.verdict is RateLevelVerdict.INSUFFICIENT_COMMAND_SAMPLES for level in levels):
            outcome = StudyOutcome.INSUFFICIENT_COMMAND_SAMPLES
            reason = "T_ref_start is below the command-sample floor at every rate"
        elif any(level.verdict is RateLevelVerdict.INSUFFICIENT_DATA for level in levels):
            outcome = StudyOutcome.INSUFFICIENT_DATA
            reason = "no update rate has three complete qualifying trials"
        else:
            outcome = StudyOutcome.NO_QUALIFIED_UPDATE_RATE
            reason = "no tested update rate passed all three trials"
        return self._result(start_t_ref, None, levels, outcome, reason)

    def _assess_trial(
        self,
        request: RateTrialRequest,
        result: RateTrialCompleted,
        floor: float,
    ) -> RateTrialAssessment:
        def trial(*args: object) -> RateTrialAssessment:
            return _trial(
                *args,
                successful_writes_per_segment=result.successful_writes_per_segment,
                captured_reference=result.captured_reference,
            )

        motion = None
        if isinstance(result.motion_evidence, MotionAcceptanceEvidence):
            motion = assess_motion_acceptance(result.motion_evidence)
            if motion.operational_failures:
                return trial(request, (), motion, None, TrialVerdict.FAILED, "operational failure")

        by_axis = {}
        for item in result.axis_evidence:
            if not isinstance(item, AxisRateEvidence):
                return trial(
                    request,
                    (),
                    None,
                    None,
                    TrialVerdict.INSUFFICIENT_DATA,
                    "rate evidence contains an unsupported axis entry",
                )
            if item.axis in by_axis:
                return trial(
                    request,
                    (),
                    None,
                    None,
                    TrialVerdict.INSUFFICIENT_DATA,
                    f"duplicate {item.axis.value} rate evidence",
                )
            if item.evidence.target_rate_hz != request.target_rate_hz:
                return trial(
                    request,
                    (),
                    None,
                    None,
                    TrialVerdict.INSUFFICIENT_DATA,
                    f"{item.axis.value} evidence uses a different update rate",
                )
            by_axis[item.axis] = item.evidence
        if set(by_axis) != {MotionAxis.PAN, MotionAxis.TILT}:
            return trial(
                request,
                (),
                None,
                None,
                TrialVerdict.INSUFFICIENT_FEEDBACK,
                "both Pan and Tilt Encoder rate evidence are required",
            )

        axes = tuple(
            AxisRateAssessment(axis, by_axis[axis], assess_rate_qualification(by_axis[axis]))
            for axis in (MotionAxis.PAN, MotionAxis.TILT)
        )
        if motion is None:
            return trial(
                request, axes, None, None, TrialVerdict.INSUFFICIENT_FEEDBACK, "motion Encoder evidence is missing"
            )
        if {axis.axis for axis in result.motion_evidence.axes} != {MotionAxis.PAN, MotionAxis.TILT}:
            return trial(
                request,
                axes,
                None,
                None,
                TrialVerdict.INSUFFICIENT_FEEDBACK,
                "motion acceptance requires Encoder evidence for both axes",
            )

        if any(axis.result.feedback_verdict == "insufficient_feedback" for axis in axes):
            return trial(
                request,
                axes,
                motion,
                None,
                TrialVerdict.INSUFFICIENT_FEEDBACK,
                "Encoder rate, age, or gap evidence is insufficient",
            )
        if motion.feedback_gaps:
            return trial(
                request,
                axes,
                motion,
                None,
                TrialVerdict.INSUFFICIENT_FEEDBACK,
                "motion acceptance could not verify fresh Encoder feedback",
            )
        if motion.evidence_gaps:
            return trial(
                request, axes, motion, None, TrialVerdict.INSUFFICIENT_DATA, "motion acceptance evidence is incomplete"
            )
        try:
            resolution = self._assess_writes(request.t_ref_seconds, floor, result.successful_writes_per_segment)
        except (TypeError, ValueError) as error:
            return trial(
                request,
                axes,
                motion,
                None,
                TrialVerdict.INSUFFICIENT_DATA,
                f"invalid successful-write evidence: {error}",
            )
        if resolution is None:
            return trial(
                request,
                axes,
                motion,
                None,
                TrialVerdict.INSUFFICIENT_DATA,
                "successful F5 writes per planner segment are missing",
            )
        if resolution.status in (
            SampleResolutionStatus.BELOW_FLOOR,
            SampleResolutionStatus.INSUFFICIENT_WRITES,
        ):
            return trial(
                request,
                axes,
                motion,
                resolution,
                TrialVerdict.INSUFFICIENT_COMMAND_SAMPLES,
                "trial did not provide five successful F5 writes per segment",
            )
        if motion.status is MotionAcceptanceStatus.INSUFFICIENT_EVIDENCE:
            return trial(
                request,
                axes,
                motion,
                resolution,
                TrialVerdict.INSUFFICIENT_DATA,
                "motion acceptance evidence is incomplete",
            )
        if motion.status is MotionAcceptanceStatus.FAILED:
            return trial(
                request,
                axes,
                motion,
                resolution,
                TrialVerdict.MOTION_FAILED,
                "motion acceptance did not pass at this update rate",
            )
        if any(axis.result.timing_verdict == "failed" for axis in axes):
            return trial(request, axes, motion, resolution, TrialVerdict.FAILED, "command timing threshold failed")
        if any(axis.result.timing_verdict != "qualified" for axis in axes):
            return trial(
                request,
                axes,
                motion,
                resolution,
                TrialVerdict.INSUFFICIENT_DATA,
                "command timing evidence is incomplete",
            )
        return trial(request, axes, motion, resolution, TrialVerdict.PASSED)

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

    def _sample_resolution(self, t_ref: float, floor: float) -> SampleResolutionDecision:
        return assess_sample_resolution(
            t_ref_seconds=t_ref,
            floor_seconds=floor,
            segment_count=len(self.plan.segment_fractions),
        )

    def _sample_floor(self, rate: int) -> float:
        return t_ref_sample_floor_seconds(
            path_length_radians=self.plan.path_length_radians,
            update_rate_hz=float(rate),
            segment_fractions=self.plan.segment_fractions,
        )

    def _validate_plan(self) -> None:
        if not isinstance(self.plan.segment_fractions, tuple):
            raise ValueError("segment_fractions must be an immutable tuple")
        t_ref_start_seconds(
            planner_minimum_seconds=self.plan.planner_minimum_seconds,
            path_length_radians=self.plan.path_length_radians,
        )
        self._sample_floor(QUALIFICATION_UPDATE_RATES_HZ[0])

    def _result(
        self,
        start_t_ref: float,
        selected_rate: int | None,
        levels: list[RateLevelAssessment],
        outcome: StudyOutcome | None = None,
        reason: str | None = None,
    ) -> RateQualificationRun:
        return RateQualificationRun(
            planner_start_t_ref_seconds=start_t_ref,
            selected_update_rate_hz=selected_rate,
            rate_levels=tuple(levels),
            sample_floor_seconds=(None if selected_rate is None else self._sample_floor(selected_rate)),
            terminal_outcome=outcome,
            reason=reason,
        )


def _level_verdict(rate: int, trials: list[RateTrialAssessment]) -> RateLevelVerdict:
    if len(trials) != RATE_TRIALS_PER_LEVEL:
        return RateLevelVerdict.INSUFFICIENT_DATA
    if any(item.verdict is TrialVerdict.INSUFFICIENT_FEEDBACK for item in trials):
        return RateLevelVerdict.INSUFFICIENT_FEEDBACK
    for axis in (MotionAxis.PAN, MotionAxis.TILT):
        evidence_by_trial: list[RateQualificationEvidence] = []
        for trial in trials:
            axis_result = next((result for result in trial.axis_results if result.axis is axis), None)
            if axis_result is None:
                return RateLevelVerdict.INSUFFICIENT_FEEDBACK
            evidence_by_trial.append(axis_result.evidence)
        assessment = assess_rate_qualification_trials(
            target_rate_hz=rate,
            trials=tuple(evidence_by_trial),
        )
        if assessment.verdict == "insufficient_feedback":
            return RateLevelVerdict.INSUFFICIENT_FEEDBACK
        if assessment.verdict == "failed":
            return RateLevelVerdict.FAILED
        if assessment.verdict != "qualified":
            return RateLevelVerdict.INSUFFICIENT_DATA
    if any(item.verdict is TrialVerdict.INSUFFICIENT_COMMAND_SAMPLES for item in trials):
        return RateLevelVerdict.INSUFFICIENT_COMMAND_SAMPLES
    if any(item.verdict is TrialVerdict.INSUFFICIENT_DATA for item in trials):
        return RateLevelVerdict.INSUFFICIENT_DATA
    if all(item.verdict is TrialVerdict.PASSED for item in trials):
        return RateLevelVerdict.QUALIFIED
    return RateLevelVerdict.FAILED


def _trial(
    request: RateTrialRequest,
    axes: tuple[AxisRateAssessment, ...],
    motion: MotionAcceptanceResult | None,
    resolution: SampleResolutionDecision | None,
    verdict: TrialVerdict,
    reason: str | None = None,
    *,
    successful_writes_per_segment: tuple[int, ...] | None = None,
    captured_reference: CapturedEncoderReference | None = None,
) -> RateTrialAssessment:
    return RateTrialAssessment(
        request.target_rate_hz,
        request.trial_number,
        axes,
        motion,
        resolution,
        verdict,
        reason,
        successful_writes_per_segment,
        captured_reference,
    )


def _reason(reason: str, fallback: str) -> str:
    return reason.strip() if isinstance(reason, str) and reason.strip() else fallback


def _exception_reason(prefix: str, error: Exception) -> str:
    return f"{prefix}: {type(error).__name__}: {error}"
