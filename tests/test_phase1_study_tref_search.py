from __future__ import annotations

from dataclasses import replace

import pytest

from gimbalctl.phase1_study_coordinator_contracts import (
    AxisRateAssessment,
    AxisRateEvidence,
    BaselineRateTrialReference,
    CandidateAttempt,
    CandidatePurpose,
    MotionCandidateCancelled,
    MotionCandidateCompleted,
    MotionCandidateFailed,
    MotionCandidateRequest,
    Phase1StudyPlan,
    RateLevelAssessment,
    RateLevelVerdict,
    RateQualificationRun,
    RateTrialAssessment,
    StudyOutcome,
    TrialVerdict,
)
from gimbalctl.phase1_study_motion_acceptance import (
    EndpointAxisEvidence,
    EndpointSample,
    MotionAcceptanceEvidence,
    MotionAxis,
    assess_motion_acceptance,
)
from gimbalctl.phase1_study_rate_qualification import (
    RateQualificationEvidence,
    assess_rate_qualification,
)
from gimbalctl.phase1_study_search_policy import assess_sample_resolution
from gimbalctl.phase1_study_tref_search import Phase1TRefSearchWorkflow
from phase1_study_contract_helpers import captured_reference, study_path


class FakeCandidatePort:
    def __init__(self, behavior=None) -> None:
        self.calls: list[MotionCandidateRequest] = []
        self.behavior = behavior

    def run_candidate(self, request: MotionCandidateRequest):
        self.calls.append(request)
        if self.behavior is not None:
            return self.behavior(request)
        return passing_candidate()


def plan(minimum: float = 5.0) -> Phase1StudyPlan:
    return Phase1StudyPlan(minimum, 3.141592653589793, (0.5, 0.5), study_path())


def passing_motion() -> MotionAcceptanceEvidence:
    samples = tuple(EndpointSample(i, i * 0.1, 0.1, 0.1, 0.1, True) for i in (1, 2, 3))
    return MotionAcceptanceEvidence(
        True,
        0,
        (
            EndpointAxisEvidence(MotionAxis.PAN, 10, 0.5, samples),
            EndpointAxisEvidence(MotionAxis.TILT, 10, 0.5, samples),
        ),
    )


def passing_candidate() -> MotionCandidateCompleted:
    return MotionCandidateCompleted(
        passing_motion(), (6, 6), captured_reference(), passing_axis_rate_evidence()
    )


def passing_axis_rate_evidence(rate: int = 500) -> tuple[AxisRateEvidence, ...]:
    evidence = RateQualificationEvidence(rate, rate * 0.95, 1 / rate, 0.0, rate * 0.9, 1 / rate, 2 / rate)
    return tuple(AxisRateEvidence(axis, evidence) for axis in (MotionAxis.PAN, MotionAxis.TILT))


def tracking_failure(*, feedback_gap: bool = False) -> MotionCandidateCompleted:
    pass_motion = passing_motion()
    pan = EndpointAxisEvidence(
        MotionAxis.PAN,
        10,
        2.0,
        () if feedback_gap else pass_motion.axes[0].endpoint_samples,
    )
    return MotionCandidateCompleted(
        MotionAcceptanceEvidence(True, 0, (pan, pass_motion.axes[1])),
        (6, 6),
        captured_reference(),
        passing_axis_rate_evidence(),
    )


def qualified_rate_run(*, minimum: float = 5.0) -> RateQualificationRun:
    study_plan = plan(minimum)
    start = 2 * study_plan.planner_minimum_seconds
    rate = 500
    floor = max(5 / (fraction * rate) for fraction in study_plan.segment_fractions)
    evidence = RateQualificationEvidence(rate, 475, 1 / rate, 0.0, 450, 1 / rate, 2 / rate)
    axes = tuple(
        AxisRateAssessment(axis, evidence, assess_rate_qualification(evidence))
        for axis in (MotionAxis.PAN, MotionAxis.TILT)
    )
    resolution = assess_sample_resolution(
        t_ref_seconds=start,
        floor_seconds=floor,
        segment_count=2,
        successful_writes_per_segment=(6, 6),
    )
    trials = tuple(
        RateTrialAssessment(
            rate,
            number,
            axes,
            # Each baseline attempt retains its own actual evidence object.
            assess_motion_acceptance(passing_motion()),
            resolution,
            TrialVerdict.PASSED,
        )
        for number in range(1, 4)
    )
    level = RateLevelAssessment(rate, RateLevelVerdict.QUALIFIED, trials, floor)
    return RateQualificationRun(start, rate, (level,), floor, None)


def make_workflow(port: FakeCandidatePort, *, minimum: float = 5.0):
    study_plan = plan(minimum)
    rate_run = qualified_rate_run(minimum=minimum)
    return Phase1TRefSearchWorkflow(plan=study_plan, rate_run=rate_run, port=port)


def test_tref_search_obeys_geometric_candidate_order_and_candidate_limit() -> None:
    port = FakeCandidatePort()
    workflow = make_workflow(port)
    result = workflow.run()

    assert [call.t_ref_seconds for call in port.calls[:9]] == pytest.approx(
        [10.0 * 0.8**power for power in range(1, 10)]
    )
    assert [call.purpose for call in port.calls[-3:]] == [CandidatePurpose.REPRODUCIBILITY] * 3
    assert all(call.path is workflow.plan.path for call in port.calls)
    assert result.outcome is StudyOutcome.CANDIDATE_LIMIT_REACHED
    assert result.best_reproducible_t_ref_seconds == 10.0 * 0.8**9


def test_crossing_floor_substitutes_and_actually_runs_the_floor_candidate() -> None:
    port = FakeCandidatePort()
    result = make_workflow(port, minimum=0.015).run()

    assert [call.t_ref_seconds for call in port.calls] == [0.024, 0.02, 0.02, 0.02, 0.02]
    assert result.outcome is StudyOutcome.FASTEST_WITHIN_TESTED_FLOOR
    assert result.best_reproducible_t_ref_seconds == 0.02


def test_baseline_at_floor_is_not_sent_as_a_duplicate_search_candidate() -> None:
    port = FakeCandidatePort()
    rate_run = qualified_rate_run(minimum=0.01)
    result = Phase1TRefSearchWorkflow(plan=plan(0.01), rate_run=rate_run, port=port).run()

    assert port.calls == []
    assert result.outcome is StudyOutcome.FASTEST_WITHIN_TESTED_FLOOR
    assert result.best_reproducible_t_ref_seconds == 0.02
    baseline_trials = rate_run.rate_levels[0].trials
    assert len(result.reproducibility_attempts) == len(baseline_trials) == 3
    for attempt, trial in zip(result.reproducibility_attempts, baseline_trials, strict=True):
        assert attempt.request is None
        reference = attempt.baseline_rate_trial
        assert reference is not None
        assert reference.target_rate_hz == 500
        assert reference.t_ref_seconds == 0.02
        assert reference.assessment is trial
        assert reference.assessment.trial_number == trial.trial_number
        assert reference.assessment.axis_results == trial.axis_results
        assert tuple(item.axis for item in reference.assessment.axis_results) == (MotionAxis.PAN, MotionAxis.TILT)
        assert attempt.motion_acceptance is trial.motion_acceptance
        assert attempt.sample_resolution is trial.sample_resolution
        assert attempt.verdict is trial.verdict


def test_baseline_remains_best_after_motion_failure_bracket_and_gets_three_new_repeats() -> None:
    def behavior(request: MotionCandidateRequest):
        return passing_candidate() if request.purpose is CandidatePurpose.REPRODUCIBILITY else tracking_failure()

    port = FakeCandidatePort(behavior)
    rate_run = qualified_rate_run(minimum=1.0)
    result = Phase1TRefSearchWorkflow(plan=plan(1.0), rate_run=rate_run, port=port).run()

    assert [call.t_ref_seconds for call in port.calls] == pytest.approx([1.6, 1.8, 2.0, 2.0, 2.0])
    assert [call.purpose for call in port.calls[-3:]] == [CandidatePurpose.REPRODUCIBILITY] * 3
    assert result.outcome is StudyOutcome.FASTEST_REPRODUCIBLE_T_REF
    assert result.best_reproducible_t_ref_seconds == 2.0
    assert len(result.reproducibility_attempts) == 3
    assert all(attempt.request is not None for attempt in result.reproducibility_attempts)
    assert all(attempt.baseline_rate_trial is None for attempt in result.reproducibility_attempts)


@pytest.mark.parametrize(
    ("field", "message"),
    (
        ("motion_acceptance", "baseline motion_acceptance"),
        ("sample_resolution", "baseline sample_resolution"),
        ("verdict", "baseline verdict"),
        ("reason", "baseline reason"),
    ),
)
def test_baseline_attempt_rejects_summary_fields_that_disagree_with_source(field: str, message: str) -> None:
    rate_run = qualified_rate_run()
    source = rate_run.rate_levels[0].trials[0]
    attempt_fields = {
        "request": None,
        "motion_acceptance": source.motion_acceptance,
        "sample_resolution": source.sample_resolution,
        "verdict": source.verdict,
        "reason": source.reason,
        "axis_rate_results": source.axis_results,
        "baseline_rate_trial": BaselineRateTrialReference(
            source.target_rate_hz,
            rate_run.planner_start_t_ref_seconds,
            source,
        ),
    }
    if field == "motion_acceptance":
        attempt_fields[field] = replace(source.motion_acceptance)
    elif field == "sample_resolution":
        attempt_fields[field] = replace(source.sample_resolution)
    elif field == "verdict":
        attempt_fields[field] = TrialVerdict.FAILED
    else:
        attempt_fields[field] = "altered summary"

    with pytest.raises(ValueError, match=message):
        CandidateAttempt(**attempt_fields)


def test_real_motion_failure_alone_opens_bounded_bisection() -> None:
    def behavior(request: MotionCandidateRequest):
        if request.purpose is CandidatePurpose.REPRODUCIBILITY:
            return passing_candidate()
        return passing_candidate() if request.t_ref_seconds >= 7.0 else tracking_failure()

    port = FakeCandidatePort(behavior)
    result = make_workflow(port).run()

    assert [call.t_ref_seconds for call in port.calls] == pytest.approx([8.0, 6.4, 7.2, 6.8, 7.2, 7.2, 7.2])
    assert [call.purpose for call in port.calls[:4]] == [
        CandidatePurpose.DESCENDING_SEARCH,
        CandidatePurpose.DESCENDING_SEARCH,
        CandidatePurpose.BINARY_REFINEMENT,
        CandidatePurpose.BINARY_REFINEMENT,
    ]
    assert result.outcome is StudyOutcome.FASTEST_REPRODUCIBLE_T_REF
    assert result.best_reproducible_t_ref_seconds == 7.2


def test_feedback_gap_with_motion_finding_cannot_form_bracket() -> None:
    def behavior(request: MotionCandidateRequest):
        return tracking_failure(feedback_gap=True)

    port = FakeCandidatePort(behavior)
    result = make_workflow(port).run()

    assert len(port.calls) == 1
    assert result.outcome is StudyOutcome.INSUFFICIENT_FEEDBACK
    assert result.candidate_attempts[0].verdict is TrialVerdict.INSUFFICIENT_FEEDBACK
    assert result.reproducibility_attempts == ()


def test_incomplete_motion_data_stops_without_becoming_a_quality_failure() -> None:
    def behavior(request: MotionCandidateRequest):
        return MotionCandidateCompleted(
            MotionAcceptanceEvidence(None, None, passing_motion().axes),
            (6, 6),
            captured_reference(),
            passing_axis_rate_evidence(),
        )

    port = FakeCandidatePort(behavior)
    result = make_workflow(port).run()

    assert len(port.calls) == 1
    assert result.outcome is StudyOutcome.INSUFFICIENT_DATA
    assert result.candidate_attempts[0].verdict is TrialVerdict.INSUFFICIENT_DATA


def test_cancelled_or_failed_candidate_does_not_promote_previous_pass() -> None:
    for response, expected in (
        (MotionCandidateCancelled("cancelled"), StudyOutcome.CANCELLED),
        (MotionCandidateFailed("driver error"), StudyOutcome.FAILED),
    ):
        port = FakeCandidatePort(
            lambda request, value=response: passing_candidate() if request.t_ref_seconds == 8.0 else value
        )
        result = make_workflow(port).run()
        assert result.outcome is expected
        assert result.best_reproducible_t_ref_seconds is None


def test_final_repeat_cancel_or_failure_prevents_reproducibility_claim() -> None:
    for response, expected in (
        (MotionCandidateCancelled("cancelled while confirming"), StudyOutcome.CANCELLED),
        (MotionCandidateFailed("final readback failed"), StudyOutcome.FAILED),
    ):

        def behavior(request: MotionCandidateRequest):
            if request.purpose is CandidatePurpose.REPRODUCIBILITY and request.ordinal == 10:
                return response
            return passing_candidate()

        result = make_workflow(FakeCandidatePort(behavior)).run()
        assert result.outcome is expected
        assert result.best_reproducible_t_ref_seconds is None
        assert len(result.reproducibility_attempts) == 1


def test_f5_operational_failure_cannot_open_a_tref_bracket() -> None:
    passing = passing_motion()
    mixed_failure = MotionAcceptanceEvidence(
        True,
        1,
        (
            EndpointAxisEvidence(MotionAxis.PAN, 10, 0.5, ()),
            passing.axes[1],
        ),
    )

    def behavior(request: MotionCandidateRequest):
        return MotionCandidateCompleted(mixed_failure, (6, 6), captured_reference(), passing_axis_rate_evidence())

    port = FakeCandidatePort(behavior)
    result = make_workflow(port).run()

    assert len(port.calls) == 1
    assert result.outcome is StudyOutcome.FAILED
    assert result.reproducibility_attempts == ()


def test_global_f5_failure_precedes_missing_axis_endpoint_evidence() -> None:
    pan_only_with_write_error = MotionAcceptanceEvidence(True, 1, (passing_motion().axes[0],))
    port = FakeCandidatePort(
        lambda _: MotionCandidateCompleted(
            pan_only_with_write_error,
            (6, 6),
            captured_reference(),
            passing_axis_rate_evidence(),
        )
    )

    result = make_workflow(port).run()

    assert len(port.calls) == 1
    assert result.outcome is StudyOutcome.FAILED
    attempt = result.candidate_attempts[0]
    assert attempt.verdict is TrialVerdict.FAILED
    assert attempt.motion_acceptance is not None
    assert attempt.motion_acceptance.operational_failures
    assert result.reproducibility_attempts == ()


def test_observed_short_write_counts_stop_search_without_a_motion_claim() -> None:
    port = FakeCandidatePort(
        lambda _: MotionCandidateCompleted(
            passing_motion(), (4, 6), captured_reference(), passing_axis_rate_evidence()
        )
    )
    result = make_workflow(port).run()

    assert len(port.calls) == 1
    assert result.outcome is StudyOutcome.INSUFFICIENT_COMMAND_SAMPLES
    assert result.candidate_attempts[0].verdict is TrialVerdict.INSUFFICIENT_COMMAND_SAMPLES


def test_final_repeat_requires_all_three_passes_for_reproducibility() -> None:
    def behavior(request: MotionCandidateRequest):
        if request.purpose is CandidatePurpose.REPRODUCIBILITY and request.ordinal == 11:
            return tracking_failure()
        return passing_candidate()

    result = make_workflow(FakeCandidatePort(behavior)).run()

    assert result.outcome is StudyOutcome.REPRODUCIBILITY_FAILED
    assert len(result.reproducibility_attempts) == 3
    assert result.best_reproducible_t_ref_seconds is None


@pytest.mark.parametrize(
    ("field", "value"),
    (
        ("moving_f5_average_rate_hz", 449.0),
        ("write_interval_p95_seconds", 0.0031),
        ("late_interval_ratio", 0.011),
    ),
)
def test_candidate_cannot_pass_or_open_motion_bracket_when_f5_cadence_fails(field: str, value: float) -> None:
    passing = passing_axis_rate_evidence()
    weaker = replace(passing[0].evidence, **{field: value})
    port = FakeCandidatePort(
        lambda _: MotionCandidateCompleted(
            passing_motion(),
            (6, 6),
            captured_reference(),
            (AxisRateEvidence(MotionAxis.PAN, weaker), passing[1]),
        )
    )

    result = make_workflow(port).run()

    assert len(port.calls) == 1
    assert result.outcome is StudyOutcome.FAILED
    assert result.candidate_attempts[0].verdict is TrialVerdict.FAILED
    assert result.candidate_attempts[0].axis_rate_results[0].result.timing_verdict == "failed"
    assert result.reproducibility_attempts == ()


def test_candidate_missing_cadence_is_insufficient_data_not_a_pass() -> None:
    port = FakeCandidatePort(
        lambda _: MotionCandidateCompleted(passing_motion(), (6, 6), captured_reference())
    )

    result = make_workflow(port).run()

    assert len(port.calls) == 1
    assert result.outcome is StudyOutcome.INSUFFICIENT_DATA
    assert result.candidate_attempts[0].verdict is TrialVerdict.INSUFFICIENT_DATA


def test_reproducibility_requires_candidate_f5_cadence_to_remain_qualified() -> None:
    passing = passing_axis_rate_evidence()
    weak = RateQualificationEvidence(500, 400, 1 / 500, 0.0, 450, 1 / 500, 2 / 500)

    def behavior(request: MotionCandidateRequest):
        if request.purpose is CandidatePurpose.REPRODUCIBILITY:
            return MotionCandidateCompleted(
                passing_motion(), (6, 6), captured_reference(), (AxisRateEvidence(MotionAxis.PAN, weak), passing[1])
            )
        return passing_candidate()

    result = make_workflow(FakeCandidatePort(behavior)).run()

    assert result.outcome is StudyOutcome.FAILED
    assert result.best_reproducible_t_ref_seconds is None
    assert len(result.reproducibility_attempts) == 1
