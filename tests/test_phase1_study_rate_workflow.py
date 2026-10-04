from __future__ import annotations

from gimbalctl.phase1_study_coordinator_contracts import (
    AxisRateEvidence,
    Phase1StudyPlan,
    RateTrialCancelled,
    RateTrialCompleted,
    RateTrialFailed,
    RateTrialRequest,
)
from gimbalctl.phase1_study_motion_acceptance import (
    EndpointAxisEvidence,
    EndpointSample,
    MotionAcceptanceEvidence,
    MotionAxis,
)
from gimbalctl.phase1_study_rate_qualification import RateQualificationEvidence, assess_rate_qualification
from gimbalctl.phase1_study_rate_workflow import Phase1RateQualificationWorkflow
from gimbalctl.phase1_study_coordinator_contracts import RateLevelVerdict, StudyOutcome
from phase1_study_contract_helpers import captured_reference, study_path


class FakeRatePort:
    def __init__(self, behavior=None) -> None:
        self.calls: list[RateTrialRequest] = []
        self.behavior = behavior

    def run_rate_trial(self, request: RateTrialRequest):
        self.calls.append(request)
        if self.behavior is not None:
            return self.behavior(request)
        return passing_trial(request.target_rate_hz)


def passing_trial(rate: int) -> RateTrialCompleted:
    evidence = passing_rate(rate)
    return RateTrialCompleted(
        (
            AxisRateEvidence(MotionAxis.PAN, evidence),
            AxisRateEvidence(MotionAxis.TILT, evidence),
        ),
        passing_motion(),
        (6, 6),
        captured_reference(),
    )


def passing_rate(rate: int) -> RateQualificationEvidence:
    return RateQualificationEvidence(rate, rate * 0.95, 1 / rate, 0.0, rate * 0.9, 1 / rate, 2 / rate)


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


def make_plan(minimum: float = 5.0) -> Phase1StudyPlan:
    return Phase1StudyPlan(minimum, 3.141592653589793, (0.5, 0.5), study_path())


def test_rate_workflow_runs_three_round_trips_in_fixed_rate_order() -> None:
    port = FakeRatePort()
    study_plan = make_plan()
    result = Phase1RateQualificationWorkflow(plan=study_plan, port=port).run()

    assert [call.target_rate_hz for call in port.calls] == ([100] * 3 + [200] * 3 + [500] * 3)
    assert [call.trial_number for call in port.calls] == [1, 2, 3] * 3
    assert all(call.path is study_plan.path for call in port.calls)
    assert [level.verdict for level in result.rate_levels] == [
        RateLevelVerdict.QUALIFIED,
        RateLevelVerdict.QUALIFIED,
        RateLevelVerdict.QUALIFIED,
    ]
    assert result.selected_update_rate_hz == 500
    assert result.terminal_outcome is None


def test_rate_workflow_does_not_average_away_one_timing_failure() -> None:
    def behavior(request: RateTrialRequest) -> RateTrialCompleted:
        completed = passing_trial(request.target_rate_hz)
        if request.target_rate_hz != 200 or request.trial_number != 2:
            return completed
        weak = RateQualificationEvidence(200, 170, 0.005, 0.0, 180, 0.005, 0.01)
        return RateTrialCompleted(
            (AxisRateEvidence(MotionAxis.PAN, weak), completed.axis_evidence[1]),
            completed.motion_evidence,
            completed.successful_writes_per_segment,
            completed.captured_reference,
        )

    port = FakeRatePort(behavior)
    result = Phase1RateQualificationWorkflow(plan=make_plan(), port=port).run()

    assert result.rate_levels[1].verdict is RateLevelVerdict.FAILED
    assert len(result.rate_levels[1].trials) == 3
    assert result.selected_update_rate_hz == 500
    assert len(port.calls) == 9


def test_encoder_feedback_shortfall_stops_before_next_rate() -> None:
    def behavior(request: RateTrialRequest) -> RateTrialCompleted:
        completed = passing_trial(request.target_rate_hz)
        incomplete = RateQualificationEvidence(100, 95, 0.01, 0.0, None, None, None)
        return RateTrialCompleted(
            (AxisRateEvidence(MotionAxis.PAN, incomplete), completed.axis_evidence[1]),
            completed.motion_evidence,
            completed.successful_writes_per_segment,
            completed.captured_reference,
        )

    port = FakeRatePort(behavior)
    result = Phase1RateQualificationWorkflow(plan=make_plan(), port=port).run()

    assert [call.target_rate_hz for call in port.calls] == [100]
    assert result.terminal_outcome is StudyOutcome.INSUFFICIENT_FEEDBACK
    assert result.selected_update_rate_hz is None


def test_f5_operational_failure_precedes_mixed_encoder_feedback_gap() -> None:
    def behavior(request: RateTrialRequest) -> RateTrialCompleted:
        completed = passing_trial(request.target_rate_hz)
        missing_pan = EndpointAxisEvidence(MotionAxis.PAN, 10, None, ())
        mixed_motion = MotionAcceptanceEvidence(
            True,
            1,
            (missing_pan, completed.motion_evidence.axes[1]),
        )
        return RateTrialCompleted(
            completed.axis_evidence,
            mixed_motion,
            completed.successful_writes_per_segment,
            completed.captured_reference,
        )

    port = FakeRatePort(behavior)
    result = Phase1RateQualificationWorkflow(plan=make_plan(), port=port).run()

    assert [call.target_rate_hz for call in port.calls] == [100]
    assert result.terminal_outcome is StudyOutcome.FAILED
    trial = result.rate_levels[0].trials[0]
    assert trial.verdict.value == "failed"
    assert trial.motion_acceptance is not None
    assert trial.motion_acceptance.operational_failures
    assert trial.motion_acceptance.feedback_gaps


def test_f5_operational_failure_precedes_rate_evidence_feedback_gap() -> None:
    missing_rate_feedback = RateQualificationEvidence(100, 95, 0.01, 0.0, None, None, None)

    def behavior(request: RateTrialRequest) -> RateTrialCompleted:
        completed = passing_trial(request.target_rate_hz)
        return RateTrialCompleted(
            (
                AxisRateEvidence(MotionAxis.PAN, missing_rate_feedback),
                completed.axis_evidence[1],
            ),
            MotionAcceptanceEvidence(True, 1, completed.motion_evidence.axes),
            completed.successful_writes_per_segment,
            completed.captured_reference,
        )

    port = FakeRatePort(behavior)
    result = Phase1RateQualificationWorkflow(plan=make_plan(), port=port).run()

    assert [call.target_rate_hz for call in port.calls] == [100]
    assert result.terminal_outcome is StudyOutcome.FAILED
    trial = result.rate_levels[0].trials[0]
    assert trial.verdict.value == "failed"
    assert trial.motion_acceptance is not None
    assert trial.motion_acceptance.operational_failures
    assert assess_rate_qualification(missing_rate_feedback).feedback_verdict == "insufficient_feedback"


def test_resolution_floor_skips_a_rate_without_sending_motion() -> None:
    port = FakeRatePort()
    result = Phase1RateQualificationWorkflow(plan=make_plan(0.015), port=port).run()

    assert [call.target_rate_hz for call in port.calls] == [500] * 3
    assert [level.verdict for level in result.rate_levels[:2]] == [
        RateLevelVerdict.INSUFFICIENT_COMMAND_SAMPLES,
        RateLevelVerdict.INSUFFICIENT_COMMAND_SAMPLES,
    ]
    assert result.selected_update_rate_hz == 500


def test_missing_motion_endpoint_feedback_is_a_terminal_feedback_gap() -> None:
    def behavior(request: RateTrialRequest) -> RateTrialCompleted:
        completed = passing_trial(request.target_rate_hz)
        missing_pan = EndpointAxisEvidence(MotionAxis.PAN, 10, None, ())
        motion = MotionAcceptanceEvidence(True, 0, (missing_pan, completed.motion_evidence.axes[1]))
        return RateTrialCompleted(
            completed.axis_evidence,
            motion,
            completed.successful_writes_per_segment,
            completed.captured_reference,
        )

    port = FakeRatePort(behavior)
    result = Phase1RateQualificationWorkflow(plan=make_plan(), port=port).run()

    assert len(port.calls) == 1
    assert result.terminal_outcome is StudyOutcome.INSUFFICIENT_FEEDBACK


def test_cancelled_rate_trial_does_not_start_another_level() -> None:
    port = FakeRatePort(lambda _: RateTrialCancelled("stop requested"))
    result = Phase1RateQualificationWorkflow(plan=make_plan(), port=port).run()

    assert len(port.calls) == 1
    assert result.terminal_outcome is StudyOutcome.CANCELLED


def test_rate_port_failure_is_terminal_and_does_not_continue_the_ladder() -> None:
    port = FakeRatePort(lambda _: RateTrialFailed("write receipt missing"))
    result = Phase1RateQualificationWorkflow(plan=make_plan(), port=port).run()

    assert len(port.calls) == 1
    assert result.terminal_outcome is StudyOutcome.FAILED


def test_missing_timing_metrics_are_not_relabelled_as_motion_failure() -> None:
    def behavior(request: RateTrialRequest) -> RateTrialCompleted:
        good = passing_trial(request.target_rate_hz)
        if request.target_rate_hz != 100:
            return good
        incomplete = RateQualificationEvidence(100, None, None, None, 90, 0.01, 0.02)
        return RateTrialCompleted(
            (AxisRateEvidence(MotionAxis.PAN, incomplete), good.axis_evidence[1]),
            good.motion_evidence,
            good.successful_writes_per_segment,
            good.captured_reference,
        )

    port = FakeRatePort(behavior)
    result = Phase1RateQualificationWorkflow(plan=make_plan(), port=port).run()

    assert result.rate_levels[0].verdict is RateLevelVerdict.INSUFFICIENT_DATA
    assert result.rate_levels[0].trials[0].verdict.value == "insufficient_data"
    assert result.selected_update_rate_hz == 500
