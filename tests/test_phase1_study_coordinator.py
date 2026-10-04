from __future__ import annotations

from collections.abc import Callable

import pytest

from gimbalctl.phase1_study_coordinator import Phase1StudyCoordinator
from gimbalctl.phase1_study_coordinator_contracts import (
    AxisRateEvidence,
    CandidatePurpose,
    MotionCandidateCancelled,
    MotionCandidateCompleted,
    MotionCandidateFailed,
    MotionCandidateRequest,
    Phase1StudyPlan,
    RateLevelVerdict,
    RateTrialCompleted,
    RateTrialRequest,
    StudyOutcome,
    StudyStage,
)
from gimbalctl.phase1_study_motion_acceptance import (
    EndpointAxisEvidence,
    EndpointSample,
    MotionAcceptanceEvidence,
    MotionAxis,
)
from gimbalctl.phase1_study_rate_qualification import RateQualificationEvidence
from phase1_study_contract_helpers import captured_reference, study_path


class FakeRatePort:
    def __init__(self, behavior: Callable[[RateTrialRequest], object] | None = None) -> None:
        self.calls: list[RateTrialRequest] = []
        self.behavior = behavior

    def run_rate_trial(self, request: RateTrialRequest):
        self.calls.append(request)
        return self.behavior(request) if self.behavior else passing_rate_trial(request.target_rate_hz)


class FakeCandidatePort:
    def __init__(self, behavior: Callable[[MotionCandidateRequest], object] | None = None) -> None:
        self.calls: list[MotionCandidateRequest] = []
        self.behavior = behavior

    def run_candidate(self, request: MotionCandidateRequest):
        self.calls.append(request)
        return self.behavior(request) if self.behavior else passing_candidate()


def passing_rate_evidence(rate: int) -> RateQualificationEvidence:
    return RateQualificationEvidence(rate, rate * 0.95, 1 / rate, 0.0, rate * 0.9, 1 / rate, 2 / rate)


def passing_rate_trial(rate: int) -> RateTrialCompleted:
    evidence = passing_rate_evidence(rate)
    return RateTrialCompleted(
        (
            AxisRateEvidence(MotionAxis.PAN, evidence),
            AxisRateEvidence(MotionAxis.TILT, evidence),
        ),
        passing_motion_evidence(),
        (6, 6),
        captured_reference(),
    )


def passing_motion_evidence() -> MotionAcceptanceEvidence:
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
    rate = passing_rate_evidence(500)
    return MotionCandidateCompleted(
        passing_motion_evidence(),
        (6, 6),
        captured_reference(),
        tuple(AxisRateEvidence(axis, rate) for axis in (MotionAxis.PAN, MotionAxis.TILT)),
    )


def tracking_failure(*, feedback_gap: bool = False) -> MotionCandidateCompleted:
    evidence = passing_motion_evidence()
    pan = EndpointAxisEvidence(
        MotionAxis.PAN,
        10,
        2.0,
        () if feedback_gap else evidence.axes[0].endpoint_samples,
    )
    rate = passing_rate_evidence(500)
    return MotionCandidateCompleted(
        MotionAcceptanceEvidence(True, 0, (pan, evidence.axes[1])),
        (6, 6),
        captured_reference(),
        tuple(AxisRateEvidence(axis, rate) for axis in (MotionAxis.PAN, MotionAxis.TILT)),
    )


def make_plan(minimum: float = 5.0, fractions: tuple[float, ...] = (0.5, 0.5)) -> Phase1StudyPlan:
    return Phase1StudyPlan(minimum, 3.141592653589793, fractions, study_path())


def make_coordinator(*, rate_behavior=None, candidate_behavior=None, plan=None):
    rate_port = FakeRatePort(rate_behavior)
    candidate_port = FakeCandidatePort(candidate_behavior)
    return (
        Phase1StudyCoordinator(plan=plan or make_plan(), rate_port=rate_port, candidate_port=candidate_port),
        rate_port,
        candidate_port,
    )


def test_top_level_runs_qualification_before_search_and_reuses_start_trials() -> None:
    sut, rate_port, candidate_port = make_coordinator()

    result = sut.run()

    assert [request.target_rate_hz for request in rate_port.calls] == [100] * 3 + [200] * 3 + [500] * 3
    assert all(level.verdict is RateLevelVerdict.QUALIFIED for level in result.rate_levels)
    assert result.selected_update_rate_hz == 500
    assert candidate_port.calls[0].t_ref_seconds == pytest.approx(8.0)
    assert all(call.t_ref_seconds != result.planner_start_t_ref_seconds for call in candidate_port.calls)
    assert len(result.candidate_attempts) == 9
    assert result.outcome is StudyOutcome.CANDIDATE_LIMIT_REACHED
    assert result.fastest_reproducible_t_ref_seconds is None
    assert result.best_reproducible_t_ref_seconds == pytest.approx(10.0 * 0.8**9)


def test_rate_only_stage_completes_without_candidate_port() -> None:
    plan = Phase1StudyPlan(
        5.0, 3.141592653589793, (0.5, 0.5), study_path(),
        stage=StudyStage.RATE_QUALIFICATION_ONLY,
    )
    rate_port = FakeRatePort()
    result = Phase1StudyCoordinator(plan=plan, rate_port=rate_port).run()

    assert len(rate_port.calls) == 9
    assert result.outcome is StudyOutcome.RATE_QUALIFICATION_COMPLETED
    assert result.selected_update_rate_hz == 500
    assert result.candidate_attempts == ()
    assert result.reproducibility_attempts == ()
    assert result.best_reproducible_t_ref_seconds is None


def test_full_stage_requires_candidate_port() -> None:
    with pytest.raises(ValueError, match="requires a candidate"):
        Phase1StudyCoordinator(plan=make_plan(), rate_port=FakeRatePort())


def test_top_level_picks_highest_rate_with_three_individual_passes() -> None:
    def behavior(request: RateTrialRequest) -> object:
        good = passing_rate_trial(request.target_rate_hz)
        if request.target_rate_hz != 200 or request.trial_number != 2:
            return good
        weak = RateQualificationEvidence(200, 170, 0.005, 0.0, 180, 0.005, 0.01)
        return RateTrialCompleted(
            (AxisRateEvidence(MotionAxis.PAN, weak), good.axis_evidence[1]),
            good.motion_evidence,
            good.successful_writes_per_segment,
            good.captured_reference,
        )

    sut, _, candidate_port = make_coordinator(rate_behavior=behavior)
    result = sut.run()

    assert result.rate_levels[1].verdict is RateLevelVerdict.FAILED
    assert result.selected_update_rate_hz == 500
    assert candidate_port.calls


def test_encoder_feedback_shortfall_stops_upgrade_and_search() -> None:
    def behavior(request: RateTrialRequest) -> object:
        good = passing_rate_trial(100)
        missing = RateQualificationEvidence(100, 95, 0.01, 0.0, None, None, None)
        return RateTrialCompleted(
            (AxisRateEvidence(MotionAxis.PAN, missing), good.axis_evidence[1]),
            good.motion_evidence,
            good.successful_writes_per_segment,
            good.captured_reference,
        )

    sut, rate_port, candidate_port = make_coordinator(rate_behavior=behavior)
    result = sut.run()

    assert result.outcome is StudyOutcome.INSUFFICIENT_FEEDBACK
    assert [call.target_rate_hz for call in rate_port.calls] == [100]
    assert candidate_port.calls == []


def test_top_level_bisects_motion_failure_then_repeats_best_candidate() -> None:
    def behavior(request: MotionCandidateRequest) -> object:
        if request.purpose is CandidatePurpose.REPRODUCIBILITY:
            return passing_candidate()
        return passing_candidate() if request.t_ref_seconds >= 7.0 else tracking_failure()

    sut, _, candidate_port = make_coordinator(candidate_behavior=behavior)
    result = sut.run()

    assert [call.t_ref_seconds for call in candidate_port.calls] == pytest.approx([8.0, 6.4, 7.2, 6.8, 7.2, 7.2, 7.2])
    assert result.outcome is StudyOutcome.FASTEST_REPRODUCIBLE_T_REF
    assert result.fastest_reproducible_t_ref_seconds == pytest.approx(7.2)


def test_floor_crossing_runs_floor_and_reports_only_within_that_floor() -> None:
    sut, rate_port, candidate_port = make_coordinator(plan=make_plan(0.015))
    result = sut.run()

    assert [call.target_rate_hz for call in rate_port.calls] == [500] * 3
    assert [call.t_ref_seconds for call in candidate_port.calls] == pytest.approx([0.024, 0.02, 0.02, 0.02, 0.02])
    assert result.outcome is StudyOutcome.FASTEST_WITHIN_TESTED_FLOOR
    assert result.fastest_reproducible_t_ref_seconds is None
    assert result.best_reproducible_t_ref_seconds == pytest.approx(0.02)


def test_candidate_cancel_or_failure_never_promotes_an_earlier_pass() -> None:
    for port_result, expected in (
        (MotionCandidateCancelled("cancelled"), StudyOutcome.CANCELLED),
        (MotionCandidateFailed("driver failure"), StudyOutcome.FAILED),
    ):

        def behavior(request: MotionCandidateRequest) -> object:
            return passing_candidate() if request.t_ref_seconds == 8.0 else port_result

        sut, _, _ = make_coordinator(candidate_behavior=behavior)
        result = sut.run()
        assert result.outcome is expected
        assert result.best_reproducible_t_ref_seconds is None
        if isinstance(port_result, MotionCandidateCancelled):
            attempts = (*result.candidate_attempts, *result.reproducibility_attempts)
            assert any(attempt.verdict.value == "cancelled" for attempt in attempts)


def test_failed_final_repeat_prevents_reproducibility_claim() -> None:
    def behavior(request: MotionCandidateRequest) -> object:
        if request.purpose is CandidatePurpose.REPRODUCIBILITY and request.ordinal == 11:
            return tracking_failure()
        return passing_candidate()

    sut, _, candidate_port = make_coordinator(candidate_behavior=behavior)
    result = sut.run()

    assert len([call for call in candidate_port.calls if call.purpose is CandidatePurpose.REPRODUCIBILITY]) == 3
    assert result.outcome is StudyOutcome.REPRODUCIBILITY_FAILED
    assert result.best_reproducible_t_ref_seconds is None


def test_invalid_planner_segment_fractions_fail_before_any_port_call() -> None:
    sut, rate_port, candidate_port = make_coordinator(plan=make_plan(fractions=(0.3, 0.3)))

    with pytest.raises(ValueError, match="normalized"):
        sut.run()

    assert rate_port.calls == []
    assert candidate_port.calls == []
