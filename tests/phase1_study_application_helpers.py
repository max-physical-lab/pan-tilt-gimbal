from __future__ import annotations

from collections.abc import Callable, Mapping
import json

from gimbalctl.encoder_feedback import EncoderAxisSampleWindow
from gimbalctl.phase1_study_application import Phase1StudyApplication
from gimbalctl.phase1_study_coordinator_contracts import (
    AxisRateEvidence,
    MotionCandidateCompleted,
    MotionCandidateRequest,
    Phase1StudyPlan,
    RateTrialCompleted,
    RateTrialRequest,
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


class EmptyFeedback:
    axis_to_node = {1: 1, 2: 2}

    def samples_since_sequences(
        self,
        after_sequence_by_axis: Mapping[int, int],
    ) -> tuple[EncoderAxisSampleWindow, ...]:
        return tuple(
            EncoderAxisSampleWindow(
                axis=axis,
                node_id=node,
                after_sequence=after_sequence_by_axis[axis],
                oldest_sequence=None,
                latest_sequence=0,
                ring_overwrites=0,
                missing_sequences=0,
                samples=(),
            )
            for axis, node in self.axis_to_node.items()
        )


class FakeRatePort:
    def __init__(
        self,
        behavior: Callable[[RateTrialRequest], object] | None = None,
        cancel_behavior: Callable[[], None] | None = None,
    ) -> None:
        self.behavior = behavior
        self.cancel_behavior = cancel_behavior
        self.calls: list[RateTrialRequest] = []
        self.operations: list[_FakeOperation] = []

    def start_rate_trial(self, request: RateTrialRequest):
        self.calls.append(request)
        operation = _FakeOperation(
            lambda: self.behavior(request) if self.behavior else passing_rate_trial(request.target_rate_hz),
            self.cancel_behavior,
        )
        self.operations.append(operation)
        return operation


class FakeCandidatePort:
    def __init__(
        self,
        behavior: Callable[[MotionCandidateRequest], object] | None = None,
        cancel_behavior: Callable[[], None] | None = None,
    ) -> None:
        self.behavior = behavior
        self.cancel_behavior = cancel_behavior
        self.calls: list[MotionCandidateRequest] = []

    def start_candidate(self, request: MotionCandidateRequest):
        self.calls.append(request)
        return _FakeOperation(
            lambda: self.behavior(request) if self.behavior else passing_candidate(), self.cancel_behavior
        )


class _FakeOperation:
    def __init__(self, wait_behavior: Callable[[], object], cancel_behavior: Callable[[], None] | None) -> None:
        self._wait_behavior = wait_behavior
        self._cancel_behavior = cancel_behavior
        self.cancel_calls = 0

    def wait(self):
        return self._wait_behavior()

    def cancel(self):
        self.cancel_calls += 1
        if self._cancel_behavior is not None:
            self._cancel_behavior()


def _rate_evidence(rate: int) -> RateQualificationEvidence:
    return RateQualificationEvidence(rate, rate * 0.95, 1 / rate, 0.0, rate * 0.9, 1 / rate, 2 / rate)


def _motion_evidence() -> MotionAcceptanceEvidence:
    samples = tuple(EndpointSample(i, i * 0.1, 0.1, 0.1, 0.1, True) for i in (1, 2, 3))
    return MotionAcceptanceEvidence(
        True,
        0,
        tuple(EndpointAxisEvidence(axis, 10, 0.5, samples) for axis in (MotionAxis.PAN, MotionAxis.TILT)),
    )


def passing_rate_trial(rate: int) -> RateTrialCompleted:
    evidence = _rate_evidence(rate)
    return RateTrialCompleted(
        tuple(AxisRateEvidence(axis, evidence) for axis in (MotionAxis.PAN, MotionAxis.TILT)),
        _motion_evidence(),
        (6, 7),
        captured_reference(),
    )


def passing_candidate() -> MotionCandidateCompleted:
    evidence = _rate_evidence(500)
    return MotionCandidateCompleted(
        _motion_evidence(),
        (8, 9),
        captured_reference(),
        tuple(AxisRateEvidence(axis, evidence) for axis in (MotionAxis.PAN, MotionAxis.TILT)),
    )


def _application(
    tmp_path,
    *,
    rate_port=None,
    candidate_port=None,
    cleanup: Callable[[], bool] = lambda: True,
    cancel_active=None,
    session_id="phase1-application-test",
    archive_root=None,
    stage=StudyStage.RATE_AND_T_REF_SEARCH,
) -> Phase1StudyApplication:
    feedback_source = EmptyFeedback()
    return Phase1StudyApplication(
        plan=Phase1StudyPlan(
            5.0, 3.141592653589793, (0.5, 0.5), study_path(), stage=stage
        ),
        rate_port=rate_port or FakeRatePort(),
        candidate_port=(candidate_port if stage is StudyStage.RATE_QUALIFICATION_ONLY else candidate_port or FakeCandidatePort()),
        archive_root=archive_root or tmp_path,
        session_id=session_id,
        current_feedback=lambda: feedback_source,
        cleanup_confirmed=cleanup,
        cancel_active=cancel_active,
    )


def _read_events(directory) -> list[dict[str, object]]:
    return [json.loads(line) for line in (directory / "events.jsonl").read_text().splitlines()]
