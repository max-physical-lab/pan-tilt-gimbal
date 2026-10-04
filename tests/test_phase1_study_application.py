from __future__ import annotations

from collections.abc import Callable, Mapping
import json
import threading

import pytest

from gimbalctl.encoder_feedback import EncoderAxisSampleWindow
from gimbalctl.phase1_study_application import (
    Phase1StudyApplication,
    Phase1StudySessionState,
)
from gimbalctl.phase1_study_coordinator_contracts import (
    AxisRateEvidence,
    MotionCandidateCompleted,
    MotionCandidateRequest,
    Phase1StudyPlan,
    RateTrialCompleted,
    RateTrialRequest,
)
from gimbalctl.phase1_study_motion_acceptance import (
    EndpointAxisEvidence,
    EndpointSample,
    MotionAcceptanceEvidence,
    MotionAxis,
)
from gimbalctl.phase1_study_rate_qualification import RateQualificationEvidence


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
    def __init__(self, behavior: Callable[[RateTrialRequest], object] | None = None) -> None:
        self.behavior = behavior
        self.calls: list[RateTrialRequest] = []

    def run_rate_trial(self, request: RateTrialRequest):
        self.calls.append(request)
        return self.behavior(request) if self.behavior else passing_rate_trial(request.target_rate_hz)


class FakeCandidatePort:
    def __init__(self, behavior: Callable[[MotionCandidateRequest], object] | None = None) -> None:
        self.behavior = behavior
        self.calls: list[MotionCandidateRequest] = []

    def run_candidate(self, request: MotionCandidateRequest):
        self.calls.append(request)
        return self.behavior(request) if self.behavior else passing_candidate()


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
    )


def passing_candidate() -> MotionCandidateCompleted:
    evidence = _rate_evidence(500)
    return MotionCandidateCompleted(
        _motion_evidence(),
        (8, 9),
        tuple(AxisRateEvidence(axis, evidence) for axis in (MotionAxis.PAN, MotionAxis.TILT)),
    )


def _application(
    tmp_path,
    *,
    rate_port=None,
    candidate_port=None,
    cleanup: Callable[[], bool] = lambda: True,
    cancel_active=None,
) -> Phase1StudyApplication:
    feedback_source = EmptyFeedback()
    return Phase1StudyApplication(
        plan=Phase1StudyPlan(5.0, 3.141592653589793, (0.5, 0.5)),
        rate_port=rate_port or FakeRatePort(),
        candidate_port=candidate_port or FakeCandidatePort(),
        archive_root=tmp_path,
        session_id="phase1-application-test",
        current_feedback=lambda: feedback_source,
        cleanup_confirmed=cleanup,
        cancel_active=cancel_active,
    )


def _read_events(directory) -> list[dict[str, object]]:
    return [json.loads(line) for line in (directory / "events.jsonl").read_text().splitlines()]


def test_complete_session_persists_trial_verdicts_writes_and_matching_manifest(tmp_path) -> None:
    rate_port = FakeRatePort()
    candidate_port = FakeCandidatePort()
    app = _application(tmp_path, rate_port=rate_port, candidate_port=candidate_port)

    assert app.status().state is Phase1StudySessionState.CREATED
    started = app.start()
    assert started.state in {
        Phase1StudySessionState.RUNNING,
        Phase1StudySessionState.FINALIZING,
        Phase1StudySessionState.COMPLETED,
    }
    done = app.wait(10)

    assert done.state is Phase1StudySessionState.COMPLETED
    assert done.result is not None
    assert done.result.outcome.value == "candidate_limit_reached"
    assert len(rate_port.calls) == 9
    assert len(candidate_port.calls) == 12
    assert done.rate_trials_started == len(rate_port.calls)
    assert done.candidate_runs_started == len(candidate_port.calls)
    assert done.current_rate_trial is None
    assert done.current_candidate is None
    assert done.finalization is not None and done.finalization.complete
    assert done.finalization.manifest is not None
    assert done.finalization.manifest["state"] == "complete"

    archive_dir = done.archive_directory
    assert archive_dir is not None
    events = _read_events(archive_dir)
    rate_rows = [row["data"] for row in events if row["name"] == "rate_trial_assessed"]
    candidate_rows = [row["data"] for row in events if row["name"] == "candidate_attempt_assessed"]
    finished = next(row["data"] for row in events if row["name"] == "study_session_finished")
    assert len(rate_rows) == 9
    assert len(candidate_rows) == 12
    assert all(row["verdict"] == "passed" for row in rate_rows + candidate_rows)
    assert all(row["successful_writes_per_segment"] == [6, 7] for row in rate_rows)
    assert all(row["successful_writes_per_segment"] == [8, 9] for row in candidate_rows)
    assert all(len(row["assessment"]["successful_writes_per_segment"]) == 2 for row in rate_rows)
    expected_rate_verdicts = [trial.verdict.value for level in done.result.rate_levels for trial in level.trials]
    expected_candidate_verdicts = [
        attempt.verdict.value for attempt in (*done.result.candidate_attempts, *done.result.reproducibility_attempts)
    ]
    assert [row["verdict"] for row in rate_rows] == expected_rate_verdicts
    assert [row["verdict"] for row in candidate_rows] == expected_candidate_verdicts
    assert finished["outcome"] == done.result.outcome.value
    manifest = json.loads((archive_dir / "manifest.json").read_text())
    assert manifest["records"]["written"] == len(events)
    assert manifest["records"]["accepted"] == len(events)
    assert manifest["records"]["written_by_kind"]["event"] == len(events)
    assert manifest["records"]["written_by_kind"]["sample"] == 0


def test_cancel_stops_next_port_call_and_seals_partial_archive(tmp_path) -> None:
    entered = threading.Event()
    release = threading.Event()

    def first_trial(request: RateTrialRequest):
        entered.set()
        assert release.wait(3)
        return passing_rate_trial(request.target_rate_hz)

    active_cancellations = []
    rate_port = FakeRatePort(first_trial)
    app = _application(
        tmp_path,
        rate_port=rate_port,
        cancel_active=lambda: active_cancellations.append(True),
    )
    app.start()
    assert entered.wait(3)
    running = app.status()
    assert running.current_rate_trial == rate_port.calls[0]
    assert running.rate_trials_started == 1
    cancelling = app.cancel()
    assert cancelling.state is Phase1StudySessionState.CANCELLING
    release.set()
    done = app.wait(10)

    assert active_cancellations == [True]
    assert done.state is Phase1StudySessionState.CANCELLED
    assert done.result is not None and done.result.outcome.value == "cancelled"
    assert done.finalization is not None and done.finalization.sealed
    assert not done.finalization.complete
    assert done.finalization.manifest is not None
    assert done.finalization.manifest["state"] == "partial"


def test_unconfirmed_cleanup_keeps_archive_unsealed_for_retry(tmp_path) -> None:
    cleanup_results = [False, True]
    app = _application(tmp_path, cleanup=lambda: cleanup_results.pop(0))
    app.start()
    pending = app.wait(10)

    assert pending.state is Phase1StudySessionState.FINALIZATION_PENDING
    assert pending.evidence is not None and not pending.evidence.archive_finalized
    assert pending.finalization is None

    done = app.retry_finalization()
    assert done.state is Phase1StudySessionState.COMPLETED
    assert done.finalization is not None and done.finalization.complete


def test_terminal_port_failure_is_retained_in_partial_archive(tmp_path) -> None:
    def broken_trial(request: RateTrialRequest):
        raise OSError("fake controller port failure")

    app = _application(tmp_path, rate_port=FakeRatePort(broken_trial))
    app.start()
    done = app.wait(10)

    assert done.state is Phase1StudySessionState.FAILED
    assert done.result is not None and done.result.outcome.value == "failed"
    assert done.finalization is not None and done.finalization.sealed
    assert done.finalization.manifest is not None
    assert done.finalization.manifest["state"] == "partial"
    assert done.archive_directory is not None
    finished = next(
        event["data"] for event in _read_events(done.archive_directory) if event["name"] == "study_session_finished"
    )
    assert "fake controller port failure" in finished["reason"]


def test_session_cannot_be_started_twice(tmp_path) -> None:
    app = _application(tmp_path)
    app.start()
    app.wait(10)
    with pytest.raises(RuntimeError, match="only start once"):
        app.start()
