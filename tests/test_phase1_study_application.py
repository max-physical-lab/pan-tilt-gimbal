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
    RateTrialCancelled,
    RateTrialFailed,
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
    session_id="phase1-application-test",
    archive_root=None,
) -> Phase1StudyApplication:
    feedback_source = EmptyFeedback()
    return Phase1StudyApplication(
        plan=Phase1StudyPlan(5.0, 3.141592653589793, (0.5, 0.5)),
        rate_port=rate_port or FakeRatePort(),
        candidate_port=candidate_port or FakeCandidatePort(),
        archive_root=archive_root or tmp_path,
        session_id=session_id,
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
    assert all(row["data"]["schema"].startswith("phase1.") for row in events)


def test_cancel_stops_next_port_call_and_seals_partial_archive(tmp_path) -> None:
    entered = threading.Event()
    release = threading.Event()
    delegate_returned = threading.Event()

    def first_trial(request: RateTrialRequest):
        entered.set()
        assert release.wait(3)
        delegate_returned.set()
        return RateTrialCancelled("interrupted by active cancel", (2, 1))

    active_cancellations = []
    rate_port = FakeRatePort(first_trial, cancel_behavior=release.set)

    def interrupt_active():
        assert not delegate_returned.is_set()
        active_cancellations.append(True)
        release.set()

    app = _application(
        tmp_path,
        rate_port=rate_port,
        cancel_active=interrupt_active,
    )
    app.start()
    assert entered.wait(3)
    running = app.status()
    assert running.current_rate_trial == rate_port.calls[0]
    assert running.rate_trials_started == 1
    cancel_done = threading.Event()
    cancel_results = []
    cancel_thread = threading.Thread(target=lambda: (cancel_results.append(app.cancel()), cancel_done.set()))
    cancel_thread.start()
    assert cancel_done.wait(3)
    cancel_thread.join(3)
    cancelling = cancel_results[0]
    assert cancelling.state is Phase1StudySessionState.CANCELLING
    done = app.wait(10)

    assert active_cancellations == [True]
    assert len(rate_port.calls) == 1
    assert done.state is Phase1StudySessionState.CANCELLED
    assert done.result is not None and done.result.outcome.value == "cancelled"
    assert done.finalization is not None and done.finalization.sealed
    assert not done.finalization.complete
    assert done.finalization.manifest is not None
    assert done.finalization.manifest["state"] == "partial"
    events = _read_events(done.archive_directory)
    terminal = next(row["data"] for row in events if row["name"] == "rate_trial_port_finished")
    assert terminal["target_rate_hz"] == 100
    assert terminal["trial_number"] == 1
    assert terminal["successful_writes_per_segment"] == [2, 1]


@pytest.mark.parametrize(
    ("port_result", "status"),
    [
        (RateTrialCancelled("operator cancelled", (2, 3)), "cancelled"),
        (RateTrialFailed("controller fault", (1, 4)), "failed"),
    ],
)
def test_interrupted_rate_trial_provenance_and_partial_writes_are_archived(tmp_path, port_result, status) -> None:
    app = _application(tmp_path, rate_port=FakeRatePort(lambda _request: port_result))
    app.start()
    done = app.wait(10)
    assert done.archive_directory is not None
    events = _read_events(done.archive_directory)
    started = next(row["data"] for row in events if row["name"] == "rate_trial_started")
    terminal = next(row["data"] for row in events if row["name"] == "rate_trial_port_finished")
    assert started["session_id"] == done.session_id
    assert started["target_rate_hz"] == terminal["target_rate_hz"] == 100
    assert started["trial_number"] == terminal["trial_number"] == 1
    assert terminal["status"] == status
    assert terminal["successful_writes_per_segment"] == list(port_result.successful_writes_per_segment)


def test_unhealthy_capture_blocks_rate_dispatch_and_archives_request(tmp_path, monkeypatch) -> None:
    from gimbalctl.phase1_study_evidence_session import Phase1StudyEvidenceSession

    calls = []

    def unhealthy(_self):
        raise RuntimeError("injected capture gap")

    monkeypatch.setattr(Phase1StudyEvidenceSession, "assert_healthy", unhealthy)
    port = FakeRatePort(lambda request: calls.append(request))
    app = _application(tmp_path, rate_port=port)
    app.start()
    done = app.wait(10)
    assert calls == []
    assert port.calls == []
    assert done.archive_directory is not None
    events = _read_events(done.archive_directory)
    skipped = next(row["data"] for row in events if row["name"] == "rate_trial_not_dispatched")
    assert skipped["target_rate_hz"] == 100 and skipped["trial_number"] == 1
    assert skipped["status"] == "failed"
    assert "injected capture gap" in skipped["reason"]


def test_unhealthy_capture_blocks_candidate_dispatch(tmp_path, monkeypatch) -> None:
    from gimbalctl.phase1_study_evidence_session import Phase1StudyEvidenceSession

    calls = 0

    def unhealthy_on_candidate(_self):
        nonlocal calls
        calls += 1
        if calls == 10:  # nine rate trials, then the first candidate boundary
            raise RuntimeError("candidate capture gap")

    monkeypatch.setattr(Phase1StudyEvidenceSession, "assert_healthy", unhealthy_on_candidate)
    rate_port = FakeRatePort()
    candidate_port = FakeCandidatePort()
    app = _application(tmp_path, rate_port=rate_port, candidate_port=candidate_port)
    app.start()
    done = app.wait(10)
    assert len(rate_port.calls) == 9
    assert candidate_port.calls == []
    events = _read_events(done.archive_directory)
    skipped = next(row["data"] for row in events if row["name"] == "candidate_not_dispatched")
    assert skipped["ordinal"] == 1 and skipped["status"] == "failed"
    assert "candidate capture gap" in skipped["reason"]


def test_candidate_cancellation_partial_write_counts_are_archived(tmp_path) -> None:
    from gimbalctl.phase1_study_coordinator_contracts import MotionCandidateCancelled

    app = _application(
        tmp_path,
        candidate_port=FakeCandidatePort(lambda _request: MotionCandidateCancelled("stopped", (2, 1))),
    )
    app.start()
    done = app.wait(10)
    rows = [row["data"] for row in _read_events(done.archive_directory) if row["name"] == "candidate_attempt_assessed"]
    assert rows[0]["verdict"] == "cancelled"
    assert rows[0]["successful_writes_per_segment"] == [2, 1]


@pytest.mark.parametrize("root_kind", ["duplicate", "unwritable"])
def test_archive_creation_failure_is_terminal_without_pending_finalization(tmp_path, root_kind) -> None:
    if root_kind == "duplicate":
        session_id = "already-used"
        existing = tmp_path / "encoder-evidence" / session_id
        existing.mkdir(parents=True)
        marker = existing / "keep.txt"
        marker.write_text("original archive")
        archive_root = tmp_path
    else:
        session_id = "invalid-root"
        archive_root = tmp_path / "regular-file"
        archive_root.write_text("not a directory")
        marker = archive_root
    app = _application(tmp_path, archive_root=archive_root, session_id=session_id)
    result = app.start()
    assert result.state is Phase1StudySessionState.FAILED
    assert result.archive_directory is None
    assert result.finalization is None
    assert not result.worker_running
    assert marker.exists()


def test_worker_thread_start_failure_finalizes_partial_archive(tmp_path, monkeypatch) -> None:
    original_start = threading.Thread.start

    def fail_study_worker(thread):
        if thread.name.startswith("phase1-study-"):
            raise RuntimeError("injected worker start failure")
        return original_start(thread)

    monkeypatch.setattr(threading.Thread, "start", fail_study_worker)
    app = _application(tmp_path)
    done = app.start()
    assert done.state is Phase1StudySessionState.FAILED
    assert done.archive_directory is not None
    assert done.finalization is not None and done.finalization.sealed
    assert done.finalization.manifest["state"] == "partial"


def test_cancel_callback_failure_wins_terminal_outcome_and_archive(tmp_path) -> None:
    entered = threading.Event()
    release = threading.Event()
    delegate_returned = threading.Event()

    def first_trial(request):
        entered.set()
        assert release.wait(3)
        delegate_returned.set()
        return passing_rate_trial(request.target_rate_hz)

    def fail_cancel():
        assert not delegate_returned.is_set()
        release.set()
        raise OSError("stop request failed")

    app = _application(
        tmp_path,
        rate_port=FakeRatePort(first_trial, cancel_behavior=release.set),
        cancel_active=fail_cancel,
    )
    app.start()
    assert entered.wait(3)
    cancel_thread = threading.Thread(target=app.cancel)
    cancel_thread.start()
    cancel_thread.join(3)
    done = app.wait(10)
    assert done.state is Phase1StudySessionState.FAILED
    assert done.result is not None and done.result.outcome.value == "failed"
    assert "stop request failed" in done.result.reason
    assert done.archive_directory is not None
    finished = next(
        row["data"] for row in _read_events(done.archive_directory) if row["name"] == "study_session_finished"
    )
    assert finished["outcome"] == "failed"
    assert done.finalization is not None and done.finalization.manifest["state"] == "partial"


def test_cancel_during_operation_admission_interrupts_registered_handle(tmp_path) -> None:
    on_start_entered = threading.Event()
    release_on_start = threading.Event()
    start_entered = threading.Event()
    wait_entered = threading.Event()
    interrupted = threading.Event()
    operations = []

    class AdmissionPort:
        def start_rate_trial(self, request):
            start_entered.set()

            def wait_for_result():
                wait_entered.set()
                assert interrupted.wait(3)
                return RateTrialCancelled("handle interrupted", (1, 0))

            operation = _FakeOperation(wait_for_result, interrupted.set)
            operations.append(operation)
            return operation

    app = _application(tmp_path, rate_port=AdmissionPort())
    registered = app._rate_port._on_start

    def pause_after_registration(request):
        registered(request)
        on_start_entered.set()
        assert release_on_start.wait(3)

    app._rate_port._on_start = pause_after_registration
    app.start()
    assert on_start_entered.wait(3)

    cancel_started = threading.Event()
    cancel_done = threading.Event()
    cancel_thread = threading.Thread(target=lambda: (cancel_started.set(), app.cancel(), cancel_done.set()))
    cancel_thread.start()
    assert cancel_started.wait(3)
    assert not cancel_done.wait(0.05)

    # Cancellation cannot slip between registration and delegate admission.
    # Releasing on_start admits the delegate and registers its handle under
    # the same gate; cancel then interrupts that exact handle.
    release_on_start.set()
    assert start_entered.wait(3)
    assert wait_entered.wait(3)
    assert cancel_done.wait(3)
    cancel_thread.join(3)
    done = app.wait(10)

    assert operations[0].cancel_calls == 1
    assert done.state is Phase1StudySessionState.CANCELLED
    assert done.archive_directory is not None
    assert len([row for row in _read_events(done.archive_directory) if row["name"] == "rate_trial_started"]) == 1


def test_overlapping_cancel_calls_interrupt_once_and_share_callback_completion(tmp_path) -> None:
    entered = threading.Event()
    release_cancel = threading.Event()
    callback_entered = threading.Event()
    wait_for_interrupt = threading.Event()

    def make_port_result(request):
        entered.set()
        assert wait_for_interrupt.wait(3)
        return RateTrialCancelled("cancelled", (1, 1))

    def delayed_interrupt():
        callback_entered.set()
        assert release_cancel.wait(3)
        wait_for_interrupt.set()

    port = FakeRatePort(make_port_result, cancel_behavior=delayed_interrupt)
    app = _application(tmp_path, rate_port=port)
    app.start()
    assert entered.wait(3)

    first_done = threading.Event()
    second_entered = threading.Event()
    second_done = threading.Event()
    first = threading.Thread(target=lambda: (app.cancel(), first_done.set()))
    second = threading.Thread(target=lambda: (second_entered.set(), app.cancel(), second_done.set()))
    first.start()
    assert callback_entered.wait(3)
    second.start()
    assert second_entered.wait(3)
    assert not second_done.wait(0.05)
    assert not first_done.is_set()
    assert len(port.calls) == 1

    release_cancel.set()
    assert first_done.wait(3)
    assert second_done.wait(3)
    first.join(3)
    second.join(3)
    done = app.wait(10)
    assert done.state is Phase1StudySessionState.CANCELLED
    # The fake handle receives one cancel even though two callers overlap.
    # FakeRatePort retains the returned handle for this assertion.
    assert port.operations[0].cancel_calls == 1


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
