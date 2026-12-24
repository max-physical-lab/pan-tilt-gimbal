from __future__ import annotations

import json
import threading

import pytest

from gimbalctl.phase1.application import Phase1StudySessionState
from gimbalctl.phase1.coordinator_contracts import (
    RateTrialCancelled,
    RateTrialFailed,
    RateTrialRequest,
    StudyOutcome,
    StudyStage,
)
from phase1_study_application_helpers import (
    FakeCandidatePort,
    FakeRatePort,
    _application,
    _read_events,
)
from waiting import LONGER_THAN_A_STOP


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
    done = app.wait(LONGER_THAN_A_STOP)

    assert done.state is Phase1StudySessionState.COMPLETED
    assert done.result is not None
    assert done.result.outcome.value == "candidate_limit_reached"
    assert len(rate_port.calls) == 9
    assert len(candidate_port.calls) == 12
    session_path = rate_port.calls[0].path
    assert all(request.path is session_path for request in rate_port.calls)
    assert all(request.path is session_path for request in candidate_port.calls)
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
    started_event = next(row["data"] for row in events if row["name"] == "study_session_started")
    assert started_event["schema"] == "phase1.study_session_started.v3"
    assert started_event["stage"] == StudyStage.RATE_AND_T_REF_SEARCH.value
    assert started_event["path"]["waypoints"] == [{"pan_degrees": 0.0, "tilt_degrees": 180.0}]
    assert started_event["path"]["operator_torque_release_canary_acknowledged_at_utc"] == (
        "2026-10-04T00:00:00+00:00"
    )
    assert started_event["path"]["operator_torque_release_canary_acknowledged"] is True
    assert rate_rows[0]["captured_reference_0x31"] == {
        "pan_0x31_coordinate_counts": 0,
        "tilt_0x31_coordinate_counts": 0,
        "captured_at_monotonic_seconds": 1.0,
        "captured_at_utc": "2026-10-04T00:00:01+00:00",
    }
    assert candidate_rows[0]["captured_reference_0x31"] == rate_rows[0]["captured_reference_0x31"]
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


def test_rate_only_session_uses_same_archive_and_lifecycle_without_candidate_port(tmp_path) -> None:
    rate_port = FakeRatePort()
    app = _application(tmp_path, rate_port=rate_port, stage=StudyStage.RATE_QUALIFICATION_ONLY)

    app.start()
    done = app.wait(LONGER_THAN_A_STOP)

    assert done.state is Phase1StudySessionState.COMPLETED
    assert done.result is not None
    assert done.result.outcome is StudyOutcome.RATE_QUALIFICATION_COMPLETED
    assert done.result.selected_update_rate_hz == 500
    assert len(rate_port.calls) == 9
    assert done.candidate_runs_started == 0
    assert done.finalization is not None and done.finalization.complete
    events = _read_events(done.archive_directory)
    started_event = next(row["data"] for row in events if row["name"] == "study_session_started")
    assert started_event["schema"] == "phase1.study_session_started.v3"
    assert started_event["stage"] == StudyStage.RATE_QUALIFICATION_ONLY.value
    assert sum(row["name"] == "rate_trial_assessed" for row in events) == 9
    assert not any("candidate" in row["name"] for row in events)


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
    done = app.wait(LONGER_THAN_A_STOP)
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
    from gimbalctl.phase1.evidence.session import Phase1StudyEvidenceSession

    calls = []

    def unhealthy(_self):
        raise RuntimeError("injected capture gap")

    monkeypatch.setattr(Phase1StudyEvidenceSession, "assert_healthy", unhealthy)
    port = FakeRatePort(lambda request: calls.append(request))
    app = _application(tmp_path, rate_port=port)
    app.start()
    done = app.wait(LONGER_THAN_A_STOP)
    assert calls == []
    assert port.calls == []
    assert done.archive_directory is not None
    events = _read_events(done.archive_directory)
    skipped = next(row["data"] for row in events if row["name"] == "rate_trial_not_dispatched")
    assert skipped["target_rate_hz"] == 100 and skipped["trial_number"] == 1
    assert skipped["status"] == "failed"
    assert "injected capture gap" in skipped["reason"]


def test_unhealthy_capture_blocks_candidate_dispatch(tmp_path, monkeypatch) -> None:
    from gimbalctl.phase1.evidence.session import Phase1StudyEvidenceSession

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
    done = app.wait(LONGER_THAN_A_STOP)
    assert len(rate_port.calls) == 9
    assert candidate_port.calls == []
    events = _read_events(done.archive_directory)
    skipped = next(row["data"] for row in events if row["name"] == "candidate_not_dispatched")
    assert skipped["ordinal"] == 1 and skipped["status"] == "failed"
    assert "candidate capture gap" in skipped["reason"]


def test_candidate_cancellation_partial_write_counts_are_archived(tmp_path) -> None:
    from gimbalctl.phase1.coordinator_contracts import MotionCandidateCancelled

    app = _application(
        tmp_path,
        candidate_port=FakeCandidatePort(lambda _request: MotionCandidateCancelled("stopped", (2, 1))),
    )
    app.start()
    done = app.wait(LONGER_THAN_A_STOP)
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


def test_unconfirmed_cleanup_keeps_archive_unsealed_for_retry(tmp_path) -> None:
    cleanup_results = [False, True]
    app = _application(tmp_path, cleanup=lambda: cleanup_results.pop(0))
    app.start()
    pending = app.wait(LONGER_THAN_A_STOP)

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
    done = app.wait(LONGER_THAN_A_STOP)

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
    app.wait(LONGER_THAN_A_STOP)
    with pytest.raises(RuntimeError, match="only start once"):
        app.start()
