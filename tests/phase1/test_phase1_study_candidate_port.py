from __future__ import annotations

from dataclasses import replace
import json
from types import SimpleNamespace
import threading
import time

import pytest

from gimbalctl.can.owner_control import CanOwnerBinding
from gimbalctl.phase1.coordinator_contracts import (
    CandidatePurpose,
    MotionCandidateCancelled,
    MotionCandidateCompleted,
    MotionCandidateFailed,
    MotionCandidateRequest,
    Phase1StudyPlan,
    RateTrialCancelled,
    RateTrialFailed,
    StudyStage,
)
from gimbalctl.phase1.application import Phase1StudyApplication
from gimbalctl.phase1.path import PanTiltWaypoint, Phase1StudyPath
from gimbalctl.phase1.session_ports import MotionCandidateOperationPort
from phase1_api.study_candidate_port import Phase1StudyCandidatePort
from phase1_study_application_helpers import EmptyFeedback, FakeRatePort, passing_rate_trial
from phase1_study_contract_helpers import captured_reference, study_path
from waiting import LONGER_THAN_A_STOP, wait_until


class _Control:
    def __init__(self, *, current_owner: bool = True, curve_length: float = 7.25) -> None:
        self.current_owner = current_owner
        self.curve_length = curve_length
        self.owner_checks: list[str] = []
        self.planner_calls: list[list[dict[int, float]]] = []

    def owner_is_current(self, owner_id: str) -> bool:
        self.owner_checks.append(owner_id)
        return self.current_owner

    def planner_path_metrics(self, waypoints: list[dict[int, float]]) -> SimpleNamespace:
        self.planner_calls.append(waypoints)
        return SimpleNamespace(curve_length_radians=self.curve_length)


def _request(path: Phase1StudyPath | None = None) -> MotionCandidateRequest:
    return MotionCandidateRequest(
        update_rate_hz=500,
        t_ref_seconds=0.75,
        purpose=CandidatePurpose.BINARY_REFINEMENT,
        ordinal=4,
        path=path or study_path(),
    )


def test_candidate_adapter_uses_runtime_path_metrics_and_existing_study_binding(monkeypatch) -> None:
    path = study_path()
    control = _Control(curve_length=8.125)
    binding = CanOwnerBinding("owner-1", {1: "auto_return", 2: "poll"})
    created: list[tuple[object, ...]] = []
    trial_operation = SimpleNamespace(wait=lambda: passing_rate_trial(500), cancel=lambda: None)

    def create_operation(*args):
        created.append(args)
        return trial_operation

    monkeypatch.setattr("phase1_api.study_candidate_port.Phase1RateTrialOperation", create_operation)
    port = Phase1StudyCandidatePort(control, "study-session", binding, path)

    operation = port.start_candidate(_request(path))
    result = operation.wait()

    assert isinstance(result, MotionCandidateCompleted)
    assert result.successful_writes_per_segment == (6, 7)
    assert result.captured_reference == captured_reference()
    assert result.axis_rate_evidence == passing_rate_trial(500).axis_evidence
    assert control.owner_checks == ["owner-1"]
    assert control.planner_calls == [
        [{1: point.pan_degrees, 2: point.tilt_degrees} for point in path.round_trip_waypoints[1:]]
    ]
    assert len(created) == 1
    assert created[0][0] is control
    assert created[0][1:3] == ("study-session", "owner-1")
    request = created[0][3]
    assert request.target_rate_hz == 500
    assert request.t_ref_seconds == 0.75
    assert request.trial_number == 4
    assert request.path is path
    assert request.path_length_radians == 8.125
    assert created[0][4] == binding.encoder_sources_by_axis


def test_candidate_adapter_rejects_owner_loss_before_planning_or_operation(monkeypatch) -> None:
    control = _Control(current_owner=False)
    port = Phase1StudyCandidatePort(control, "study-session", CanOwnerBinding("stale-owner", {}), study_path())
    monkeypatch.setattr(
        "phase1_api.study_candidate_port.Phase1RateTrialOperation",
        lambda *_args: pytest.fail("must not construct a trial after owner loss"),
    )

    with pytest.raises(RuntimeError, match="no longer current"):
        port.start_candidate(_request())

    assert control.planner_calls == []
    assert control.owner_checks == ["stale-owner"]


def test_candidate_adapter_rejects_a_different_path_before_owner_access() -> None:
    control = _Control()
    port = Phase1StudyCandidatePort(control, "study-session", CanOwnerBinding("owner-1", {}), study_path())
    fixed_path = study_path()
    different_path = Phase1StudyPath(
        (PanTiltWaypoint(1.0, fixed_path.waypoints[0].tilt_degrees),),
        fixed_path.torque_release_canary,
    )

    with pytest.raises(ValueError, match="immutable study path"):
        port.start_candidate(_request(different_path))

    assert control.owner_checks == []
    assert control.planner_calls == []


@pytest.mark.parametrize(
    ("trial_result", "expected_type"),
    [
        (
            RateTrialCancelled(
                "cancelled", (2, 3), captured_reference(), {"1": {"f5_rows": []}}, {"1": {"confirmed": True}}
            ),
            MotionCandidateCancelled,
        ),
        (
            RateTrialFailed(
                "driver error", (1, 0), captured_reference(), {"2": {"f5_rows": []}}, {"2": {"confirmed": False}}
            ),
            MotionCandidateFailed,
        ),
    ],
)
def test_candidate_operation_maps_cancel_and_failure(trial_result, expected_type, monkeypatch) -> None:
    fake = SimpleNamespace(wait=lambda: trial_result, cancel=lambda: None)
    monkeypatch.setattr("phase1_api.study_candidate_port.Phase1RateTrialOperation", lambda *_: fake)
    port = Phase1StudyCandidatePort(_Control(), "study-session", CanOwnerBinding("owner-1", {}), study_path())

    result = port.start_candidate(_request()).wait()

    assert isinstance(result, expected_type)
    assert result.reason == trial_result.reason
    assert result.successful_writes_per_segment == trial_result.successful_writes_per_segment
    assert result.captured_reference == trial_result.captured_reference
    assert result.raw_trace_evidence_by_axis == trial_result.raw_trace_evidence_by_axis
    assert result.torque_release_evidence_by_axis == trial_result.torque_release_evidence_by_axis


def test_candidate_operation_cancel_delegates_to_the_same_rate_trial(monkeypatch) -> None:
    calls: list[str] = []
    fake = SimpleNamespace(wait=lambda: RateTrialCancelled("cancelled"), cancel=lambda: calls.append("cancel"))
    monkeypatch.setattr("phase1_api.study_candidate_port.Phase1RateTrialOperation", lambda *_: fake)
    port = Phase1StudyCandidatePort(_Control(), "study-session", CanOwnerBinding("owner-1", {}), study_path())

    port.start_candidate(_request()).cancel()

    assert calls == ["cancel"]


def test_candidate_operation_does_not_promote_incomplete_trial_to_completed(monkeypatch) -> None:
    incomplete = SimpleNamespace(
        motion_evidence=None,
        successful_writes_per_segment=(3, 4),
        captured_reference=captured_reference(),
    )
    # Use the real result type to exercise its optional evidence contract.
    from gimbalctl.phase1.coordinator_contracts import RateTrialCompleted

    fake = SimpleNamespace(wait=lambda: RateTrialCompleted((), **incomplete.__dict__), cancel=lambda: None)
    monkeypatch.setattr("phase1_api.study_candidate_port.Phase1RateTrialOperation", lambda *_: fake)
    port = Phase1StudyCandidatePort(_Control(), "study-session", CanOwnerBinding("owner-1", {}), study_path())

    result = port.start_candidate(_request()).wait()

    assert isinstance(result, MotionCandidateFailed)
    assert "lacks motion or per-segment" in result.reason


@pytest.mark.parametrize("candidate_status", ("completed", "failed", "cancelled", "raises"))
def test_application_archives_candidate_raw_evidence_and_cleans_once(
    tmp_path, monkeypatch, candidate_status: str
) -> None:
    path = study_path()
    control = _Control(curve_length=8.0)
    binding = CanOwnerBinding("owner-1", {1: "poll", 2: "poll"})
    rate_port = FakeRatePort()
    base_monotonic = time.monotonic() + 1.0
    raw = {
        str(axis): {
            "owner_instance_id": "owner-1",
            "path_id": "candidate-path",
            "reference_generation": axis,
            "encoder_source": "poll",
            "f5_rows": [{"write_completed_monotonic_seconds": base_monotonic}],
            "encoder_rows": [{"received_at_monotonic_seconds": base_monotonic + 0.1}],
            "speed_rows": [{"received_at_monotonic_seconds": base_monotonic + 0.2}],
            "feedback_cycles": [{"cycle_started_monotonic_ns": int((base_monotonic + 0.3) * 1_000_000_000)}],
        }
        for axis in (1, 2)
    }
    torque_release = {
        str(axis): {
            "confirmed": True,
            "command": {"enabled": False},
            "readback": {"enabled": False},
            "acknowledged_at_utc": "2026-10-05T00:00:00Z",
        }
        for axis in (1, 2)
    }

    def create_operation(_control, _session_id, _owner_id, request, _sources):
        class Operation:
            def cancel(self) -> None:
                return None

            def wait(self):
                if candidate_status == "completed":
                    return replace(
                        passing_rate_trial(request.target_rate_hz),
                        raw_trace_evidence_by_axis=raw,
                        torque_release_evidence_by_axis=torque_release,
                    )
                if candidate_status == "failed":
                    return RateTrialFailed(
                        "candidate actuator failure",
                        (5, 5),
                        captured_reference(),
                        raw,
                        torque_release,
                    )
                if candidate_status == "raises":
                    raise RuntimeError("trial wait failed without a result")
                return RateTrialCancelled("candidate cancelled", (3, 4), captured_reference(), raw, torque_release)

        return Operation()

    monkeypatch.setattr("phase1_api.study_candidate_port.Phase1RateTrialOperation", create_operation)
    candidate_port: MotionCandidateOperationPort = Phase1StudyCandidatePort(control, "study-session", binding, path)
    cleanup_calls: list[str] = []
    feedback = EmptyFeedback()
    app = Phase1StudyApplication(
        plan=Phase1StudyPlan(5.0, 3.141592653589793, (0.5, 0.5), path, stage=StudyStage.RATE_AND_T_REF_SEARCH),
        rate_port=rate_port,
        candidate_port=candidate_port,
        archive_root=tmp_path,
        session_id="study-session",
        current_feedback=lambda: feedback,
        cleanup_confirmed=lambda: cleanup_calls.append("session-cleanup") or True,
    )

    app.start()
    snapshot = app.wait(timeout_seconds=LONGER_THAN_A_STOP)

    assert not snapshot.worker_running
    assert snapshot.archive_directory is not None
    assert snapshot.candidate_runs_started > 0
    assert len(rate_port.calls) == 9
    assert cleanup_calls == ["session-cleanup"]
    event_rows = [json.loads(line) for line in (snapshot.archive_directory / "events.jsonl").read_text().splitlines()]
    sample_rows = [json.loads(line) for line in (snapshot.archive_directory / "samples.jsonl").read_text().splitlines()]
    candidate_events = [row["data"] for row in event_rows if row["name"] == "candidate_attempt_assessed"]
    completion_events = [row["data"] for row in event_rows if row["name"] == "candidate_port_finished"]
    raw_candidate_rows = [row["data"] for row in sample_rows if row["name"] == "phase1_candidate_raw"]
    assert candidate_events
    assert candidate_events[0]["schema"] == "phase1.candidate_attempt_assessed.v2"
    assert completion_events
    assert len(completion_events) == snapshot.candidate_runs_started
    assert completion_events[0]["schema"] == "phase1.candidate_port_finished.v1"
    expected_status = "failed" if candidate_status == "raises" else candidate_status
    assert completion_events[0]["status"] == expected_status
    if candidate_status == "raises":
        assert completion_events[0]["torque_release_evidence_by_axis"] is None
        assert completion_events[0]["raw_trace_archive_status"] == "unavailable"
        assert raw_candidate_rows == []
    else:
        assert completion_events[0]["torque_release_evidence_by_axis"] == torque_release
        assert completion_events[0]["raw_trace_archive_status"] == "archived"
        assert {row["family"] for row in raw_candidate_rows} == {
            "f5_rows",
            "encoder_rows",
            "speed_rows",
            "feedback_cycles",
        }
        assert len(raw_candidate_rows) == snapshot.candidate_runs_started * 8
    if candidate_status == "completed":
        assert snapshot.result is not None and snapshot.result.candidate_attempts
    else:
        assert snapshot.result is not None and snapshot.result.reason


def test_application_cancel_interrupts_candidate_once_and_archives_partial_trace(tmp_path, monkeypatch) -> None:
    path = study_path()
    control = _Control(curve_length=8.0)
    binding = CanOwnerBinding("owner-1", {1: "poll", 2: "poll"})
    candidate_started = threading.Event()
    operation_cancelled = threading.Event()
    cancel_calls: list[str] = []
    cleanup_calls: list[str] = []
    feedback = EmptyFeedback()
    base_monotonic = time.monotonic() + 1.0
    raw = {
        str(axis): {
            "owner_instance_id": "owner-1",
            "path_id": "candidate-path",
            "reference_generation": axis,
            "encoder_source": "poll",
            "f5_rows": [{"write_completed_monotonic_seconds": base_monotonic}],
            "encoder_rows": [],
            "speed_rows": [],
            "feedback_cycles": [],
        }
        for axis in (1, 2)
    }
    torque_release = {str(axis): {"confirmed": True} for axis in (1, 2)}

    def create_operation(_control, _session_id, _owner_id, request, _sources):
        class Operation:
            def cancel(self) -> None:
                cancel_calls.append("cancel")
                operation_cancelled.set()

            def wait(self):
                candidate_started.set()
                wait_until(operation_cancelled.is_set)
                return RateTrialCancelled("session cancelled", (1, 0), captured_reference(), raw, torque_release)

        return Operation()

    monkeypatch.setattr("phase1_api.study_candidate_port.Phase1RateTrialOperation", create_operation)
    app = Phase1StudyApplication(
        plan=Phase1StudyPlan(5.0, 3.141592653589793, (0.5, 0.5), path, stage=StudyStage.RATE_AND_T_REF_SEARCH),
        rate_port=FakeRatePort(),
        candidate_port=Phase1StudyCandidatePort(control, "cancel-session", binding, path),
        archive_root=tmp_path,
        session_id="cancel-session",
        current_feedback=lambda: feedback,
        cleanup_confirmed=lambda: cleanup_calls.append("session-cleanup") or True,
    )

    app.start()
    wait_until(candidate_started.is_set, 5)
    app.cancel()
    snapshot = app.wait(timeout_seconds=LONGER_THAN_A_STOP)

    assert not snapshot.worker_running
    assert cancel_calls == ["cancel"]
    assert cleanup_calls == ["session-cleanup"]
    assert snapshot.archive_directory is not None
    events = [json.loads(line) for line in (snapshot.archive_directory / "events.jsonl").read_text().splitlines()]
    completion = [row["data"] for row in events if row["name"] == "candidate_port_finished"]
    assert len(completion) == 1
    assert completion[0]["status"] == "cancelled"
    assert completion[0]["raw_trace_archive_status"] == "archived"
    samples = [json.loads(line) for line in (snapshot.archive_directory / "samples.jsonl").read_text().splitlines()]
    assert len([row for row in samples if row["name"] == "phase1_candidate_raw"]) == 2


def test_candidate_start_owner_loss_archives_terminal_unavailable_evidence(tmp_path, monkeypatch) -> None:
    path = study_path()
    control = _Control(current_owner=False)
    cleanup_calls: list[str] = []
    feedback = EmptyFeedback()
    monkeypatch.setattr(
        "phase1_api.study_candidate_port.Phase1RateTrialOperation",
        lambda *_args: pytest.fail("must not construct a trial after owner loss"),
    )
    app = Phase1StudyApplication(
        plan=Phase1StudyPlan(5.0, 3.141592653589793, (0.5, 0.5), path, stage=StudyStage.RATE_AND_T_REF_SEARCH),
        rate_port=FakeRatePort(),
        candidate_port=Phase1StudyCandidatePort(
            control, "owner-loss-session", CanOwnerBinding("stale-owner", {}), path
        ),
        archive_root=tmp_path,
        session_id="owner-loss-session",
        current_feedback=lambda: feedback,
        cleanup_confirmed=lambda: cleanup_calls.append("cleanup") or True,
    )

    app.start()
    snapshot = app.wait(timeout_seconds=LONGER_THAN_A_STOP)

    assert snapshot.candidate_runs_started == 1
    assert snapshot.result is not None and snapshot.result.outcome.value == "failed"
    assert cleanup_calls == ["cleanup"]
    assert snapshot.archive_directory is not None
    events = [json.loads(line) for line in (snapshot.archive_directory / "events.jsonl").read_text().splitlines()]
    terminal = [row["data"] for row in events if row["name"] == "candidate_port_finished"]
    attempts = [row["data"] for row in events if row["name"] == "candidate_attempt_assessed"]
    assert len(terminal) == len(attempts) == 1
    assert terminal[0]["status"] == "failed"
    assert terminal[0]["raw_trace_archive_status"] == "unavailable"
    assert "pinned monolithic CAN owner is no longer current" in attempts[0]["reason"]


def test_candidate_archive_failure_stops_search_and_seals_partial(tmp_path, monkeypatch) -> None:
    path = study_path()
    control = _Control()
    cleanup_calls: list[str] = []
    feedback = EmptyFeedback()

    def create_operation(_control, _session_id, _owner_id, request, _sources):
        class Operation:
            def cancel(self) -> None:
                return None

            def wait(self):
                return passing_rate_trial(request.target_rate_hz)

        return Operation()

    def fail_candidate_archive(*_args, **_kwargs):
        raise RuntimeError("injected candidate archive backpressure failure")

    monkeypatch.setattr("phase1_api.study_candidate_port.Phase1RateTrialOperation", create_operation)
    monkeypatch.setattr(
        "gimbalctl.phase1.session_recorder.Phase1StudySessionRecorder.candidate_port_finished",
        fail_candidate_archive,
    )
    app = Phase1StudyApplication(
        plan=Phase1StudyPlan(5.0, 3.141592653589793, (0.5, 0.5), path, stage=StudyStage.RATE_AND_T_REF_SEARCH),
        rate_port=FakeRatePort(),
        candidate_port=Phase1StudyCandidatePort(
            control, "archive-failure-session", CanOwnerBinding("owner-1", {}), path
        ),
        archive_root=tmp_path,
        session_id="archive-failure-session",
        current_feedback=lambda: feedback,
        cleanup_confirmed=lambda: cleanup_calls.append("cleanup") or True,
    )

    app.start()
    snapshot = app.wait(timeout_seconds=LONGER_THAN_A_STOP)

    assert snapshot.candidate_runs_started == 1
    assert snapshot.result is not None and snapshot.result.outcome.value == "failed"
    assert "candidate archive backpressure failure" in snapshot.result.reason
    assert cleanup_calls == ["cleanup"]
    assert snapshot.archive_directory is not None
    manifest = json.loads((snapshot.archive_directory / "manifest.json").read_text())
    assert manifest["state"] == "partial"
    events = [json.loads(line) for line in (snapshot.archive_directory / "events.jsonl").read_text().splitlines()]
    assert any(row["name"] == "candidate_attempt_assessed" for row in events)
    assert not any(row["name"] == "candidate_port_finished" for row in events)
