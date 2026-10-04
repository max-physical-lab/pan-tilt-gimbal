from __future__ import annotations

from dataclasses import replace
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from gimbalctl.phase1_study_application import Phase1StudySessionSnapshot, Phase1StudySessionState
from gimbalctl.phase1_study_path import (
    TORQUE_RELEASE_CANARY_CONFIRMATION,
    PanTiltWaypoint,
    Phase1StudyPath,
    TorqueReleaseCanaryAcknowledgement,
)
from gimbalctl.pointing_geometry import PanTiltPointing, pan_tilt_coordinate_path_length_radians
from tools import phase1_study_service


def _path() -> Phase1StudyPath:
    return Phase1StudyPath(
        (PanTiltWaypoint(30, 45),),
        TorqueReleaseCanaryAcknowledgement(
            TORQUE_RELEASE_CANARY_CONFIRMATION, "2026-10-05T00:00:00Z"
        ),
    )


def _snapshot(session_id: str, *, running: bool) -> Phase1StudySessionSnapshot:
    return Phase1StudySessionSnapshot(
        session_id=session_id,
        state=Phase1StudySessionState.RUNNING if running else Phase1StudySessionState.COMPLETED,
        started=True,
        cancellation_requested=False,
        worker_running=running,
        archive_directory=None,
        rate_trials_started=0,
        candidate_runs_started=0,
        current_rate_trial=None,
        current_candidate=None,
        result=None,
        error=None,
        evidence=None,
        finalization=None,
    )


class _Control:
    def __init__(self) -> None:
        self.reserved: str | None = None
        self.released: str | None = None
        self.abandoned: str | None = None
        self.disable_calls: list[int] = []
        self.active = False
        self.references: set[int] = set()
        self.disable_failures_remaining = 0
        self.enabled = {1: True, 2: True}

    def reserve_study(self, session_id):
        if self.reserved is not None:
            raise RuntimeError("lease already held")
        self.reserved = session_id

    def abandon_study_reservation(self, session_id):
        self.abandoned = session_id
        self.reserved = None

    def pin_study_owner(self, session_id):
        return SimpleNamespace(instance_id="owner-1", encoder_sources_by_axis={1: "poll", 2: "auto_return"})

    def encoder_feedback_source(self, owner_id):
        return object()

    def planner_minimum_duration_seconds(self, waypoints):
        self.planner_waypoints = waypoints
        return 1.25

    def planner_segment_duration_fractions(self, waypoints):
        self.planner_waypoints = waypoints
        return (0.4, 0.6)

    def has_active_motion(self):
        return self.active

    def request_stop(self, axis):
        self.active = False
        return {"status": "stopping"}

    def has_reference(self, axis):
        return axis in self.references

    def release_position_reference(self, axis):
        self.references.discard(axis)
        return {"status": "ok"}

    def set_can_enabled(self, axis, enabled):
        if not enabled:
            self.disable_calls.append(axis)
            if self.disable_failures_remaining:
                self.disable_failures_remaining -= 1
                return {"status": "error", "enabled": True}
        self.enabled[axis] = enabled
        return {"status": "ok", "enabled": enabled}

    def can_enable_confirmed(self, axis, enabled):
        return self.enabled[axis] is enabled

    def release_study_lease_if_safe(self, session_id, *, cleanup_confirmed):
        if cleanup_confirmed and self.reserved == session_id:
            self.released = session_id
            self.reserved = None
            return True
        return False


class _Application:
    instances = []

    def __init__(self, **kwargs) -> None:
        self.kwargs = kwargs
        self.session_id = kwargs["session_id"]
        self.snapshot = _snapshot(self.session_id, running=True)
        self.__class__.instances.append(self)

    def start(self):
        return self.snapshot

    def status(self):
        return self.snapshot

    def cancel(self):
        return self.snapshot

    def wait(self, timeout_seconds=None):
        self.snapshot = _snapshot(self.session_id, running=False)
        return self.snapshot


def test_service_composes_rate_only_application_and_holds_lease_until_cleanup(monkeypatch, tmp_path: Path) -> None:
    _Application.instances.clear()
    monkeypatch.setattr(phase1_study_service, "Phase1StudyApplication", _Application)
    control = _Control()
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)

    result = service.start(_path())
    app = _Application.instances[-1]
    plan = app.kwargs["plan"]
    expected = pan_tilt_coordinate_path_length_radians(
        (PanTiltPointing(0, 0), PanTiltPointing(30, 45))
    ) * 2
    planar_approximation = 2 * math.hypot(math.radians(30), math.radians(45))

    assert result["status"] == "accepted"
    assert plan.stage.value == "rate_qualification_only"
    assert plan.path_length_radians == pytest.approx(expected)
    assert plan.path_length_radians != pytest.approx(planar_approximation)
    assert plan.planner_minimum_seconds == 1.25
    assert plan.segment_fractions == (0.4, 0.6)
    assert control.planner_waypoints == [{1: 30, 2: 45}, {1: 0.0, 2: 0.0}]
    assert control.reserved == app.session_id
    assert control.released is None
    assert service.owner_close_blocked() is True
    assert service.snapshot()["experiment"]["session_id"] == app.session_id
    with pytest.raises(RuntimeError, match="already running"):
        service.start(_path())

    app.snapshot = _snapshot(app.session_id, running=False)
    assert app.kwargs["cleanup_confirmed"]() is True
    assert control.disable_calls == [1, 2]
    assert control.released == app.session_id
    assert service.owner_close_blocked() is False


def test_service_rejects_path_that_does_not_exercise_both_axes_before_reserving(tmp_path: Path) -> None:
    control = _Control()
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)
    pan_only = Phase1StudyPath(
        (PanTiltWaypoint(30, 0),),
        TorqueReleaseCanaryAcknowledgement(
            TORQUE_RELEASE_CANARY_CONFIRMATION, "2026-10-05T00:00:00Z"
        ),
    )

    with pytest.raises(ValueError, match="exercise both Pan and Tilt"):
        service.start(pan_only)
    assert control.reserved is None


def test_terminal_retained_lease_exposes_safe_cleanup_recovery(monkeypatch, tmp_path: Path) -> None:
    _Application.instances.clear()
    monkeypatch.setattr(phase1_study_service, "Phase1StudyApplication", _Application)
    control = _Control()
    control.disable_failures_remaining = 1
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)
    result = service.start(_path())
    session_id = result["session"]["session_id"]
    app = _Application.instances[-1]
    app.snapshot = _snapshot(session_id, running=False)

    failed = service.recover_cleanup(session_id)
    assert failed == {"status": "incomplete", "cleanup_recovered": False,
                      "archive_sealed": None, "lease_retained": True}
    assert service.snapshot()["experiment"]["cleanup_recovery_available"] is True
    assert service.owner_close_blocked() is True

    recovered = service.recover_cleanup(session_id)
    assert recovered == {"status": "ok", "cleanup_recovered": True,
                         "archive_sealed": True, "lease_retained": False}
    assert service.owner_close_blocked() is False


def test_recover_cleanup_retries_real_application_archive_sealing(monkeypatch, tmp_path: Path) -> None:
    from phase1_study_application_helpers import EmptyFeedback, FakeRatePort
    from gimbalctl.phase1_study_application import Phase1StudyApplication

    control = _Control()
    control.disable_failures_remaining = 1
    feedback = EmptyFeedback()
    control.encoder_feedback_source = lambda _owner: feedback
    monkeypatch.setattr(phase1_study_service, "Phase1RateTrialPort",
                        lambda *_args: FakeRatePort())
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)

    result = service.start(_path())
    session_id = result["session"]["session_id"]
    app = service._session
    assert isinstance(app, Phase1StudyApplication)
    terminal = app.wait(timeout_seconds=10)
    assert terminal.state is Phase1StudySessionState.FINALIZATION_PENDING
    assert terminal.finalization is None
    assert service.snapshot()["experiment"]["cleanup_recovery_available"] is True

    recovered = service.recover_cleanup(session_id)

    assert recovered == {"status": "ok", "cleanup_recovered": True,
                         "archive_sealed": True, "lease_retained": False}
    sealed = app.status()
    assert sealed.state is Phase1StudySessionState.COMPLETED
    assert sealed.finalization is not None and sealed.finalization.sealed
    assert sealed.finalization.manifest["state"] == "complete"
    assert (sealed.archive_directory / "manifest.json").is_file()


def test_service_abandons_reservation_when_owner_preflight_fails(monkeypatch, tmp_path: Path) -> None:
    class _FailingControl(_Control):
        def pin_study_owner(self, session_id):
            raise RuntimeError("owner changed")

    service = phase1_study_service.Phase1StudyService(_FailingControl(), archive_root=tmp_path)

    with pytest.raises(RuntimeError, match="owner changed"):
        service.start(_path())

    assert service.control.abandoned is not None
    assert service.control.reserved is None


def test_failed_capture_start_runs_control_cleanup_before_releasing_lease(monkeypatch, tmp_path: Path) -> None:
    class _FailedStartApplication(_Application):
        def start(self):
            self.snapshot = replace(
                self.snapshot,
                state=Phase1StudySessionState.FAILED,
                worker_running=False,
                error="capture source unavailable",
            )
            return self.snapshot

    _FailedStartApplication.instances.clear()
    monkeypatch.setattr(phase1_study_service, "Phase1StudyApplication", _FailedStartApplication)
    control = _Control()
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)

    with pytest.raises(RuntimeError, match="capture source unavailable"):
        service.start(_path())

    assert control.disable_calls == [1, 2]
    assert control.released is not None
    assert control.reserved is None
    assert service.snapshot()["experiment"] is None


def test_unsettled_motion_keeps_torque_and_owner_lease_for_recovery(monkeypatch, tmp_path: Path) -> None:
    class _UnsettledControl(_Control):
        def request_stop(self, axis):
            return {"status": "rejected"}

    _Application.instances.clear()
    monkeypatch.setattr(phase1_study_service, "Phase1StudyApplication", _Application)
    control = _UnsettledControl()
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)
    service.start(_path())
    app = _Application.instances[-1]
    control.active = True

    assert app.kwargs["cleanup_confirmed"]() is False
    assert control.disable_calls == []
    assert control.released is None
    assert service.owner_close_blocked() is True
    assert service.close(timeout_seconds=0) is False


def test_archive_read_is_metadata_only_and_artifacts_are_allowlisted(monkeypatch, tmp_path: Path) -> None:
    session_id = "phase1-rate-123"
    directory = tmp_path / "encoder-evidence" / session_id
    directory.mkdir(parents=True)
    (directory / "samples.jsonl").write_text("{}\n", encoding="utf-8")
    seen = {}

    def fake_read(path, diagnostics, *, include_rows=True):
        seen["include_rows"] = include_rows
        return (
            {"session_id": session_id, "state": "complete"},
            {"event": [(1, {"large": "row"})], "sample": [(1, {"large": "row"})]} if include_rows else {"event": [], "sample": []},
            {"events.jsonl": 10_000, "samples.jsonl": 500_000},
            {"events.jsonl": 0, "samples.jsonl": 0},
            {"status": "verified", "issues": []},
        )

    monkeypatch.setattr(phase1_study_service, "read_phase1_archive", fake_read)
    service = phase1_study_service.Phase1StudyService(_Control(), archive_root=tmp_path)

    result = service.read_archive(session_id)

    assert seen["include_rows"] is False
    assert result["line_counts"]["samples.jsonl"] == 500_000
    assert "events" not in result and "samples" not in result
    assert service.archive_artifact_path(session_id, "samples.jsonl") == directory / "samples.jsonl"
    with pytest.raises(ValueError, match="not supported"):
        service.archive_artifact_path(session_id, "../../secret")


def test_archive_artifact_rejects_session_symlink(tmp_path: Path) -> None:
    root = tmp_path / "encoder-evidence"
    root.mkdir()
    outside = tmp_path / "outside"
    outside.mkdir()
    (outside / "samples.jsonl").write_text("secret\n", encoding="utf-8")
    (root / "phase1-rate-link").symlink_to(outside, target_is_directory=True)
    service = phase1_study_service.Phase1StudyService(_Control(), archive_root=tmp_path)

    with pytest.raises(ValueError, match="symlink"):
        service.archive_artifact_path("phase1-rate-link", "samples.jsonl")
