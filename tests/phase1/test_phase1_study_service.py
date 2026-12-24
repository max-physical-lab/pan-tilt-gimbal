from __future__ import annotations

from dataclasses import replace
from contextlib import nullcontext
import math
from pathlib import Path
import sys
import threading
from types import SimpleNamespace

import pytest

from gimbalctl.phase1.application import Phase1StudySessionSnapshot, Phase1StudySessionState
from gimbalctl.phase1.coordinator_contracts import StudyStage
from gimbalctl.phase1.path import (
    TORQUE_RELEASE_CANARY_CONFIRMATION,
    PanTiltWaypoint,
    Phase1StudyPath,
    TorqueReleaseCanaryAcknowledgement,
)
from gimbalctl.phase1.session_recorder import Phase1StudySessionRecorder
from gimbalctl.motion.operator_path import planner_path_metrics
from gimbalctl.motion.pointing_geometry import PanTiltPointing, pan_tilt_coordinate_path_length_radians
from tools.phase1_api import study_service as phase1_study_service
sys.path.insert(0, str(Path(__file__).parents[2] / "tools"))
from gimbal_control_api import ApiState
from control_runtime.motor_power_service import MotorPowerService, MotorPowerServicePorts
from control_runtime.speed_lease_registry import SpeedLeaseRegistry
from waiting import LONGER_THAN_A_STOP, join, wait_until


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
        self.power_off = False
        self.planner_snapshot = {
            "axes": {
                str(axis): {
                    "max_velocity_degrees_per_second": 100.0 if axis == 1 else 20.0,
                    "max_acceleration_degrees_per_second_squared": 100.0,
                    "max_jerk_degrees_per_second_cubed": 1000.0,
                    "position_range_degrees": {"minimum": -1000.0, "maximum": 1000.0},
                }
                for axis in (1, 2)
            }
        }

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

    def planner_path_metrics(self, waypoints):
        self.planner_waypoints = waypoints
        metrics = planner_path_metrics(self.planner_snapshot, waypoints)
        return replace(metrics, minimum_duration_seconds=1.25)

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

    def release_study_lease_after_power_cut(self, session_id):
        if self.power_off and self.reserved == session_id:
            self.enabled = {1: None, 2: None}
            self.released = session_id
            self.reserved = None
            return True
        return False

    def motor_power_is_off(self):
        return self.power_off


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

    def record_power_cut_cleanup_fallback(self, _pre_cut_can_results=None):
        self.power_cut_fallback_recorded = True


def test_service_composes_rate_only_application_and_holds_lease_until_cleanup(monkeypatch, tmp_path: Path) -> None:
    _Application.instances.clear()
    monkeypatch.setattr(phase1_study_service, "Phase1StudyApplication", _Application)
    control = _Control()
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)

    result = service.start(_path())
    app = _Application.instances[-1]
    plan = app.kwargs["plan"]
    expected = planner_path_metrics(control.planner_snapshot,
        [{1: 30, 2: 45}, {1: 0.0, 2: 0.0}]
    ).curve_length_radians
    planar_approximation = 2 * math.hypot(math.radians(30), math.radians(45))

    assert result["status"] == "accepted"
    assert plan.stage.value == "rate_qualification_only"
    assert plan.path_length_radians == pytest.approx(expected)
    assert plan.path_length_radians != pytest.approx(planar_approximation)
    assert plan.planner_minimum_seconds == 1.25
    assert plan.segment_fractions == pytest.approx(
        planner_path_metrics(control.planner_snapshot, control.planner_waypoints).segment_duration_fractions
    )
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


def test_service_composes_search_port_with_same_study_lease_and_path(monkeypatch, tmp_path: Path) -> None:
    _Application.instances.clear()
    monkeypatch.setattr(phase1_study_service, "Phase1StudyApplication", _Application)
    control = _Control()
    captured: dict[str, object] = {}

    class _CandidatePort:
        def __init__(self, owner, session_id, binding, path):
            captured.update(owner=owner, session_id=session_id, binding=binding, path=path)

    monkeypatch.setattr(phase1_study_service, "Phase1StudyCandidatePort", _CandidatePort)
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)

    service.start(_path(), stage=StudyStage.RATE_AND_T_REF_SEARCH)

    app = _Application.instances[-1]
    assert app.kwargs["plan"].stage is StudyStage.RATE_AND_T_REF_SEARCH
    assert isinstance(app.kwargs["candidate_port"], _CandidatePort)
    assert captured["owner"] is control
    assert captured["session_id"] == app.session_id == control.reserved
    assert captured["binding"] is service._binding
    assert captured["path"] is app.kwargs["plan"].path
    assert app.kwargs["cleanup_confirmed"]() is True
    assert control.released == app.session_id


def test_service_rejects_unknown_stage_before_reserving_study_lease(tmp_path: Path) -> None:
    control = _Control()
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)

    with pytest.raises(TypeError, match="stage must be a StudyStage"):
        service.start(_path(), stage="rate_and_t_ref_search")

    assert control.reserved is None


def test_multiaxis_waypoint_t_ref_uses_runtime_curve_length_not_coordinate_polyline(
    monkeypatch, tmp_path: Path
) -> None:
    _Application.instances.clear()
    monkeypatch.setattr(phase1_study_service, "Phase1StudyApplication", _Application)
    control = _Control()
    path = Phase1StudyPath(
        (PanTiltWaypoint(10, 1), PanTiltWaypoint(10, 31)),
        TorqueReleaseCanaryAcknowledgement(
            TORQUE_RELEASE_CANARY_CONFIRMATION, "2026-10-05T00:00:00Z"
        ),
    )
    points = path.round_trip_waypoints
    coordinate_polyline = math.fsum(
        pan_tilt_coordinate_path_length_radians((
            PanTiltPointing(left.pan_degrees, left.tilt_degrees),
            PanTiltPointing(right.pan_degrees, right.tilt_degrees),
        ))
        for left, right in zip(points, points[1:])
    )

    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)
    service.start(path)
    plan = _Application.instances[-1].kwargs["plan"]

    assert plan.path_length_radians == pytest.approx(
        planner_path_metrics(control.planner_snapshot, control.planner_waypoints).curve_length_radians
    )
    assert plan.path_length_radians != pytest.approx(coordinate_polyline, rel=1e-3)


def test_reviewed_full_range_multiaxis_route_admits_with_runtime_curve_scale(
    monkeypatch, tmp_path: Path
) -> None:
    from gimbalctl.phase1.search_policy import t_ref_start_seconds

    _Application.instances.clear()
    monkeypatch.setattr(phase1_study_service, "Phase1StudyApplication", _Application)
    control = _Control()
    path = Phase1StudyPath(
        (
            PanTiltWaypoint(-60, 0),
            PanTiltWaypoint(0, 60),
            PanTiltWaypoint(60, 60),
        ),
        TorqueReleaseCanaryAcknowledgement(
            TORQUE_RELEASE_CANARY_CONFIRMATION, "2026-10-05T00:00:00Z"
        ),
    )
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)

    accepted = service.start(path)
    plan = _Application.instances[-1].kwargs["plan"]
    t_ref = t_ref_start_seconds(
        planner_minimum_seconds=plan.planner_minimum_seconds,
        path_length_radians=plan.path_length_radians,
    )

    assert accepted["status"] == "accepted"
    assert t_ref * plan.path_length_radians / math.pi >= plan.planner_minimum_seconds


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
    from gimbalctl.phase1.application import Phase1StudyApplication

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
    terminal = app.wait(timeout_seconds=LONGER_THAN_A_STOP)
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


def test_confirmed_gpio_power_cut_releases_study_lease_without_fabricating_can_ack(
    monkeypatch, tmp_path: Path
) -> None:
    _Application.instances.clear()
    monkeypatch.setattr(phase1_study_service, "Phase1StudyApplication", _Application)
    control = _Control()
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)
    accepted = service.start(_path())
    session_id = accepted["session"]["session_id"]
    control.power_off = True

    resolution = service.confirm_power_cut(session_id, timeout_seconds=0.1)

    assert resolution["status"] == "resolved"
    assert resolution["lease_retained"] is False
    assert control.disable_calls == []
    assert control.enabled == {1: None, 2: None}
    assert control.released == session_id
    assert service.owner_close_blocked() is False


def test_retried_power_cut_confirmation_records_one_fallback_event(monkeypatch, tmp_path: Path) -> None:
    class _StillRunningApplication(_Application):
        def __init__(self, **kwargs):
            super().__init__(**kwargs)
            self.fallback_record_count = 0

        def wait(self, timeout_seconds=None):
            return self.snapshot

        def record_power_cut_cleanup_fallback(self, _pre_cut_can_results=None):
            self.fallback_record_count += 1

    _StillRunningApplication.instances.clear()
    monkeypatch.setattr(phase1_study_service, "Phase1StudyApplication", _StillRunningApplication)
    control = _Control()
    service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)
    accepted = service.start(_path())
    session_id = accepted["session"]["session_id"]
    control.power_off = True

    first = service.confirm_power_cut(session_id, timeout_seconds=0)
    second = service.confirm_power_cut(session_id, timeout_seconds=0)

    assert first["status"] == second["status"] == "pending_worker"
    assert _StillRunningApplication.instances[-1].fallback_record_count == 1
    assert len(service._power_cut_sessions) == 1
    assert len(service._power_cut_events_recorded) == 1


@pytest.mark.parametrize(
    ("ack_rows", "expected_status", "expected_aggregate"),
    [
        ([{"node_id": 1, "disable_ack_statuses": ["ack"]},
          {"node_id": 2, "disable_ack_statuses": ["ack"]}],
         {"1": "acknowledged", "2": "acknowledged"}, True),
        ([{"node_id": 1, "disable_ack_statuses": []},
          {"node_id": 2, "disable_ack_statuses": []}],
         {"1": "unacknowledged", "2": "unacknowledged"}, False),
    ],
)
def test_power_cut_archive_recorder_distinguishes_pre_cut_ack_results(
    ack_rows, expected_status, expected_aggregate
) -> None:
    class Evidence:
        def __init__(self):
            self.event = None

        def append_event_with_backpressure(self, name, *, monotonic_ns, deadline_monotonic, data):
            self.event = (name, data)

    evidence = Evidence()
    Phase1StudySessionRecorder(evidence, "session").power_cut_cleanup_fallback(ack_rows)

    assert evidence.event is not None
    name, data = evidence.event
    assert name == "power_cut_cleanup_fallback"
    assert data["schema"] == "phase1.power_cut_cleanup_fallback.v2"
    assert data["power_off_pre_cut_disable_ack_by_axis"] == expected_status
    assert data["can_disable_acknowledged"] is expected_aggregate
    assert data["drive_enable_readback"] == "unknown"
    assert data["phase1_trial_cleanup_evidence"] == "recorded_separately_on_trial_event"


def test_manual_power_off_cancels_real_study_application_without_gate_deadlock(
    monkeypatch, tmp_path: Path,
) -> None:
    from gimbalctl.phase1.application import Phase1StudyApplication
    from gimbalctl.phase1.coordinator_contracts import RateTrialFailed
    from gimbalctl.phase1.archive.reader import read_phase1_archive
    from phase1_study_application_helpers import EmptyFeedback

    gpio = {"on": True}
    api = SimpleNamespace(
        _motor_command_gate=threading.RLock(),
        _stationary_encoder_capture_reserved=False,
        stationary_capture_reserved=lambda: False,
        _power_off_in_progress=False,
        motor_power=SimpleNamespace(read=lambda: SimpleNamespace(logical_on=gpio["on"])),
    )
    cleanup_acquired_gate = threading.Event()
    worker_waiting_for_cut = threading.Event()

    class BlockingOperation:
        def cancel(self):
            def simulated_can_stop_cleanup():
                with api._motor_command_gate:
                    cleanup_acquired_gate.set()
            thread = threading.Thread(target=simulated_can_stop_cleanup)
            thread.start()
            join(thread)
            assert not thread.is_alive(), "study cancel attempted to wait while power-off held CAN gate"

        def wait(self):
            worker_waiting_for_cut.set()
            while gpio["on"]:
                threading.Event().wait(0.005)
            return RateTrialFailed(
                "GPIO17 power cut interrupted torque release; CAN ACK unavailable",
                torque_release_evidence_by_axis={
                    "1": {"confirmed": False, "reason": "power_removed_before_can_ack"},
                    "2": {"confirmed": False, "reason": "power_removed_before_can_ack"},
                },
            )

    class BlockingPort:
        def start_rate_trial(self, _request):
            return BlockingOperation()

    control = _Control()
    feedback = EmptyFeedback()
    control.encoder_feedback_source = lambda _owner: feedback
    control.motor_power_is_off = lambda: not gpio["on"]

    def release_after_power_cut(session_id):
        if gpio["on"] or control.reserved != session_id:
            return False
        control.enabled = {1: None, 2: None}
        control.released = session_id
        control.reserved = None
        return True

    control.release_study_lease_after_power_cut = release_after_power_cut
    actual_service = phase1_study_service.Phase1StudyService(control, archive_root=tmp_path)
    monkeypatch.setattr(phase1_study_service, "Phase1RateTrialPort", lambda *_args: BlockingPort())
    real_prepare = actual_service.prepare_power_off

    class BoundedServiceProxy:
        def prepare_power_off(self, *, timeout_seconds):
            return real_prepare(timeout_seconds=0.0)

        def confirm_power_cut(self, session_id, *, timeout_seconds, pre_cut_can_results=None):
            return actual_service.confirm_power_cut(
                session_id,
                timeout_seconds=timeout_seconds,
                pre_cut_can_results=pre_cut_can_results,
            )

    api.phase1_study_service = BoundedServiceProxy()
    api._motor_power_service = MotorPowerService(
        MotorPowerServicePorts(
            motor_power=api.motor_power,
            motor_command_gate=api._motor_command_gate,
            io_lock=threading.Lock(),
            capture_reserved=api.stationary_capture_reserved,
            power_off_in_progress=lambda: api._power_off_in_progress,
            set_power_off_in_progress=lambda value: setattr(api, "_power_off_in_progress", value),
            phase1_study_service=lambda: api.phase1_study_service,
            prepare_runtime_power_off=lambda: None,
            speed_lease_registry=SpeedLeaseRegistry((1, 2), lease_seconds=1.5),
            clear_motion_sample_window=lambda: None,
            best_effort_power_cut_can_cleanup=lambda: (
                [
                    {"node_id": 1, "stop_command": "one_way_f6", "stop_readback_rpm": 0,
                     "disable_ack_statuses": ["acknowledged"]},
                    {"node_id": 2, "stop_command": "one_way_f6", "stop_readback_rpm": 0,
                     "disable_ack_statuses": []},
                ],
                None,
            ),
            publish_motor_power_observation=lambda _gpio: None,
            record_event=lambda *_args, **_kwargs: None,
            clear_can_enabled_cache=lambda: None,
            bus_session=lambda: nullcontext(),
            gpio_payload=lambda state: {"pin": 17, "physical_level": int(state.logical_on),
                                        "enabled": state.logical_on, "raw": "fake"},
            manual_power_cut_confirmation_field="manual_confirmation",
            automatic_motor_power_cut=False,
            axes=(1, 2),
            power_cut_io_lock_timeout=0.5,
        )
    )
    api._motor_power_service._set_power_unlocked = lambda enabled, **_kwargs: (
        gpio.__setitem__("on", enabled)
        or {
            "status": "ok",
            "enabled": enabled,
            "can_before_manual_power_cut": [
                {
                    "node_id": 1,
                    "stop_command": "one_way_f6",
                    "stop_readback_rpm": 0,
                    "disable_ack_statuses": ["acknowledged"],
                },
                {
                    "node_id": 2,
                    "stop_command": "one_way_f6",
                    "stop_readback_rpm": 0,
                    "disable_ack_statuses": [],
                },
            ],
        }
    )
    actual_service.start(_path())
    app = actual_service._session
    assert isinstance(app, Phase1StudyApplication)
    wait_until(worker_waiting_for_cut.is_set, 3)

    result = ApiState.set_motor_power(api, False, manual_confirmation=True)
    terminal = app.wait(timeout_seconds=LONGER_THAN_A_STOP)

    assert result["status"] == "ok"
    assert cleanup_acquired_gate.is_set()
    assert gpio["on"] is False
    assert terminal.worker_running is False
    assert actual_service.owner_close_blocked() is False
    assert actual_service._power_cut_sessions == set()
    assert actual_service._power_cut_events_recorded == set()
    assert terminal.finalization is not None and terminal.finalization.sealed
    assert terminal.finalization.manifest["state"] == "partial"
    assert terminal.archive_directory is not None
    diagnostics = []
    _manifest, rows, _counts, _malformed, integrity = read_phase1_archive(
        terminal.archive_directory, diagnostics, include_rows=True
    )
    finished = next(
        row[1]["data"] for row in rows["event"]
        if row[1].get("name") == "rate_trial_port_finished"
    )
    assert integrity["status"] == "partial"
    assert not diagnostics
    assert finished["status"] == "failed"
    assert all(
        evidence["confirmed"] is False
        for evidence in finished["torque_release_evidence_by_axis"].values()
    )
    fallback = next(
        row[1]["data"] for row in rows["event"]
        if row[1].get("name") == "power_cut_cleanup_fallback"
    )
    assert fallback["gpio17_off_readback"] is True
    assert fallback["can_disable_acknowledged"] is False
    assert fallback["power_off_pre_cut_disable_ack_by_axis"] == {
        "1": "acknowledged",
        "2": "unacknowledged",
    }
    assert fallback["power_off_pre_cut_can_results"][0]["stop_readback_rpm"] == 0
    assert fallback["phase1_trial_cleanup_evidence"] == "recorded_separately_on_trial_event"
    assert fallback["drive_enable_readback"] == "unknown"


def test_study_archive_queue_holds_a_whole_raw_trial_batch() -> None:
    import inspect

    from gimbalctl.phase1.application import ARCHIVE_QUEUE_CAPACITY, Phase1StudyApplication

    default = inspect.signature(Phase1StudyApplication).parameters["queue_capacity"].default
    assert default == ARCHIVE_QUEUE_CAPACITY >= 16384
