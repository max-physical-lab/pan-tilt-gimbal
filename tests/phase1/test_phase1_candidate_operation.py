from __future__ import annotations

import threading
from types import SimpleNamespace
import time

import pytest

from gimbalctl.phase1.candidate.session import Phase1CandidateRequest
from gimbalctl.phase1.candidate.session import CandidateState, Phase1CandidateSession
from gimbalctl.motion.runtime import PlannedMotionRuntime
from gimbalctl.motion.operator_path import start_operator_t_ref_path
from gimbalctl.phase1.candidate.control import CandidateOwnerBinding
from tools.phase1_api import candidate_operation as phase1_candidate_operation
from tools.phase1_api.candidate_api_adapter import Phase1CandidateApiAdapter
from tools.phase1_api.candidate_operation import Phase1CandidateOperation
from tools.control_runtime.speed_lease_registry import SpeedLeaseRegistry
from waiting import LONGER_THAN_A_STOP, wait_until


def _noop_speed_trace() -> SimpleNamespace:
    return SimpleNamespace(
        extend_sample_window=lambda *args, **kwargs: None,
        clear_sample_window=lambda *args, **kwargs: None,
        wake=lambda: None,
    )



class _Motion:
    def __init__(self, *, active: bool):
        self.active = active
        self.axis_state = "moving" if active else "settled"
        self.path_starts = 0

    def has_active_motion(self):
        return self.active

    def state_for_axis(self, _axis):
        return self.axis_state

    def has_reference(self, _axis):
        return False


class _Owner:
    instance_id = "owner-1"
    running = True

    class _Feedback:
        class _Metrics:
            class _Axis:
                auto_return_uncertain = False
                auto_return_state = "disabled"

            axes = {1: _Axis(), 2: _Axis()}

        def metrics(self):
            return self._Metrics()

    encoder_feedback = _Feedback()


class _State:
    def __init__(self, *, active: bool, stop_responses=None):
        self.motion_runtime = _Motion(active=active)
        self.stop_calls = []
        self.stop_responses = list(stop_responses or [{"status": "stopping"}])
        self.disabled = []
        self.owner = _Owner()
        self._can_owner = self.owner
        self._can_enabled_cache = {1: False, 2: False}
        self._control_priority = threading.Event()
        self._experiment_session_id = "phase1-test"
        self._experiment_motion_mode = "phase1_candidate"

    def stop_planned_position(self, axis, *, source):
        self.stop_calls.append(axis)
        response = self.stop_responses.pop(0)
        if isinstance(response, Exception):
            raise response
        return response

    def release_position_reference(self, axis, *, source):
        return {"status": "ok"}

    def set_can_enable(self, axis, enabled):
        self.disabled.append((axis, enabled))
        self._can_enabled_cache[axis] = enabled
        return {"status": "ok", "enabled": False}


class _OperationTestAdapter(Phase1CandidateApiAdapter):
    """Let focused operation tests inject an already pinned owner binding."""

    def owner_is_current(self, owner_instance_id):
        owner = getattr(self._api, "_can_owner", None)
        return owner is not None and owner.running and owner.instance_id == owner_instance_id


def _control(state):
    if not hasattr(state, "__dict__"):
        state = type("MinimalApiState", (), {})()
    if not hasattr(state, "_can_enabled_cache"):
        state._can_enabled_cache = {1: False, 2: False}
    if not hasattr(state, "can_enabled_snapshot"):
        state.can_enabled_snapshot = lambda: dict(state._can_enabled_cache)
    if not hasattr(state, "can_enabled"):
        state.can_enabled = lambda axis: state._can_enabled_cache.get(axis)
    if not hasattr(state, "_clear_can_enabled_cache"):
        state._clear_can_enabled_cache = lambda: state._can_enabled_cache.update({1: None, 2: None})
    if not hasattr(state, "speed_lease_registry"):
        state.speed_lease_registry = SpeedLeaseRegistry((1, 2), lease_seconds=1.5)
    if not hasattr(state, "_clear_motion_sample_window"):
        state._clear_motion_sample_window = lambda: None
    if not hasattr(state, "_speed_trace"):
        state._speed_trace = _noop_speed_trace()
    if not hasattr(state, "_can_enabled_lock"):
        state._can_enabled_lock = threading.Lock()
    return _OperationTestAdapter(state)


def _operation(state):
    return Phase1CandidateOperation(
        _control(state),
        "phase1-test",
        Phase1CandidateRequest(1, 10.0, 3.0, 100, True),
        "/tmp/unused-phase1-candidate-test",
    )


def test_cancel_uses_planner_stop_but_does_not_claim_stop_completion():
    state = _State(active=True)
    operation = _operation(state)
    operation.owner = CandidateOwnerBinding("owner-1", {1: "poll", 2: "poll"})
    operation._motion_started = True
    operation.cancel()
    assert state.stop_calls == [1]
    with pytest.raises(RuntimeError, match="did not reach settled"):
        operation._wait_until_settled(deadline=time.monotonic() + 0.01)


@pytest.mark.parametrize(
    "first_response",
    [RuntimeError("temporary stop failure"), {"status": "rejected"}],
)
def test_stop_request_failure_is_retryable(first_response):
    state = _State(active=True, stop_responses=[first_response, {"status": "stopping"}])
    operation = _operation(state)
    operation.owner = CandidateOwnerBinding("owner-1", {1: "poll", 2: "poll"})
    operation._motion_started = True
    with pytest.raises(RuntimeError):
        operation.cancel()
    assert operation._stop_accepted is False
    operation.cancel()
    assert state.stop_calls == [1, 1]
    assert operation._stop_accepted is True


def test_cancel_before_start_never_calls_planner():
    state = _State(active=False)
    state._motor_command_gate = threading.RLock()
    state._position_setpoint_gate = threading.RLock()
    state._experiment_session_id = "phase1-test"
    state.motion_runtime.set_update_rate = lambda _rate: None
    state.set_planned_t_ref_path = lambda *_args, **_kwargs: setattr(
        state.motion_runtime, "path_starts", state.motion_runtime.path_starts + 1
    ) or {"status": "ok"}
    operation = _operation(state)
    operation.owner = CandidateOwnerBinding("owner-1", {1: "poll", 2: "poll"})
    cancelled = threading.Event()
    cancelled.set()
    with pytest.raises(RuntimeError, match="cancelled before motion admission"):
        operation._start_motion(cancelled)
    assert state.motion_runtime.path_starts == 0


def test_cleanup_releases_references_and_torque_only_after_settled():
    state = _State(active=False)
    state._can_enabled_cache = {1: True, 2: True}
    operation = _operation(state)
    operation.owner = CandidateOwnerBinding("owner-1", {1: "poll", 2: "poll"})
    operation._motion_started = True
    assert operation._controlled_cleanup(cancelled=threading.Event()) is None
    assert operation._cleanup_confirmed is True
    assert state.disabled == [(1, False), (2, False)]


def test_real_planner_accepted_response_marks_path_admitted():
    class _StateWithRealPlanner:
        def __init__(self):
            self.motion_runtime = PlannedMotionRuntime()
            self._motor_command_gate = threading.RLock()
            self._experiment_lock = threading.RLock()
            self._position_setpoint_gate = threading.RLock()
            self._experiment_session_id = "phase1-test"
            self._experiment_motion_mode = "phase1_candidate"
            self._can_enabled_cache = {1: True, 2: True}
            self.owner = _Owner()
            self._can_owner = self.owner

        def set_planned_t_ref_path(self, waypoints, *, t_ref_seconds, update_rate_hz, experiment_session_id):
            assert experiment_session_id == self._experiment_session_id
            return start_operator_t_ref_path(
                self.motion_runtime,
                waypoints,
                t_ref_seconds=t_ref_seconds,
                update_rate_hz=update_rate_hz,
            )

    state = _StateWithRealPlanner()
    for axis in (1, 2):
        state.motion_runtime.capture_reference(
            axis,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-60 if axis == 1 else None,
            maximum_angle_deg=60 if axis == 1 else None,
        )
    operation = _operation(state)
    operation.owner = CandidateOwnerBinding("owner-1", {1: "poll", 2: "poll"})
    operation.encoder_sources_by_axis = {1: "poll", 2: "auto_return"}
    operation._update_run_metadata()
    operation._wait_for_f5_generation = lambda _cancelled: 7
    class _Evidence:
        cursors = object()

        def update_session_metadata(self, metadata):
            self.metadata = dict(metadata)

    operation.evidence = _Evidence()

    operation._start_motion(threading.Event())

    path = state.motion_runtime.snapshot()["coordinated_path"]
    assert operation._motion_started is True
    assert operation._path_id == path["path_id"]
    assert operation.session_metadata["derived_planned_duration_seconds"] == path["duration_seconds"]
    assert operation.session_metadata["axis_encoder_sources"] == {"1": "poll", "2": "auto_return"}


def test_unexpected_planner_response_reconciles_active_motion_before_error():
    class _ActiveMotion(_Motion):
        def snapshot(self):
            return {"coordinated_path": {"path_id": "unexpected-active-path"}}

        def set_update_rate(self, _rate):
            return {"status": "ok"}

    state = _State(active=True)
    state.motion_runtime = _ActiveMotion(active=True)
    state._motor_command_gate = threading.RLock()
    state._experiment_lock = threading.RLock()
    state._position_setpoint_gate = threading.RLock()
    state._experiment_session_id = "phase1-test"
    state._can_enabled_cache = {1: True, 2: True}
    state.set_planned_t_ref_path = lambda *_args, **_kwargs: {"status": "unknown"}
    operation = _operation(state)
    operation.owner = CandidateOwnerBinding("owner-1", {1: "poll", 2: "poll"})

    with pytest.raises(RuntimeError, match="did not confirm path admission"):
        operation._start_motion(threading.Event())

    assert operation._motion_started is True
    assert operation._path_id == "unexpected-active-path"


@pytest.mark.parametrize(
    ("cleanup_confirmed", "lease_released", "expected_status", "expected_outcome"),
    [
        (True, True, "cancelled", "cancelled"),
        (False, False, "failed", "cleanup_unconfirmed"),
    ],
)
def test_cancel_terminal_result_requires_cleanup_archive_and_lease_release(
    cleanup_confirmed,
    lease_released,
    expected_status,
    expected_outcome,
):
    class _Evidence:
        def __init__(self):
            self.outcome = None

        def fail_and_seal(self, _reason, *, cleanup_confirmed, session_outcome, cancel_requested):
            self.outcome = session_outcome if cleanup_confirmed else "cleanup_unconfirmed"
            return {
                "status": "failed",
                "archive_sealed": True,
                "archive_complete": False,
                "session_outcome": self.outcome,
                "cancel_requested": cancel_requested,
            }

    operation = _operation(object())
    evidence = _Evidence()
    operation._pin_owner = lambda: None
    operation._prepare_evidence = lambda: setattr(operation, "evidence", evidence)
    operation._capture_references = lambda: None
    operation._controlled_cleanup = lambda *, cancelled: setattr(
        operation, "_cleanup_confirmed", cleanup_confirmed
    ) or None
    operation._release_lease_if_safe = lambda: lease_released
    cancelled = threading.Event()
    cancelled.set()
    operation._cancel_accepted = True

    result = operation.run(cancelled)

    assert result["status"] == expected_status
    assert result["session_outcome"] == expected_outcome
    assert evidence.outcome == expected_outcome
    if not cleanup_confirmed:
        assert result["recovery_required"] is True
        assert result["control_lease_retained"] is True


@pytest.mark.parametrize(
    ("cleanup_confirmed", "expected_state", "expected_outcome"),
    [
        (True, CandidateState.CANCELLED, "cancelled"),
        (False, CandidateState.FAILED, "cleanup_unconfirmed"),
    ],
)
def test_accepted_cancel_manifest_matches_api_terminal_state(
    cleanup_confirmed,
    expected_state,
    expected_outcome,
):
    class _Evidence:
        def __init__(self):
            self.outcome = None

        def fail_and_seal(
            self,
            _reason,
            *,
            cleanup_confirmed,
            session_outcome,
            cancel_requested,
        ):
            self.outcome = session_outcome if cleanup_confirmed else "cleanup_unconfirmed"
            return {
                "status": "failed",
                "archive_sealed": True,
                "archive_complete": False,
                "session_outcome": self.outcome,
                "manifest_session_outcome": self.outcome,
                "cancel_requested": cancel_requested,
            }

    operation = _operation(object())
    evidence = _Evidence()
    reference_capture_entered = threading.Event()
    allow_reference_capture = threading.Event()
    operation._pin_owner = lambda: None
    operation._prepare_evidence = lambda: setattr(operation, "evidence", evidence)

    def capture_references():
        reference_capture_entered.set()
        wait_until(allow_reference_capture.is_set)

    operation._capture_references = capture_references
    operation._update_run_metadata = lambda: None
    operation._controlled_cleanup = lambda *, cancelled: setattr(
        operation, "_cleanup_confirmed", cleanup_confirmed
    )
    operation._release_lease_if_safe = lambda: cleanup_confirmed
    session = Phase1CandidateSession("phase1-cancelled", operation)
    session.start()
    wait_until(reference_capture_entered.is_set)

    cancelling = session.cancel()
    assert cancelling.state == CandidateState.CANCELLING
    assert cancelling.cancellation_control_state == "cancelled_before_motion"
    allow_reference_capture.set()
    terminal = session.wait(timeout_seconds=LONGER_THAN_A_STOP)

    assert terminal.state == expected_state
    assert terminal.result["status"] == ("cancelled" if cleanup_confirmed else "failed")
    assert terminal.result["session_outcome"] == evidence.outcome == expected_outcome
    assert terminal.result["manifest_session_outcome"] == evidence.outcome


def test_cancel_racing_archive_finalization_cannot_change_terminal_outcome():
    class _Evidence:
        def __init__(self):
            self.finalization_started = threading.Event()
            self.allow_finalization = threading.Event()
            self.manifest_outcome = None

        def update_session_metadata(self, _metadata):
            pass

        def build_and_archive(self, **_kwargs):
            self.finalization_started.set()
            wait_until(self.allow_finalization.is_set)
            self.manifest_outcome = "phase1_single_candidate_completed"
            return {
                "status": "complete",
                "archive_sealed": True,
                "archive_complete": True,
                "session_outcome": "phase1_single_candidate_completed",
            }

    operation = _operation(object())
    evidence = _Evidence()
    operation._pin_owner = lambda: None
    operation._prepare_evidence = lambda: setattr(operation, "evidence", evidence)
    operation._capture_references = lambda: None
    operation._update_run_metadata = lambda: None

    def start_motion(_cancelled):
        operation._motion_start = 1.0
        operation._path_id = "path-finalizing"
        operation._reference_generation = 3

    operation._start_motion = start_motion
    operation._wait_motion = lambda _cancelled: None
    operation._wait_for_settle_cycles = lambda _cancelled: None
    operation._last_moving_f5_time = lambda: 2.0
    operation._settle_time_bounds = lambda: (2.1, 2.3)
    operation._controlled_cleanup = lambda *, cancelled: setattr(
        operation, "_cleanup_confirmed", True
    )
    operation._release_lease_if_safe = lambda: True
    session = Phase1CandidateSession("phase1-finalizing", operation)

    assert session.start().state == CandidateState.RUNNING
    wait_until(evidence.finalization_started.is_set)
    during_finalization = session.cancel()
    assert during_finalization.state == CandidateState.RUNNING
    assert during_finalization.cancellation_requested is False
    assert during_finalization.cancellation_control_state == "too_late_finalizing"

    evidence.allow_finalization.set()
    terminal = session.wait(timeout_seconds=LONGER_THAN_A_STOP)
    assert terminal.state == CandidateState.COMPLETED
    assert terminal.cancellation_requested is False
    assert terminal.result["status"] == "complete"
    assert terminal.result["session_outcome"] == "phase1_single_candidate_completed"
    assert terminal.result["session_outcome"] == evidence.manifest_outcome


def test_owner_identity_change_is_fail_closed():
    state = type("State", (), {"_can_owner": type("Owner", (), {"instance_id": "other", "running": True})()})()
    operation = _operation(state)
    operation.owner = CandidateOwnerBinding("owner-1", {1: "poll", 2: "poll"})
    with pytest.raises(RuntimeError, match="identity changed"):
        operation._check_owner()


def test_archive_start_failure_never_starts_motion(monkeypatch):
    class _Power:
        def read(self):
            return type("Power", (), {"logical_on": True})()

    class _CaptureMotion(_Motion):
        def __init__(self):
            super().__init__(active=False)
            self.references = set()

        def has_reference(self, axis):
            return axis in self.references

    class _CaptureState:
        def __init__(self):
            self._motor_command_gate = threading.RLock()
            self._experiment_lock = threading.RLock()
            self._position_setpoint_gate = threading.RLock()
            self._experiment_session_id = "phase1-test"
            self._experiment_motion_mode = "phase1_candidate"
            self._can_owner = _Owner()
            self._stationary_encoder_capture_reserved = False
            self._can_enabled_cache = {1: True, 2: True}
            self._control_priority = threading.Event()
            self.motor_power = _Power()
            self.motion_runtime = _CaptureMotion()
            self.path_starts = 0
            self.disabled = []
            self.fail_reference_axis = None
            self.disable_fail_nodes = set()

        def stationary_capture_reserved(self):
            return self._stationary_encoder_capture_reserved

        def _active_speed_nodes(self):
            return []

        def capture_position_reference(self, axis, **_kwargs):
            if axis == self.fail_reference_axis:
                return {"status": "failed", "reason": "synthetic reference failure"}
            self.motion_runtime.references.add(axis)
            return {"status": "ok"}

        def release_position_reference(self, axis, *, source):
            self.motion_runtime.references.remove(axis)
            return {"status": "ok"}

        def set_can_enable(self, axis, enabled):
            self.disabled.append((axis, enabled))
            if not enabled and axis in self.disable_fail_nodes:
                return {"status": "failed", "enabled": True}
            self._can_enabled_cache[axis] = enabled
            return {"status": "ok", "enabled": False}

        def set_planned_t_ref_path(self, *_args, **_kwargs):
            self.path_starts += 1
            raise AssertionError("motion must not start after archive setup failure")

        @property
        def runtime_identity(self):
            return {"component": "test"}

    class _ArchiveFailure:
        def __init__(self, *_args, **_kwargs):
            pass

        def start(self):
            raise OSError("archive root is not writable")

        def fail_and_seal(self, reason, *, cleanup_confirmed):
            return {
                "status": "failed",
                "reason": reason,
                "archive_sealed": False,
                "cleanup_confirmed": cleanup_confirmed,
            }

    monkeypatch.setattr(phase1_candidate_operation, "Phase1CandidateEvidence", _ArchiveFailure)
    state = _CaptureState()
    operation = Phase1CandidateOperation(
        _control(state),
        "phase1-test",
        Phase1CandidateRequest(1, 10.0, 3.0, 100, True),
        "/unwritable",
    )
    result = operation.run(threading.Event())
    assert result["status"] == "failed"
    assert state.path_starts == 0
    assert state.disabled == [(1, False), (2, False)]


def test_reference_startup_failure_and_unconfirmed_disable_retain_exclusive_lease():
    class _Power:
        def read(self):
            return type("Power", (), {"logical_on": True})()

    class _CaptureMotion(_Motion):
        def __init__(self):
            super().__init__(active=False)
            self.references = set()

        def has_reference(self, axis):
            return axis in self.references

    class _State:
        def __init__(self):
            self._motor_command_gate = threading.RLock()
            self._experiment_lock = threading.RLock()
            self._position_setpoint_gate = threading.RLock()
            self._experiment_session_id = "phase1-test"
            self._experiment_motion_mode = "phase1_candidate"
            self._can_owner = _Owner()
            self._stationary_encoder_capture_reserved = False
            self._can_enabled_cache = {1: True, 2: True}
            self._control_priority = threading.Event()
            self.motor_power = _Power()
            self.motion_runtime = _CaptureMotion()
            self.fail_reference_axis = 2
            self.disabled = []
            self.path_starts = 0

        def stationary_capture_reserved(self):
            return self._stationary_encoder_capture_reserved

        def _active_speed_nodes(self):
            return []

        def capture_position_reference(self, axis, **_kwargs):
            if axis == self.fail_reference_axis:
                return {"status": "failed", "reason": "synthetic reference failure"}
            self.motion_runtime.references.add(axis)
            return {"status": "ok"}

        def release_position_reference(self, axis, *, source):
            self.motion_runtime.references.discard(axis)
            return {"status": "ok"}

        def set_can_enable(self, axis, enabled):
            self.disabled.append((axis, enabled))
            if not enabled and axis == 2:
                return {"status": "failed", "enabled": True}
            self._can_enabled_cache[axis] = enabled
            return {"status": "ok", "enabled": False}

        def set_planned_t_ref_path(self, *_args, experiment_session_id=None, **_kwargs):
            if self._experiment_session_id != experiment_session_id:
                return {"status": "blocked", "reason": "experiment owns control channel"}
            self.path_starts += 1
            return {"status": "ok"}

    state = _State()
    operation = Phase1CandidateOperation(
        _control(state),
        "phase1-test",
        Phase1CandidateRequest(1, 10.0, 3.0, 100, True),
        "/tmp/unused-phase1-candidate-test",
    )
    result = operation.run(threading.Event())
    assert result["status"] == "failed"
    assert result["control_cleanup_confirmed"] is False
    assert result["control_lease_retained"] is True
    assert state._experiment_session_id == "phase1-test"
    assert state._can_enabled_cache == {1: False, 2: True}
    assert state.set_planned_t_ref_path([{}], t_ref_seconds=1, update_rate_hz=100)["status"] == "blocked"
    assert state.path_starts == 0
