from __future__ import annotations

import threading
import time

import pytest

from gimbalctl.phase1_candidate_session import Phase1CandidateRequest
from tools import phase1_candidate_operation
from tools.phase1_candidate_operation import Phase1CandidateOperation


class _Motion:
    def __init__(self, *, active: bool):
        self.active = active
        self.axis_state = "moving" if active else "settled"

    def has_active_motion(self):
        return self.active

    def state_for_axis(self, _axis):
        return self.axis_state

    def has_reference(self, _axis):
        return False


class _Owner:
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
    def __init__(self, *, active: bool):
        self.motion_runtime = _Motion(active=active)
        self.stop_calls = []
        self.disabled = []
        self.owner = _Owner()
        self._can_owner = self.owner

    def stop_planned_position(self, axis):
        self.stop_calls.append(axis)
        return {"status": "stopping"}

    def release_position_reference(self, axis):
        return {"status": "ok"}

    def set_can_enable(self, axis, enabled):
        self.disabled.append((axis, enabled))
        return {"status": "ok", "enabled": False}


def _operation(state):
    return Phase1CandidateOperation(
        state,
        "phase1-test",
        Phase1CandidateRequest(1, 10.0, 3.0, 100, True),
        "/tmp/unused-phase1-candidate-test",
    )


def test_cancel_uses_planner_stop_but_does_not_claim_stop_completion():
    state = _State(active=True)
    operation = _operation(state)
    operation.owner = state.owner
    operation._motion_started = True
    operation.cancel()
    assert state.stop_calls == [1]
    with pytest.raises(RuntimeError, match="did not reach settled"):
        operation._wait_until_settled(deadline=time.monotonic() + 0.01)


def test_cleanup_releases_references_and_torque_only_after_settled():
    state = _State(active=False)
    operation = _operation(state)
    operation.owner = state.owner
    operation._motion_started = True
    assert operation._controlled_cleanup(cancelled=threading.Event()) is None
    assert operation._cleanup_confirmed is True
    assert state.disabled == [(1, False), (2, False)]


def test_owner_identity_change_is_fail_closed():
    state = type("State", (), {"_can_owner": object()})()
    operation = _operation(state)
    operation.owner = object()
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
            self._speed_generation_lock = threading.Lock()
            self._experiment_session_id = "phase1-test"
            self._experiment_motion_mode = "phase1_candidate"
            self._can_owner = _Owner()
            self._stationary_encoder_capture_reserved = False
            self._can_enabled_cache = {1: True, 2: True}
            self._speed_lease_until = {1: 0.0, 2: 0.0}
            self._speed_lease_speed = {1: 0, 2: 0}
            self._speed_last_command_at = {1: 0.0, 2: 0.0}
            self._motion_sample_until = {1: 0.0, 2: 0.0}
            self._control_priority = threading.Event()
            self.motor_power = _Power()
            self.motion_runtime = _CaptureMotion()
            self.path_starts = 0
            self.disabled = []

        def _active_speed_nodes(self):
            return []

        def capture_position_reference(self, axis, **_kwargs):
            self.motion_runtime.references.add(axis)
            return {"status": "ok"}

        def release_position_reference(self, axis):
            self.motion_runtime.references.remove(axis)
            return {"status": "ok"}

        def set_can_enable(self, axis, enabled):
            self.disabled.append((axis, enabled))
            return {"status": "ok", "enabled": False}

        def set_planned_t_ref_path(self, *_args, **_kwargs):
            self.path_starts += 1
            raise AssertionError("motion must not start after archive setup failure")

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
        state,
        "phase1-test",
        Phase1CandidateRequest(1, 10.0, 3.0, 100, True),
        "/unwritable",
    )
    result = operation.run(threading.Event())
    assert result["status"] == "failed"
    assert state.path_starts == 0
    assert state.disabled == [(1, False), (2, False)]
