from __future__ import annotations

import ast
from pathlib import Path
import threading
from types import SimpleNamespace

from tools.phase1_candidate_api_adapter import Phase1CandidateApiAdapter
from tools.speed_lease_registry import SpeedLeaseRegistry


ROOT = Path(__file__).parents[1]


def _noop_speed_trace() -> SimpleNamespace:
    return SimpleNamespace(
        extend_sample_window=lambda *args, **kwargs: None,
        clear_sample_window=lambda *args, **kwargs: None,
        wake=lambda: None,
    )



class _Motion:
    def __init__(self) -> None:
        self.active = False
        self.references: set[int] = set()

    def has_active_motion(self) -> bool:
        return self.active

    def has_reference(self, axis: int) -> bool:
        return axis in self.references

    def snapshot(self) -> dict[str, object]:
        return {"axes": {"1": {"state": "ready"}, "2": {"state": "ready"}}}


class _EncoderMetrics:
    auto_return_uncertain = False
    auto_return_state = "disabled"


class _Feedback:
    class _Metrics:
        axes = {1: _EncoderMetrics(), 2: _EncoderMetrics()}

    def metrics(self):
        return self._Metrics()

    def samples_since_sequences(self, _cursors):
        return ()


class _Owner:
    running = True
    instance_id = "owner-a"
    encoder_feedback = _Feedback()


class _Power:
    def read(self):
        return type("PowerObservation", (), {"logical_on": True})()


class _ApiState:
    def __init__(self) -> None:
        self._motor_command_gate = threading.RLock()
        self._position_setpoint_gate = threading.RLock()
        self._experiment_lock = threading.RLock()
        self._can_enabled_lock = threading.Lock()
        self._experiment_session_id = None
        self._experiment_motion_mode = None
        self._stationary_encoder_capture_reserved = False
        self._owner = _Owner()
        self._can_enabled_cache = {1: True, 2: True}
        self.speed_lease_registry = SpeedLeaseRegistry((1, 2), lease_seconds=1.5)
        for axis in (1, 2):
            self.speed_lease_registry.claim(axis)
            self.speed_lease_registry.set_command(
                axis, 1, now=0.0, angular_velocity_rad_s=0.01
            )
        self._speed_trace = _noop_speed_trace()
        self._control_priority = threading.Event()
        self.motion_runtime = _Motion()
        self.motor_power = _Power()
        self.runtime_identity = {"component": "gimbal-control-runtime"}

    def _clear_motion_sample_window(self) -> None:
        self._speed_trace.clear_sample_window()

    def stationary_capture_reserved(self):
        return self._stationary_encoder_capture_reserved

    def current_can_owner(self):
        return self._owner

    def can_enabled_snapshot(self):
        return dict(self._can_enabled_cache)

    def can_enabled(self, axis):
        return self._can_enabled_cache.get(axis)

    def _clear_can_enabled_cache(self):
        self._can_enabled_cache.update({1: None, 2: None})

    def _active_speed_nodes(self):
        return []

    def _set_motion_study_active(self, session_id, mode):
        if session_id is None:
            assert self._experiment_motion_mode == mode
            self._experiment_session_id = None
            self._experiment_motion_mode = None
            return
        assert self._experiment_session_id is None
        self._experiment_session_id = session_id
        self._experiment_motion_mode = mode


def test_candidate_adapter_pins_existing_owner_and_fails_closed_on_owner_loss():
    state = _ApiState()
    control = Phase1CandidateApiAdapter(state)
    control.reserve_candidate("candidate-1")

    binding = control.pin_owner("candidate-1")
    assert binding.instance_id == "owner-a"
    assert dict(binding.encoder_sources_by_axis) == {1: "poll", 2: "poll"}
    assert control.owner_is_current(binding.instance_id)

    state._owner = _Owner()
    state._owner.instance_id = "owner-b"
    assert not control.owner_is_current(binding.instance_id)
    assert control.encoder_feedback_source(binding.instance_id) is None


def test_candidate_lease_release_requires_confirmed_safe_state():
    state = _ApiState()
    control = Phase1CandidateApiAdapter(state)
    control.reserve_candidate("candidate-2")
    assert control.release_candidate_lease_if_safe("candidate-2", cleanup_confirmed=True) is False

    state._can_enabled_cache.update({1: False, 2: False})
    assert control.release_candidate_lease_if_safe("candidate-2", cleanup_confirmed=True) is True
    assert state._experiment_session_id is None
    assert state._experiment_motion_mode is None
    assert all(state.speed_lease_registry.snapshot(axis).expires_at == 0 for axis in (1, 2))
    assert all(state.speed_lease_registry.snapshot(axis).speed_rpm == 0 for axis in (1, 2))
    assert not state._control_priority.is_set()


def test_candidate_use_case_collaborators_do_not_import_or_store_api_state():
    collaborators = (
        "phase1_candidate_operation.py",
        "phase1_candidate_feedback.py",
        "phase1_candidate_cleanup.py",
        "phase1_candidate_evidence.py",
        "phase1_candidate_capture.py",
        "phase1_candidate_window.py",
        "phase1_candidate_service.py",
    )
    for name in collaborators:
        source = (ROOT / "tools" / name).read_text(encoding="utf-8")
        tree = ast.parse(source)
        assert "self.state" not in source, name
        assert "state._can_owner" not in source, name
        assert "state.motion_runtime" not in source, name
        assert not any(
            isinstance(node, ast.ImportFrom)
            and node.module == "gimbal_control_api"
            for node in ast.walk(tree)
        ), name
