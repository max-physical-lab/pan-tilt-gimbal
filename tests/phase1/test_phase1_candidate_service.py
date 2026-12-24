from __future__ import annotations

import threading

import pytest

from gimbalctl.phase1.candidate.session import Phase1CandidateRequest
from tools.phase1_api import candidate_service as phase1_candidate_service
from tools.phase1_api.candidate_api_adapter import Phase1CandidateApiAdapter
from waiting import LONGER_THAN_A_STOP, join, wait_until


class _Power:
    def read(self):
        return type("Power", (), {"logical_on": True})()


class _Motion:
    def has_active_motion(self):
        return False

    def has_reference(self, _axis):
        return False


class _Owner:
    running = True


class _State:
    def __init__(self):
        self._motor_command_gate = threading.RLock()
        self._experiment_lock = threading.RLock()
        self._experiment_session_id = None
        self._experiment_motion_mode = None
        self._stationary_encoder_capture_reserved = False
        self._owner = _Owner()
        self.motor_power = _Power()
        self.motion_runtime = _Motion()
        self._can_enabled_cache = {1: True, 2: True}
        self._can_enabled_lock = threading.Lock()
        self._active_speed_nodes = lambda: []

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

    def _set_motion_study_active(self, session_id, mode):
        with self._motor_command_gate, self._experiment_lock:
            if session_id is None:
                if self._experiment_motion_mode != mode:
                    raise RuntimeError("owner mismatch")
                self._experiment_session_id = None
                self._experiment_motion_mode = None
                return
            if self._experiment_session_id is not None:
                raise RuntimeError("busy")
            self._experiment_session_id = session_id
            self._experiment_motion_mode = mode


class _BlockingOperation:
    def __init__(self, control, session_id, _request, _root):
        self.control = control
        self.session_id = session_id
        self.done = threading.Event()

    def run(self, cancelled):
        wait_until(self.done.is_set)
        self.control.abandon_candidate_reservation(self.session_id)
        return {"status": "failed", "reason": "cancelled"}

    def cancel(self):
        self.done.set()


def test_candidate_admission_atomically_reserves_experiment_gate(monkeypatch, tmp_path):
    monkeypatch.setattr(phase1_candidate_service, "Phase1CandidateOperation", _BlockingOperation)
    state = _State()
    service = phase1_candidate_service.Phase1CandidateService(
        Phase1CandidateApiAdapter(state), archive_root=tmp_path
    )
    request = Phase1CandidateRequest(1, 10.0, 3.0, 100, True)
    accepted = service.start(request)
    session_id = accepted["session"]["session_id"]
    assert state._experiment_session_id == session_id
    with pytest.raises(RuntimeError, match="candidate is already running"):
        service.start(request)
    assert service.close(timeout_seconds=1.0) is True
    assert service._session.wait(timeout_seconds=LONGER_THAN_A_STOP).worker_running is False
    assert state._experiment_session_id is None


def test_concurrent_services_cannot_both_reserve_candidate(monkeypatch, tmp_path):
    monkeypatch.setattr(phase1_candidate_service, "Phase1CandidateOperation", _BlockingOperation)
    state = _State()
    services = [
        phase1_candidate_service.Phase1CandidateService(
            Phase1CandidateApiAdapter(state), archive_root=tmp_path
        )
        for _ in range(2)
    ]
    request = Phase1CandidateRequest(1, 10.0, 3.0, 100, True)
    start_gate = threading.Barrier(3)
    accepted = []
    rejected = []

    def start(service):
        start_gate.wait()
        try:
            accepted.append((service, service.start(request)))
        except RuntimeError as error:
            rejected.append(str(error))

    workers = [threading.Thread(target=start, args=(service,)) for service in services]
    for worker in workers:
        worker.start()
    start_gate.wait()
    for worker in workers:
        join(worker)

    assert len(accepted) == 1
    assert len(rejected) == 1
    winning_service, response = accepted[0]
    assert state._experiment_session_id == response["session"]["session_id"]
    assert winning_service.close(timeout_seconds=1.0) is True
    assert state._experiment_session_id is None
