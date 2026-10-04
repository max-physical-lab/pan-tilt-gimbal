"""Single-session admission and lookup for Phase 1 candidate operations."""

from __future__ import annotations

from pathlib import Path
import threading
import uuid
from typing import Any

from gimbalctl.phase1_candidate_session import Phase1CandidateRequest, Phase1CandidateSession

from phase1_candidate_operation import Phase1CandidateOperation


class Phase1CandidateService:
    def __init__(self, state: Any, *, archive_root: Path) -> None:
        self.state = state
        self.archive_root = Path(archive_root)
        self._lock = threading.RLock()
        self._session: Phase1CandidateSession | None = None

    def start(self, request: Phase1CandidateRequest) -> dict[str, object]:
        with self._lock, self.state._motor_command_gate, self.state._experiment_lock:
            if self._session is not None and self._session.status().worker_running:
                raise RuntimeError("a Phase 1 candidate is already running")
            self._preflight_locked()
            session_id = f"phase1-{uuid.uuid4().hex}"
            self.state._set_motion_study_active(session_id, "phase1_candidate")
            operation = Phase1CandidateOperation(
                self.state,
                session_id,
                request,
                self.archive_root,
            )
            session = Phase1CandidateSession(session_id, operation)
            self._session = session
            snapshot = session.start()
            if snapshot.state.value == "failed" and not snapshot.worker_running:
                self.state._experiment_session_id = None
                self.state._experiment_motion_mode = None
                raise RuntimeError(snapshot.error or "candidate worker did not start")
            return {"status": "accepted", "session": snapshot.as_dict()}

    def cancel(self, session_id: str | None = None) -> dict[str, object]:
        with self._lock:
            session = self._session
            if session is None:
                raise RuntimeError("there is no Phase 1 candidate session")
            if session_id is not None and session_id != session.session_id:
                raise RuntimeError("session_id does not match the active candidate")
        return {"status": "ok", "session": session.cancel().as_dict()}

    def snapshot(self) -> dict[str, object]:
        with self._lock:
            session = self._session
        return {
            "status": "ok",
            "experiment": None if session is None else session.status().as_dict(),
        }

    def close(self, *, timeout_seconds: float) -> bool:
        """Cancel and join the non-daemon candidate worker during API shutdown."""
        with self._lock:
            session = self._session
        if session is None or not session.status().worker_running:
            return True
        try:
            session.cancel()
        finally:
            terminal = session.wait(timeout_seconds=timeout_seconds)
        return not terminal.worker_running

    def _preflight_locked(self) -> None:
        state = self.state
        if state._experiment_session_id is not None:
            raise RuntimeError("another experiment owns the control channel")
        if getattr(state, "_stationary_encoder_capture_reserved", False):
            raise RuntimeError("stationary encoder capture owns CAN polling")
        owner = getattr(state, "_can_owner", None)
        if owner is None or not owner.running:
            raise RuntimeError("the existing monolithic CAN owner is unavailable")
        if not state.motor_power.read().logical_on:
            raise RuntimeError("motor power GPIO17 must already be on")
        if state.motion_runtime.has_active_motion() or state._active_speed_nodes():
            raise RuntimeError("motion or speed lease is active")
        if any(state.motion_runtime.has_reference(axis) for axis in (1, 2)):
            raise RuntimeError("release planned-position references before starting a candidate")
        with state._speed_generation_lock:
            enabled = dict(state._can_enabled_cache)
        if any(enabled.get(axis) is not True for axis in (1, 2)):
            raise RuntimeError("both drives must be confirmed enabled before candidate admission")
