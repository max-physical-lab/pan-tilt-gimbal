"""Single-session admission and lookup for Phase 1 candidate operations."""

from __future__ import annotations

from pathlib import Path
import threading
import uuid

from gimbalctl.phase1.candidate.control import Phase1CandidateControlPort
from gimbalctl.phase1.candidate.session import Phase1CandidateRequest, Phase1CandidateSession

from phase1_api.candidate_operation import Phase1CandidateOperation


class Phase1CandidateService:
    def __init__(self, control: Phase1CandidateControlPort, *, archive_root: Path) -> None:
        self.control = control
        self.archive_root = Path(archive_root)
        self._lock = threading.RLock()
        self._session: Phase1CandidateSession | None = None

    def start(self, request: Phase1CandidateRequest) -> dict[str, object]:
        with self._lock:
            if self._session is not None and self._session.status().worker_running:
                raise RuntimeError("a Phase 1 candidate is already running")
            session_id = f"phase1-{uuid.uuid4().hex}"
            self.control.reserve_candidate(session_id)
            operation = Phase1CandidateOperation(
                self.control,
                session_id,
                request,
                self.archive_root,
            )
            session = Phase1CandidateSession(session_id, operation)
            self._session = session
            snapshot = session.start()
            if snapshot.state.value == "failed" and not snapshot.worker_running:
                self.control.abandon_candidate_reservation(session_id)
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
