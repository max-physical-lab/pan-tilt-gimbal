"""Lifecycle for one asynchronous Phase 1 motion candidate.

This module owns session identity, cancellation linearization and status only.
The injected operation owns CAN, motion, evidence collection and persistence.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import math
import threading
from typing import Any, Protocol

from gimbalctl.motion.runtime_model import SUPPORTED_POSITION_UPDATE_RATES_HZ


@dataclass(frozen=True, slots=True)
class Phase1CandidateRequest:
    """One static A-to-B target used by a controlled research canary."""

    axis: int
    target_degrees: float
    t_ref_seconds: float
    update_rate_hz: int
    torque_release_canary_confirmed: bool

    def __post_init__(self) -> None:
        if type(self.axis) is not int or self.axis not in {1, 2}:
            raise ValueError("axis must be Pan (1) or Tilt (2)")
        for name, value in (("target_degrees", self.target_degrees), ("t_ref_seconds", self.t_ref_seconds)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
                raise ValueError(f"{name} must be a finite number")
        if self.target_degrees == 0:
            raise ValueError("target_degrees must produce a non-zero single-axis move")
        if self.axis == 1 and abs(float(self.target_degrees)) > 60.0:
            raise ValueError("Pan target must remain within ±60 degrees of the fresh reference")
        if float(self.t_ref_seconds) <= 0:
            raise ValueError("t_ref_seconds must be positive")
        if type(self.update_rate_hz) is not int or self.update_rate_hz not in SUPPORTED_POSITION_UPDATE_RATES_HZ:
            raise ValueError("update_rate_hz is not supported by the current motion runtime")
        if self.torque_release_canary_confirmed is not True:
            raise ValueError("supervised torque-release canary confirmation is required")


class CandidateState(StrEnum):
    CREATED = "created"
    RUNNING = "running"
    CANCELLING = "cancelling"
    COMPLETED = "completed"
    CANCELLED = "cancelled"
    FAILED = "failed"


class CandidateOperation(Protocol):
    def run(self, cancelled: threading.Event) -> dict[str, object]: ...

    def cancel(self) -> str: ...


@dataclass(frozen=True, slots=True)
class CandidateSnapshot:
    session_id: str
    state: CandidateState
    started: bool
    cancellation_requested: bool
    cancellation_control_state: str | None
    worker_running: bool
    result: dict[str, object] | None
    error: str | None

    def as_dict(self) -> dict[str, Any]:
        return {
            "session_id": self.session_id,
            "state": self.state.value,
            "started": self.started,
            "cancellation_requested": self.cancellation_requested,
            "cancellation_control_state": self.cancellation_control_state,
            "worker_running": self.worker_running,
            "result": self.result,
            "error": self.error,
        }


class Phase1CandidateSession:
    """Run one candidate and preserve terminal state for API readback."""

    def __init__(self, session_id: str, operation: CandidateOperation) -> None:
        if not session_id or not isinstance(session_id, str):
            raise ValueError("session_id must be a non-empty string")
        self.session_id = session_id
        self._operation = operation
        self._cancelled = threading.Event()
        self._lock = threading.RLock()
        self._state = CandidateState.CREATED
        self._worker: threading.Thread | None = None
        self._result: dict[str, object] | None = None
        self._error: str | None = None
        self._cancellation_control_state: str | None = None

    def start(self) -> CandidateSnapshot:
        with self._lock:
            if self._worker is not None:
                raise RuntimeError("candidate session can only start once")
            self._state = CandidateState.RUNNING
            self._worker = threading.Thread(
                target=self._run,
                name=f"phase1-candidate-{self.session_id}",
                daemon=False,
            )
            try:
                self._worker.start()
            except Exception as error:
                self._worker = None
                self._state = CandidateState.FAILED
                self._error = f"worker_start_failed: {type(error).__name__}: {error}"
        return self.status()

    def cancel(self) -> CandidateSnapshot:
        with self._lock:
            if self._state in {CandidateState.COMPLETED, CandidateState.CANCELLED, CandidateState.FAILED}:
                return self._snapshot_locked()
            if self._worker is None:
                raise RuntimeError("candidate session has not started")
            if not self._cancelled.is_set():
                # The operation synchronizes with planner admission and does
                # not return "stop_accepted" until the owner accepts a stop.
                # Keep the session RUNNING if that request fails so callers
                # cannot mistake an unaccepted stop for a successful cancel.
                control_state = self._operation.cancel()
                self._cancellation_control_state = control_state
                if control_state == "too_late_finalizing":
                    return self._snapshot_locked()
                self._cancelled.set()
                self._state = CandidateState.CANCELLING
        return self.status()

    def status(self) -> CandidateSnapshot:
        with self._lock:
            return self._snapshot_locked()

    def wait(self, timeout_seconds: float | None = None) -> CandidateSnapshot:
        with self._lock:
            worker = self._worker
        if worker is not None:
            worker.join(timeout_seconds)
        return self.status()

    def _run(self) -> None:
        try:
            result = self._operation.run(self._cancelled)
        except Exception as error:
            with self._lock:
                self._error = f"{type(error).__name__}: {error}"
                self._state = CandidateState.FAILED
            return
        with self._lock:
            self._result = result
            if self._cancelled.is_set() and result.get("status") == "cancelled":
                self._state = CandidateState.CANCELLED
            elif result.get("status") == "complete":
                self._state = CandidateState.COMPLETED
            else:
                self._state = CandidateState.FAILED
                self._error = str(result.get("reason") or "candidate_evidence_incomplete")

    def _snapshot_locked(self) -> CandidateSnapshot:
        worker = self._worker
        return CandidateSnapshot(
            session_id=self.session_id,
            state=self._state,
            started=worker is not None,
            cancellation_requested=self._cancelled.is_set(),
            cancellation_control_state=self._cancellation_control_state,
            worker_running=worker is not None and worker.is_alive(),
            result=None if self._result is None else dict(self._result),
            error=self._error,
        )
