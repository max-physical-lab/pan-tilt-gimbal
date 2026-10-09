"""Cancellable offline operation-start/wait adapters for Phase 1 ports.

An adapter's ``start_*`` method is the short command-admission boundary. It
must return a cancellable operation handle promptly and must not wait for the
motion to finish. The shared gate serializes that start with cancellation;
waiting for completion happens after releasing the gate.
"""

from __future__ import annotations

import threading
from typing import Callable, Protocol

from gimbalctl.phase1.coordinator_contracts import (
    MotionCandidateCancelled,
    MotionCandidateFailed,
    MotionCandidateRequest,
    MotionCandidatePortResult,
    RateTrialCancelled,
    RateTrialFailed,
    RateTrialPortResult,
    RateTrialRequest,
)


class RateTrialOperation(Protocol):
    """One admitted rate trial, with a fast interrupt and blocking result wait."""

    def cancel(self) -> None: ...

    def wait(self) -> RateTrialPortResult: ...


class RateTrialOperationPort(Protocol):
    """Admit a trial promptly; return its handle before waiting for completion."""

    def start_rate_trial(self, request: RateTrialRequest) -> RateTrialOperation: ...


class MotionCandidateOperation(Protocol):
    """One admitted candidate, with a fast interrupt and blocking result wait."""

    def cancel(self) -> None: ...

    def wait(self) -> MotionCandidatePortResult: ...


class MotionCandidateOperationPort(Protocol):
    """Admit a candidate promptly; return its handle before waiting for completion."""

    def start_candidate(self, request: MotionCandidateRequest) -> MotionCandidateOperation: ...


class CancellableRatePort:
    """Adapt operation handles to the coordinator's synchronous port contract."""

    def __init__(
        self,
        delegate: RateTrialOperationPort,
        cancelled: threading.Event,
        dispatch_lock: threading.Lock,
        ensure_healthy: Callable[[], None],
        on_not_dispatched: Callable[[RateTrialRequest, str, str], None],
        on_start: Callable[[RateTrialRequest], None],
        on_result: Callable[[RateTrialRequest, RateTrialPortResult | None, str | None], None],
        on_finish: Callable[[], None],
    ) -> None:
        self._delegate = delegate
        self._cancelled = cancelled
        self._dispatch_lock = dispatch_lock
        self._ensure_healthy = ensure_healthy
        self._on_not_dispatched = on_not_dispatched
        self._on_start = on_start
        self._on_result = on_result
        self._on_finish = on_finish
        self._active: RateTrialOperation | None = None
        self._active_cancel_issued = False

    def run_rate_trial(self, request: RateTrialRequest) -> RateTrialPortResult:
        with self._dispatch_lock:
            if self._cancelled.is_set():
                self._on_not_dispatched(request, "cancelled", "session cancellation requested")
                return RateTrialCancelled("session cancellation requested")
            try:
                self._ensure_healthy()
            except Exception as error:
                reason = f"evidence capture is unhealthy: {type(error).__name__}: {error}"
                self._on_not_dispatched(request, "failed", reason)
                return RateTrialFailed(reason)
            self._on_start(request)
            try:
                operation = self._delegate.start_rate_trial(request)
                _validate_operation(operation, "rate trial")
            except Exception as error:
                reason = f"{type(error).__name__}: {error}"
                try:
                    self._on_result(request, None, reason)
                finally:
                    self._on_finish()
                raise
            self._active = operation
            self._active_cancel_issued = False

        try:
            result = operation.wait()
        except Exception as error:
            reason = f"{type(error).__name__}: {error}"
            try:
                self._on_result(request, None, reason)
            finally:
                self._finish(operation)
            raise
        try:
            self._on_result(request, result, None)
            return result
        finally:
            self._finish(operation)

    def cancel_active_locked(self) -> Callable[[], None] | None:
        """Return a handle interrupt once; caller must hold the dispatch gate."""

        if self._active is None or self._active_cancel_issued:
            return None
        self._active_cancel_issued = True
        return self._active.cancel

    def _finish(self, operation: RateTrialOperation) -> None:
        with self._dispatch_lock:
            if self._active is operation:
                self._active = None
                self._active_cancel_issued = False
        self._on_finish()


class CancellableCandidatePort:
    """Adapt candidate operation handles to the coordinator's sync contract."""

    def __init__(
        self,
        delegate: MotionCandidateOperationPort,
        cancelled: threading.Event,
        dispatch_lock: threading.Lock,
        ensure_healthy: Callable[[], None],
        on_not_dispatched: Callable[[MotionCandidateRequest, str, str], None],
        on_start: Callable[[MotionCandidateRequest], None],
        on_finish: Callable[[], None],
        on_result: Callable[[MotionCandidateRequest, MotionCandidatePortResult | None, str | None], None] | None = None,
    ) -> None:
        self._delegate = delegate
        self._cancelled = cancelled
        self._dispatch_lock = dispatch_lock
        self._ensure_healthy = ensure_healthy
        self._on_not_dispatched = on_not_dispatched
        self._on_start = on_start
        self._on_finish = on_finish
        self._on_result = on_result or (lambda _request, _result, _error: None)
        self._active: MotionCandidateOperation | None = None
        self._active_cancel_issued = False

    def run_candidate(self, request: MotionCandidateRequest) -> MotionCandidatePortResult:
        start_error: Exception | None = None
        with self._dispatch_lock:
            if self._cancelled.is_set():
                reason = "session cancellation requested"
                self._on_not_dispatched(request, "cancelled", reason)
                return MotionCandidateCancelled(reason)
            try:
                self._ensure_healthy()
            except Exception as error:
                reason = f"evidence capture is unhealthy: {type(error).__name__}: {error}"
                self._on_not_dispatched(request, "failed", reason)
                return MotionCandidateFailed(reason)
            self._on_start(request)
            try:
                operation = self._delegate.start_candidate(request)
                _validate_operation(operation, "motion candidate")
            except Exception as error:
                start_error = error
            else:
                self._active = operation
                self._active_cancel_issued = False

        if start_error is not None:
            self._on_finish()
            self._on_result(request, None, f"{type(start_error).__name__}: {start_error}")
            raise start_error

        try:
            result = operation.wait()
        except Exception as error:
            self._finish(operation)
            self._on_result(request, None, f"{type(error).__name__}: {error}")
            raise
        self._finish(operation)
        self._on_result(request, result, None)
        return result

    def cancel_active_locked(self) -> Callable[[], None] | None:
        """Return a handle interrupt once; caller must hold the dispatch gate."""

        if self._active is None or self._active_cancel_issued:
            return None
        self._active_cancel_issued = True
        return self._active.cancel

    def _finish(self, operation: MotionCandidateOperation) -> None:
        with self._dispatch_lock:
            if self._active is operation:
                self._active = None
                self._active_cancel_issued = False
        self._on_finish()


def _validate_operation(operation: object, label: str) -> None:
    if not callable(getattr(operation, "wait", None)) or not callable(getattr(operation, "cancel", None)):
        raise TypeError(f"{label} start must return a handle with wait() and cancel()")
