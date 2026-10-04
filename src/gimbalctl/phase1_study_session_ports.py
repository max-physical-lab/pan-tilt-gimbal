"""Lifecycle-aware decorators for the two Phase 1 coordinator ports."""

from __future__ import annotations

import threading
from typing import Callable

from .phase1_study_coordinator_contracts import (
    MotionCandidateCancelled,
    MotionCandidateFailed,
    MotionCandidatePort,
    MotionCandidateRequest,
    RateQualificationPort,
    RateTrialCancelled,
    RateTrialFailed,
    RateTrialPortResult,
    RateTrialRequest,
)


class CancellableRatePort:
    """Track active rate trials and stop dispatching after cancellation."""

    def __init__(
        self,
        delegate: RateQualificationPort,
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

    def run_rate_trial(self, request: RateTrialRequest):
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
            try:
                self._on_start(request)
            except Exception as error:
                reason = f"{type(error).__name__}: {error}"
                try:
                    self._on_result(request, None, reason)
                finally:
                    self._on_finish()
                raise
        try:
            result = self._delegate.run_rate_trial(request)
        except Exception as error:
            reason = f"{type(error).__name__}: {error}"
            try:
                self._on_result(request, None, reason)
            finally:
                self._on_finish()
            raise
        try:
            self._on_result(request, result, None)
            return result
        finally:
            self._on_finish()


class CancellableCandidatePort:
    """Track active motion candidates and stop dispatching after cancellation."""

    def __init__(
        self,
        delegate: MotionCandidatePort,
        cancelled: threading.Event,
        dispatch_lock: threading.Lock,
        ensure_healthy: Callable[[], None],
        on_not_dispatched: Callable[[MotionCandidateRequest, str, str], None],
        on_start: Callable[[MotionCandidateRequest], None],
        on_finish: Callable[[], None],
    ) -> None:
        self._delegate = delegate
        self._cancelled = cancelled
        self._dispatch_lock = dispatch_lock
        self._ensure_healthy = ensure_healthy
        self._on_not_dispatched = on_not_dispatched
        self._on_start = on_start
        self._on_finish = on_finish

    def run_candidate(self, request: MotionCandidateRequest):
        with self._dispatch_lock:
            if self._cancelled.is_set():
                reason = "session cancellation requested"
                self._on_not_dispatched(request, "cancelled", reason)
                return MotionCandidateCancelled("session cancellation requested")
            try:
                self._ensure_healthy()
            except Exception as error:
                reason = f"evidence capture is unhealthy: {type(error).__name__}: {error}"
                self._on_not_dispatched(request, "failed", reason)
                return MotionCandidateFailed(reason)
            self._on_start(request)
        try:
            return self._delegate.run_candidate(request)
        finally:
            self._on_finish()
