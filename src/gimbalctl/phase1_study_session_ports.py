"""Lifecycle-aware decorators for the two Phase 1 coordinator ports."""

from __future__ import annotations

import threading
from typing import Callable

from .phase1_study_coordinator_contracts import (
    MotionCandidateCancelled,
    MotionCandidatePort,
    MotionCandidateRequest,
    RateQualificationPort,
    RateTrialCancelled,
    RateTrialRequest,
)


class CancellableRatePort:
    """Track active rate trials and stop dispatching after cancellation."""

    def __init__(
        self,
        delegate: RateQualificationPort,
        cancelled: threading.Event,
        on_start: Callable[[RateTrialRequest], None],
        on_finish: Callable[[], None],
    ) -> None:
        self._delegate = delegate
        self._cancelled = cancelled
        self._on_start = on_start
        self._on_finish = on_finish

    def run_rate_trial(self, request: RateTrialRequest):
        if self._cancelled.is_set():
            return RateTrialCancelled("session cancellation requested")
        self._on_start(request)
        try:
            return self._delegate.run_rate_trial(request)
        finally:
            self._on_finish()


class CancellableCandidatePort:
    """Track active motion candidates and stop dispatching after cancellation."""

    def __init__(
        self,
        delegate: MotionCandidatePort,
        cancelled: threading.Event,
        on_start: Callable[[MotionCandidateRequest], None],
        on_finish: Callable[[], None],
    ) -> None:
        self._delegate = delegate
        self._cancelled = cancelled
        self._on_start = on_start
        self._on_finish = on_finish

    def run_candidate(self, request: MotionCandidateRequest):
        if self._cancelled.is_set():
            return MotionCandidateCancelled("session cancellation requested")
        self._on_start(request)
        try:
            return self._delegate.run_candidate(request)
        finally:
            self._on_finish()
