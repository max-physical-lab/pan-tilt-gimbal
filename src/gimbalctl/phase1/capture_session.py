"""Own one session's feedback identity and encoder-capture lifecycle."""

from __future__ import annotations

from dataclasses import dataclass
import threading
import time
from typing import Callable, Mapping
from types import MappingProxyType

from gimbalctl.phase1.archive.store import Phase1StudyArchive
from gimbalctl.encoder.feedback_models import EncoderAxisSampleWindow
from gimbalctl.phase1.encoder.capture import (
    EncoderCaptureResult,
    EncoderSampleWindowSource,
    Phase1StudyEncoderCapture,
)


class Phase1StudyCaptureError(RuntimeError):
    """The session no longer has continuous evidence from its pinned owner."""


@dataclass(frozen=True, slots=True)
class Phase1StudyCaptureSnapshot:
    started: bool
    closed: bool
    worker_running: bool
    result: EncoderCaptureResult | None
    reasons: tuple[str, ...]


class _PinnedFeedback:
    """Read-only adapter that rejects feedback from a recreated CAN owner."""

    def __init__(
        self,
        feedback: EncoderSampleWindowSource,
        current_feedback: Callable[[], EncoderSampleWindowSource | None],
    ) -> None:
        self._feedback = feedback
        self._current_feedback = current_feedback
        self._axis_to_node = MappingProxyType(dict(feedback.axis_to_node))

    @property
    def axis_to_node(self) -> Mapping[int, int]:
        return self._axis_to_node

    def samples_since_sequences(
        self,
        after_sequence_by_axis: Mapping[int, int],
    ) -> tuple[EncoderAxisSampleWindow, ...]:
        if self._current_feedback() is not self._feedback:
            raise Phase1StudyCaptureError(
                "CAN owner or Encoder feedback instance changed during the study"
            )
        if dict(self._feedback.axis_to_node) != dict(self._axis_to_node):
            raise Phase1StudyCaptureError("Encoder axis-to-node mapping changed during the study")
        return self._feedback.samples_since_sequences(after_sequence_by_axis)


class Phase1StudyCaptureSession:
    """Pin one existing owner's feedback ring and manage its capture worker.

    This class does not create or control a CAN owner. A coordinator supplies
    the active owner's read-only feedback source and starts capture before any
    reference capture or motion.
    """

    def __init__(
        self,
        *,
        archive: Phase1StudyArchive,
        current_feedback: Callable[[], EncoderSampleWindowSource | None],
        close_timeout_seconds: float = 5.0,
        expected_encoder_source: str | Mapping[int, str] | None = None,
    ) -> None:
        self.archive = archive
        self.current_feedback = current_feedback
        self.close_timeout_seconds = close_timeout_seconds
        self.expected_encoder_source = expected_encoder_source
        self._lock = threading.RLock()
        self._capture: Phase1StudyEncoderCapture | None = None
        self._pinned_feedback: EncoderSampleWindowSource | None = None
        self._axis_to_node: dict[int, int] | None = None
        self._started = False
        self._closed = False
        self._reasons: list[str] = []

    def start(self) -> Phase1StudyCaptureSnapshot:
        """Start from the latest per-axis sequence before the caller acts."""

        with self._lock:
            if self._capture is not None or self._closed:
                raise RuntimeError("Phase 1 capture session can only start once")
        try:
            feedback = self.current_feedback()
            if feedback is None:
                raise Phase1StudyCaptureError(
                    "the active CAN owner does not expose live Encoder feedback"
                )
            axes = dict(feedback.axis_to_node)
            if not axes:
                raise Phase1StudyCaptureError("the active CAN owner has no configured Encoder axes")
            initial = feedback.samples_since_sequences({axis: 0 for axis in axes})
            if (
                len(initial) != len(axes)
                or {window.axis for window in initial} != set(axes)
            ):
                raise Phase1StudyCaptureError(
                    "Encoder feedback snapshot did not include every configured axis"
                )
            cursors = {window.axis: window.latest_sequence for window in initial}
            capture = Phase1StudyEncoderCapture(
                _PinnedFeedback(feedback, self.current_feedback),
                self.archive,
                close_timeout_seconds=self.close_timeout_seconds,
                expected_source=self.expected_encoder_source,
            )
            with self._lock:
                self._pinned_feedback = feedback
                self._axis_to_node = axes
                self._capture = capture
            result = capture.start(after_sequence_by_axis=cursors)
            with self._lock:
                self._started = result.started
            self._append_event(
                "encoder_capture_started",
                {
                    "start_sequences": dict(result.start_sequences),
                    "axes_to_nodes": {str(axis): node for axis, node in axes.items()},
                },
            )
            return self.snapshot()
        except Exception as error:
            reason = f"Encoder capture did not start: {type(error).__name__}: {error}"
            self._remember_reason(reason)
            self._append_event("encoder_capture_start_failed", {"reason": reason})
            raise

    def assert_healthy(self) -> None:
        """Reject a lost owner, ring gap, or failed capture worker."""

        with self._lock:
            capture = self._capture
            pinned_feedback = self._pinned_feedback
            axis_to_node = self._axis_to_node
            started = self._started
            reasons = tuple(self._reasons)
        if reasons:
            raise Phase1StudyCaptureError("; ".join(reasons))
        if not started or capture is None or pinned_feedback is None:
            raise Phase1StudyCaptureError("Encoder evidence capture is not running")
        if self.current_feedback() is not pinned_feedback:
            reason = "CAN owner or Encoder feedback instance changed during the study"
            self._record_failure(reason)
            raise Phase1StudyCaptureError(reason)
        if axis_to_node is None or dict(pinned_feedback.axis_to_node) != axis_to_node:
            reason = "Encoder axis-to-node mapping changed during the study"
            self._record_failure(reason)
            raise Phase1StudyCaptureError(reason)
        result = capture.result()
        if result.fatal_error is not None or result.incomplete_reasons:
            failures = list(result.incomplete_reasons)
            if result.fatal_error is not None:
                failures.append(result.fatal_error)
            reason = "; ".join(dict.fromkeys(failures))
            self._record_failure(reason)
            raise Phase1StudyCaptureError(reason)

    def close(self) -> EncoderCaptureResult:
        """Stop the recorder and wait for its final ring snapshot.

        A join timeout preserves the live worker and can be retried. It never
        implies archive durability; sealing belongs to the archive layer.
        """

        with self._lock:
            capture = self._capture
            started = self._started
        if not started or capture is None:
            raise RuntimeError("Encoder capture session did not start")
        result = capture.close()
        if not result.closed:
            raise TimeoutError("Encoder capture worker did not close cleanly")
        with self._lock:
            self._closed = True
        for reason in result.incomplete_reasons:
            self._remember_reason(reason)
        if result.fatal_error is not None:
            self._remember_reason(result.fatal_error)
        return result

    def snapshot(self) -> Phase1StudyCaptureSnapshot:
        with self._lock:
            capture = self._capture
            started = self._started
            closed = self._closed
            reasons = list(self._reasons)
        result = capture.result() if capture is not None and started else None
        if result is not None:
            reasons.extend(result.incomplete_reasons)
            if result.fatal_error is not None:
                reasons.append(result.fatal_error)
        return Phase1StudyCaptureSnapshot(
            started=started,
            closed=closed,
            worker_running=capture is not None and capture.worker_running,
            result=result,
            reasons=tuple(dict.fromkeys(reasons)),
        )

    def _record_failure(self, reason: str) -> None:
        self._remember_reason(reason)
        self._append_event("encoder_capture_incomplete", {"reason": reason})

    def _remember_reason(self, reason: str) -> None:
        with self._lock:
            if reason not in self._reasons:
                self._reasons.append(reason)

    def _append_event(self, name: str, data: dict[str, object]) -> None:
        try:
            schemas = {
                "encoder_capture_started": "phase1.encoder_capture_started.v1",
                "encoder_capture_start_failed": "phase1.encoder_capture_start_failed.v1",
                "encoder_capture_incomplete": "phase1.encoder_capture_incomplete.v1",
            }
            schema = schemas.get(name)
            if schema is None:
                raise ValueError(f"unsupported capture event: {name}")
            self.archive.append_event(
                name,
                monotonic_ns=time.monotonic_ns(),
                data={"schema": schema, **data},
            )
        except Exception:
            # Capture state remains failed even if the bounded archive queue
            # cannot accept its diagnostic; the archive itself records loss.
            pass
