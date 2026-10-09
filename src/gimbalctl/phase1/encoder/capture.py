"""Background, loss-explicit capture of raw Phase 1 encoder feedback.

The capture worker drains bounded in-memory encoder rings and submits records
to :mod:`gimbalctl.phase1.archive.store`'s non-blocking queue. It never runs on the CAN
receive callback or motion-control tick and does not own either lifecycle.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import threading
import time
from typing import Callable, Mapping, Protocol

from gimbalctl.encoder.feedback_models import EncoderAxisSampleWindow
from gimbalctl.phase1.archive.store import ArchiveQueueFull, ArchiveWriteError, Phase1StudyArchive
from gimbalctl.phase1.encoder.evidence import (
    EncoderCaptureRecord,
    record_order,
    records_for_windows,
    seconds_to_ns,
)


DEFAULT_CAPTURE_POLL_INTERVAL_SECONDS = 0.002
DEFAULT_CAPTURE_CLOSE_TIMEOUT_SECONDS = 5.0


class EncoderSampleWindowSource(Protocol):
    """Small public boundary required from live feedback or a deterministic fake."""

    axis_to_node: Mapping[int, int]

    def samples_since_sequences(
        self,
        after_sequence_by_axis: Mapping[int, int],
    ) -> tuple[EncoderAxisSampleWindow, ...]: ...


@dataclass(frozen=True)
class EncoderCaptureResult:
    """Queue-submission accounting, not proof that queued records reached disk.

    ``complete`` means the closed capture found no known ring gaps or rejected
    submissions. The session coordinator must finalize the archive and inspect
    its manifest before claiming a durable, complete capture.
    """

    started: bool
    closed: bool
    complete: bool
    start_sequences: Mapping[int, int]
    latest_sequences: Mapping[int, int]
    samples_accepted_by_archive: int
    samples_accepted_by_axis: Mapping[int, int]
    ring_missing_sequences_by_axis: Mapping[int, int]
    archive_rejected_samples_by_axis: Mapping[int, int]
    archive_rejected_evidence_records: int
    incomplete_reasons: tuple[str, ...]
    fatal_error: str | None


class Phase1StudyEncoderCapture:
    """Drain all feedback-ring samples after explicit per-axis cursors.

    ``close`` wakes the worker and waits for its final atomic feedback snapshot
    to be submitted to the archive queue. It does not wait for disk durability;
    the session coordinator owns ``archive.finalize()`` and must check the
    resulting manifest state and ``data_loss_detected`` field.
    """

    def __init__(
        self,
        feedback: EncoderSampleWindowSource,
        archive: Phase1StudyArchive,
        *,
        expected_source: str | Mapping[int, str] | None = None,
        poll_interval_seconds: float = DEFAULT_CAPTURE_POLL_INTERVAL_SECONDS,
        close_timeout_seconds: float = DEFAULT_CAPTURE_CLOSE_TIMEOUT_SECONDS,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        if (
            isinstance(poll_interval_seconds, bool)
            or not math.isfinite(poll_interval_seconds)
            or poll_interval_seconds <= 0
        ):
            raise ValueError("poll_interval_seconds must be positive and finite")
        if (
            isinstance(close_timeout_seconds, bool)
            or not math.isfinite(close_timeout_seconds)
            or close_timeout_seconds <= 0
        ):
            raise ValueError("close_timeout_seconds must be positive and finite")
        self.feedback = feedback
        self.archive = archive
        if isinstance(expected_source, str):
            if not expected_source:
                raise ValueError("expected_source must be a non-empty string or None")
        elif expected_source is not None:
            if not isinstance(expected_source, Mapping) or any(
                type(axis) is not int or not isinstance(source, str) or not source
                for axis, source in expected_source.items()
            ):
                raise ValueError("expected_source mapping must map integer axes to non-empty source names")
            expected_source = dict(expected_source)
        self.expected_source = expected_source
        self.poll_interval_seconds = poll_interval_seconds
        self.close_timeout_seconds = close_timeout_seconds
        self._monotonic = monotonic
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._worker: threading.Thread | None = None
        self._started = False
        self._closed = False
        self._cursor: dict[int, int] = {}
        self._start_sequences: dict[int, int] = {}
        self._samples_accepted = 0
        self._samples_accepted_by_axis: dict[int, int] = {}
        self._ring_missing: dict[int, int] = {}
        self._archive_rejected_samples: dict[int, int] = {}
        self._archive_rejected_evidence = 0
        self._incomplete_reasons: list[str] = []
        self._fatal_error: str | None = None
        self._pending_loss: dict[str, object] | None = None

    def start(self, *, after_sequence_by_axis: Mapping[int, int]) -> EncoderCaptureResult:
        """Start at caller-declared software receive cursors for every axis."""

        with self._lock:
            if self._started or self._closed:
                raise RuntimeError("encoder capture can only be started once")
            if not isinstance(after_sequence_by_axis, Mapping):
                raise TypeError("after_sequence_by_axis must be a mapping")
            cursors = dict(after_sequence_by_axis)
            if set(cursors) != set(self.feedback.axis_to_node):
                raise ValueError("capture cursors must exactly match configured encoder axes")
            for axis, sequence in cursors.items():
                if isinstance(axis, bool) or not isinstance(axis, int):
                    raise ValueError("capture axes must be integers")
                if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
                    raise ValueError("capture cursors must be non-negative integers")
            # Take one atomic read now to reject future or malformed cursors
            # before claiming a running capture session.
            windows = self.feedback.samples_since_sequences(cursors)
            if any(cursors[window.axis] > window.latest_sequence for window in windows):
                raise ValueError("capture cursor is ahead of its latest software receive sequence")
            self._cursor = cursors
            self._start_sequences = dict(cursors)
            self._ring_missing = {axis: 0 for axis in cursors}
            self._samples_accepted_by_axis = {axis: 0 for axis in cursors}
            self._archive_rejected_samples = {axis: 0 for axis in cursors}
            self._started = True
            self._worker = threading.Thread(
                target=self._run,
                name=f"phase1-encoder-capture-{self.archive.session_id}",
                daemon=False,
            )
            try:
                self._worker.start()
            except Exception:
                self._started = False
                self._worker = None
                raise
            return self.result()

    def close(self) -> EncoderCaptureResult:
        """Stop after a final ring snapshot and wait for archive submissions."""

        with self._lock:
            if not self._started:
                raise RuntimeError("encoder capture has not been started")
            if self._closed:
                return self._result_locked()
            self._stop.set()
            worker = self._worker
        if worker is not None:
            worker.join(timeout=self.close_timeout_seconds)
            if worker.is_alive():
                raise TimeoutError("encoder capture worker did not stop before the cleanup deadline")
        with self._lock:
            self._closed = True
            return self._result_locked()

    def result(self) -> EncoderCaptureResult:
        """Return a consistent progress snapshot without waiting for capture."""

        with self._lock:
            return self._result_locked()

    @property
    def worker_running(self) -> bool:
        """Whether the recorder thread still owns an active drain loop."""

        with self._lock:
            worker = self._worker
        return worker is not None and worker.is_alive()

    def _result_locked(self) -> EncoderCaptureResult:
        complete = (
            self._started
            and self._closed
            and not self._incomplete_reasons
            and self._fatal_error is None
        )
        return EncoderCaptureResult(
            started=self._started,
            closed=self._closed,
            complete=complete,
            start_sequences=dict(self._start_sequences),
            latest_sequences=dict(self._cursor),
            samples_accepted_by_archive=self._samples_accepted,
            samples_accepted_by_axis=dict(self._samples_accepted_by_axis),
            ring_missing_sequences_by_axis=dict(self._ring_missing),
            archive_rejected_samples_by_axis=dict(self._archive_rejected_samples),
            archive_rejected_evidence_records=self._archive_rejected_evidence,
            incomplete_reasons=tuple(self._incomplete_reasons),
            fatal_error=self._fatal_error,
        )

    def _run(self) -> None:
        while not self._stop.is_set() and self._fatal_error is None:
            self._drain_once()
            if self._fatal_error is None:
                self._stop.wait(self.poll_interval_seconds)
        if self._fatal_error is None:
            self._drain_once()

    def _drain_once(self) -> None:
        try:
            windows = self.feedback.samples_since_sequences(self._cursor)
            records = records_for_windows(
                windows,
                observed_at_monotonic_ns=seconds_to_ns(self._monotonic()),
            )
            if self.expected_source is not None:
                unexpected = sorted({
                    (window.axis, sample.source)
                    for window in windows
                    for sample in window.samples
                    if sample.source != (
                        self.expected_source.get(window.axis)
                        if isinstance(self.expected_source, Mapping)
                        else self.expected_source
                    )
                })
                if unexpected:
                    rendered = ", ".join(f"axis {axis}: {source!r}" for axis, source in unexpected)
                    self._add_incomplete_reason(
                        f"Encoder source confusion for {rendered}"
                    )
            with self._lock:
                for window in windows:
                    self._cursor[window.axis] = window.latest_sequence
                    if window.missing_sequences:
                        self._ring_missing[window.axis] += window.missing_sequences
                        self._add_incomplete_reason(
                            f"encoder ring lost {window.missing_sequences} software sequence(s) on axis {window.axis}"
                        )
            if self._pending_loss is not None:
                records.append(self._pending_loss_record())
                records.sort(key=record_order)
            self._append_records(records)
        except Exception as error:
            self._set_fatal_error(error)

    def _pending_loss_record(self) -> EncoderCaptureRecord:
        assert self._pending_loss is not None
        return EncoderCaptureRecord(
            monotonic_ns=int(self._pending_loss["monotonic_ns"]),
            priority=-1,
            axis=0,
            sequence=0,
            name="encoder_archive_incomplete",
            data={key: value for key, value in self._pending_loss.items() if key != "monotonic_ns"},
        )

    def _append_records(self, records: list[EncoderCaptureRecord]) -> None:
        offset = 0
        while offset < len(records):
            record = records[offset]
            try:
                if record.name == "encoder_0x35":
                    self.archive.append_sample(
                        record.name,
                        monotonic_ns=record.monotonic_ns,
                        data=record.data,
                    )
                    with self._lock:
                        self._samples_accepted += 1
                        self._samples_accepted_by_axis[record.axis] += 1
                else:
                    self.archive.append_event(
                        record.name,
                        monotonic_ns=record.monotonic_ns,
                        data=record.data,
                    )
                    if record.name == "encoder_archive_incomplete":
                        self._pending_loss = None
            except (ArchiveQueueFull, ArchiveWriteError) as error:
                self._note_append_failure(error, records[offset:])
                if isinstance(error, ArchiveWriteError):
                    self._set_fatal_error(error)
                return
            except Exception as error:
                self._note_append_failure(error, records[offset:])
                self._set_fatal_error(error)
                return
            offset += 1

    def _note_append_failure(self, error: Exception, rejected: list[EncoderCaptureRecord]) -> None:
        with self._lock:
            self._add_incomplete_reason(f"archive append failed: {type(error).__name__}: {error}")
            failure_ns = rejected[0].monotonic_ns if rejected else seconds_to_ns(self._monotonic())
            if self._pending_loss is None:
                self._pending_loss = {
                    "schema": "phase1.encoder_archive_incomplete.v1",
                    "monotonic_ns": failure_ns,
                    "failure_type": type(error).__name__,
                    "failure_message": str(error),
                    "software_sequence_semantics": "process_receive_sequence_not_device_frame_sequence",
                    "rejected_samples_by_axis": {axis: 0 for axis in self._cursor},
                    "ring_missing_sequences_by_axis": dict(self._ring_missing),
                    "unarchived_ring_gap_events": 0,
                    "rejected_record_count": 0,
                }
            else:
                self._pending_loss["monotonic_ns"] = min(int(self._pending_loss["monotonic_ns"]), failure_ns)
            dropped_by_axis = self._pending_loss["rejected_samples_by_axis"]
            assert isinstance(dropped_by_axis, dict)
            for record in rejected:
                self._pending_loss["rejected_record_count"] = int(self._pending_loss["rejected_record_count"]) + 1
                if record.name == "encoder_0x35":
                    self._archive_rejected_samples[record.axis] += 1
                    dropped_by_axis[record.axis] = int(dropped_by_axis[record.axis]) + 1
                elif record.name == "encoder_ring_gap":
                    self._archive_rejected_evidence += 1
                    self._pending_loss["unarchived_ring_gap_events"] = (
                        int(self._pending_loss["unarchived_ring_gap_events"]) + 1
                    )
            self._pending_loss["last_failure_type"] = type(error).__name__
            self._pending_loss["last_failure_message"] = str(error)

    def _add_incomplete_reason(self, reason: str) -> None:
        with self._lock:
            if reason not in self._incomplete_reasons:
                self._incomplete_reasons.append(reason)

    def _set_fatal_error(self, error: Exception) -> None:
        with self._lock:
            if self._fatal_error is None:
                self._fatal_error = f"{type(error).__name__}: {error}"
            self._add_incomplete_reason(f"capture stopped after {self._fatal_error}")
        self._stop.set()
