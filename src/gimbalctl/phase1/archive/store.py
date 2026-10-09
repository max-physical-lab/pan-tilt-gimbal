"""Append-only persistence for Phase 1 study events and samples.

The caller assigns source monotonic timestamps; this module derives each UTC
timestamp from one session clock anchor and never imports motion, CAN, or API
code. JSONL sequence numbers represent successful append/enqueue order, not
chronology. Concurrent producers may append older source timestamps after
newer ones. Consumers reconstruct chronology by sorting both JSONL files by
``(monotonic_ns, sequence)``. Bounded background writes keep filesystem I/O off
producer threads. The manifest and SHA256SUMS cover only the two data files,
avoiding a self-referential checksum.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import queue
import re
import stat
import threading
import time
import uuid
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Literal, Mapping


MANIFEST_SCHEMA = "pan-tilt-gimbal.phase1-study.manifest.v1"
_SESSION_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}\Z")
_DATA_FILES = {"event": "events.jsonl", "sample": "samples.jsonl"}
_MAX_RECORD_BYTES = 1024 * 1024
DEFAULT_FINALIZE_TIMEOUT_SECONDS = 10.0
_STOP = object()


class ArchiveQueueFull(RuntimeError):
    """Raised synchronously when the bounded disk-writer queue is full."""


class ArchiveWriteError(RuntimeError):
    """Raised when the background writer has failed."""


class ArchiveFinalizationError(RuntimeError):
    """A permanent metadata I/O failure left the archive unsealed."""


@dataclass(frozen=True, slots=True)
class ClockAnchor:
    """UTC/monotonic pair used to derive all archived event timestamps."""

    utc: datetime
    monotonic_ns: int

    def __post_init__(self) -> None:
        if self.utc.tzinfo is None or self.utc.utcoffset() is None:
            raise ValueError("clock anchor UTC must be timezone-aware")
        if type(self.monotonic_ns) is not int or self.monotonic_ns < 0:
            raise ValueError("clock anchor monotonic_ns must be a non-negative integer")
        object.__setattr__(self, "utc", self.utc.astimezone(timezone.utc))

    @classmethod
    def capture(cls) -> ClockAnchor:
        return cls(datetime.now(timezone.utc), time.monotonic_ns())

    def utc_at(self, monotonic_ns: int) -> str:
        delta_ns = monotonic_ns - self.monotonic_ns
        if delta_ns < 0:
            raise ValueError("record monotonic_ns precedes the session clock anchor")
        try:
            value = self.utc + timedelta(microseconds=delta_ns // 1_000)
        except OverflowError as exc:
            raise ValueError("record monotonic_ns is outside the UTC clock range") from exc
        return value.isoformat(timespec="microseconds").replace("+00:00", "Z")


class Phase1StudyArchive:
    """One session's bounded, append-only JSONL writer.

    The globally increasing ``sequence`` identifies accepted ingestion order
    across event and sample files. ``monotonic_ns`` and its derived UTC value
    preserve the producer's source time; they may be out of sequence when
    asynchronous telemetry is appended after newer session events.
    """

    def __init__(
        self,
        *,
        session_id: str,
        directory: Path,
        directory_fd: int,
        file_fds: dict[str, int],
        anchor: ClockAnchor,
        queue_capacity: int,
    ) -> None:
        self.session_id = session_id
        self.directory = directory
        self._directory_fd = directory_fd
        self._file_fds = file_fds
        self._anchor = anchor
        self._queue: queue.Queue[tuple[str, int, bytes] | object] = queue.Queue(maxsize=queue_capacity)
        self._lock = threading.Lock()
        self._append_lock = threading.Lock()
        self._next_sequence = 1
        self._maximum_monotonic_ns = anchor.monotonic_ns
        self._written = 0
        self._written_by_kind = {"event": 0, "sample": 0}
        self._writer_error: Exception | None = None
        self._queue_overflow_rejected = 0
        self._queue_overflow_by_kind = {"event": 0, "sample": 0}
        self._writer_failure_rejected = 0
        self._writer_failure_by_kind = {"event": 0, "sample": 0}
        self._accepting = True
        self._finalizing = False
        self._finalized = False
        self._finalize_lock = threading.Lock()
        self._stop_queued = False
        self._final_state: Literal["complete", "partial"] | None = None
        self._final_reason: str | None = None
        self._final_metadata: dict[str, object] = {}
        self._finalization_error: Exception | None = None
        self._worker = threading.Thread(
            target=self._write_loop,
            name=f"phase1-archive-{session_id}",
            daemon=False,
        )
        self._worker.start()

    @property
    def writer_running(self) -> bool:
        """Whether the asynchronous JSONL writer still owns its worker thread."""

        return self._worker.is_alive()

    @property
    def finalization_failed(self) -> bool:
        """Whether a terminal metadata I/O failure made this archive unsealable."""

        with self._lock:
            return self._finalization_error is not None

    @classmethod
    def create(
        cls,
        archive_root: Path,
        *,
        session_id: str | None = None,
        anchor: ClockAnchor | None = None,
        queue_capacity: int = 512,
    ) -> Phase1StudyArchive:
        """Create a unique private session directory and start its writer."""

        clock = anchor or ClockAnchor.capture()
        chosen_id = _new_session_id(clock) if session_id is None else session_id
        if not isinstance(chosen_id, str) or not _SESSION_ID.fullmatch(chosen_id) or chosen_id in {".", ".."}:
            raise ValueError("session_id must be a simple path component")
        if type(queue_capacity) is not int or queue_capacity < 1:
            raise ValueError("queue_capacity must be a positive integer")

        root = Path(archive_root).expanduser()
        root.mkdir(parents=True, exist_ok=True)
        canonical_root = root.resolve(strict=True)
        root_fd = os.open(canonical_root, _directory_flags())
        session_fd = -1
        file_fds: dict[str, int] = {}
        created_files: list[str] = []
        session_created = False
        try:
            try:
                existing = os.stat(chosen_id, dir_fd=root_fd, follow_symlinks=False)
            except FileNotFoundError:
                pass
            else:
                if stat.S_ISLNK(existing.st_mode):
                    raise ValueError("session path must not be a symlink")
                raise FileExistsError(f"session already exists: {chosen_id}")

            os.mkdir(chosen_id, mode=0o700, dir_fd=root_fd)
            session_created = True
            session_fd = os.open(chosen_id, _directory_flags(no_follow=True), dir_fd=root_fd)
            os.fchmod(session_fd, 0o700)
            for kind, name in _DATA_FILES.items():
                file_fds[kind] = os.open(
                    name,
                    os.O_CREAT | os.O_EXCL | os.O_RDWR | os.O_APPEND | _nofollow_flag(),
                    0o600,
                    dir_fd=session_fd,
                )
                created_files.append(name)
        except Exception:
            for fd in file_fds.values():
                os.close(fd)
            if session_fd >= 0:
                for name in created_files:
                    try:
                        os.unlink(name, dir_fd=session_fd)
                    except FileNotFoundError:
                        pass
                os.close(session_fd)
            if session_created:
                try:
                    os.rmdir(chosen_id, dir_fd=root_fd)
                except OSError:
                    pass
            raise
        finally:
            os.close(root_fd)

        return cls(
            session_id=chosen_id,
            directory=canonical_root / chosen_id,
            directory_fd=session_fd,
            file_fds=file_fds,
            anchor=clock,
            queue_capacity=queue_capacity,
        )

    def append_event(self, name: str, *, monotonic_ns: int, data: dict[str, object]) -> int:
        """Queue an event; return its ingestion sequence without waiting for disk I/O."""

        return self._append("event", name, monotonic_ns, data)

    def append_event_with_backpressure(
        self,
        name: str,
        *,
        monotonic_ns: int,
        data: dict[str, object],
        deadline_monotonic: float,
    ) -> int:
        """Append a critical lifecycle event while respecting the bounded writer."""
        if not math.isfinite(deadline_monotonic):
            raise ValueError("archive append deadline must be finite")
        return self._append(
            "event", name, monotonic_ns, data,
            deadline_monotonic=deadline_monotonic,
        )

    def append_sample(self, name: str, *, monotonic_ns: int, data: dict[str, object]) -> int:
        """Queue a sample; return its ingestion sequence without waiting for disk I/O."""

        return self._append("sample", name, monotonic_ns, data)

    def append_sample_with_backpressure(
        self,
        name: str,
        *,
        monotonic_ns: int,
        data: dict[str, object],
        deadline_monotonic: float,
    ) -> int:
        """Wait for bounded writer capacity until one batch-wide deadline.

        This is for finite raw-trial batches. It preserves the fixed queue
        bound and applies producer backpressure; expiry is accounted as data
        loss so finalization cannot incorrectly seal the archive as complete.
        """
        if not math.isfinite(deadline_monotonic):
            raise ValueError("archive append deadline must be finite")
        return self._append(
            "sample", name, monotonic_ns, data,
            deadline_monotonic=deadline_monotonic,
        )

    def _append(
        self,
        kind: str,
        name: str,
        monotonic_ns: int,
        data: dict[str, object],
        *,
        deadline_monotonic: float | None = None,
    ) -> int:
        # Serialize producers while allowing the disk worker to acquire the
        # state lock as it drains the bounded queue. Holding _lock while
        # waiting for queue capacity would deadlock the worker at saturation.
        with self._append_lock:
            with self._lock:
                if not self._accepting:
                    raise RuntimeError("archive is already finalizing or finalized")
                if self._writer_error is not None:
                    self._writer_failure_rejected += 1
                    self._writer_failure_by_kind[kind] += 1
                    raise ArchiveWriteError("archive writer has failed") from self._writer_error
                if not isinstance(name, str) or not name.strip():
                    raise ValueError("record name must be a non-empty string")
                if type(monotonic_ns) is not int or monotonic_ns < 0:
                    raise ValueError("record monotonic_ns must be a non-negative integer")
                if not isinstance(data, dict):
                    raise ValueError("record data must be an object")
                timestamp = self._anchor.utc_at(monotonic_ns)
                sequence = self._next_sequence
                record = {
                    "sequence": sequence,
                    "kind": kind,
                    "name": name,
                    "monotonic_ns": monotonic_ns,
                    "timestamp_utc": timestamp,
                    "data": data,
                }
                line = (json.dumps(record, sort_keys=True, separators=(",", ":"), allow_nan=False) + "\n").encode("utf-8")
                if len(line) > _MAX_RECORD_BYTES:
                    raise ValueError(f"record exceeds {_MAX_RECORD_BYTES} bytes")
            try:
                if deadline_monotonic is None:
                    self._queue.put_nowait((kind, sequence, line))
                else:
                    remaining = deadline_monotonic - time.monotonic()
                    if remaining <= 0:
                        raise queue.Full
                    self._queue.put((kind, sequence, line), timeout=remaining)
            except queue.Full as exc:
                with self._lock:
                    self._queue_overflow_rejected += 1
                    self._queue_overflow_by_kind[kind] += 1
                message = (
                    "archive writer queue did not accept the record before the backpressure deadline"
                    if deadline_monotonic is not None
                    else "archive writer queue is full"
                )
                raise ArchiveQueueFull(message) from exc
            with self._lock:
                self._next_sequence += 1
                self._maximum_monotonic_ns = max(self._maximum_monotonic_ns, monotonic_ns)
            return sequence

    def finalize(
        self,
        *,
        state: Literal["complete", "partial"] = "complete",
        reason: str | None = None,
        session_metadata: Mapping[str, object] | None = None,
        timeout_seconds: float = DEFAULT_FINALIZE_TIMEOUT_SECONDS,
    ) -> dict[str, object]:
        """Drain writes within a deadline, checksum data, and seal metadata.

        A timeout leaves the writer and file descriptors alive. The same
        ``state`` and ``reason`` may be passed later to resume finalization;
        appends remain closed from the first attempt onward.
        """

        if state not in {"complete", "partial"}:
            raise ValueError("state must be 'complete' or 'partial'")
        if state == "partial" and (not isinstance(reason, str) or not reason.strip()):
            raise ValueError("partial finalization requires a reason")
        if state == "complete" and reason is not None:
            raise ValueError("complete finalization must not include a partial reason")
        metadata = dict(session_metadata or {})
        try:
            json.dumps(metadata, sort_keys=True, allow_nan=False)
        except (TypeError, ValueError) as error:
            raise ValueError("session_metadata must contain finite JSON values") from error
        if (
            isinstance(timeout_seconds, bool)
            or not isinstance(timeout_seconds, (int, float))
            or not math.isfinite(timeout_seconds)
            or timeout_seconds <= 0
        ):
            raise ValueError("timeout_seconds must be positive and finite")

        with self._finalize_lock:
            with self._append_lock:
                return self._finalize_with_deadline(state, reason, metadata, float(timeout_seconds))

    def _finalize_with_deadline(
        self,
        state: Literal["complete", "partial"],
        reason: str | None,
        session_metadata: Mapping[str, object],
        timeout_seconds: float,
    ) -> dict[str, object]:
        deadline = time.monotonic() + timeout_seconds
        with self._lock:
            if self._finalization_error is not None:
                raise ArchiveFinalizationError(
                    "archive finalization previously failed; this session remains unsealed"
                ) from self._finalization_error
            if self._finalized:
                raise RuntimeError("archive has already been finalized")
            if self._finalizing:
                if (
                    state != self._final_state
                    or reason != self._final_reason
                    or dict(session_metadata) != self._final_metadata
                ):
                    raise RuntimeError("archive finalization retry must preserve its original state and reason")
            else:
                self._accepting = False
                self._finalizing = True
                self._final_state = state
                self._final_reason = reason
                self._final_metadata = dict(session_metadata)
            writer_error = self._writer_error
            stop_queued = self._stop_queued

        if self._worker.is_alive() and writer_error is None and not stop_queued:
            remaining = max(0.0, deadline - time.monotonic())
            try:
                self._queue.put(_STOP, timeout=remaining)
            except queue.Full as error:
                raise TimeoutError("archive writer queue did not drain before the finalization deadline") from error
            with self._lock:
                self._stop_queued = True

        self._worker.join(timeout=max(0.0, deadline - time.monotonic()))
        if self._worker.is_alive():
            raise TimeoutError("archive writer did not stop before the finalization deadline")

        with self._lock:
            writer_error = self._writer_error
            accepted = self._next_sequence - 1
            written = self._written
            queue_overflow_rejected = self._queue_overflow_rejected
            rejected = {
                "queue_overflow": queue_overflow_rejected,
                "queue_overflow_by_kind": dict(self._queue_overflow_by_kind),
                "writer_failure": self._writer_failure_rejected,
                "writer_failure_by_kind": dict(self._writer_failure_by_kind),
            }
            written_by_kind = dict(self._written_by_kind)
        accepted_not_written = max(0, accepted - written)
        loss_reasons = []
        if queue_overflow_rejected:
            loss_reasons.append(f"queue_overflow_rejected={queue_overflow_rejected}")
        if writer_error is not None:
            loss_reasons.append(f"writer_error={type(writer_error).__name__}: {writer_error}")
        if accepted_not_written and writer_error is not None:
            loss_reasons.append(f"accepted_not_written={accepted_not_written}")
        if loss_reasons:
            state = "partial"
            reason = "; ".join(filter(None, (reason, *loss_reasons)))

        try:
            for fd in self._file_fds.values():
                os.fsync(fd)
            artifacts = {_DATA_FILES[kind]: _describe_file(fd) for kind, fd in self._file_fds.items()}
            checksum_text = "".join(f"{item['sha256']}  {name}\n" for name, item in sorted(artifacts.items()))
            _write_exclusive(self._directory_fd, "SHA256SUMS", checksum_text.encode("ascii"))

            finalized_mono_ns = max(time.monotonic_ns(), self._maximum_monotonic_ns)
            manifest: dict[str, object] = {
                "schema": MANIFEST_SCHEMA,
                "session_id": self.session_id,
                "state": state,
                "reason": reason,
                "created_at_utc": self._anchor.utc_at(self._anchor.monotonic_ns),
                "finalized_at_utc": self._anchor.utc_at(finalized_mono_ns),
                "clock_anchor": {
                    "utc": self._anchor.utc.isoformat(timespec="microseconds").replace("+00:00", "Z"),
                    "monotonic_ns": self._anchor.monotonic_ns,
                },
                "records": {
                    "accepted": accepted,
                    "written": written,
                    "written_by_kind": written_by_kind,
                },
                "data_loss_detected": bool(loss_reasons),
                "rejected_records": rejected,
                "writer_failure": (
                    {
                        "type": type(writer_error).__name__,
                        "message": str(writer_error),
                        "accepted_not_written": accepted_not_written,
                    }
                    if writer_error is not None
                    else None
                ),
                # Metadata files are intentionally excluded to avoid self-reference.
                "artifacts": artifacts,
            }
            if session_metadata:
                manifest["session_metadata"] = dict(session_metadata)
            manifest_bytes = (json.dumps(manifest, sort_keys=True, indent=2, allow_nan=False) + "\n").encode("utf-8")
            _write_exclusive(self._directory_fd, "manifest.json", manifest_bytes)
            os.fsync(self._directory_fd)
            self._finalized = True
        except Exception as error:
            with self._lock:
                self._finalization_error = error
            raise ArchiveFinalizationError(
                "archive metadata I/O failed; "
                f"{type(error).__name__}: {error}; evidence remains unsealed at {self.directory}"
            ) from error
        finally:
            try:
                self._close_files()
            except Exception as error:
                with self._lock:
                    if self._finalization_error is None:
                        self._finalization_error = error
                raise ArchiveFinalizationError(
                    "archive file handles could not be closed cleanly; "
                    f"{type(error).__name__}: {error}; evidence remains unsealed at {self.directory}"
                ) from error
        if writer_error is not None:
            raise ArchiveWriteError(
                f"archive was partially finalized at {self.directory / 'manifest.json'}"
            ) from writer_error
        return manifest

    def _write_loop(self) -> None:
        while True:
            item = self._queue.get()
            try:
                if item is _STOP:
                    return
                kind, _sequence, line = item
                _write_data_line(self._file_fds[kind], line)
                with self._lock:
                    self._written += 1
                    self._written_by_kind[kind] += 1
            except Exception as exc:
                with self._lock:
                    self._writer_error = exc
                self._discard_queue()
                return
            finally:
                self._queue.task_done()

    def _discard_queue(self) -> None:
        while True:
            try:
                self._queue.get_nowait()
            except queue.Empty:
                return
            else:
                self._queue.task_done()

    def _close_files(self) -> None:
        first_error: OSError | None = None
        for fd in self._file_fds.values():
            try:
                os.close(fd)
            except OSError as error:
                if first_error is None:
                    first_error = error
        self._file_fds.clear()
        if self._directory_fd >= 0:
            directory_fd = self._directory_fd
            self._directory_fd = -1
            try:
                os.close(directory_fd)
            except OSError as error:
                if first_error is None:
                    first_error = error
        if first_error is not None:
            raise first_error


def _new_session_id(anchor: ClockAnchor) -> str:
    created = anchor.utc.strftime("%Y%m%dT%H%M%S%fZ")
    return f"{created}-{uuid.uuid4().hex[:8]}"


def _directory_flags(*, no_follow: bool = False) -> int:
    flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | getattr(os, "O_CLOEXEC", 0)
    if no_follow:
        flags |= _nofollow_flag()
    return flags


def _nofollow_flag() -> int:
    return getattr(os, "O_NOFOLLOW", 0)


def _append_bytes(fd: int, data: bytes) -> None:
    remaining = memoryview(data)
    while remaining:
        written = os.write(fd, remaining)
        if written <= 0:
            raise OSError("archive write made no progress")
        remaining = remaining[written:]


def _write_data_line(fd: int, data: bytes) -> None:
    _append_bytes(fd, data)


def _describe_file(fd: int) -> dict[str, int | str]:
    digest = hashlib.sha256()
    size = os.fstat(fd).st_size
    offset = 0
    while offset < size:
        block = os.pread(fd, min(1024 * 1024, size - offset), offset)
        if not block:
            raise OSError("archive file changed while calculating checksum")
        digest.update(block)
        offset += len(block)
    return {"sha256": digest.hexdigest(), "size_bytes": size}


def _write_exclusive(directory_fd: int, name: str, data: bytes) -> None:
    fd = os.open(
        name,
        os.O_CREAT | os.O_EXCL | os.O_WRONLY | _nofollow_flag(),
        0o600,
        dir_fd=directory_fd,
    )
    try:
        _append_bytes(fd, data)
        os.fsync(fd)
    except Exception:
        os.close(fd)
        try:
            os.unlink(name, dir_fd=directory_fd)
        except OSError:
            pass
        raise
    os.close(fd)
