"""Sweep archive I/O: the JSONL writer, atomic JSON files, capture archiving and the runtime error type."""

from __future__ import annotations

import hashlib
import json
import os
import queue
import shutil
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from gimbalctl.sweep.runtime_limits import WRITER_QUEUE_CAPACITY


class SweepRuntimeError(RuntimeError):
    pass


class _JsonlWriter:
    """Bounded async append-only JSONL writer; queue overflow fails the run."""

    def __init__(self, path: Path) -> None:
        self.path = path
        path.parent.mkdir(parents=True, exist_ok=True)
        self._queue: queue.Queue[dict[str, Any] | None] = queue.Queue(maxsize=WRITER_QUEUE_CAPACITY)
        self._closing = threading.Event()
        self._error: str | None = None
        self._accepted = 0
        self._written = 0
        self._peak_depth = 0
        self._thread = threading.Thread(target=self._write_loop, name=f"capture-{path.name}", daemon=True)
        self._thread.start()

    def append(self, record: dict[str, Any]) -> None:
        if self._error:
            raise SweepRuntimeError(self._error)
        if self._closing.is_set():
            raise SweepRuntimeError("attempted to append to a closed experiment log")
        try:
            self._queue.put_nowait(record)
        except queue.Full as exc:
            raise SweepRuntimeError(f"experiment log queue overflow: {self.path.name}") from exc
        self._accepted += 1
        self._peak_depth = max(self._peak_depth, self._queue.qsize())

    def _write_loop(self) -> None:
        try:
            with self.path.open("xb", buffering=64 * 1024) as output:
                last_flush = time.monotonic()
                while not self._closing.is_set() or not self._queue.empty():
                    try:
                        record = self._queue.get(timeout=0.1)
                    except queue.Empty:
                        record = None
                    if record is not None:
                        line = json.dumps(record, separators=(",", ":"), allow_nan=False).encode("utf-8") + b"\n"
                        output.write(line)
                        self._written += 1
                    now = time.monotonic()
                    if now - last_flush >= 1.0:
                        output.flush()
                        last_flush = now
                output.flush()
                os.fsync(output.fileno())
        except (OSError, ValueError, TypeError) as exc:
            self._error = f"{type(exc).__name__}: {exc}"

    def close(self) -> dict[str, Any]:
        self._closing.set()
        self._thread.join(timeout=10.0)
        if self._thread.is_alive():
            self._error = self._error or "experiment log writer did not close within 10 seconds"
        if self._error:
            raise SweepRuntimeError(f"failed to finalize {self.path.name}: {self._error}")
        if self._accepted != self._written:
            raise SweepRuntimeError(
                f"experiment log count mismatch for {self.path.name}: "
                f"accepted={self._accepted}, written={self._written}"
            )
        return {
            "path": str(self.path),
            "record_count": self._written,
            "peak_queue_depth": self._peak_depth,
            "sha256": sha256_file(self.path),
            "bytes": self.path.stat().st_size,
        }


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _read_partial_jsonl(path: Path) -> tuple[list[dict[str, Any]], int]:
    """Return complete object records and malformed/non-object line count."""
    records: list[dict[str, Any]] = []
    malformed_lines = 0
    with path.open("rb") as source:
        for raw_line in source:
            try:
                line = raw_line.decode("utf-8")
            except UnicodeDecodeError:
                malformed_lines += 1
                continue
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                malformed_lines += 1
                continue
            if isinstance(record, dict):
                records.append(record)
            else:
                malformed_lines += 1
    return records, malformed_lines


def _write_new_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as output:
        output.write((json.dumps(payload, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False) + "\n").encode("utf-8"))
        output.flush()
        os.fsync(output.fileno())


def _write_json_atomic(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{uuid.uuid4().hex}.tmp")
    try:
        with temporary.open("xb") as output:
            output.write(
                (json.dumps(payload, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False) + "\n").encode("utf-8")
            )
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, path)
        directory_fd = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    finally:
        temporary.unlink(missing_ok=True)


def _archive_capture(source: Path, destination: Path, capture_status: dict[str, Any]) -> dict[str, Any]:
    """Copy the observer's closed raw capture into the self-contained session."""
    expected = capture_status.get("sha256")
    if capture_status.get("state") != "complete" or not isinstance(expected, str):
        raise SweepRuntimeError(f"IMU capture is not complete and hashed: {capture_status}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with source.open("rb") as input_file, destination.open("xb") as output_file:
        shutil.copyfileobj(input_file, output_file, length=1024 * 1024)
        output_file.flush()
        os.fsync(output_file.fileno())
    actual = sha256_file(destination)
    if actual != expected:
        raise SweepRuntimeError(
            f"archived IMU hash mismatch: observer={expected}, archive={actual}"
        )
    return {"path": str(destination), "bytes": destination.stat().st_size, "sha256": actual}


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def _append_failure(current: str | None, message: str) -> str:
    return f"{current}; {message}" if current else message


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as source:
        for line_number, line in enumerate(source, start=1):
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError as exc:
                raise SweepRuntimeError(f"invalid JSONL at {path}:{line_number}: {exc}") from exc
            if not isinstance(record, dict):
                raise SweepRuntimeError(f"invalid JSONL record at {path}:{line_number}")
            records.append(record)
    return records
