"""The control API's two journals: bounded, best-effort events, and the durable record of every planned path."""

from __future__ import annotations

import errno
import hashlib
import json
import os
import sys
import threading
import time
from collections import deque
from collections.abc import Mapping, Sequence
from concurrent.futures import Future, ThreadPoolExecutor
from datetime import UTC, datetime
from pathlib import Path
from typing import Any, Callable

from gimbalctl.motion.value_types import CommandRefused, JobEnd, MotionJob

INTENT_WAIT_SECONDS = 2.0  # a disk slower than this is in trouble, and the sender is still waiting for its answer
CLOSE_WAIT_SECONDS = 2.0
DEFAULT_LIST_LENGTH = 10
MAX_LIST_LENGTH = 50
AXIS_NAMES = {1: "pan", 2: "tilt"}


class ControlEventJournal:
    """Serialize event numbering, bounded history, and JSONL journal updates.

    Callers own event meaning and record construction. The builder runs while
    the journal lock is held so sequence assignment, in-memory order, and file
    append order describe the same event order.
    """

    def __init__(self, path: Path | None, *, history_limit: int, max_bytes: int) -> None:
        if history_limit < 1 or max_bytes < 1:
            raise ValueError("journal bounds must be positive")
        self.path = path
        self.history_limit = history_limit
        self.max_bytes = max_bytes
        self._lock = threading.Lock()
        self._sequence = 0
        self._history: deque[dict[str, Any]] = deque(maxlen=history_limit)
        if path is not None:
            self._restore()

    @property
    def sequence(self) -> int:
        with self._lock:
            return self._sequence

    @property
    def history(self) -> list[dict[str, Any]]:
        with self._lock:
            return json.loads(json.dumps(list(self._history), ensure_ascii=False))

    def append(self, build_record: Callable[[int], dict[str, Any]]) -> dict[str, Any]:
        """Build and append one event, assigning its sequence atomically."""
        with self._lock:
            sequence = self._sequence + 1
            record = build_record(sequence)
            if not isinstance(record, dict) or record.get("sequence") != sequence:
                raise ValueError("event record builder must preserve assigned sequence")
            self._sequence = sequence
            self._history.append(record)
            self._persist_locked(record)
            return json.loads(json.dumps(record, ensure_ascii=False))

    def snapshot(self, limit: int) -> tuple[int, list[dict[str, Any]]]:
        safe_limit = max(1, min(self.history_limit, int(limit)))
        with self._lock:
            events = list(self._history)[-safe_limit:]
            return self._sequence, json.loads(json.dumps(events, ensure_ascii=False))

    def _restore(self) -> None:
        assert self.path is not None
        try:
            raw = self.path.read_bytes()
        except OSError:
            return
        if len(raw) > self.max_bytes:
            raw = raw[-self.max_bytes:]
        for line in raw.splitlines():
            try:
                record = json.loads(line.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if not isinstance(record, dict) or not isinstance(record.get("sequence"), int):
                continue
            self._history.append(record)
            self._sequence = max(self._sequence, record["sequence"])

    def _persist_locked(self, record: dict[str, Any]) -> None:
        if self.path is None:
            return
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")
            if self.path.stat().st_size <= self.max_bytes:
                return
            records = self.path.read_text(encoding="utf-8").splitlines()
            keep = records[-self.history_limit:]
            temporary = self.path.with_suffix(".jsonl.tmp")
            temporary.write_text("\n".join(keep) + "\n", encoding="utf-8")
            temporary.replace(self.path)
        except OSError as exc:
            # Persistence must never break motor control; stderr remains the
            # durable fallback consumed by systemd's journal.
            print(
                f"[gimbal-event] persistent journal unavailable: {type(exc).__name__}: {exc}",
                file=sys.stderr,
                flush=True,
            )


class JobJournal:
    """jobs.jsonl: the one record of every planned path, answered from again after a restart.

    A job has two rows: `intent`, on disk before its first setpoint can be sent, then `refused` (nothing was moved for it)
    or `outcome`. One of an earlier process with neither is `unknown`: it may have moved, and nothing later fills that in.
    A thread of its own writes; only `intent` and `close` wait for the disk, and only for a bounded time.
    """

    def __init__(self, path: Path, boot: str) -> None:
        self.path = path
        self.boot = boot
        self._disk = ThreadPoolExecutor(max_workers=1, thread_name_prefix="job-journal")
        self._lock = threading.Lock()  # guards memory only, never held across a disk access
        self._open: dict[str, dict[str, Any]] = {}  # what was asked, for the jobs with no end yet
        self._unsaved: deque[dict[str, Any]] = deque()
        self._disk_error: str | None = None

    def intent(self, job: MotionJob, target: Sequence[Mapping[int, float]], asked: Mapping[str, Any]) -> None:
        """Put the job on disk; CommandRefused when that fails or takes too long: the job must then not start."""

        points = [{AXIS_NAMES[node_id]: degrees for node_id, degrees in point.items()} for point in target]
        parameters = json.dumps({**asked, "target": points}, sort_keys=True, allow_nan=False)
        row = {
            "job": job.id, "boot": self.boot, "kind": "path", "by": job.by, "target": points,
            "digest": hashlib.sha256(parameters.encode()).hexdigest(),
        }
        with self._lock:
            self._open[job.id] = row
        try:
            self._append({**row, "event": "intent"}).result(INTENT_WAIT_SECONDS)
        except OSError as error:  # a TimeoutError is one, without a text
            why = str(error) or f"not saved within {INTENT_WAIT_SECONDS:g} s"
            raise CommandRefused(
                "job_journal_unsaved",
                f"the job journal {self.path} could not save this command ({why}); nothing was moved. "
                "Send it again once the disk takes that file; Stop and power work without it",
            ) from error

    def refused(self, job: MotionJob, reason: str) -> None:
        self._finish(job.id, {"event": "refused", "reason": reason})

    def ended(self, end: JobEnd) -> None:
        """Hand the end to the disk's thread and return: the control loop calls this between setpoints."""

        self._finish(end.job, {
            "event": "outcome", "outcome": end.outcome, "stopped": end.stopped, "ended_by": end.ended_by, "run_t": end.run_t,
            "pose": {AXIS_NAMES[node_id]: degrees for node_id, degrees in end.pose.items()},
            **({} if end.why is None else {"why": end.why}),
            **({} if end.replaced_by is None else {"replaced_by": end.replaced_by}),
        })

    def close(self) -> None:
        """Wait a bounded time for the rows still on their way; one the disk keeps refusing is lost with the process."""

        try:
            self._disk.submit(self._save).result(CLOSE_WAIT_SECONDS)
        except OSError as error:
            print(f"[gimbal-jobs] rows lost at shutdown: {len(self._unsaved)}: {error!r}", file=sys.stderr, flush=True)

    def record(self, job: str) -> dict[str, Any]:
        """The job's status (running, ended, not_sent, unknown or not_found) and its rows."""

        jobs, coverage = self._read(lambda known: known == job, 1)
        return self._told(job, jobs[job]) if job in jobs else {"job": job, "status": "not_found", "journal": coverage}

    def recent(self, count: int) -> dict[str, Any]:
        """The newest jobs, newest first, and how far back the journal goes."""

        jobs, coverage = self._read(lambda _job: True, max(1, min(MAX_LIST_LENGTH, count)))
        return {"jobs": [self._told(job, rows) for job, rows in reversed(jobs.items())], "journal": coverage}

    def _finish(self, job: str, end: Mapping[str, Any]) -> None:
        with self._lock:
            row = self._open.pop(job, None)
        if row is not None:  # a job ends once
            self._append({**row, **end})

    def _append(self, row: dict[str, Any]) -> Future[None]:
        with self._lock:
            self._unsaved.append({**row, "t": round(time.time(), 3)})
        return self._disk.submit(self._save)

    def _save(self) -> None:
        """Write every row not on disk yet, oldest first, so one the disk refused earlier goes before the newer ones."""

        while self._unsaved:
            try:
                _append_durably(self.path, self._unsaved[0])
            except OSError as error:
                self._disk_error = str(error)
                print(f"[gimbal-jobs] {self.path}: {error!r}", file=sys.stderr, flush=True)
                raise
            with self._lock:
                self._unsaved.popleft()
            self._disk_error = None

    def _read(self, wanted: Callable[[str], bool], newest: int) -> tuple[dict[str, list[dict[str, Any]]], dict[str, Any]]:
        """The rows of the newest wanted jobs, oldest job first, and what the journal covers."""

        with self._lock:
            unsaved = list(self._unsaved)
        why = self._disk_error or "not written yet"
        jobs: dict[str, list[dict[str, Any]]] = {}
        seen: set[str] = set()
        coverage: dict[str, Any] = {"file": str(self.path), "since": None, "boot": self.boot}

        def take(row: dict[str, Any]) -> None:
            job = row["job"]
            coverage["since"] = coverage["since"] or datetime.fromtimestamp(row["t"], UTC).strftime("%Y-%m-%dT%H:%M:%SZ")
            if job not in seen and wanted(job):
                jobs[job] = []
                if len(jobs) > newest:
                    del jobs[next(iter(jobs))]
            seen.add(job)
            if row not in jobs.get(job, [row]):  # a row whose fsync failed after its write is written twice
                jobs[job].append(row)

        try:
            with self.path.open(encoding="utf-8", errors="replace") as lines:
                for line in lines:
                    try:
                        row = json.loads(line)
                    except ValueError:
                        continue  # torn by a power cut or a full disk
                    if row not in unsaved:
                        take(row)
        except FileNotFoundError:
            pass
        except OSError as error:
            coverage["unread"] = str(error)
        for row in unsaved:
            take({**row, "unsaved": why})
        return jobs, {**coverage, "jobs": len(seen)}

    def _told(self, job: str, rows: list[dict[str, Any]]) -> dict[str, Any]:
        first, last = rows[0], rows[-1]
        if last["event"] == "outcome":
            said = {"status": "ended", "outcome": last["outcome"], "stopped": last["stopped"]}
        elif last["event"] == "refused":
            said = {"status": "not_sent", "reason": last["reason"]}
        else:
            said = {"status": "running" if first["boot"] == self.boot else "unknown"}
        return {"job": job, **said, "by": first["by"], "t": first["t"], "target": first["target"], "evidence": rows}


def _append_durably(path: Path, row: Mapping[str, Any]) -> None:
    line = json.dumps(row, sort_keys=True).encode() + b"\n"
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor = os.open(path, os.O_RDWR | os.O_APPEND | os.O_CREAT, 0o640)
    try:
        size = os.fstat(descriptor).st_size
        if size and os.pread(descriptor, 1, size - 1) != b"\n":
            line = b"\n" + line  # the last write was cut short: keep its rest out of this row
        if os.write(descriptor, line) < len(line):
            raise OSError(errno.ENOSPC, "only a part of the row was written")
        os.fsync(descriptor)
    finally:
        os.close(descriptor)
