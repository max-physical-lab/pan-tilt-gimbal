"""Bounded, best-effort event history and JSONL persistence for the control API."""

from __future__ import annotations

import json
import sys
import threading
from collections import deque
from pathlib import Path
from typing import Any, Callable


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
