"""Raw-evidence recorder: append-only JSONL plus a SHA-256 manifest, one directory per run.

Layout of ``<root>/<run_id>/``:
  run.json        what was run (suite/reference spec, envelope, clock domain, software identity)
  events.jsonl    runner marks (move started, move done, abort ...) on the client clock
  encoder.jsonl   0x35 motor-encoder rows exactly as the API served them
  commands.jsonl  F5 position setpoints the Pi actually wrote
  power.jsonl     INA3221 motor power on the client clock
  rows carry the Pi's monotonic clock; run.json "client_minus_device_s" converts client marks into that domain
  SHA256SUMS      sha256 + byte size of every file above, written when the run closes
Nothing is filtered or resampled here; analysis (session.py / report.py) happens later and offline.
"""

from __future__ import annotations

import hashlib
import json
import os
import platform
import threading
import time
import uuid
from pathlib import Path
from typing import Any

from benchmark.port import AXES, GimbalPort

RAW_FILES = ("events.jsonl", "encoder.jsonl", "commands.jsonl", "power.jsonl")
POLL_SECONDS = 0.05  # 12 rows per axis per poll at 250 Hz; the API ring holds ~30 s, so there is ample slack
POWER_SECONDS = 0.2
GUARD_EVERY_POLLS = 4
WAIT_SLICE_SECONDS = 0.02


class Recorder:
    """Writes the raw evidence of one run.

    On a real-time port (HTTP) the API is polled by a background thread, so a poll of a few hundred milliseconds never
    delays the runner's own control calls (the carrot loop of the tracking benchmark runs at its own cadence). On a
    virtual-time port (the simulator) time only advances inside ``wait``, so polling stays inline.
    """

    def __init__(
        self, port: GimbalPort, root: Path, *, kind: str, meta: dict[str, Any], run_id: str | None = None, background: bool | None = None,
    ) -> None:
        self.port = port
        self._background = bool(getattr(port, "real_time", False)) if background is None else background
        self._lock = threading.RLock()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._failure: BaseException | None = None
        self._abort: str | None = None
        self._reading = None
        self.run_id = run_id or f"{time.strftime('%Y%m%dT%H%M%S')}-{kind}-{uuid.uuid4().hex[:8]}"
        self.dir = Path(root) / self.run_id
        self.dir.mkdir(parents=True, exist_ok=False)  # never reuse a run directory
        self._files = {name: (self.dir / name).open("a", encoding="utf-8") for name in RAW_FILES}
        self._cursor: dict[tuple[str, int], int] = {}  # from sequence 0: capturing the reference empties the API's rings, so nothing old is replayed
        self._last_power = -1e9
        self._polls = 0
        self._offset: float | None = None  # min over polls of (client time - newest device row time)
        self.counts = {name: 0 for name in RAW_FILES} | {"gap_rows": 0}
        self.meta = {
            "run_id": self.run_id, "kind": kind, "started_unix": time.time(), "python": platform.python_version(),
            "host": platform.node(), **meta,
        }
        self._write_meta()

    def _write_meta(self) -> None:
        (self.dir / "run.json").write_text(json.dumps(self.meta, indent=2, sort_keys=True, default=str) + "\n", encoding="utf-8")

    def _append(self, name: str, row: dict[str, Any]) -> None:
        with self._lock:
            self._files[name].write(json.dumps(row, separators=(",", ":")) + "\n")
            self.counts[name] += 1

    def mark(self, label: str, **fields: Any) -> None:
        self._append("events.jsonl", {"t": self.port.clock(), "label": label, **fields})

    def update_meta(self, **fields: Any) -> None:
        with self._lock:
            self.meta.update(fields)
            self._write_meta()

    def poll(self) -> None:
        """Pull whatever new rows the API has; call often enough that its 8192-row rings never overflow."""
        for node in AXES:
            for name, stream, fetch in (("encoder.jsonl", "enc", self.port.encoder_rows), ("commands.jsonl", "cmd", self.port.command_rows)):
                before, previous = self.port.clock(), self._cursor.get((stream, node), 0)
                rows, latest = fetch(node, previous)
                midpoint = (before + self.port.clock()) / 2.0
                self._cursor[(stream, node)] = latest
                if rows and isinstance(rows[-1].get("monotonic"), (int, float)):
                    sample = midpoint - float(rows[-1]["monotonic"])
                    self._offset = sample if self._offset is None else min(self._offset, sample)
                expected = previous + 1 if previous else (rows[0]["sequence"] if rows else 0)
                for row in rows:
                    if row["sequence"] != expected:
                        self.counts["gap_rows"] += row["sequence"] - expected  # rows the API ring dropped before we polled
                    expected = row["sequence"] + 1
                    if name == "encoder.jsonl" and row.get("sample_kind") != "raw_encoder_0x35_telemetry":
                        continue  # 0x31 settle rows live in another coordinate frame and are not motion samples
                    self._append(name, {"axis": node, **row})
        now = self.port.clock()
        if now - self._last_power >= POWER_SECONDS:
            self._last_power = now
            reading = self.port.power()
            if reading is not None:
                self._reading = reading
                self._append("power.jsonl", {"t": reading.t, "watts": reading.motor_watts, "saturated": reading.saturated})

    def start(self, guard=None) -> None:
        """Begin background polling (real-time ports only); the guard is then checked from the polling thread."""
        if not self._background or self._thread is not None:
            return
        self._thread = threading.Thread(target=self._poll_forever, args=(guard,), name="benchmark-recorder", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join()
            self._thread = None

    def _poll_forever(self, guard) -> None:
        polls = 0
        while not self._stop.is_set():
            try:
                self.poll()
                polls += 1
                if guard is not None and polls % GUARD_EVERY_POLLS == 0 and self._abort is None:
                    self._abort = guard.check(self._reading)
            except BaseException as exc:  # noqa: BLE001 - handed to the runner thread, which tears the run down
                self._failure = exc
                return
            self._stop.wait(POLL_SECONDS)

    def wait(self, seconds: float, *, guard=None) -> str | None:
        """Sleep ``seconds`` of the port's clock while recording; returns the guard's abort reason if it fires.

        The deadline is read from the clock, not counted in sleeps: a slow poll must not stretch the wait.
        """
        end = self.port.clock() + seconds
        while True:
            if self._thread is not None:
                if self._failure is not None:
                    raise self._failure
                if self._abort:
                    return self._abort
            remaining = end - self.port.clock()
            if remaining <= 1e-9:
                return None
            if self._thread is not None:
                self.port.sleep(min(WAIT_SLICE_SECONDS, remaining))
                continue
            self.port.sleep(min(POLL_SECONDS, remaining))
            self.poll()
            self._polls += 1
            if guard is not None and self._polls % GUARD_EVERY_POLLS == 0:
                reason = guard.check(self.port.power())
                if reason:
                    return reason

    def close(self, **final: Any) -> Path:
        self.stop()
        # client_minus_device_s: client clock minus the Pi's monotonic clock, from the freshest poll (error ~ row age).
        self.update_meta(
            finished_unix=time.time(), counts=dict(self.counts), client_minus_device_s=self._offset,
            api_read_retries=getattr(self.port, "read_retries", 0), **final,
        )
        for handle in self._files.values():
            handle.flush()
            os.fsync(handle.fileno())
            handle.close()
        lines = []
        for name in ("run.json", *RAW_FILES):
            data = (self.dir / name).read_bytes()
            lines.append(f"{hashlib.sha256(data).hexdigest()}  {len(data)}  {name}")
        (self.dir / "SHA256SUMS").write_text("\n".join(lines) + "\n", encoding="utf-8")
        return self.dir


def verify_manifest(directory: Path) -> list[str]:
    """Names of files whose bytes no longer match SHA256SUMS (empty means the run is intact)."""
    bad = []
    for line in (Path(directory) / "SHA256SUMS").read_text(encoding="utf-8").splitlines():
        digest, size, name = line.split(None, 2)
        data = (Path(directory) / name).read_bytes()
        if hashlib.sha256(data).hexdigest() != digest or len(data) != int(size):
            bad.append(name)
    return bad
