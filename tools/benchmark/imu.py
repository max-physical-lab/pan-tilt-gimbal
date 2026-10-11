"""Live IMU samples from the Pi's loopback-only server-sent-event stream, read through ssh (standard library only).

The sensor service on the Pi (LSM6DS3, about 52 Hz) publishes every sample as one SSE ``data:`` line, stamped with
the Pi's monotonic clock - the same clock the encoder and command rows carry - so no time alignment is needed
beyond the client/device offset the capture already estimates. Each row also gets the client time it arrived at, to
cross-check that offset.
"""

from __future__ import annotations

import json
import subprocess
import threading
import time
from typing import Any

from benchmark.port import BenchmarkError

STREAM_URL = "http://127.0.0.1:8767/stream"
FIRST_SAMPLE_TIMEOUT_S = 10.0
FIELDS = ("source_id", "sequence", "timestamp_ms", "monotonic", "gyro_monotonic", "accel_monotonic", "gyro_dps", "accel_g")


class SshImuStream:
    def __init__(self, target: str, url: str = STREAM_URL) -> None:
        self._command = [
            "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=5", target,
            f"curl -s -N --max-time 3600 {url}",
        ]
        self._process: subprocess.Popen[str] | None = None
        self._thread: threading.Thread | None = None
        self._rows: list[dict[str, Any]] = []
        self._lock = threading.Lock()
        self._first = threading.Event()

    def start(self) -> None:
        """Open the stream and wait for the first sample; raises if the sensor service cannot be reached."""
        if self._process is not None:
            return
        self._process = subprocess.Popen(self._command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
        self._thread = threading.Thread(target=self._read, name="benchmark-imu", daemon=True)
        self._thread.start()
        if not self._first.wait(FIRST_SAMPLE_TIMEOUT_S):
            error = self._process.stderr.read() if self._process.poll() is not None and self._process.stderr else ""
            self.stop()
            raise BenchmarkError(f"no IMU samples within {FIRST_SAMPLE_TIMEOUT_S:g} s through ssh: {error.strip() or 'the stream stayed silent'}")

    def _read(self) -> None:
        assert self._process is not None and self._process.stdout is not None
        for line in self._process.stdout:
            if not line.startswith("data:"):
                continue  # SSE comments, ids and blank separators
            try:
                payload = json.loads(line[5:])
            except ValueError:
                continue
            row = {name: payload.get(name) for name in FIELDS} | {"client_receive_s": time.monotonic()}
            with self._lock:
                self._rows.append(row)
            self._first.set()

    def rows(self, after: int) -> tuple[list[dict[str, Any]], int]:
        """Samples with a buffer index above ``after`` (a plain count), and the new count."""
        with self._lock:
            fresh = self._rows[after:]
            return fresh, after + len(fresh)

    def stop(self) -> None:
        process, self._process = self._process, None
        if process is None:
            return
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None
        for stream in (process.stdout, process.stderr):
            if stream is not None:
                stream.close()
