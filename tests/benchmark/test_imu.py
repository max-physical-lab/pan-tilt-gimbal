from __future__ import annotations

import json
import sys

import pytest

from benchmark.imu import SshImuStream
from benchmark.port import BenchmarkError

SAMPLE = {"source_id": "lsm6ds3", "sequence": 1, "timestamp_ms": 1000, "monotonic": 5.0, "gyro_monotonic": 5.0, "accel_monotonic": 5.0, "gyro_dps": [1.0, 2.0, 3.0], "accel_g": [0.0, 0.0, 1.0]}


def _stream(script: str) -> SshImuStream:
    stream = SshImuStream("nobody@nowhere")
    stream._command = [sys.executable, "-I", "-c", script]  # stand in for `ssh host curl -N <sse url>`
    return stream


def test_samples_are_parsed_from_sse_and_keep_the_device_clock() -> None:
    lines = [": keep-alive", "", "event: sample", "data: " + json.dumps(SAMPLE), "data: not json", "data: " + json.dumps(SAMPLE | {"sequence": 2})]
    stream = _stream("import sys, time\n" + "".join(f"print({line!r}, flush=True)\n" for line in lines) + "time.sleep(0.5)")
    stream.start()
    try:
        deadline = 0
        while len(stream._rows) < 2 and deadline < 100:
            import time
            time.sleep(0.02)
            deadline += 1
        rows, cursor = stream.rows(0)
        assert [r["sequence"] for r in rows] == [1, 2] and cursor == 2
        assert rows[0]["gyro_dps"] == [1.0, 2.0, 3.0] and rows[0]["monotonic"] == 5.0 and rows[0]["client_receive_s"] > 0
        assert stream.rows(cursor) == ([], 2)
    finally:
        stream.stop()


def test_a_silent_or_unreachable_stream_is_refused_with_the_reason(monkeypatch) -> None:
    monkeypatch.setattr("benchmark.imu.FIRST_SAMPLE_TIMEOUT_S", 0.5)
    stream = _stream("import sys; print('ssh: connection refused', file=sys.stderr)")
    with pytest.raises(BenchmarkError, match="no IMU samples.*connection refused"):
        stream.start()
