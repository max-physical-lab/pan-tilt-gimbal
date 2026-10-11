from __future__ import annotations

import json
import time

import pytest

from benchmark.port import BenchmarkError
from benchmark.recorder import Recorder, verify_manifest
from benchmark.session import load
from benchmark.sim import SimGimbal


def _recorded(tmp_path, seconds: float = 0.5):
    sim = SimGimbal()
    for node in (1, 2):
        sim.set_encoder_auto_return(node, 4)
        sim.capture_reference(node)
    recorder = Recorder(sim, tmp_path, kind="discrete", meta={"suite": "t"}, run_id="r1")
    recorder.mark("reference_captured")
    sim.start_path([(1.0, 0.0)], 60.0, 200)  # the runtime traces 0x35 rows only once a path is running
    recorder.wait(seconds)
    return sim, recorder


def test_run_directories_are_never_reused(tmp_path) -> None:
    _, recorder = _recorded(tmp_path)
    recorder.close()
    with pytest.raises(FileExistsError):
        Recorder(SimGimbal(), tmp_path, kind="discrete", meta={}, run_id="r1")


def test_sealed_runs_verify_and_any_edit_is_caught(tmp_path) -> None:
    _, recorder = _recorded(tmp_path)
    directory = recorder.close(outcome="completed")
    assert verify_manifest(directory) == []
    rows = (directory / "encoder.jsonl").read_text().splitlines()
    (directory / "encoder.jsonl").write_text("\n".join(rows[:-1]) + "\n")
    assert verify_manifest(directory) == ["encoder.jsonl"]
    with pytest.raises(BenchmarkError, match="changed since the run was sealed"):
        load(directory)


def test_rows_are_recorded_once_and_the_clock_offset_is_estimated(tmp_path) -> None:
    sim, recorder = _recorded(tmp_path, 1.0)
    directory = recorder.close()
    meta = json.loads((directory / "run.json").read_text())
    sequences = [json.loads(line)["sequence"] for line in (directory / "encoder.jsonl").read_text().splitlines() if json.loads(line)["axis"] == 1]
    assert sequences == sorted(set(sequences)) and len(sequences) > 150
    assert meta["counts"]["gap_rows"] == 0
    # The sim's device clock IS the client clock, so the best (freshest-row) estimate is the row age: about one encoder period.
    assert 0.0 <= meta["client_minus_device_s"] < 0.02


class _GappyPort:
    """Serves encoder rows 1-3 and then 11-13: the API ring overwrote 4-10 before the next poll."""

    def __init__(self) -> None:
        self.now = 0.0
        self._pages = [[1, 2, 3], [11, 12, 13]]

    def clock(self) -> float:
        self.now += 0.001
        return self.now

    def encoder_rows(self, node: int, after: int):
        rows = [{"sequence": q, "monotonic": self.now, "sample_kind": "raw_encoder_0x35_telemetry"} for q in (self._pages.pop(0) if self._pages else [])]
        return (rows, rows[-1]["sequence"]) if rows else ([], after)

    def command_rows(self, node: int, after: int):
        return [], after

    def power(self):
        return None


def test_rows_dropped_by_the_api_ring_are_counted(tmp_path) -> None:
    recorder = Recorder(_GappyPort(), tmp_path, kind="discrete", meta={}, run_id="gap")
    recorder.poll()  # axis 1 gets rows 1-3, axis 2 gets 11-13 (first rows seen cannot be judged)
    recorder.poll()  # nothing left
    assert recorder.counts["gap_rows"] == 0
    port = _GappyPort()
    port._pages = [[1, 2, 3], [], [11, 12, 13], []]  # axis 1: 1-3 then 11-13
    recorder2 = Recorder(port, tmp_path, kind="discrete", meta={}, run_id="gap2")
    recorder2.poll()
    recorder2.poll()
    assert recorder2.counts["gap_rows"] == 7
    recorder.close()
    recorder2.close()


def test_capturing_the_reference_empties_the_rings_so_a_run_records_from_its_first_row(tmp_path) -> None:
    sim = SimGimbal()
    for node in (1, 2):
        sim.set_encoder_auto_return(node, 4)
        sim.capture_reference(node)
    sim.start_path([(1.0, 0.0)], 60.0, 200)
    sim.sleep(2.0)  # an earlier run left rows in the rings
    recorder = Recorder(sim, tmp_path, kind="discrete", meta={}, run_id="h")
    for node in (1, 2):
        sim.capture_reference(node)  # restarts both rings' sequences at 1, as the real runtime does
    sim.start_path([(1.0, 0.0)], 60.0, 200)
    recorder.wait(0.2)
    first = json.loads((recorder.dir / "encoder.jsonl").read_text().splitlines()[0])
    assert first["sequence"] == 1
    recorder.close()


class _RealTimePort:
    """A wall-clock port with a steady row stream, like the HTTP one (no simulator: time here really passes)."""

    real_time = True
    polls = 0

    def __init__(self) -> None:
        self.fail_after = None

    def clock(self) -> float:
        return time.monotonic()

    def sleep(self, seconds: float) -> None:
        time.sleep(seconds)

    def power(self):
        return None

    def encoder_rows(self, node: int, after: int):
        self.polls += 1
        if self.fail_after is not None and self.polls > self.fail_after:
            raise BenchmarkError("API unreachable")
        rows = [{"sequence": after + 1, "monotonic": time.monotonic(), "sample_kind": "raw_encoder_0x35_telemetry", "raw_encoder_counts_0x35": after}]
        return rows, after + 1

    def command_rows(self, node: int, after: int):
        return [], after


def test_a_real_time_port_is_polled_in_the_background_while_the_runner_keeps_its_own_cadence(tmp_path) -> None:
    port = _RealTimePort()
    recorder = Recorder(port, tmp_path, kind="discrete", meta={}, run_id="bg")
    assert recorder._background
    recorder.start()
    started = time.monotonic()
    marks = 0
    while time.monotonic() - started < 0.4:  # the runner's loop: its calls are not delayed by the poller
        recorder.mark("carrot")
        marks += 1
        assert recorder.wait(0.02) is None
    directory = recorder.close()
    assert recorder._thread is None and marks >= 10
    rows = (directory / "encoder.jsonl").read_text().splitlines()
    assert len(rows) >= 8 and verify_manifest(directory) == []  # polled every 50 ms by the thread, 0.4 s, two axes
    assert recorder.counts["events.jsonl"] == marks


def test_a_background_polling_failure_or_guard_abort_reaches_the_runners_wait(tmp_path) -> None:
    port = _RealTimePort()
    port.fail_after = 3
    recorder = Recorder(port, tmp_path, kind="discrete", meta={}, run_id="fail")
    recorder.start()
    with pytest.raises(BenchmarkError, match="unreachable"):
        recorder.wait(2.0)
    recorder.close()

    class Tripped:
        def check(self, reading):
            return "motor shunt saturated"

    recorder = Recorder(_RealTimePort(), tmp_path, kind="discrete", meta={}, run_id="guard")
    recorder.start(Tripped())
    assert recorder.wait(5.0) == "motor shunt saturated"
    recorder.close()
