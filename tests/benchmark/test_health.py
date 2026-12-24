from __future__ import annotations

import copy
import json

import numpy as np
import pytest

import gimbal_benchmark as cli
from benchmark import health
from benchmark.analysis import analyze, format_summary
from benchmark.port import BenchmarkError
from benchmark.runner import MIN_AUTO_RETURN_PERIOD_MS, Aborted, check_bus_traffic, run_benchmark
from benchmark.safety import ACTIVE_PATH_STATES, FAULT_PATH_STATES, Guard, preflight
from benchmark.sim import SimGimbal


def _dead_bus_run(tmp_path, dies_at=2.0):
    sim = SimGimbal(bus_dies_at_s=dies_at)
    out = tmp_path / "dead.json"
    with pytest.raises(Aborted) as caught:
        run_benchmark(sim, out, t_ref_s=6.0, points=6, seed=3)
    return sim, out, caught.value, json.loads(out.read_text())


def test_a_bus_that_dies_mid_path_stops_the_run_and_says_so(tmp_path) -> None:
    sim, out, error, record = _dead_bus_run(tmp_path)
    assert "encoder stream silent" in str(error) and error.record_path == out
    assert record["outcome"] == "aborted" and {x["node"] for x in record["health"]["stream_silent"]} == {1, 2}
    started = next(e["t"] for e in record["events"] if e["label"] == "path_started")
    stopped = next(e["t"] for e in record["events"] if e["label"] == "abort")
    assert 2.0 <= stopped - started <= 2.0 + health.SILENCE_SECONDS + 0.4  # found within a quarter second, not at the end of the path
    assert record["plan"]["duration_seconds"] > 8.0
    assert any("restart pan-tilt-gimbal-api" in note for note in record["notes"])


def test_a_dead_bus_does_not_hold_the_teardown_for_a_minute(tmp_path) -> None:
    sim, _, _, record = _dead_bus_run(tmp_path)
    abort = next(e["t"] for e in record["events"] if e["label"] == "abort")
    assert sim.now - abort < 20.0  # four patient steps of 15 s each took a minute before; now 3 s each
    assert any("release axis 1" in line and "fault" in line for line in record["teardown"])


def test_a_faulted_path_state_does_not_hold_the_teardown_on_releases_that_cannot_succeed() -> None:
    class Faulted(SimGimbal):
        def path_state(self) -> str:
            return "fault"

        def release(self, node: int) -> None:
            raise BenchmarkError("HTTP 409: position controller fault must be resolved before release")

    sim = Faulted()
    started = sim.now
    from benchmark.safety import teardown

    report = teardown(sim)
    assert sim.now - started < 20.0  # two patient releases of 15 s each took 35 s on the real gimbal
    assert any("cycle the motor supply" in line for line in report) and any("release axis 1" in line and "409" in line for line in report)


def test_a_stream_that_ends_with_the_path_is_not_a_dead_bus(tmp_path) -> None:
    out = tmp_path / "quiet.json"
    run_benchmark(SimGimbal(stream_ends_with_path=True), out, t_ref_s=6.0, points=4, seed=3)
    record = json.loads(out.read_text())
    assert record["outcome"] == "completed" and record["health"]["stream_silent"] == []
    assert analyze(record).summary["run"]["valid"] is True


def test_polling_that_runs_behind_a_live_stream_is_not_a_dead_bus(tmp_path) -> None:
    """2026-10-12: the soak was aborted at 11 s because the newest fetched row was 2.5 s old; the stream was alive, the polling was behind."""

    class Behind(SimGimbal):
        def encoder_rows(self, node: int, after: int):
            rows = self._enc_rows[node][after:after + 5]  # far fewer rows per poll than the stream makes: always something to fetch, always old
            return rows, after + len(rows)

    out = tmp_path / "behind.json"
    run_benchmark(Behind(), out, t_ref_s=6.0, points=4, seed=3)
    record = json.loads(out.read_text())
    assert record["outcome"] == "completed" and record["health"]["stream_silent"] == []
    assert max(record["health"]["max_row_age_s"].values()) > health.SILENCE_SECONDS  # the lag is reported, not mistaken for silence


def test_a_good_run_is_valid(sim_record, sim_analysis) -> None:
    run = sim_analysis.summary["run"]
    assert run["valid"] is True and run["problems"] == [] and sim_record["health"]["stream_silent"] == []
    assert not format_summary(sim_analysis.summary).startswith("INVALID RUN")


def test_a_record_whose_encoder_stream_ended_early_is_flagged_even_if_it_says_completed(sim_record) -> None:
    cut = copy.deepcopy(sim_record)  # what the 2026-10-12 record looked like: completed, F5 rows to the end, encoder rows only for the first part
    start = min(float(r["monotonic"]) for r in cut["encoder"]["1"])
    for node in ("1", "2"):
        cut["encoder"][node] = [r for r in cut["encoder"][node] if float(r["monotonic"]) < start + 3.0]
    summary = analyze(cut).summary
    assert cut["outcome"] == "completed" and summary["run"]["valid"] is False
    assert any("encoder stream ended" in problem for problem in summary["run"]["problems"])
    assert format_summary(summary).startswith("INVALID RUN: ")


def test_a_record_from_before_the_health_field_is_still_analysed(sim_record) -> None:
    old = copy.deepcopy(sim_record)
    del old["health"]
    assert analyze(old).summary["run"]["valid"] is True


def test_the_cli_names_the_record_of_an_aborted_run_and_exits_3(tmp_path, monkeypatch, capsys) -> None:
    monkeypatch.setattr(cli, "SimGimbal", lambda: SimGimbal(bus_dies_at_s=2.0))
    assert cli.main(["run", "--t-ref", "6", "--points", "6", "--seed", "3", "--simulate", "--out", str(tmp_path)]) == 3
    captured = capsys.readouterr()
    record = next(p for p in tmp_path.iterdir() if p.name.endswith("n6.json"))
    assert "aborted: " in captured.err and f"recorded {record}" in captured.err and "INVALID RUN" in captured.out
    assert cli.main(["analyze", str(record), "--out", str(tmp_path / "again"), "--no-plots"]) == 3


def test_a_completed_run_exits_0_only_when_its_data_is_valid(tmp_path, monkeypatch) -> None:
    assert cli.main(["run", "--t-ref", "5", "--points", "3", "--simulate", "--out", str(tmp_path / "ok.json"), "--no-analyze"]) == 0
    monkeypatch.setattr(cli, "SimGimbal", lambda: SimGimbal(stream_ends_with_path=True))
    assert cli.main(["run", "--t-ref", "5", "--points", "3", "--simulate", "--out", str(tmp_path / "quiet.json")]) == 0


class StubPort:
    def __init__(self, state):
        self.state = state

    def path_state(self):
        return self.state

    def status(self):
        return {"motor_power": {"enabled": True}, "readiness": {"state": "ready"}, "axes": [{"node_id": n, "online": True} for n in (1, 2)]}


def test_the_guard_knows_the_runtimes_own_fault_state() -> None:
    assert "fault" in FAULT_PATH_STATES and "stopping" in ACTIVE_PATH_STATES
    assert "fault" in (Guard(StubPort("fault")).check() or "")
    assert "power_off" in (Guard(StubPort("power_off")).check() or "")
    assert Guard(StubPort("complete")).check() is None
    assert preflight(StubPort("stopping")) == ["a planned path is already active"]


@pytest.mark.parametrize("end", ["fault", "power_off"])
def test_a_path_that_fails_is_an_abort_not_a_finished_run(tmp_path, end) -> None:
    class Faulting(SimGimbal):
        def path_state(self):
            state = super().path_state()
            return end if state == "awaiting_encoder_settle" else state

    with pytest.raises(Aborted, match=end):
        run_benchmark(Faulting(), tmp_path / "f.json", t_ref_s=6.0, points=3, seed=3)
    assert json.loads((tmp_path / "f.json").read_text())["outcome"] == "aborted"


def test_the_real_gimbal_refuses_the_auto_return_period_that_took_the_bus_down(tmp_path) -> None:
    class Real(SimGimbal):
        real_time = True

    real = Real()
    for period in (1, 2, MIN_AUTO_RETURN_PERIOD_MS - 1):
        with pytest.raises(BenchmarkError, match="refused on the real gimbal"):
            check_bus_traffic(real, period)
    check_bus_traffic(real, MIN_AUTO_RETURN_PERIOD_MS)  # 250 Hz is the validated limit
    check_bus_traffic(SimGimbal(), 1)  # the simulator carries no bus
    with pytest.raises(BenchmarkError, match="refused on the real gimbal"):
        run_benchmark(real, tmp_path / "x.json", t_ref_s=5.0, points=3, auto_return_hz=500)
    assert not any(real._ref.values()) and not list(tmp_path.iterdir())  # refused before anything moved


def test_the_liveness_assessment_needs_no_live_data() -> None:
    t = {"1": np.arange(0.0, 6.0, 0.004), "2": np.arange(0.0, 2.0, 0.004)}
    result = health.assess({"outcome": "completed"}, 6.0, t)
    assert result["valid"] is False and result["encoder_last_row_s"]["2"] == pytest.approx(1.996) and len(result["problems"]) == 1
    assert health.assess({"outcome": "aborted", "reason": "x"}, 6.0, {"1": t["1"]})["valid"] is False
