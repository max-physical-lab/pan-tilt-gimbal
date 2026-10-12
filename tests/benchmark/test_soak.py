from __future__ import annotations

import json

import numpy as np
import pytest

import gimbal_benchmark as cli
from benchmark import health
from benchmark.port import BenchmarkError
from benchmark.sim import SimGimbal
from benchmark.soak import AMPLITUDE_DEG, SCHEMA, analyze_soak, run_soak


def _soak(tmp_path, *argv):
    code = cli.main(["soak", "--simulate", "--out", str(tmp_path / "soak.json"), *argv])
    return code, json.loads((tmp_path / "soak.json").read_text()), json.loads((tmp_path / "soak.analysis.json").read_text())


def test_a_soak_streams_both_rates_for_the_asked_time_and_passes(tmp_path, capsys) -> None:
    code, record, summary = _soak(tmp_path, "--seconds", "8", "--f5-hz", "500", "--auto-return-hz", "250")
    assert code == 0 and record["schema"] == SCHEMA and summary["verdict"] == "pass", summary["problems"]
    assert record["plan"]["duration_seconds"] == pytest.approx(8.0, rel=0.01)  # T_ref is solved from the planner's own path length
    assert record["inputs"]["amplitude_deg"] == AMPLITUDE_DEG and record["inputs"]["t_ref_s"] > 1000.0
    for ax in summary["axes"].values():
        assert ax["encoder_rate_hz"] == pytest.approx(250.0, rel=0.02) and ax["max_gap_ms"] < 10.0
        assert ax["f5_rows"] is None and len(ax["per_second"]) == 8  # the F5 trace is not fetched: the pacer's frame counter vouches for the stream
        assert all(sec["encoder"] == pytest.approx(250, abs=3) for sec in ax["per_second"][:-1])
    assert record["counts"]["commands"] == {"1": 0, "2": 0} and summary["bus"]["f5_stream_frames"] == pytest.approx(2 * 8 * 500, rel=0.02)
    assert "PASS" in capsys.readouterr().out


def test_a_pacer_that_sent_too_few_frames_fails_the_soak_even_though_nothing_else_complains(tmp_path) -> None:
    _, record, _ = _soak(tmp_path, "--seconds", "6", "--f5-hz", "500", "--auto-return-hz", "250")
    record["can_counters"][-1]["f5_stream_frames"] = record["can_counters"][0]["f5_stream_frames"] + 3000  # half of the 6000 needed
    summary = analyze_soak(record)
    assert summary["verdict"] == "fail" and any("F5 frames" in problem for problem in summary["problems"])


def test_a_soak_whose_frame_counter_was_barely_read_cannot_pass_without_auto_return(tmp_path) -> None:
    _, record, _ = _soak(tmp_path, "--seconds", "9", "--f5-hz", "500")
    record["can_counters"] = record["can_counters"][:2]
    summary = analyze_soak(record)
    assert summary["verdict"] == "fail" and any("read too rarely" in problem for problem in summary["problems"])


def test_without_auto_return_the_soak_judges_the_received_frames_because_the_runtime_keeps_no_rows(tmp_path) -> None:
    code, record, summary = _soak(tmp_path, "--seconds", "6", "--f5-hz", "500")
    assert code == 0 and summary["verdict"] == "pass", summary["problems"]
    assert record["settings"]["encoder_period_ms"] == 0 and record["settings"]["auto_return_hz"] == 0.0
    assert summary["axes"]["1"]["encoder_rows"] == 0 and summary["rx"]["rx_hz"] > 50 and summary["rx"]["max_stall_s"] <= 1.0
    assert record["health"]["stream_silent"] == [] and health.assess(record, 6.0, {"1": np.array([]), "2": np.array([])})["valid"] is True  # no rows is not a failure here


def test_a_bus_that_dies_without_auto_return_is_found_through_the_frame_counter(tmp_path, capsys) -> None:
    sim_cli = cli.SimGimbal
    cli.SimGimbal = lambda: SimGimbal(bus_dies_at_s=4.0)
    try:
        code = cli.main(["soak", "--simulate", "--seconds", "20", "--f5-hz", "500", "--out", str(tmp_path / "soak.json")])
    finally:
        cli.SimGimbal = sim_cli
    record = json.loads((tmp_path / "soak.json").read_text())
    assert code == 3 and record["outcome"] == "aborted" and record["health"]["stream_silent"][0]["stream"] == "rx_frames"
    started = next(e["t"] for e in record["events"] if e["label"] == "path_started")
    stopped = next(e["t"] for e in record["events"] if e["label"] == "abort")
    assert 4.0 + 3.0 <= stopped - started <= 4.0 + 3.0 + 2.5  # three quiet seconds, read once a second
    assert "received no CAN frame" in capsys.readouterr().out


def test_a_bus_that_dies_during_the_soak_fails_it_and_says_when(tmp_path, capsys) -> None:
    sim_cli = cli.SimGimbal
    cli.SimGimbal = lambda: SimGimbal(bus_dies_at_s=2.0)
    try:
        code = cli.main(["soak", "--simulate", "--seconds", "10", "--f5-hz", "500", "--auto-return-hz", "250", "--out", str(tmp_path / "soak.json")])
    finally:
        cli.SimGimbal = sim_cli
    assert code == 3
    summary = json.loads((tmp_path / "soak.analysis.json").read_text())
    assert summary["verdict"] == "fail" and any("silent" in problem for problem in summary["problems"])
    captured = capsys.readouterr()
    assert "FAIL" in captured.out and "aborted:" in captured.err and "recorded" in captured.err


def test_a_stream_slower_than_asked_fails_the_rate_check(tmp_path) -> None:
    _, record, _ = _soak(tmp_path, "--seconds", "6", "--f5-hz", "200", "--auto-return-hz", "250")
    for node in ("1", "2"):
        record["encoder"][node] = record["encoder"][node][::2]  # every other frame lost
    summary = analyze_soak(record)
    assert summary["verdict"] == "fail" and any("encoder rate" in problem for problem in summary["problems"])


def test_a_record_without_an_f5_stream_is_a_failed_soak_not_a_crash() -> None:
    summary = analyze_soak({"commands": {"1": [], "2": []}, "settings": {"update_rate_hz": 200, "auto_return_hz": 250.0}, "inputs": {}, "plan": None})
    assert summary["verdict"] == "fail" and "F5 stream" in summary["problems"][0]


@pytest.mark.parametrize("seconds", [0.0, 1.0, 601.0, float("nan")])
def test_the_soak_time_is_bounded(tmp_path, seconds) -> None:
    sim = SimGimbal()
    with pytest.raises(BenchmarkError, match="soak time"):
        run_soak(sim, tmp_path / "x.json", seconds=seconds)
    assert not any(sim._ref.values()) and not list(tmp_path.iterdir())


def test_the_real_gimbal_refuses_the_dangerous_rate_unless_the_operator_insists(tmp_path) -> None:
    class Real(SimGimbal):
        real_time = True

    sim = Real()
    with pytest.raises(BenchmarkError, match="refused on the real gimbal"):
        run_soak(sim, tmp_path / "x.json", seconds=10.0, auto_return_hz=500.0)
    assert not any(sim._ref.values()) and not list(tmp_path.iterdir())
    assert cli.main(["soak", "--simulate", "--seconds", "6", "--f5-hz", "500", "--auto-return-hz", "500", "--allow-unsafe-auto-return", "--out", str(tmp_path / "ok.json")]) == 0
    assert json.loads((tmp_path / "ok.json").read_text())["settings"]["allow_unsafe_auto_return"] is True


def test_the_unsafe_flag_reaches_the_port_only_when_it_was_given(tmp_path) -> None:
    asked: list[tuple[int, int, bool]] = []

    class Spy(SimGimbal):
        def set_encoder_auto_return(self, node: int, period_ms: int, allow_unsafe: bool = False) -> None:
            asked.append((node, period_ms, allow_unsafe))
            super().set_encoder_auto_return(node, period_ms, allow_unsafe)

    run_soak(Spy(), tmp_path / "a.json", seconds=6.0, f5_hz=200, auto_return_hz=250.0)
    run_soak(Spy(), tmp_path / "b.json", seconds=6.0, f5_hz=500, auto_return_hz=500.0, allow_unsafe_auto_return=True)
    assert {a for a in asked if a[1] == 4} == {(1, 4, False), (2, 4, False)} and {a for a in asked if a[1] == 2} == {(1, 2, True), (2, 2, True)}


def test_analyze_judges_a_soak_record(tmp_path, capsys) -> None:
    _soak(tmp_path, "--seconds", "6", "--f5-hz", "200", "--auto-return-hz", "250")
    capsys.readouterr()
    assert cli.main(["analyze", str(tmp_path / "soak.json"), "--out", str(tmp_path / "again")]) == 0
    assert "PASS" in capsys.readouterr().out and (tmp_path / "again" / "soak.analysis.json").exists()
