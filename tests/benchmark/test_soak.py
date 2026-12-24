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
    first = record["can_counters"][0]["f5_stream_frames"]
    for read in record["can_counters"]:
        read["f5_stream_frames"] = first + (read["f5_stream_frames"] - first) // 2  # half of the 6000 needed, at every reading
    summary = analyze_soak(record)
    assert summary["verdict"] == "fail" and summary["f5"]["verdict"] == "insufficient"
    assert summary["f5"]["upper"] == pytest.approx(3000, abs=5)
    assert any(f"at most {summary['f5']['upper']} F5 frames" in problem for problem in summary["problems"]), summary["problems"]


def _counter_record(readings: list[dict]) -> dict:
    """A soak record with frame-counter readings only: the path runs from t=1 to t=7 at 2 x 500 Hz, so it needs 6,000 F5 frames."""
    empty = {"1": [], "2": []}
    return {
        "plan": {"duration_seconds": 6}, "inputs": {"seconds": 6}, "outcome": "completed",
        "events": [{"label": "path_started", "t": 1}, {"label": "path_end_expected", "t": 7}],
        "commands": empty, "encoder": empty, "can_counters": readings,
        "settings": {"commands_recorded": False, "update_rate_hz": 500, "auto_return_hz": 0},
    }


def _reading(t: float, frames: int, **extra) -> dict:
    return {"t": t, "f5_stream_frames": frames, "rx_frames": 100 * t, **extra}


_FULL = [_reading(t, min(max(0, t - 1), 6) * 1000) for t in range(10)]


@pytest.mark.parametrize(
    ("readings", "delivery", "verdict"),
    [  # job 46549: counted on receipt at once, one counter, no reset; the received-frame counter keeps moving
        pytest.param(_FULL, "sufficient", "pass", id="whole-path-delivered"),
        pytest.param(_FULL[-2:], "cannot_verify", "fail", id="only-the-two-reads-after-the-path"),
        pytest.param([_reading(t, 0) for t in range(10)], "insufficient", "fail", id="nothing-sent"),
        pytest.param([_reading(t, min(t, 6) * 1000) for t in range(10)], "insufficient", "fail", id="first-second-sent-before-the-start"),
        # a request that spans the start or the planned end places its count on neither side of it
        pytest.param([_reading(0, 0), _reading(1.05, 0, t_error_s=0.1), _reading(7, 6000)], "cannot_verify", "fail", id="first-inside-may-predate-the-start"),
        pytest.param([_reading(1, 0), _reading(6.95, 6000, t_error_s=0.1), _reading(9, 6000)], "cannot_verify", "fail", id="last-inside-may-follow-the-end"),
        pytest.param([_reading(0, 0), _reading(0.95, 200, t_error_s=0.1), _reading(7, 6000)], "cannot_verify", "fail", id="last-before-may-follow-the-start"),
        pytest.param([_reading(1, 0), _reading(7.05, 5800, t_error_s=0.1), _reading(9, 6000)], "cannot_verify", "fail", id="first-after-may-predate-the-end"),
        pytest.param(
            [_reading(0, 0), _reading(1.1, 0, t_error_s=0.05), _reading(6.9, 5900, t_error_s=0.05), _reading(9, 6000)],
            "sufficient", "pass", id="reads-that-lie-wholly-inside-the-path-count",
        ),
    ],
)
def test_only_frames_the_readings_place_inside_the_path_count_for_it(readings, delivery, verdict) -> None:
    summary = analyze_soak(_counter_record(readings))
    assert summary["verdict"] == verdict, summary["problems"]
    assert summary["f5"]["verdict"] == delivery, summary["f5"]


def test_a_soak_whose_counter_was_never_read_before_the_path_says_it_cannot_tell_instead_of_none_sent() -> None:
    problems = analyze_soak(_counter_record(_FULL[-2:]))["problems"]
    assert any("F5 stream cannot be verified" in problem and "before the path start" in problem for problem in problems), problems
    assert not any("sent 0" in problem for problem in problems)


def test_a_stale_counter_snapshot_dates_the_reading_by_its_age_not_by_the_query() -> None:
    """The status page serves the pacer counter from a snapshot the runtime does not refresh while a path runs (seen
    2026-10-12: 55 reads inside a 60 s path all at the value of its first 50 ms). Its age dates it: no reading then proves
    the path short, and none proves it delivered."""
    readings = [_reading(0, 0, pacer_age_s=0.2), _reading(1, 0, pacer_age_s=0.3)]
    readings += [_reading(t, 50, pacer_age_s=t - 1.05) for t in range(2, 9)]  # the snapshot taken 50 ms into the path
    readings += [_reading(9, 6050, pacer_age_s=0.4)]
    summary = analyze_soak(_counter_record(readings))
    assert (summary["f5"]["verdict"], summary["f5"]["upper"]) == ("cannot_verify", 6050), summary["f5"]
    face_value = analyze_soak(_counter_record([{k: v for k, v in r.items() if k != "pacer_age_s"} for r in readings]))
    assert face_value["f5"]["verdict"] == "insufficient"  # the same values read as fresh say the path sent at most 50
    assert any("at most 50 F5 frames" in p and "does not say how old" in p for p in face_value["problems"]), face_value["problems"]


def test_a_counter_that_went_backwards_inside_the_bracket_cannot_be_attributed() -> None:
    readings = [_reading(0, 9000), _reading(1, 9000), _reading(4, 0), _reading(7, 3000), _reading(8, 3000)]  # the owner restarted mid-path
    summary = analyze_soak(_counter_record(readings))
    assert summary["f5"]["verdict"] == "cannot_verify" and any("went backwards" in problem for problem in summary["problems"])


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
