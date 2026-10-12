"""The encoder polled by the host on the F5 grid (``encoder_poll_hz``): rates, the record it leaves, and how it is judged."""

from __future__ import annotations

import copy
import json

import numpy as np
import pytest

import gimbal_benchmark as cli
from benchmark import canload, health
from benchmark.analysis import analyze, format_summary, poll_summary
from benchmark.port import BenchmarkError
from benchmark.runner import DEFAULT_MAX_ENCODER_HZ, check_encoder_hz, default_encoder_hz, encoder_hz_choices, run_benchmark
from benchmark.sim import SimGimbal
from benchmark.soak import analyze_soak, run_soak


class Real(SimGimbal):
    real_time = True


@pytest.fixture(scope="module")
def polled(tmp_path_factory):
    out = tmp_path_factory.mktemp("polled") / "run.json"
    run_benchmark(SimGimbal(), out, t_ref_s=4.0, points=4, seed=2, f5_hz=400, encoder_hz=100)
    return json.loads(out.read_text())


def test_the_polling_rates_are_the_divisors_of_the_f5_rate_from_50_hz_up() -> None:
    assert encoder_hz_choices(500) == [50, 100, 125, 250, 500]
    assert encoder_hz_choices(200) == [50, 100, 200]
    assert encoder_hz_choices(100) == [50, 100]
    assert [default_encoder_hz(f5) for f5 in (100, 200, 300, 400, 500)] == [100, 200, 150, 200, 250]  # the fastest of them within the measured range
    assert DEFAULT_MAX_ENCODER_HZ == 250


@pytest.mark.parametrize("hz, f5", [(150, 200), (40, 200), (49, 100), (300, 200), (0, 200), (75, 500)])
def test_a_rate_the_pacer_cannot_keep_is_refused_before_anything_moves(tmp_path, hz, f5) -> None:
    sim = SimGimbal()
    with pytest.raises(BenchmarkError, match="is not available"):
        run_benchmark(sim, tmp_path / "x.json", t_ref_s=4.0, points=3, f5_hz=f5, encoder_hz=hz)
    assert not any(sim._ref.values()) and not list(tmp_path.iterdir())


def test_the_real_gimbal_takes_no_polling_rate_above_what_was_measured_unless_the_operator_insists() -> None:
    with pytest.raises(BenchmarkError, match="refused on the real gimbal"):
        check_encoder_hz(500, 500, port=Real())
    assert check_encoder_hz(250, 500, port=Real()) == 250
    assert check_encoder_hz(500, 500, port=Real(), allow_unsafe=True) == 500
    assert check_encoder_hz(500, 500, port=SimGimbal()) == 500  # the simulator carries no bus
    with pytest.raises(BenchmarkError, match="whole number"):
        check_encoder_hz(True, 500)


def test_the_encoder_is_streamed_or_polled_never_both(tmp_path) -> None:
    sim = SimGimbal()
    with pytest.raises(BenchmarkError, match="not both"):
        run_benchmark(sim, tmp_path / "x.json", t_ref_s=4.0, points=3, auto_return_hz=250, encoder_hz=100)
    assert not any(sim._ref.values()) and not list(tmp_path.iterdir())


def test_a_polled_run_records_the_setting_and_replies_that_carry_their_own_timing(polled) -> None:
    settings = polled["settings"]
    assert settings["encoder_poll_hz"] == 100 and settings["encoder_period_ms"] == 0 and settings["auto_return_hz"] == 0.0 and settings["update_rate_hz"] == 400
    assert polled["outcome"] == "completed" and polled["path_response"]["encoder_poll_hz"] == 100 and polled["health"]["stream_silent"] == []
    duration = polled["plan"]["duration_seconds"]
    for node in ("1", "2"):
        rows = polled["encoder"][node]
        assert {x["source"] for x in rows} == {"poll"}
        assert len(rows) / duration == pytest.approx(100.0, rel=0.03)
        assert all(0.0 < x["poll_rtt_ms"] <= 12.0 and "reply_to_next_f5_margin_ms" in x for x in rows)
        times = [x["monotonic"] for x in rows]
        assert times == sorted(times) and len(set(times)) == len(times)  # a poll reply is an ordinary sample: monotone, one row each
    counters = polled["can_counters"]
    assert counters[-1]["polls_sent"] - counters[0]["polls_sent"] == pytest.approx(2 * 100 * duration, rel=0.03)
    assert counters[-1]["f5_stream_frames"] - counters[0]["f5_stream_frames"] == pytest.approx(2 * 400 * duration, rel=0.02)  # polls never count as F5 frames


def test_the_servos_are_told_to_stay_quiet_while_the_host_polls(tmp_path) -> None:
    asked: list[tuple[int, int]] = []

    class Spy(SimGimbal):
        def set_encoder_auto_return(self, node, period_ms, allow_unsafe=False) -> None:
            asked.append((node, period_ms))
            super().set_encoder_auto_return(node, period_ms, allow_unsafe)

    run_benchmark(Spy(), tmp_path / "x.json", t_ref_s=4.0, points=3, f5_hz=200, encoder_hz=100)
    assert {a for a in asked if a[1]} == set() and {a[0] for a in asked} == {1, 2}  # period 0 on both: the host is the only talker


def test_a_runtime_that_predates_slot_polling_is_found_out_before_the_gimbal_moves(tmp_path) -> None:
    sim = SimGimbal(supports_slot_polling=False)
    with pytest.raises(BenchmarkError, match="predates slot polling"):
        run_benchmark(sim, tmp_path / "x.json", t_ref_s=4.0, points=3, f5_hz=200, encoder_hz=100)
    record = json.loads((tmp_path / "x.json").read_text())
    assert record["outcome"] == "aborted" and not sim._path_started and not any(sim._ref.values())


def test_a_path_the_runtime_accepted_without_polling_is_not_flown_blind(tmp_path) -> None:
    class Forgetful(SimGimbal):
        def start_path(self, waypoints, t_ref_s, rate_hz, encoder_poll_hz=None):
            return {k: v for k, v in super().start_path(waypoints, t_ref_s, rate_hz, encoder_poll_hz).items() if k != "encoder_poll_hz"}

    with pytest.raises(BenchmarkError, match="without encoder_poll_hz 100"):
        run_benchmark(Forgetful(), tmp_path / "x.json", t_ref_s=4.0, points=3, f5_hz=200, encoder_hz=100)


def test_the_analysis_reports_the_round_trip_and_the_margin_to_the_next_f5(polled) -> None:
    summary = analyze(polled).summary
    polling = summary["polling"]
    assert summary["run"]["valid"] is True and summary["run"]["encoder_poll_hz"] == 100
    assert polling == poll_summary(polled) and polling["encoder_poll_hz"] == 100
    for ax in polling["axes"].values():
        assert 0.9 < ax["rtt_ms"]["p50"] < 2.2 and ax["rtt_ms"]["p99"] < 12.0 and ax["rtt_ms"]["max"] >= ax["rtt_ms"]["p99"]
        assert ax["margin_ms"]["min"] <= ax["margin_ms"]["p01"] <= ax["margin_ms"]["p50"] < 2.5  # the next F5 frame of a 400 Hz grid is one 2.5 ms slot after the poll's
        assert 0 < ax["replies_after_next_f5"] < 0.3 * ax["replies"]  # the log-normal tail (about 18 % beyond 2.5 ms)
    assert polling["counters"]["polls_sent"] > 0 and polling["counters"]["poll_timeouts"] == 0
    text = format_summary(summary)
    assert "slot polling 100 Hz (auto-return off)" in text and "round trip p50" in text and "queries scheduled" in text
    assert "encoder query" in text and "encoder reply" in text and "auto-return" not in text.split("CAN bus (path)")[1].split("\n")[0]


def test_a_reply_slower_than_the_next_f5_slot_is_counted(tmp_path) -> None:
    out = tmp_path / "fast.json"
    run_benchmark(SimGimbal(), out, t_ref_s=4.0, points=3, seed=2, f5_hz=500, encoder_hz=250)  # a poll every 4 ms, the next F5 2 ms later: the log-normal tail passes it
    summary = poll_summary(json.loads(out.read_text()))
    assert all(0 < ax["replies_after_next_f5"] < ax["replies"] for ax in summary["axes"].values())
    assert all(ax["margin_ms"]["min"] < 0.0 < ax["margin_ms"]["p50"] for ax in summary["axes"].values())


def test_the_bus_model_counts_queries_and_replies_instead_of_auto_return(polled) -> None:
    duration = polled["plan"]["duration_seconds"]
    series = {"enc_t": {}, "cmd_t": {}}
    t0 = min(float(x["monotonic"]) for x in polled["commands"]["1"] if x.get("path_id"))
    for node in ("1", "2"):
        series["enc_t"][node] = np.array([x["monotonic"] for x in polled["encoder"][node]]) - t0
        series["cmd_t"][node] = np.array([x["monotonic"] for x in polled["commands"][node]]) - t0
    summary, out = canload.analyze(polled, t0, duration, series)
    assert set(summary["model_data_bytes"]) == {"f5_write", "poll_request", "poll_reply"}
    assert summary["model_data_bytes"]["poll_request"] == 2 and summary["model_data_bytes"]["poll_reply"] == 8
    rate = summary["path"]["frames_per_s"]
    assert rate["f5_write"] == pytest.approx(800.0, rel=0.03) and rate["poll_request"] == pytest.approx(200.0, rel=0.05) and rate["poll_reply"] == pytest.approx(200.0, rel=0.05)
    expected = (800 * canload.frame_bits(8) + 200 * canload.frame_bits(2) + 200 * canload.frame_bits(8)) / canload.BITRATE_BPS * 100.0
    assert summary["path"]["nominal_pct_mean"] == pytest.approx(expected, rel=0.04)
    assert set(out["nominal"]) == {"f5_write", "poll_request", "poll_reply"}
    check = summary["counter_check"]
    assert check["polls_sent_counter"] == pytest.approx(2 * 100 * duration, rel=0.03) and check["f5_stream_frames_counter"] == check["f5_path_rows"]


def test_a_query_is_placed_before_its_reply_by_the_round_trip() -> None:
    reply = np.arange(0.0, 1.0, 0.01)
    rows = [{"source": "poll", "poll_rtt_ms": 2.0} for _ in reply]
    f5 = np.arange(0.0, 1.0, 0.0025)
    record = {"encoder": {"1": rows}, "commands": {"1": [{"path_id": "p"}] * len(f5)}, "can_counters": []}
    summary, out = canload.analyze(record, 0.0, 1.0, {"enc_t": {"1": reply}, "cmd_t": {"1": f5}})
    assert out["nominal"]["poll_request"].sum() > 0 and summary["path"]["frames_per_s"]["poll_request"] == pytest.approx(100.0, rel=0.05)


def test_a_record_from_before_polling_is_analysed_exactly_as_it_was(sim_record) -> None:
    summary = analyze(sim_record).summary
    assert summary["polling"] is None and poll_summary(sim_record) is None and summary["run"]["encoder_poll_hz"] is None
    assert set(summary["can_bus"]["model_data_bytes"]) == {"f5_write", "auto_return"}
    assert set(summary["can_bus"]["path"]["nominal_pct_mean_by_frame"]) == {"f5_write", "auto_return"}
    assert "polls_sent_counter" not in summary["can_bus"]["counter_check"] and "slot polling" not in format_summary(summary)
    old = copy.deepcopy(sim_record)
    for key in ("polls_scheduled", "polls_sent", "polls_fenced", "polls_failed", "poll_slots_skipped", "poll_timeouts", "poll_ambiguous_replies"):
        for read in old["can_counters"]:
            read.pop(key, None)  # the counters of a record written before they existed
    del old["settings"]["encoder_poll_hz"]
    assert analyze(old).summary["run"]["valid"] is True and analyze(old).summary["polling"] is None


def test_polling_slower_than_the_old_constants_assume_is_not_read_as_gaps(tmp_path) -> None:
    out = tmp_path / "slow.json"
    run_benchmark(SimGimbal(), out, t_ref_s=4.0, points=3, seed=2, f5_hz=200, encoder_hz=50)
    summary = analyze(json.loads(out.read_text())).summary
    assert summary["run"]["valid"] is True
    for e in summary["encoder_intervals"].values():
        assert e["mean_us"] == pytest.approx(20000.0, rel=0.03) and e["gap_count"] == 0 and e["gap_threshold_ms"] == 50.0 and e["beyond_limit"] == 0


def test_a_polled_record_is_judged_for_a_silent_stream_even_though_auto_return_is_off() -> None:
    record = {"outcome": "completed", "settings": {"encoder_period_ms": 0, "encoder_poll_hz": 100}}
    t = {"1": np.arange(0.0, 3.0, 0.01), "2": np.arange(0.0, 6.0, 0.01)}
    result = health.assess(record, 6.0, t)
    assert result["valid"] is False and any("axis 1 encoder stream ended" in problem for problem in result["problems"])
    record["settings"]["encoder_poll_hz"] = None
    assert health.assess(record, 6.0, t)["valid"] is True  # nothing polling and auto-return off: no rows to judge


def test_the_plots_are_drawn_for_a_polled_record(tmp_path, polled) -> None:
    pytest.importorskip("matplotlib")
    from benchmark.plots import plot_all

    written = plot_all(polled, analyze(polled), tmp_path / "run")
    assert [p.name for p in written] == ["run-trajectory.png", "run-encoder-interval.png"] and all(p.stat().st_size > 20_000 for p in written)


# -- the soak ---------------------------------------------------------------------------------------------------------------------


def _soak(tmp_path, monkeypatch, *argv, sim=None):
    if sim is not None:
        monkeypatch.setattr(cli, "SimGimbal", sim)
    code = cli.main(["soak", "--simulate", "--out", str(tmp_path / "soak.json"), *argv])
    return code, json.loads((tmp_path / "soak.json").read_text()), json.loads((tmp_path / "soak.analysis.json").read_text())


def test_a_polled_soak_passes_and_reports_the_polls(tmp_path, monkeypatch, capsys) -> None:
    code, record, summary = _soak(tmp_path, monkeypatch, "--seconds", "8", "--f5-hz", "500", "--encoder-hz", "250")
    assert code == 0 and summary["verdict"] == "pass", summary["problems"]
    assert record["settings"]["encoder_poll_hz"] == 250 and record["schema"].startswith("gimbal-benchmark/soak/")
    for ax in summary["axes"].values():
        assert ax["encoder_rate_hz"] == pytest.approx(250.0, rel=0.02) and ax["max_gap_ms"] < 20.0 and ax["sources"] == {"poll": ax["encoder_rows"]}
    assert summary["polling"]["counters"]["polls_sent"] == pytest.approx(2 * 8 * 250, rel=0.02) and summary["polling"]["counters"]["poll_timeouts"] == 0
    assert summary["rx"] is None  # the rows are the liveness evidence, as with auto-return
    out = capsys.readouterr().out
    assert "slot polling 250 Hz" in out and "PASS" in out and "round trip" in out


def test_encoder_hz_auto_is_the_fastest_rate_within_the_measured_range(tmp_path, monkeypatch) -> None:
    _, record, _ = _soak(tmp_path, monkeypatch, "--seconds", "6", "--f5-hz", "500", "--encoder-hz", "auto")
    assert record["settings"]["encoder_poll_hz"] == 250
    args = cli._parser().parse_args(["soak", "--simulate", "--seconds", "6", "--f5-hz", "500", "--encoder-hz", "auto"])
    assert cli._soak_output(tmp_path, args).name.endswith("-f5-500-enc-250.json")


def test_replies_that_never_come_fail_the_soak_and_say_how_many(tmp_path, monkeypatch) -> None:
    code, _, summary = _soak(tmp_path, monkeypatch, "--seconds", "6", "--f5-hz", "500", "--encoder-hz", "250", sim=lambda: SimGimbal(poll_loss_every=10))
    assert code == 3 and summary["verdict"] == "fail"
    assert any("no reply within the window" in problem for problem in summary["problems"]) and any("encoder rate" in problem for problem in summary["problems"])


def test_a_pacer_that_failed_to_write_queries_fails_the_soak(tmp_path, monkeypatch) -> None:
    _, record, _ = _soak(tmp_path, monkeypatch, "--seconds", "6", "--f5-hz", "500", "--encoder-hz", "250")
    failed = copy.deepcopy(record)
    failed["can_counters"][-1]["polls_failed"] += 3
    assert any("failed to write 3 encoder queries" in problem for problem in analyze_soak(failed)["problems"])
    silent = copy.deepcopy(record)
    for read in silent["can_counters"]:
        read["polls_sent"] = 0
    assert any("wrote no encoder query" in problem for problem in analyze_soak(silent)["problems"])


def test_a_bus_that_dies_under_slot_polling_is_found_through_the_silent_replies(tmp_path, monkeypatch, capsys) -> None:
    code, record, summary = _soak(tmp_path, monkeypatch, "--seconds", "10", "--f5-hz", "500", "--encoder-hz", "250", sim=lambda: SimGimbal(bus_dies_at_s=2.0))
    assert code == 3 and record["outcome"] == "aborted" and summary["verdict"] == "fail" and any("silent" in problem for problem in summary["problems"])
    started = next(e["t"] for e in record["events"] if e["label"] == "path_started")
    stopped = next(e["t"] for e in record["events"] if e["label"] == "abort")
    assert 2.0 <= stopped - started <= 2.0 + health.SILENCE_SECONDS + 0.6  # found within a quarter second of the replies stopping
    assert "FAIL" in capsys.readouterr().out


def test_a_soak_takes_either_auto_return_or_polling_and_only_a_rate_the_grid_has(tmp_path) -> None:
    sim = SimGimbal()
    with pytest.raises(BenchmarkError, match="not both"):
        run_soak(sim, tmp_path / "a.json", seconds=6.0, f5_hz=500, auto_return_hz=250.0, encoder_hz=250)
    with pytest.raises(BenchmarkError, match="is not available"):
        run_soak(sim, tmp_path / "b.json", seconds=6.0, f5_hz=200, encoder_hz=150)
    assert not any(sim._ref.values()) and not list(tmp_path.iterdir())


def test_a_real_soak_stays_within_the_measured_polling_range_unless_told_otherwise(tmp_path) -> None:
    sim = Real()
    with pytest.raises(BenchmarkError, match="refused on the real gimbal"):
        run_soak(sim, tmp_path / "x.json", seconds=6.0, f5_hz=500, encoder_hz=500)
    assert not any(sim._ref.values()) and not list(tmp_path.iterdir())
    run_soak(Real(), tmp_path / "ok.json", seconds=6.0, f5_hz=500, encoder_hz=500, allow_unsafe_auto_return=True)
    assert json.loads((tmp_path / "ok.json").read_text())["settings"]["encoder_poll_hz"] == 500
