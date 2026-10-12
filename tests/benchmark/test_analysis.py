from __future__ import annotations

import copy
import json

import numpy as np
import pytest

from benchmark.analysis import SCHEMA_PREFIX, analyze, format_summary, load, slope_rate
from benchmark.port import BenchmarkError


def test_a_first_order_drive_lag_is_recovered_as_the_encoder_shift(sim_analysis) -> None:
    for tracking in sim_analysis.summary["tracking"].values():
        assert tracking["encoder_sign"] == 1
        assert tracking["best_shift_ms"] == pytest.approx(30.0, abs=8.0)  # the simulated drive lags its command by 30 ms
        assert tracking["rms_at_best_shift_deg"] < tracking["rms_deg"] and tracking["final_error_deg"] == pytest.approx(0.0, abs=0.05)
        assert tracking["settled_within_band_after_s"] is not None


def test_a_reversed_encoder_is_detected_not_scored_as_a_huge_error(sim_record, sim_analysis) -> None:
    flipped = copy.deepcopy(sim_record)
    for row in flipped["encoder"]["1"]:
        row["raw_encoder_counts_0x35"] = -row["raw_encoder_counts_0x35"]
    again = analyze(flipped).summary["tracking"]["1"]
    assert again["encoder_sign"] == -1 and again["rms_deg"] == pytest.approx(sim_analysis.summary["tracking"]["1"]["rms_deg"], abs=0.01)


def test_f5_rows_are_checked_against_the_plan_and_the_hold_keepalive_is_found(sim_analysis) -> None:
    for f5 in sim_analysis.summary["f5"].values():
        assert f5["path_rate_hz"] == pytest.approx(200.0, abs=0.5) and f5["interval_median_us"] == pytest.approx(5000.0, abs=5.0)
        assert f5["max_deviation_from_plan_deg"] < 0.5
        assert f5["hold_writes"] >= 2 and f5["hold_period_median_s"] == pytest.approx(0.5, abs=0.01)


def test_encoder_interval_statistics_match_the_stream(sim_analysis) -> None:
    for node, stats in sim_analysis.summary["encoder_intervals"].items():
        assert stats["mean_us"] == pytest.approx(4000.0, abs=2.0) and stats["std_us"] < 5.0
        assert stats["beyond_limit"] == 0 and stats["gaps_over_20ms"] == [] and stats["burst_fraction"] == 0.0
        assert len(sim_analysis.series["enc_intervals_us"][node]) == stats["intervals"]


def test_imu_and_power_summaries_use_the_rest_baseline(sim_analysis) -> None:
    imu = sim_analysis.summary["imu"]
    assert imu["rate_hz"] == pytest.approx(52.8, rel=0.02) and imu["rest_bias_dps"] == pytest.approx([2.0, -5.6, -2.9], abs=0.05)
    assert imu["gyro_peak_dps"] > 20.0
    assert sim_analysis.summary["power"]["1"]["peak_w"] >= sim_analysis.summary["power"]["1"]["mean_w"] > 0


def test_the_summary_is_plain_json_and_prints(sim_analysis) -> None:
    again = json.loads(json.dumps(sim_analysis.summary))
    assert again["run"]["t_ref_s"] == 3.0 and again["run"]["points"] == 5
    text = format_summary(sim_analysis.summary)
    assert "Pan" in text and "Tilt" in text and "F5" in text and "encoder" in text


def test_slope_rate_is_robust_to_jitter_and_blank_across_a_gap() -> None:
    rng = np.random.default_rng(0)
    t = np.arange(400) * 0.004 + rng.normal(0.0, 0.0012, 400)  # a 250 Hz stream stamped with 1.2 ms of jitter
    t = np.sort(t)
    _, rate = slope_rate(t)
    assert np.nanmedian(rate) == pytest.approx(250.0, rel=0.03) and np.nanstd(rate) < 12.0
    gapped = np.concatenate([t[:200], t[200:] + 1.0])  # a one second stream stop
    _, rate = slope_rate(gapped)
    assert np.isnan(rate).sum() >= 20 and np.isfinite(rate).sum() > 300


def test_unusable_records_are_refused_with_the_reason(tmp_path, sim_record, sim_record_path) -> None:
    other = tmp_path / "other.json"
    other.write_text(json.dumps({"schema": "something/else"}))
    with pytest.raises(BenchmarkError, match="not a discrete benchmark record"):
        load(other)
    with pytest.raises(BenchmarkError, match="cannot read"):
        load(tmp_path / "missing.json")
    unplanned = copy.deepcopy(sim_record) | {"plan": None}
    with pytest.raises(BenchmarkError, match="no plan"):
        analyze(unplanned)
    never_started = copy.deepcopy(sim_record)
    for node in "12":
        never_started["commands"][node] = [row for row in never_started["commands"][node] if not row.get("path_id")]
    with pytest.raises(BenchmarkError, match="no F5 rows of the path"):
        analyze(never_started)
    assert sim_record["schema"].startswith(SCHEMA_PREFIX) and load(sim_record_path)["run_id"] == sim_record["run_id"]


def test_the_can_bus_occupation_of_the_simulated_run_matches_its_traffic(sim_analysis) -> None:
    bus = sim_analysis.summary["can_bus"]
    path = bus["path"]
    # 200 Hz F5 x 2 axes and 250 Hz auto-return x 2 axes, 8-byte frames; the servos answer no F5
    assert path["nominal_pct_mean"] == pytest.approx((400 * 111 + 500 * 111) / 500_000 * 100.0, rel=0.03)
    assert path["worst_case_pct_mean"] > path["nominal_pct_mean"] and path["nominal_pct_peak"] < 40.0
    assert bus["rest"] is None  # the simulator, like the runtime's trace ring, has no rows before the first path
    check = bus["counter_check"]
    assert check["f5_stream_frames_counter"] == check["f5_path_rows"] > 0  # the frame counter agrees with the rows
    assert sim_analysis.summary["run"]["f5_update_rate_hz"] == 200 and sim_analysis.summary["run"]["auto_return_hz"] == 250.0


def test_the_start_request_latency_is_reported(sim_analysis) -> None:
    assert sim_analysis.summary["run"]["start_request_latency_s"] == pytest.approx(0.0, abs=0.01)  # the simulator answers at once


def test_a_record_from_before_the_counters_existed_still_analyses(sim_record) -> None:
    old = copy.deepcopy(sim_record)
    old.pop("can_counters")
    analysis = analyze(old)
    assert analysis.summary["can_bus"]["counter_check"] is None and analysis.summary["can_bus"]["path"] is not None
    assert "counter check" not in format_summary(analysis.summary) and "CAN bus (path)" in format_summary(analysis.summary)


def _cut(rows: list[dict], first: int, count: int) -> list[dict]:
    return rows[:first] + rows[first + count:]


def test_a_clean_run_has_unbroken_counters_successful_writes_and_scored_hops(sim_analysis) -> None:
    summary = sim_analysis.summary
    for node, e in summary["encoder_intervals"].items():
        assert e["sequence"]["frames_missing"] == 0 and e["sequence"]["jumps"] == 0 and e["sequence"]["reversals"] == 0
        assert e["gap_count"] == 0 and e["gaps_delivered_late"] == 0 and e["gaps_with_missing_frames"] == 0
        health = summary["f5"][node]["write_health"]
        assert health["failed_writes"] == 0 and health["rows_checked"] == len(sim_analysis.series["cmd_t"][node]) and health["errors"] == []
    assert summary["imu"]["sequence"]["frames_missing"] == 0 and summary["imu"]["rows_without_gyro"] == 0
    hops = summary["hops"]
    assert hops["count"] == 5 and len(hops["edges_s"]) == 6 and hops["edge_vs_plan_knot_max_ms"] <= 1000.0 / 200 + 1e-6  # within one F5 tick of the planner's knots
    for ax in hops["axes"].values():
        assert [r["hop"] for r in ax["rows"]] == list(range(5)) and all(r["encoder_rows"] > 50 and r["f5_rows"] > 50 for r in ax["rows"])
        assert max(r["rms_deg"] for r in ax["rows"]) < 3.0  # the 30 ms drive lag only


def test_rows_the_receiver_counted_but_never_recorded_are_found_from_the_counter(sim_record) -> None:
    broken = copy.deepcopy(sim_record)
    broken["encoder"]["1"] = _cut(broken["encoder"]["1"], 1000, 30)  # 30 frames vanish: a 124 ms hole the counter shows
    e = analyze(broken).summary["encoder_intervals"]["1"]
    assert e["sequence"]["frames_missing"] == 30 and e["sequence"]["jumps"] == 1 and e["sequence"]["frames_counted"] == len(broken["encoder"]["1"]) + 30
    assert e["gap_count"] == 1 and e["gaps_over_20ms"][0]["missing_frames"] == 30 and e["gaps_with_missing_frames"] == 1 and e["gaps_delivered_late"] == 0
    assert analyze(broken).summary["encoder_intervals"]["2"]["sequence"]["frames_missing"] == 0  # the other axis is untouched


def test_a_stall_followed_by_a_burst_is_a_late_delivery_not_a_loss(sim_record) -> None:
    stalled = copy.deepcopy(sim_record)
    rows = stalled["encoder"]["2"]
    for i in range(1000, 1007):  # seven frames stamped together when the receiver woke up: the counter never skipped
        rows[i]["monotonic"] = rows[1007]["monotonic"] - 0.0001 * (1007 - i)
    e = analyze(stalled).summary["encoder_intervals"]["2"]
    assert e["sequence"]["frames_missing"] == 0 and e["gap_count"] == 1 and e["gaps_delivered_late"] == 1 and e["gaps_with_missing_frames"] == 0
    assert e["gaps_over_20ms"][0]["missing_frames"] == 0


def test_a_restarted_stream_and_a_stuck_counter_are_told_apart(sim_record) -> None:
    other = copy.deepcopy(sim_record)
    rows = other["encoder"]["1"]
    for row in rows[2000:]:
        row["stream_generation"] = 2  # a new stream restarts the receiver's numbering: not a loss
        row["source_sequence"] -= 10_000
    rows.insert(500, dict(rows[500]))  # the same frame recorded twice: a row that did not advance the counter
    sequence = analyze(other).summary["encoder_intervals"]["1"]["sequence"]
    assert sequence["frames_missing"] == 0 and sequence["reversals"] == 1


def test_failed_f5_writes_are_counted_and_described(sim_record) -> None:
    failing = copy.deepcopy(sim_record)
    rows = failing["commands"]["1"]
    for i in (300, 301, 302):
        rows[i] |= {"write_status": "timeout", "write_error_type": "CanTimeout", "write_error_message": "SLCAN write timed out"}
    rows[400]["stale_generation_at_completion"] = True
    health = analyze(failing).summary["f5"]["1"]["write_health"]
    assert health["failed_writes"] == 3 and health["stale_generation_writes"] == 1 and len(health["errors"]) == 3
    assert health["errors"][0]["type"] == "CanTimeout" and health["errors"][0]["status"] == "timeout" and health["errors"][0]["at_s"] > 0.0
    assert analyze(failing).summary["f5"]["2"]["write_health"]["failed_writes"] == 0
    text = format_summary(analyze(failing).summary)
    assert "3 of" in text and "FAILED" in text and "CanTimeout" in text


def test_only_the_first_failed_writes_are_listed_but_all_are_counted(sim_record) -> None:
    failing = copy.deepcopy(sim_record)
    for row in failing["commands"]["1"][100:160]:
        row["write_status"] = "error"
    health = analyze(failing).summary["f5"]["1"]["write_health"]
    assert health["failed_writes"] == 60 and len(health["errors"]) == 5


def test_imu_losses_and_rows_without_a_gyro_sample_are_reported(sim_record) -> None:
    lossy = copy.deepcopy(sim_record)
    lossy["imu"] = _cut(lossy["imu"], 100, 10)
    lossy["imu"][50]["gyro_dps"] = None  # accelerometer-only row, as the real stream sometimes delivers
    imu = analyze(lossy).summary["imu"]
    assert imu["sequence"]["frames_missing"] == 10 and imu["rows_without_gyro"] == 1 and imu["rows"] == len(lossy["imu"]) - 1


def test_a_hop_that_tracks_badly_is_the_one_named_worst(sim_record, sim_analysis) -> None:
    bad = copy.deepcopy(sim_record)
    a, b = sim_analysis.summary["hops"]["edges_s"][2:4]  # hop 2 only: the encoder reads 10 degrees of Pan off
    t0 = sim_analysis.series["t0"]
    for row in bad["encoder"]["1"]:
        if a <= row["monotonic"] - t0 < b:
            row["raw_encoder_counts_0x35"] += round(10.0 * 6.0 / 360.0 * 16384.0)
    ax = analyze(bad).summary["hops"]["axes"]["1"]
    clean = sim_analysis.summary["hops"]["axes"]["1"]["rows"]
    assert ax["worst_rms_hop"] == 2 and ax["rows"][2]["rms_deg"] > max(r["rms_deg"] for r in clean) + 5.0
    assert [r["rms_deg"] for r in ax["rows"] if r["hop"] != 2] == [r["rms_deg"] for r in clean if r["hop"] != 2]  # the other hops are scored as before
    assert analyze(bad).summary["hops"]["axes"]["2"]["worst_rms_hop"] is not None
    assert "worst hop 2" in format_summary(analyze(bad).summary)


def test_a_record_from_before_these_fields_still_analyses(sim_record) -> None:
    old = copy.deepcopy(sim_record)
    for node in "12":
        for row in old["encoder"][node]:
            row.pop("source_sequence")
        for row in old["commands"][node]:
            for key in ("write_status", "path_segment_index", "path_segment_count"):
                row.pop(key)
    for row in old["imu"]:
        row.pop("sequence")
    summary = analyze(old).summary
    assert summary["hops"] is None and summary["imu"]["sequence"] is None
    assert all(summary["f5"][n]["write_health"] is None and summary["encoder_intervals"][n]["sequence"] is None for n in "12")
    assert summary["encoder_intervals"]["1"]["gaps_delivered_late"] is None
    text = format_summary(summary)
    assert "no counter in this record" in text and "no write outcomes in this record" in text and "hops:" not in text
