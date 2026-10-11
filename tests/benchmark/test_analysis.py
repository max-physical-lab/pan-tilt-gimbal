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
    # 200 Hz F5 x 2 axes and 250 Hz auto-return x 2 axes, 8-byte frames; one modelled 3-byte status reply per F5
    assert path["nominal_pct_mean"] == pytest.approx((400 * 111 + 400 * 71 + 500 * 111) / 500_000 * 100.0, rel=0.03)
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
