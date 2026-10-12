from __future__ import annotations

import numpy as np
import pytest

from benchmark.canload import BITRATE_BPS, WINDOW_S, analyze, frame_bits


@pytest.mark.parametrize("data_bytes, nominal, worst", [(0, 47, 55), (3, 71, 85), (8, 111, 135)])
def test_frame_length_on_the_wire(data_bytes, nominal, worst) -> None:
    assert frame_bits(data_bytes) == nominal and frame_bits(data_bytes, worst_case=True) == worst  # 47 + 8n bits, plus at most one stuff bit per four


def _run(f5_hz=200.0, auto_hz=250.0, path=(2.0, 8.0), span=(-2.0, 10.0)):
    """Frame timestamps (seconds since the path start) of a bus carrying a path, as the capture records them."""
    f5 = np.arange(path[0], path[1], 1.0 / f5_hz)
    enc = np.arange(span[0], span[1], 1.0 / auto_hz)
    series = {"enc_t": {"1": enc, "2": enc}, "cmd_t": {"1": f5, "2": f5}}
    record = {"commands": {"1": [{"path_id": "p"}] * len(f5), "2": [{"path_id": "p"}] * len(f5)}, "can_counters": []}
    return record, series, path[1] - path[0]


def test_occupation_is_the_recorded_frames_times_their_lengths() -> None:
    record, series, duration = _run()
    summary, out = analyze(record, path_start := 2.0, duration, {k: {n: v - path_start for n, v in d.items()} for k, d in series.items()})
    assert path_start == 2.0
    path, rest = summary["path"], summary["rest"]
    assert path["nominal_pct_mean"] == pytest.approx((400 * 111 + 500 * 111) / BITRATE_BPS * 100.0, rel=0.01)
    assert path["worst_case_pct_mean"] == pytest.approx((400 * 135 + 500 * 135) / BITRATE_BPS * 100.0, rel=0.01)
    assert path["nominal_pct_mean_by_frame"] == pytest.approx({"f5_write": 8.88, "auto_return": 11.1}, rel=0.01)
    assert path["frames_per_s"] == pytest.approx({"f5_write": 400.0, "auto_return": 500.0}, rel=0.01)
    assert rest["nominal_pct_mean"] == pytest.approx(500 * 111 / BITRATE_BPS * 100.0, rel=0.01) and rest["frames_per_s"]["f5_write"] == 0.0
    assert np.all(out["total_worst"] >= out["total_nominal"]) and summary["window_s"] == WINDOW_S
    assert "f5_reply" not in summary["model_data_bytes"]  # the servos answer no F5 (response mode none): there is nothing to model


def test_the_traffic_settings_move_the_occupation_the_way_the_frame_rates_say() -> None:
    def occupation(f5_hz, auto_hz):
        record, series, duration = _run(f5_hz, auto_hz, path=(0.0, 6.0), span=(-1.0, 7.0))
        return analyze(record, 0.0, duration, series)[0]["path"]["nominal_pct_mean"]

    base = occupation(200.0, 250.0)
    assert occupation(400.0, 250.0) - base == pytest.approx(400 * 111 / BITRATE_BPS * 100.0, rel=0.03)  # 200 Hz more F5 on two axes
    assert occupation(200.0, 500.0) - base == pytest.approx(500 * 111 / BITRATE_BPS * 100.0, rel=0.03)  # 250 Hz more auto-return on two axes


def test_the_runtime_counter_is_checked_against_the_f5_rows() -> None:
    record, series, duration = _run(path=(0.0, 2.0), span=(-1.0, 3.0))
    rows = sum(len(t) for t in series["cmd_t"].values())
    record["can_counters"] = [
        {"t": 0.0, "f5_stream_frames": 100, "relayed_frames": 5, "rx_frames": 1000, "rx_unrelated": 0},
        {"t": 5.0, "f5_stream_frames": 100 + rows, "relayed_frames": 9, "rx_frames": 3500, "rx_unrelated": 0},
    ]
    check = analyze(record, 0.0, duration, series)[0]["counter_check"]
    assert check["f5_stream_frames_counter"] == check["f5_path_rows"] == rows and check["relayed_frames_counter"] == 4 and check["rx_frames_counter"] == 2500


def test_a_record_without_frames_gives_nothing() -> None:
    assert analyze({"commands": {}}, 0.0, 1.0, {"enc_t": {"1": np.array([])}, "cmd_t": {"1": np.array([])}}) is None
