from __future__ import annotations

import math
import threading
import time

import pytest

from gimbalctl.hardware.sensor_history import TieredHistory


def _fill(history: TieredHistory, seconds: float, hz: float, start: float = 1000.0, value=lambda t: t) -> float:
    count = int(seconds * hz)
    for index in range(count):
        moment = start + index / hz
        history.append(moment, (value(moment), -value(moment)))
    return start + (count - 1) / hz


def test_a_short_window_returns_raw_rows_in_order() -> None:
    history = TieredHistory(("a", "b"), fine_rows=1000)
    newest = _fill(history, 0.5, 100)
    result = history.read(window=10, max_points=200)
    assert result["tier"] == "fine" and result["rows"] == 50
    assert result["t"][0] == pytest.approx(1000.0) and result["t"][-1] == pytest.approx(newest)
    assert result["mean"]["a"] == result["min"]["a"] == result["max"]["a"]
    assert result["mean"]["b"][3] == pytest.approx(-result["mean"]["a"][3], abs=1e-4)


def test_the_window_and_the_since_cursor_select_rows() -> None:
    history = TieredHistory(("a", "b"), fine_rows=2000)
    newest = _fill(history, 2.0, 100)
    last_second = history.read(window=1.0, max_points=500)
    assert last_second["t"][0] >= newest - 1.0 and len(last_second["t"]) == 100
    cursor = last_second["t"][-1]
    _fill(history, 0.3, 100, start=newest + 0.01)
    fresh = history.read(window=60, max_points=500, since=cursor)
    assert len(fresh["t"]) == 30 and fresh["t"][0] > cursor


def test_a_long_window_uses_aggregated_tiers_and_keeps_spikes() -> None:
    history = TieredHistory(("a", "b"), fine_rows=500, mid_rows=600, coarse_rows=200)
    _fill(history, 120, 400, value=lambda t: 5.0 if abs(t - 1050.0) < 0.001 else 1.0)
    result = history.read(window=120, max_points=100)
    assert result["tier"] in ("mid", "coarse")
    assert max(result["max"]["a"]) == 5.0 and min(result["min"]["a"]) == 1.0
    assert all(abs(mean - 1.0) < 0.2 for mean in result["mean"]["a"])
    assert len(result["t"]) <= 100


def test_buckets_never_exceed_the_requested_point_count() -> None:
    history = TieredHistory(("a", "b"), fine_rows=5000)
    _fill(history, 10, 400)
    for points in (10, 50, 333):
        assert len(history.read(window=60, max_points=points)["t"]) <= points


def test_unmeasured_values_are_skipped_not_averaged_as_zero() -> None:
    history = TieredHistory(("gyro", "accel"), fine_rows=200)
    for index in range(40):
        moment = 10.0 + index * 0.01
        history.append(moment, (2.0, math.nan) if index % 2 == 0 else (math.nan, 3.0))
    result = history.read(window=10, max_points=10)
    assert result["tier"] == "fine"
    assert result["mean"]["gyro"] == [2.0] * 10 and result["mean"]["accel"] == [3.0] * 10
    only_gap = TieredHistory(("a",), fine_rows=10)
    only_gap.append(1.0, (math.nan,))
    assert only_gap.read(window=5, max_points=5)["mean"]["a"] == [None]


def test_the_fine_ring_forgets_old_rows_and_a_long_read_falls_back_to_a_coarser_tier() -> None:
    history = TieredHistory(("a", "b"), fine_rows=100, mid_rows=1000, coarse_rows=100)
    newest = _fill(history, 30, 100)  # 3000 rows through a 100-row fine ring
    result = history.read(window=30, max_points=300)
    assert result["tier"] == "mid" and result["t"][0] < newest - 25
    recent = history.read(window=0.5, max_points=300)
    assert recent["tier"] == "fine" and recent["rows"] <= 100


def test_a_read_during_heavy_appending_returns_consistent_rows() -> None:
    history = TieredHistory(("a", "b"), fine_rows=4000)
    stop = threading.Event()

    def writer() -> None:
        moment = 0.0
        while not stop.is_set():
            history.append(moment, (moment, -moment))
            moment += 0.001

    thread = threading.Thread(target=writer)
    thread.start()
    try:
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            result = history.read(window=60, max_points=200)
            times = result["t"]
            assert times == sorted(times)
            for a, b in zip(result["mean"]["a"], result["mean"]["b"]):
                assert a is None or abs(a + b) < 1e-3  # a row is never half-written
    finally:
        stop.set()
        thread.join()


def test_an_empty_history_reads_empty() -> None:
    result = TieredHistory(("a",), fine_rows=10).read(window=5, max_points=10)
    assert result["t"] == [] and result["mean"] == {"a": []}
