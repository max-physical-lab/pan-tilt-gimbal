from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[2] / "tools"))

from diagnostics import tft_bus_probe as probe  # noqa: E402


def _raw(*, spi_bytes: int, full_frames: int, attitude: int, seconds: float = 10.0) -> dict:
    keys = ("render_count", "attitude_render_count", "control_render_count",
            "system_refresh_count", "full_frame_write_count")
    return {
        "before": {"t": 100.0, "bytes": 1_000, "transfers": 10, "cpu_ticks": 500,
                   "display": dict.fromkeys(keys, 0)},
        "after": {"t": 100.0 + seconds, "bytes": 1_000 + spi_bytes, "transfers": 110, "cpu_ticks": 600,
                  "display": {**dict.fromkeys(keys, 0), "attitude_render_count": attitude,
                              "full_frame_write_count": full_frames}},
        "requested_hz": 24_000_000,
        "core_hz": 500_000_000,
        "clock_ticks_per_s": 100,
    }


def test_actual_spi_clock_uses_the_next_even_divisor_of_the_core_clock() -> None:
    assert probe.actual_spi_hz(24_000_000, 500_000_000) == pytest.approx(500e6 / 22)
    assert probe.actual_spi_hz(50_000_000, 500_000_000) == 50_000_000
    assert probe.actual_spi_hz(None, 500_000_000) is None


def test_summary_separates_whole_frame_refreshes_from_attitude_updates() -> None:
    frame = probe.FRAME_BYTES
    summary = probe.summarize(_raw(spi_bytes=10 * frame + 5_000, full_frames=10, attitude=50))

    assert summary["full_frame_share_of_bus_bytes_percent"] == pytest.approx(100 * 10 * frame / (10 * frame + 5_000), abs=0.1)
    assert summary["bytes_per_attitude_update_excluding_full_frames"] == 100
    assert summary["attitude_updates_per_s"] == 5.0
    assert summary["display_process_cpu_percent"] == 10.0
    assert summary["bus_occupancy_percent"] == pytest.approx(
        100 * (10 * frame + 5_000) * 8 / 10 / (500e6 / 22), abs=0.1
    )


def test_summary_without_attitude_updates_reports_no_per_update_figure() -> None:
    assert probe.summarize(_raw(spi_bytes=0, full_frames=0, attitude=0))["bytes_per_attitude_update_excluding_full_frames"] is None
