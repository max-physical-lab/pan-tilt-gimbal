from __future__ import annotations

from pathlib import Path


HTML = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text(encoding="utf-8")


def test_panel_shows_live_imu_metrics_in_collapsed_diagnostics() -> None:
    diagnostics = HTML.split('<details class="diagnostics">', 1)[1].split("</details>", 1)[0]

    assert 'id="imu-state"' in diagnostics
    assert 'id="imu-gyro"' in diagnostics
    assert 'id="imu-accel"' in diagnostics
    assert 'id="imu-rate"' in diagnostics
    assert 'id="imu-baseline"' in diagnostics
    assert 'id="imu-classification"' in diagnostics
    assert "XYZ 是感測器本體座標" in diagnostics
    assert '<script type="module" src="/assets/js/app.js"></script>' in HTML
    assert 'id="imu-stream-state"' in diagnostics
    assert (Path(__file__).parents[1] / "web" / "assets" / "js" / "telemetry" / "imu-panel.mjs").is_file()
    assert (Path(__file__).parents[1] / "web" / "assets" / "js" / "telemetry" / "timeline.mjs").is_file()
