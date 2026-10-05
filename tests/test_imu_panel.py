from __future__ import annotations

from pathlib import Path


HTML = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text(encoding="utf-8")


def test_panel_shows_live_imu_metrics_in_collapsed_diagnostics() -> None:
    diagnostics = HTML.split('<main id="diagnostics-page"', 1)[1].split("</main>", 1)[0]

    assert 'id="imu-state"' in diagnostics
    assert 'id="imu-gyro"' in diagnostics
    assert 'id="imu-accel"' in diagnostics
    assert 'id="imu-rate"' in diagnostics
    assert 'id="imu-baseline"' in diagnostics
    assert 'id="imu-classification"' in diagnostics
    assert 'id="diagnostics-page"' in HTML
    assert "XYZ 是感測器本體座標" in diagnostics
    assert "renderImu(data.gimbal.imu || null)" in HTML
    assert "new EventSource(IMU_STREAM_URL)" in HTML
    assert "telemetryHistoryStore.ingestImu(payload)" in HTML
    assert "setInterval(updateImuStreamReadout, IMU_READOUT_REFRESH_INTERVAL_MS);" in HTML
    assert "metrics.gyro_mean_dps" not in HTML
    assert "metrics.accel_mean_g" not in HTML
