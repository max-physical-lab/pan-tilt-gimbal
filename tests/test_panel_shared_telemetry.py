from pathlib import Path


ROOT = Path(__file__).parents[1]
HTML = (ROOT / "web" / "gimbal_panel.html").read_text(encoding="utf-8")


def test_imu_and_system_share_one_timeline_and_one_time_range() -> None:
    assert 'data-telemetry-panel="imu"' in HTML
    assert 'data-telemetry-panel="system"' in HTML
    assert HTML.count("data-telemetry-timeline") == 1
    assert HTML.count("data-timeline-follow") == 1
    assert HTML.count("data-timeline-host") == 1
    assert [f'data-timeline-window="{seconds}"' in HTML for seconds in
            (10, 60, 300, 900, 3600, 21600)] == [True] * 6
    assert "IMU 約 52 Hz、系統約 5 秒一筆" in HTML
