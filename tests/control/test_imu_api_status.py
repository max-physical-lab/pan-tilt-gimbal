from __future__ import annotations

import json
from pathlib import Path

from control_runtime.state_diagnostics import _read_imu_observer_status  # noqa: E402


def _status_payload(status_monotonic: float) -> dict[str, object]:
    return {
        "state": "sampling_52hz",
        "status_monotonic": status_monotonic,
        "sample_age_seconds": 0.02,
        "imu_data_fresh": True,
        "gyro_data_fresh": True,
        "accel_data_fresh": True,
        "baseline_valid": True,
        "yaw_reference_confidence": "ambiguous_bias_or_steady_yaw",
        "latest_classification": "no_motion_signal_in_window",
        "latest": {"metrics": {"gyro_mean_dps": [1.0, 2.0, 3.0]}},
    }


def test_imu_status_exposes_fresh_observer_data_without_claiming_yaw_reference(tmp_path: Path) -> None:
    status_file = tmp_path / "status.json"
    status_file.write_text(json.dumps(_status_payload(100.0)), encoding="utf-8")

    result = _read_imu_observer_status(status_file, now_monotonic=101.0)

    assert result["state"] == "sampling_52hz"
    assert result["fresh"] is True
    assert result["imu_data_fresh"] is True
    assert result["sample_age_seconds"] == 0.02
    assert result["baseline_valid"] is True
    assert result["yaw_reference_confidence"] == "ambiguous_bias_or_steady_yaw"
    assert result["latest"]["metrics"]["gyro_mean_dps"] == [1.0, 2.0, 3.0]


def test_imu_status_marks_old_heartbeat_stale_and_disables_channel_freshness(tmp_path: Path) -> None:
    status_file = tmp_path / "status.json"
    status_file.write_text(json.dumps(_status_payload(100.0)), encoding="utf-8")

    result = _read_imu_observer_status(status_file, now_monotonic=104.0)

    assert result["fresh"] is False
    assert result["imu_data_fresh"] is False
    assert result["gyro_data_fresh"] is False
    assert result["accel_data_fresh"] is False
    assert result["status_age_seconds"] == 4.0


def test_imu_status_reports_missing_and_malformed_files_as_unavailable(tmp_path: Path) -> None:
    missing = _read_imu_observer_status(tmp_path / "missing.json", now_monotonic=100.0)
    assert missing == {"state": "unavailable", "fresh": False, "error": "status_file_missing"}

    malformed_path = tmp_path / "malformed.json"
    malformed_path.write_text("{", encoding="utf-8")
    malformed = _read_imu_observer_status(malformed_path, now_monotonic=100.0)
    assert malformed["state"] == "unavailable"
    assert malformed["fresh"] is False
    assert malformed["error"] == "status_file_unreadable:JSONDecodeError"


def test_imu_status_passes_through_only_a_whitelisted_stream_rate(tmp_path: Path) -> None:
    from gimbalctl.hardware.imu_fifo import STREAM_HZ_CHOICES
    from control_runtime.state_constants import IMU_STREAM_HZ_CHOICES

    assert IMU_STREAM_HZ_CHOICES == STREAM_HZ_CHOICES
    status_file = tmp_path / "status.json"
    for reported, expected in ((208, 208), (100, None), (True, None), ("208", None), (None, None)):
        payload = _status_payload(100.0)
        payload["rate"] = {"stream_hz": reported}
        status_file.write_text(json.dumps(payload), encoding="utf-8")
        assert _read_imu_observer_status(status_file, now_monotonic=101.0)["stream_hz"] == expected
    status_file.write_text(json.dumps(_status_payload(100.0)), encoding="utf-8")
    assert _read_imu_observer_status(status_file, now_monotonic=101.0)["stream_hz"] is None
