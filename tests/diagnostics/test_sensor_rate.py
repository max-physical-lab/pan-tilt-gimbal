from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[2] / "tools"))

from diagnostics import sensor_rate  # noqa: E402


def test_imu_request_goes_through_ssh_to_the_loopback_control_endpoint(monkeypatch) -> None:
    seen: list[str] = []

    def fake_ssh(host: str, command: str, **_kwargs) -> str:
        seen.append(command)
        return json.dumps({"status": "ok", "odr_hz": 1660}) + "\n200"

    monkeypatch.setattr(sensor_rate, "_ssh", fake_ssh)
    document = sensor_rate.imu_call("pi", "/settings", {"odr_hz": 1660})
    assert document["odr_hz"] == 1660
    assert "127.0.0.1:8767/settings" in seen[0] and '"odr_hz": 1660' in seen[0]


def test_a_refused_imu_request_reports_the_services_reason(monkeypatch) -> None:
    monkeypatch.setattr(
        sensor_rate, "_ssh",
        lambda *_a, **_k: json.dumps({"status": "error", "message": "IMU needs 194% of the 100 kHz I2C bus"}) + "\n400",
    )
    with pytest.raises(sensor_rate.CliError, match="194%"):
        sensor_rate.imu_call("pi", "/settings", {"odr_hz": 1660})


def test_preset_max_sets_both_devices_and_default_restores_the_legacy_rates(monkeypatch, capsys) -> None:
    calls: list[tuple[str, object]] = []
    monkeypatch.setattr(sensor_rate, "imu_call", lambda host, path, body=None: calls.append(("imu", body)) or {"ok": 1})
    monkeypatch.setattr(
        sensor_rate, "power_call",
        lambda host, path, body=None: calls.append(("power", body)) or {"settings": {"read_hz": body["read_hz"]}},
    )
    assert sensor_rate.main(["preset", "max"]) == 0
    assert sensor_rate.main(["preset", "default"]) == 0
    assert calls == [("imu", {"odr_hz": 1660}), ("power", {"read_hz": 800}),
                     ("imu", {"odr_hz": 52}), ("power", {"read_hz": 2})]
    capsys.readouterr()


def test_failures_exit_nonzero_without_a_traceback(monkeypatch, capsys) -> None:
    def refuse(*_a, **_k):
        raise sensor_rate.CliError("power monitor refused (400): read_hz must be one of [2, 10]")

    monkeypatch.setattr(sensor_rate, "power_call", refuse)
    assert sensor_rate.main(["set", "power", "--hz", "7"]) == 1
    assert "read_hz must be one of" in capsys.readouterr().err
