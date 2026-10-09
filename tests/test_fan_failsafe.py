from __future__ import annotations

from pathlib import Path

import gimbal_fan_failsafe
from gimbalctl.hardware.gpio import GpioError


def test_failsafe_requests_full_cooling(monkeypatch, capsys) -> None:
    requested: list[int] = []

    class Output:
        def set_duty(self, duty: int) -> int:
            requested.append(duty)
            return duty

    monkeypatch.setattr(gimbal_fan_failsafe, "default_fan_output", Output)

    assert gimbal_fan_failsafe.main() == 0
    assert requested == [255]
    assert "255" in capsys.readouterr().out


def test_failsafe_reports_unavailable_driver(monkeypatch, capsys) -> None:
    class Output:
        def set_duty(self, duty: int) -> int:
            raise GpioError("PWM driver unavailable")

    monkeypatch.setattr(gimbal_fan_failsafe, "default_fan_output", Output)

    assert gimbal_fan_failsafe.main() == 1
    assert "PWM driver unavailable" in capsys.readouterr().err


def test_systemd_runs_full_cooling_failsafe_when_api_stops() -> None:
    service = (
        Path(__file__).parents[1] / "deploy" / "units" / "pan-tilt-gimbal-fan-api.service"
    ).read_text(encoding="utf-8")

    assert "ExecStopPost=/usr/bin/python3 /opt/pan-tilt-gimbal-fan-api/current/tools/gimbal_fan_failsafe.py --all" in service
    assert "PrivateDevices=true" not in service
    assert "SupplementaryGroups=gpio" in service
    assert "Environment=GIMBAL_FAN_OUTPUT=hardware_pwm" in service
    assert "User=root" in service
    assert "Conflicts=p900-fan-api.service" in service
    assert "CapabilityBoundingSet=" in service
    assert "RestrictAddressFamilies=AF_INET AF_UNIX" in service
    assert "AF_CAN" not in service
    assert "GPIO17" not in service
