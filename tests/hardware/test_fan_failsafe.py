from __future__ import annotations

from pathlib import Path

import gimbal_fan_failsafe
from gimbalctl.hardware.gpio import GpioError


def test_failsafe_requests_full_cooling(monkeypatch, capsys) -> None:
    monkeypatch.setattr(gimbal_fan_failsafe, "system_is_shutting_down", lambda: False)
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
    monkeypatch.setattr(gimbal_fan_failsafe, "system_is_shutting_down", lambda: False)
    class Output:
        def set_duty(self, duty: int) -> int:
            raise GpioError("PWM driver unavailable")

    monkeypatch.setattr(gimbal_fan_failsafe, "default_fan_output", Output)

    assert gimbal_fan_failsafe.main() == 1
    assert "PWM driver unavailable" in capsys.readouterr().err


def test_failsafe_leaves_the_fans_alone_during_shutdown(monkeypatch, capsys) -> None:
    class Output:
        def set_duty(self, duty: int) -> int:
            raise AssertionError("the fans must not be driven while the system shuts down")

    monkeypatch.setattr(gimbal_fan_failsafe, "default_fan_output", Output)
    monkeypatch.setattr(gimbal_fan_failsafe, "system_is_shutting_down", lambda: True)

    assert gimbal_fan_failsafe.main(["--all"]) == 0
    assert "shutting down" in capsys.readouterr().out


def test_shutdown_detection_reads_systemd_and_fails_open(monkeypatch) -> None:
    import subprocess

    def run(state: str):
        return lambda *a, **k: subprocess.CompletedProcess(a, 1, stdout=state + "\n")

    monkeypatch.setattr(subprocess, "run", run("stopping"))
    assert gimbal_fan_failsafe.system_is_shutting_down() is True
    monkeypatch.setattr(subprocess, "run", run("running"))
    assert gimbal_fan_failsafe.system_is_shutting_down() is False

    def boom(*a, **k):
        raise OSError("no systemctl")

    monkeypatch.setattr(subprocess, "run", boom)
    assert gimbal_fan_failsafe.system_is_shutting_down() is False  # in doubt: behave as a normal stop


def test_systemd_runs_full_cooling_failsafe_when_api_stops() -> None:
    service = (
        Path(__file__).parents[2] / "deploy" / "units" / "pan-tilt-gimbal-fan-api.service"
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
