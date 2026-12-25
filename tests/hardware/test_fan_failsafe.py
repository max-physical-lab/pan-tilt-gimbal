from __future__ import annotations

from pathlib import Path

import pytest

import gimbal_fan_failsafe
from gimbalctl.hardware import fan_outputs
from gimbalctl.hardware.gpio import GpioError


def test_failsafe_requests_full_cooling(monkeypatch, capsys) -> None:
    monkeypatch.setattr(gimbal_fan_failsafe, "system_is_shutting_down", lambda: False)
    requested: list[int] = []

    class Output:
        def set_duty(self, duty: int) -> int:
            requested.append(duty)
            return duty

    monkeypatch.setattr(gimbal_fan_failsafe, "default_fan_output", Output)
    monkeypatch.setattr(gimbal_fan_failsafe, "nidec_full_output", lambda: requested.append(255) or 255)

    assert gimbal_fan_failsafe.main() == 0
    assert requested == [255, 255]  # both fan groups
    assert "Nidec pair: output=255" in capsys.readouterr().out


def test_failsafe_reports_unavailable_driver(monkeypatch, capsys) -> None:
    monkeypatch.setattr(gimbal_fan_failsafe, "system_is_shutting_down", lambda: False)
    class Output:
        def set_duty(self, duty: int) -> int:
            raise GpioError("PWM driver unavailable")

    monkeypatch.setattr(gimbal_fan_failsafe, "default_fan_output", Output)
    monkeypatch.setattr(gimbal_fan_failsafe, "nidec_full_output", lambda: 255)

    assert gimbal_fan_failsafe.main() == 1
    out = capsys.readouterr()
    assert "PWM driver unavailable" in out.err
    assert "Nidec pair: output=255" in out.out  # one group failing does not skip the other


def test_nidec_failsafe_powers_the_fans_even_without_the_pwm_driver(monkeypatch) -> None:
    switched: list[bool] = []

    class Gate:
        def __init__(self, pin: int) -> None:
            pass

        def set(self, enabled: bool):
            switched.append(enabled)
            return type("State", (), {"logical_on": enabled})()

    def no_driver(**kwargs):
        raise GpioError("pwm-gpio overlay missing")

    monkeypatch.setattr(fan_outputs, "PinctrlLine", Gate)
    monkeypatch.setattr(fan_outputs, "PwmSysfsOutput", no_driver)
    with pytest.raises(GpioError, match="overlay"):
        fan_outputs.nidec_full_output()
    assert switched == [True]


def test_failsafe_leaves_the_fans_alone_during_shutdown(monkeypatch, capsys) -> None:
    class Output:
        def set_duty(self, duty: int) -> int:
            raise AssertionError("the fans must not be driven while the system shuts down")

    monkeypatch.setattr(gimbal_fan_failsafe, "default_fan_output", Output)
    monkeypatch.setattr(gimbal_fan_failsafe, "system_is_shutting_down", lambda: True)

    assert gimbal_fan_failsafe.main() == 0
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

    assert "ExecStopPost=/usr/bin/python3 /opt/pan-tilt-gimbal/current/tools/gimbal_fan_failsafe.py\n" in service
    assert "PrivateDevices=true" not in service
    assert "SupplementaryGroups=gpio" in service
    assert "User=root" in service
    assert "CapabilityBoundingSet=" in service
    assert "RestrictAddressFamilies=AF_INET AF_UNIX" in service
    assert "AF_CAN" not in service
    assert "GPIO17" not in service
