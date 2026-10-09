from __future__ import annotations

import subprocess

import pytest

from gimbalctl.hardware.gpio import PinctrlLine


def test_pinctrl_line_reads_active_high_level(monkeypatch) -> None:
    def fake_run(args, **kwargs):
        assert args == ["/fake/pinctrl", "get", "27"]
        return subprocess.CompletedProcess(
            args, 0, stdout="GPIO27 : op dh | hi // GPIO27 = 1\n", stderr=""
        )

    monkeypatch.setattr("gimbalctl.hardware.gpio.subprocess.run", fake_run)
    state = PinctrlLine(27, executable="/fake/pinctrl").read()
    assert state.pin == 27
    assert state.physical_level == 1
    assert state.logical_on is True


def test_pinctrl_line_sets_active_high_low(monkeypatch) -> None:
    calls = []

    def fake_run(args, **kwargs):
        calls.append(args)
        if args[1] == "get":
            return subprocess.CompletedProcess(
                args, 0, stdout="GPIO17 : op dl | lo // GPIO17 = 0\n", stderr=""
            )
        return subprocess.CompletedProcess(args, 0, stdout="", stderr="")

    monkeypatch.setattr("gimbalctl.hardware.gpio.subprocess.run", fake_run)
    state = PinctrlLine(17, executable="/fake/pinctrl").set(False)
    assert state.logical_on is False
    assert calls == [["/fake/pinctrl", "set", "17", "op", "dl"], ["/fake/pinctrl", "get", "17"]]


def test_pinctrl_line_routes_an_alt_function_and_reads_its_name(monkeypatch) -> None:
    calls: list[list[str]] = []

    def fake_run(args, **kwargs):
        calls.append(args)
        text = "13: a0    pn | lo // GPIO13 = PWM0_1\n" if args[1] == "get" else ""
        return subprocess.CompletedProcess(args, 0, stdout=text, stderr="")

    monkeypatch.setattr(subprocess, "run", fake_run)
    line = PinctrlLine(13, executable="/fake/pinctrl")
    line.set_alt(0)
    assert calls[-1] == ["/fake/pinctrl", "set", "13", "a0", "pn"]
    assert line.function() == "PWM0_1"
    for bad in (-1, 6, True, "a0"):
        with pytest.raises(ValueError):
            line.set_alt(bad)  # type: ignore[arg-type]
