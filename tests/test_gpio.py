from __future__ import annotations

import subprocess

from gimbalctl.gpio import PinctrlLine


def test_pinctrl_line_reads_active_high_level(monkeypatch) -> None:
    def fake_run(args, **kwargs):
        assert args == ["/fake/pinctrl", "get", "27"]
        return subprocess.CompletedProcess(
            args, 0, stdout="GPIO27 : op dh | hi // GPIO27 = 1\n", stderr=""
        )

    monkeypatch.setattr("gimbalctl.gpio.subprocess.run", fake_run)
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

    monkeypatch.setattr("gimbalctl.gpio.subprocess.run", fake_run)
    state = PinctrlLine(17, executable="/fake/pinctrl").set(False)
    assert state.logical_on is False
    assert calls == [["/fake/pinctrl", "set", "17", "op", "dl"], ["/fake/pinctrl", "get", "17"]]
