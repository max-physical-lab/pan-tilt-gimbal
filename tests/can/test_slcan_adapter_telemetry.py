"""The adapter's own lines (BELL, probe replies) are counted and no longer swallow the frame behind them."""

from __future__ import annotations

import pytest

from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.codec import encode_slcan
from gimbalctl.can.frames import CanFrame

FRAME = CanFrame(1, bytes([0x35, 1, 2, 3, 4, 5, 6, 7]))


def _bus(monkeypatch, incoming: bytes) -> SlcanBus:
    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 17
    monkeypatch.setattr(bus, "_require_open", lambda: None)
    bus._rx = bytearray(incoming)
    return bus


def test_a_bell_in_front_of_a_frame_is_counted_and_the_frame_is_kept(monkeypatch) -> None:
    bus = _bus(monkeypatch, b"\x07" + encode_slcan(FRAME))  # a BELL ends no line: the frame follows it directly
    received = bus.receive(0.0)
    assert received is not None and received.arbitration_id == 1 and received.data == FRAME.data
    assert bus.adapter.bell == 1 and bus.adapter.unknown_lines == 0


def test_several_bells_and_a_bare_bell_line_are_counted(monkeypatch) -> None:
    bus = _bus(monkeypatch, b"\x07\x07\x07\r" + b"\x07" + encode_slcan(FRAME))
    assert bus.receive(0.0) is not None
    assert bus.adapter.bell == 4 and bus.adapter.snapshot()["last_bell_age_seconds"] is not None


def test_probe_replies_are_recorded_not_mistaken_for_frames(monkeypatch) -> None:
    bus = _bus(monkeypatch, b"V1013\rF00\r" + encode_slcan(FRAME))
    assert bus.receive(0.0) is not None
    assert bus.adapter.replies == {"V": "V1013", "F": "F00"} and bus.adapter.unknown_lines == 0
    assert bus.adapter.snapshot()["bell"] == 0


def test_lines_nobody_asked_for_are_counted_and_extended_frames_are_ignored(monkeypatch) -> None:
    bus = _bus(monkeypatch, b"zz9\rT0000000180000000000000000\r" + encode_slcan(FRAME))
    assert bus.receive(0.0) is not None
    assert bus.adapter.unknown_lines == 1 and bus.adapter.bell == 0


@pytest.mark.parametrize("incoming", [b"", b"\r", b"\x07\r"])
def test_nothing_to_return_is_none(monkeypatch, incoming) -> None:
    bus = _bus(monkeypatch, incoming)
    monkeypatch.setattr("gimbalctl.can.bus_io.select.select", lambda *_args: ([], [], []))
    assert bus.receive(0.0) is None
