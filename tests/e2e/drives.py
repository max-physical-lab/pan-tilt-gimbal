"""The far end of the CAN cable: an SLCAN adapter on a pseudo terminal with two simulated SERVO42D drives behind it.

Written from docs/servo42d and docs/gimbal-can.md, not from the service's codec, so that the two check each other. It has
what the service uses on this machine: motion commands are not answered (0x8C none), and the adapter answers neither V nor F.
Bus timing, load and motor torque are not simulated.
"""

from __future__ import annotations

import math
import os
import pty
import select
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

COUNTS_PER_TURN = 0x4000
COUNTS_PER_SECOND_PER_RPM = COUNTS_PER_TURN / 60
START_COUNTS = 5000.0  # some turn and angle that is not zero
PHYSICS_STEP_SECONDS = 0.001
INSTANT_RPM_PER_SECOND = 1e9
LENGTHS = {
    0x00: 3, 0x01: 5, 0x30: 2, 0x31: 2, 0x32: 2, 0x35: 2, 0x39: 2, 0x3A: 2, 0x92: 2, 0xF3: 3, 0xF4: 8, 0xF5: 8, 0xF6: 5,
}
PARAMETERS = {0x84: b"\x10", 0x8C: b"\x00\x00"}  # 16 microsteps; motion commands are not answered
STANDING_COUNTS = 3  # rounding of a held target, about 0.01 degrees at the output


@dataclass(frozen=True, slots=True)
class Heard:
    """One frame the service put on the bus."""

    at: float  # time.monotonic()
    node: int
    data: bytes
    moves: bool  # it asks for a speed, or for a position other than the one the drive stands at


@dataclass
class Drive:
    """A drive with its motor. Counts grow clockwise; a positive speed is counter-clockwise, so it lowers them."""

    node: int
    silent: bool = False  # unplugged from the bus: it neither hears nor answers, and goes on with its last command
    powered: bool = False
    enabled: bool = False
    counts: float = START_COUNTS  # since the drive was built; the coordinate the commands use starts at ``zero``
    zero: float = 0.0
    rpm: float = 0.0
    reports: dict[int, list[float]] = field(default_factory=dict)  # auto-return: code -> [period, next time]
    _goal_rpm: float = 0.0
    _goal_counts: float | None = None  # set in position mode, where _goal_rpm is the speed limit
    _slope: float = INSTANT_RPM_PER_SECOND
    _at: float = field(default_factory=time.monotonic)

    def supply(self, on: bool) -> None:
        if self.powered and not on:
            self.reports.clear()
            self._release()
        self.powered = on

    def advance(self, now: float) -> None:
        while self._at < now:
            step = min(PHYSICS_STEP_SECONDS, now - self._at)
            self._at = now if step < PHYSICS_STEP_SECONDS else self._at + step
            if self.enabled:
                self._turn(step)

    def _turn(self, step: float) -> None:
        goal, left = self._goal_rpm, None
        if self._goal_counts is not None:
            left = self._goal_counts - self.counts
            braking = math.sqrt(2 * self._slope * abs(left) / COUNTS_PER_SECOND_PER_RPM)
            goal = math.copysign(min(self._goal_rpm, braking), -left)
        change = self._slope * step
        self.rpm += max(-change, min(change, goal - self.rpm))
        moved = -self.rpm * COUNTS_PER_SECOND_PER_RPM * step
        if left is not None and moved * left >= 0 and abs(moved) >= abs(left):
            self.counts, self.rpm = self._goal_counts, 0.0
        else:
            self.counts += moved

    def _release(self) -> None:
        self.enabled, self.rpm, self._goal_rpm, self._goal_counts = False, 0.0, 0.0, None

    def asks_to_move(self, data: bytes) -> bool:
        speed = int.from_bytes(data[1:3], "big")
        if data[0] == 0xF6:
            return speed & 0x0FFF != 0
        target = self.zero + int.from_bytes(data[4:7], "big", signed=True)
        return data[0] == 0xF5 and speed != 0 and abs(target - self.counts) > STANDING_COUNTS

    def obey(self, data: bytes, now: float) -> bytes | None:
        """Carry out one command and return the answer's bytes before the checksum."""

        code = data[0]
        if code in (0xF4, 0xF5, 0xF6):
            self._move(code, data)
            return None
        if code == 0x00:
            return data[1:2] + PARAMETERS.get(data[1], b"\xff\xff")
        if code == 0x01:
            period = int.from_bytes(data[2:4], "big") / 1000
            self.reports.pop(data[1], None)
            if period:
                self.reports[data[1]] = [period, now + period]
            return data[:2] + b"\x01"
        if code == 0xF3:
            if not data[1]:
                self._release()
            self.enabled = bool(data[1])
            return b"\xf3\x01"
        if code == 0x92:
            self.zero = self.counts
            return b"\x92\x01"
        return self.read(code)

    def _move(self, code: int, data: bytes) -> None:
        if not self.enabled:
            return
        speed, acceleration = int.from_bytes(data[1:3], "big"), data[3]
        self._slope = 1 / ((256 - acceleration) * 50e-6) if acceleration else INSTANT_RPM_PER_SECOND
        if code == 0xF6:
            self._goal_counts, self._goal_rpm = None, (speed & 0x0FFF) * (-1 if speed & 0x8000 else 1)
        elif speed == 0:
            self._goal_counts, self._goal_rpm = None, 0.0
        else:
            start = self.zero if code == 0xF5 else self.counts
            self._goal_counts, self._goal_rpm = start + int.from_bytes(data[4:7], "big", signed=True), speed

    def read(self, code: int) -> bytes:
        counts = round(self.counts)
        value = {
            0x30: lambda: (counts // COUNTS_PER_TURN).to_bytes(4, "big", signed=True) + (counts % COUNTS_PER_TURN).to_bytes(2, "big"),
            0x31: lambda: (counts - round(self.zero)).to_bytes(6, "big", signed=True),
            0x32: lambda: round(self.rpm).to_bytes(2, "big", signed=True),
            0x35: lambda: counts.to_bytes(6, "big", signed=True),
            0x39: lambda: bytes(4),  # the simulated position loop has no error
            0x3A: lambda: bytes([self.enabled]),
        }[code]()
        return bytes([code]) + value


class Drives:
    """Both drives and the adapter, served by a thread. ``channel`` is the serial device to give to the service."""

    def __init__(self, power_file: Path) -> None:
        self._power_file = power_file
        self._terminal, service_side = pty.openpty()
        self.channel = os.ttyname(service_side)
        os.close(service_side)  # the service claims the device exclusively, and that claim ends with the last open copy
        os.set_blocking(self._terminal, False)
        self.axes = {1: Drive(1), 2: Drive(2)}
        self.heard: list[Heard] = []
        self.rejected: list[bytes] = []  # lines that no adapter or drive would accept
        self._adapter_open = False
        self._lock = threading.Lock()
        self._closing = threading.Event()
        self._thread = threading.Thread(target=self._serve, name="simulated-drives")
        self._thread.start()

    def close(self) -> None:
        self._closing.set()
        self._thread.join()
        os.close(self._terminal)

    def now(self, node: int) -> Drive:
        """The drive, moved on to this moment."""

        with self._lock:
            self.axes[node].advance(time.monotonic())
        return self.axes[node]

    def _serve(self) -> None:
        buffer = b""
        while not self._closing.is_set():
            chunk = b""
            if select.select([self._terminal], [], [], 0.005)[0]:
                try:
                    chunk = os.read(self._terminal, 4096)
                except OSError:
                    pass
                if not chunk:  # no process has the device open
                    self._closing.wait(0.005)
            *lines, buffer = (buffer + chunk).split(b"\r")
            now, powered = time.monotonic(), self._power_file.read_text().strip() == "1"
            with self._lock:
                for drive in self.axes.values():
                    drive.advance(now)
                    drive.supply(powered)
                for line in lines:
                    self._line(line, now)
                self._report(now)

    def _line(self, line: bytes, now: float) -> None:
        if line in (b"C", b"O"):
            self._adapter_open = line == b"O"
        elif line in (b"S6", b"V", b"F"):  # 500 kbit/s; the adapter has no answer to the two probes
            pass
        elif frame := self._frame(line):
            node, data = frame
            drive = self.axes[node]
            self.heard.append(Heard(now, node, data, drive.asks_to_move(data)))
            if drive.powered and not drive.silent and (answer := drive.obey(data, now)):
                self._answer(node, answer)
        else:
            self.rejected.append(line)

    def _frame(self, line: bytes) -> tuple[int, bytes] | None:
        try:
            node, data = int(line[1:4], 16), bytes.fromhex(line[5:].decode())
            whole = line[:1] == b"t" and int(line[4:5], 16) == len(data) == LENGTHS[data[0]]
        except (ValueError, LookupError):
            return None
        return (node, data) if whole and self._adapter_open and node in self.axes and data[-1] == _checksum(node, data[:-1]) else None

    def _report(self, now: float) -> None:
        for drive in self.axes.values():
            for code, report in drive.reports.items():
                if now >= report[1]:
                    report[1] = max(report[1] + report[0], now)
                    if not drive.silent:
                        self._answer(drive.node, drive.read(code))

    def _answer(self, node: int, data: bytes) -> None:
        frame = data + bytes([_checksum(node, data)])
        try:
            os.write(self._terminal, f"t{node:03X}{len(frame)}{frame.hex().upper()}\r".encode())
        except OSError:
            pass  # nobody has the device open, or nobody reads it: the frame is lost, as on the wire


def _checksum(node: int, data: bytes) -> int:
    return (node + sum(data)) & 0xFF
