"""Safe, dependency-free CAN control for MKS SERVO42D_CAN.

The Raspberry Pi uses a CANable in SLCAN mode.  This module deliberately
keeps the transport small and explicit so the gimbal probe can run on the Pi
without installing a Python CAN stack.  Motion is never implicit: callers must
first prove that a node ID produces one unambiguous encoder response.

The wire format follows the MKS SERVO42D/57D_CAN manual:

    CAN ID, DLC, function/data bytes, checksum
    checksum = (CAN ID + sum(all bytes before checksum)) & 0xff

The ``0x31`` encoder command returns a signed 48-bit encoder axis.  Relative
position motion uses ``0xF4`` with a signed 24-bit axis delta.
"""

from __future__ import annotations

import glob
import errno
import fcntl
import os
import sys
import threading
import termios
import time
from typing import Callable

from gimbalctl.can.bus_commands import SlcanBusDeviceControlMixin, SlcanBusMotionMixin
from gimbalctl.can.bus_io import AdapterTelemetry, SlcanBusFrameIOMixin, SlcanBusReadbackMixin
from gimbalctl.can.bus_readers import SlcanBusEncoderReadersMixin, SlcanBusSpeedReaderMixin, SlcanBusSystemReadersMixin
from gimbalctl.can.errors import CanReceiveOwnershipError, GimbalCanError
from gimbalctl.can.frames import CAN_BITRATE_COMMANDS, DEFAULT_CAN_BITRATE, DEFAULT_CAN_CHANNEL, DEFAULT_SERIAL_BAUD


def find_canable_channel() -> str:
    """Return an identified CANable path; never guess a generic tty."""

    configured = os.environ.get("GIMBAL_CAN_CHANNEL", "").strip()
    if configured:
        if os.path.exists(configured):
            return configured
        raise GimbalCanError(f"configured CANable channel is missing: {configured}")

    if os.path.exists(DEFAULT_CAN_CHANNEL):
        return DEFAULT_CAN_CHANNEL

    candidates = sorted(glob.glob("/dev/serial/by-id/*CANable*"))
    if len(candidates) == 1:
        return candidates[0]
    if len(candidates) > 1:
        raise GimbalCanError(
            "multiple CANable serial devices found; configure GIMBAL_CAN_CHANNEL explicitly: "
            + ", ".join(candidates)
        )
    raise GimbalCanError(
        "no identified CANable serial device found; refusing generic /dev/ttyACM0 fallback"
    )


# Asked once after the channel is open: the firmware version ("V") and the status flags ("F"). An adapter that does not know
# a command answers with a BELL, which is counted, so the probe doubles as a check of what the firmware supports.
ADAPTER_PROBES = ("V", "F")


class SlcanBus(
    SlcanBusFrameIOMixin,
    SlcanBusReadbackMixin,
    SlcanBusEncoderReadersMixin,
    SlcanBusSystemReadersMixin,
    SlcanBusSpeedReaderMixin,
    SlcanBusMotionMixin,
    SlcanBusDeviceControlMixin,
):
    """Minimal SLCAN transport for a CANable in serial-line mode."""

    def __init__(
        self,
        channel: str | os.PathLike[str] | None = None,
        *,
        serial_baud: int = DEFAULT_SERIAL_BAUD,
        can_bitrate: int = DEFAULT_CAN_BITRATE,
    ) -> None:
        self.channel = str(channel or find_canable_channel())
        self.serial_baud = serial_baud
        self.can_bitrate = can_bitrate
        self._fd: int | None = None
        self.adapter = AdapterTelemetry()
        self._rx = bytearray()
        self._exclusive_claimed = False
        self._protocol_access_claimed = False
        self._tx_lock = threading.Lock()
        # While an F5 pacer child shares this fd it is the only writer; send()
        # relays (payload, CAN ID, opcode, deadline) through it instead.
        self._tx_route: Callable[[bytes, int, int | None, float], None] | None = None
        # Owner changes and fd reads must be serialized as one critical
        # section; checking ownership before select()/read() alone is racy.
        self._rx_read_lock = threading.RLock()
        self._rx_owner_lock = threading.Lock()
        self._rx_owner: object | None = None

    def __enter__(self) -> "SlcanBus":
        if self.can_bitrate not in CAN_BITRATE_COMMANDS:
            raise ValueError(f"unsupported CAN bitrate: {self.can_bitrate}")
        flags = os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK
        try:
            self._fd = os.open(self.channel, flags)
        except OSError as exc:
            if exc.errno == errno.EBUSY:
                raise GimbalCanError(
                    f"CANable channel is busy (another process owns {self.channel})"
                ) from exc
            raise
        try:
            try:
                # All project SLCAN clients cooperate on the device inode lock.
                # Acquire it before any TTY/CAN configuration to close the
                # startup-check-to-open race between old and new API processes.
                fcntl.flock(self._fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError as exc:
                fd, self._fd = self._fd, None
                os.close(fd)
                raise GimbalCanError(
                    f"CANable channel is locked by another gimbal process: {self.channel}"
                ) from exc
            self._claim_exclusive()
            self._protocol_access_claimed = True
            self._configure_serial()
            self._flush_input()
            self._slcan_command("C")
            self._slcan_command(CAN_BITRATE_COMMANDS[self.can_bitrate])
            self._slcan_command("O")
            self._flush_input()
            for probe in ADAPTER_PROBES:  # the replies are read, with every other line, by whoever owns RX
                self._slcan_command(probe)
        except Exception:
            self.close()
            raise
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def close(self) -> None:
        with self._rx_read_lock:
            if self._fd is None:
                return
            with self._rx_owner_lock:
                if self._rx_owner is not None:
                    raise CanReceiveOwnershipError(
                        "stop the active CAN receiver before closing the SLCAN bus"
                    )
            if self._protocol_access_claimed:
                try:
                    self._slcan_command("C")
                except OSError:
                    pass
            self._tx_route = None
            os.close(self._fd)
            self._fd = None
            self._exclusive_claimed = False
            self._protocol_access_claimed = False

    def fileno(self) -> int:
        """The open tty fd, for a child process that inherits it."""

        self._require_open()
        assert self._fd is not None
        return self._fd

    def set_tx_route(self, route: Callable[[bytes, int, int | None, float], None] | None) -> None:
        """Relay every later send() through ``route`` (``None`` restores direct writes)."""

        with self._tx_lock:
            self._tx_route = route

    @property
    def exclusive_claimed(self) -> bool:
        """Whether this session has claimed the tty against later openers."""

        return self._exclusive_claimed

    def _claim_exclusive(self) -> None:
        """Prevent a second process from opening this serial CAN adapter.

        TIOCEXCL is a kernel-level tty guard.  It is intentionally applied
        before SLCAN configuration so a competing opener cannot change the
        line discipline or inject text between our setup commands.
        """

        request = getattr(termios, "TIOCEXCL", None)
        if request is None:
            raise GimbalCanError("platform does not expose tty exclusive-open support")
        try:
            fcntl.ioctl(self._fd, request)
        except OSError as exc:
            raise GimbalCanError(
                f"failed to claim exclusive CANable channel {self.channel}: {exc}"
            ) from exc
        self._exclusive_claimed = True

    def _configure_serial(self) -> None:
        self._require_open()
        attrs = termios.tcgetattr(self._fd)
        # macOS names no speed above 230400, but its speeds are plain numbers.
        baud = getattr(termios, f"B{self.serial_baud}", self.serial_baud if sys.platform == "darwin" else None)
        if baud is None:
            raise ValueError(f"unsupported host serial baud: {self.serial_baud}")
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = baud
        attrs[5] = baud
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 1
        termios.tcsetattr(self._fd, termios.TCSANOW, attrs)

    def _slcan_command(self, command: str) -> None:
        self._require_open()
        os.write(self._fd, (command + "\r").encode("ascii"))
        time.sleep(0.02)

    def _flush_input(self) -> None:
        with self._rx_read_lock:
            self._require_open()
            self._require_receive_owner(None)
            termios.tcflush(self._fd, termios.TCIFLUSH)
            self._rx.clear()

    def _current_receive_owner(self) -> object | None:
        with self._rx_owner_lock:
            return self._rx_owner

    def _require_open(self) -> None:
        if self._fd is None:
            raise GimbalCanError("SLCAN bus is not open")
