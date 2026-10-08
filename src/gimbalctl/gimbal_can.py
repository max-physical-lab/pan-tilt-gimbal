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
import math
import os
import select
import threading
import termios
import time
from dataclasses import dataclass, field, replace
from enum import Enum
from typing import Callable, Iterable, Protocol


DEFAULT_SERIAL_BAUD = 460800
DEFAULT_CAN_BITRATE = 500_000
DEFAULT_ENCODER_COUNTS_PER_REVOLUTION = 0x4000
DEFAULT_CAN_CHANNEL = "/dev/serial/by-id/usb-Openlight_Labs_CANable2_b158aa7_github.com_normaldotcom_canable2.git_2064337C3630-if00"


class MonotonicClock(Protocol):
    """Clock interface for deadline-based CAN operations and deterministic tests."""

    def monotonic(self) -> float: ...

    def monotonic_ns(self) -> int: ...


class SystemMonotonicClock:
    """Production implementation backed by Python's system monotonic clocks."""

    @staticmethod
    def monotonic() -> float:
        return time.monotonic()

    @staticmethod
    def monotonic_ns() -> int:
        return time.monotonic_ns()


SYSTEM_MONOTONIC_CLOCK = SystemMonotonicClock()

CAN_BITRATE_COMMANDS = {
    125_000: "S4",
    250_000: "S5",
    500_000: "S6",
    1_000_000: "S8",
}


class GimbalCanError(RuntimeError):
    """Base class for expected gimbal CAN failures."""


class CanTimeout(GimbalCanError):
    """No matching CAN response arrived before the deadline."""


class CanCollision(GimbalCanError):
    """More than one distinct device answered the same CAN ID."""


class CanProtocolError(GimbalCanError):
    """A frame was malformed or failed its MKS checksum."""


class CanReceiveOwnershipError(GimbalCanError):
    """A caller tried to read CAN while another in-process receiver owns RX."""


class AutoReturnAckStatus(Enum):
    """Status returned after accepting or rejecting a 0x01 configuration."""

    REJECTED = "rejected"
    ACCEPTED = "accepted"


@dataclass(frozen=True)
class CanFrame:
    arbitration_id: int
    data: bytes
    received_at_monotonic: float | None = field(default=None, compare=False)
    request_started_at_monotonic: float | None = field(default=None, compare=False)


@dataclass(frozen=True)
class EncoderReading:
    node_id: int
    axis: int
    raw_frame: CanFrame
    observed_at: float
    request_attempts: int = 1

    @property
    def motor_degrees(self) -> float:
        return self.axis * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION


@dataclass(frozen=True)
class MultiTurnEncoderReading:
    """The 0x30 single-turn absolute value plus MCU-maintained turn carry."""

    node_id: int
    carry: int
    value: int
    raw_frame: CanFrame
    observed_at: float

    @property
    def cumulative_counts(self) -> int:
        return self.carry * DEFAULT_ENCODER_COUNTS_PER_REVOLUTION + self.value

    @property
    def single_turn_degrees(self) -> float:
        return self.value * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION

    @property
    def cumulative_degrees(self) -> float:
        return self.cumulative_counts * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION


@dataclass(frozen=True)
class SpeedReading:
    node_id: int
    rpm: int
    raw_frame: CanFrame
    observed_at: float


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


def checksum(can_id: int, payload_without_checksum: bytes) -> int:
    _validate_can_id(can_id)
    return (can_id + sum(payload_without_checksum)) & 0xFF


def mks_command(can_id: int, *body: int) -> bytes:
    payload = bytes(body)
    if not payload:
        raise ValueError("MKS command body must not be empty")
    return payload + bytes([checksum(can_id, payload)])


def encode_slcan(frame: CanFrame) -> bytes:
    """Encode one standard (11-bit) CAN frame for SLCAN firmware."""

    _validate_can_id(frame.arbitration_id)
    if len(frame.data) > 8:
        raise ValueError("classic CAN payload must be at most 8 bytes")
    return (
        f"t{frame.arbitration_id:03X}{len(frame.data):X}{frame.data.hex().upper()}\r"
    ).encode("ascii")


def parse_slcan(line: bytes | str) -> CanFrame:
    """Parse one standard SLCAN frame, rejecting malformed input."""

    if isinstance(line, bytes):
        try:
            text = line.decode("ascii")
        except UnicodeDecodeError as error:
            raise CanProtocolError("SLCAN line is not ASCII") from error
    else:
        text = line
    text = text.strip()
    if not text or text[0] != "t":
        raise CanProtocolError(f"unsupported SLCAN line: {text!r}")
    if len(text) < 5:
        raise CanProtocolError(f"short SLCAN frame: {text!r}")
    try:
        arbitration_id = int(text[1:4], 16)
        dlc = int(text[4], 16)
    except ValueError as error:
        raise CanProtocolError(f"invalid SLCAN header: {text!r}") from error
    payload_hex = text[5:]
    if len(payload_hex) != dlc * 2:
        raise CanProtocolError(f"SLCAN DLC mismatch: {text!r}")
    try:
        data = bytes.fromhex(payload_hex)
    except ValueError as error:
        raise CanProtocolError(f"invalid SLCAN payload: {text!r}") from error
    return CanFrame(arbitration_id=arbitration_id, data=data)


def _validate_can_id(can_id: int) -> None:
    if not 0 <= can_id <= 0x7FF:
        raise ValueError(f"standard CAN ID out of range: {can_id}")


def _signed(value: int, bits: int) -> int:
    sign = 1 << (bits - 1)
    return value - (1 << bits) if value & sign else value


def _validate_reply(frame: CanFrame, expected_code: int) -> None:
    if len(frame.data) < 2 or frame.data[0] != expected_code:
        raise CanProtocolError(
            f"unexpected MKS response: id=0x{frame.arbitration_id:03x} "
            f"data={frame.data.hex()} expected=0x{expected_code:02x}"
        )
    expected = checksum(frame.arbitration_id, frame.data[:-1])
    if frame.data[-1] != expected:
        raise CanProtocolError(
            f"MKS checksum mismatch: id=0x{frame.arbitration_id:03x} "
            f"data={frame.data.hex()} expected=0x{expected:02x}"
        )


def validate_mks_reply(frame: CanFrame, expected_code: int) -> None:
    """Validate an MKS response function byte and checksum."""

    _validate_reply(frame, expected_code)


def decode_encoder(frame: CanFrame) -> int:
    """Decode the MKS 0x31 signed 48-bit cumulative encoder response."""

    return _decode_signed_48(frame, expected_code=0x31)


def decode_raw_encoder(frame: CanFrame) -> int:
    """Decode the 0x35 signed 48-bit raw cumulative encoder response."""

    return _decode_signed_48(frame, expected_code=0x35)


def _decode_signed_48(frame: CanFrame, *, expected_code: int) -> int:
    _validate_reply(frame, expected_code)
    if len(frame.data) != 8:
        raise CanProtocolError(
            f"encoder response must be 8 bytes, got {len(frame.data)}"
        )
    return int.from_bytes(frame.data[1:7], byteorder="big", signed=True)


def decode_multi_turn_encoder(frame: CanFrame) -> tuple[int, int]:
    """Decode 0x30 as (signed turn carry, unsigned single-turn value)."""

    _validate_reply(frame, 0x30)
    if len(frame.data) != 8:
        raise CanProtocolError(
            f"multi-turn encoder response must be 8 bytes, got {len(frame.data)}"
        )
    carry = int.from_bytes(frame.data[1:5], byteorder="big", signed=True)
    value = int.from_bytes(frame.data[5:7], byteorder="big", signed=False)
    if value > DEFAULT_ENCODER_COUNTS_PER_REVOLUTION - 1:
        raise CanProtocolError(f"single-turn encoder value out of range: {value}")
    return carry, value


def decode_speed(frame: CanFrame) -> int:
    """Decode 0x32; positive is CCW and negative is CW per the manual."""

    _validate_reply(frame, 0x32)
    if len(frame.data) != 4:
        raise CanProtocolError(f"speed response must be 4 bytes, got {len(frame.data)}")
    return int.from_bytes(frame.data[1:3], byteorder="big", signed=True)


def decode_enable(frame: CanFrame) -> bool:
    """Decode 0x3A motor-enable status (1=holding torque, 0=relaxed)."""

    _validate_reply(frame, 0x3A)
    if len(frame.data) != 3:
        raise CanProtocolError(f"enable response must be 3 bytes, got {len(frame.data)}")
    if frame.data[1] not in {0, 1}:
        raise CanProtocolError(f"invalid motor enable value: {frame.data[1]}")
    return bool(frame.data[1])


def decode_angle_error(frame: CanFrame) -> int:
    """Decode the MKS 0x39 signed 32-bit position error."""

    _validate_reply(frame, 0x39)
    if len(frame.data) != 6:
        raise CanProtocolError(
            f"angle-error response must be 6 bytes, got {len(frame.data)}"
        )
    return int.from_bytes(frame.data[1:5], byteorder="big", signed=True)


def relative_motion_command(
    can_id: int, *, speed_rpm: int, acceleration: int, counts: int
) -> CanFrame:
    """Build, but do not send, an MKS relative-position command."""

    if not 0 <= speed_rpm <= 3000:
        raise ValueError("speed_rpm must be between 0 and 3000")
    if not 0 <= acceleration <= 255:
        raise ValueError("acceleration must be between 0 and 255")
    if not -(1 << 23) < counts < (1 << 23):
        raise ValueError("counts must fit the MKS signed 24-bit axis")
    axis = counts & 0xFFFFFF
    body = bytes(
        (
            0xF4,
            (speed_rpm >> 8) & 0xFF,
            speed_rpm & 0xFF,
            acceleration,
            (axis >> 16) & 0xFF,
            (axis >> 8) & 0xFF,
            axis & 0xFF,
        )
    )
    return CanFrame(can_id, mks_command(can_id, *body))


def absolute_motion_command(
    can_id: int, *, speed_rpm: int, acceleration: int, counts: int
) -> CanFrame:
    """Build, but do not send, an MKS absolute-coordinate motion command.

    The SERVO42D must already have a valid coordinate zero before this command
    is used. ``counts`` is the signed 24-bit target coordinate, not a relative
    delta. Keeping this builder separate from the API makes protocol encoding
    independently testable before any position-control UI can issue motion.
    """

    _validate_can_id(can_id)
    if not 0 <= speed_rpm <= 3000:
        raise ValueError("speed_rpm must be between 0 and 3000")
    if not 0 <= acceleration <= 255:
        raise ValueError("acceleration must be between 0 and 255")
    if not -(1 << 23) < counts < (1 << 23):
        raise ValueError("counts must fit the MKS signed 24-bit axis")
    axis = counts & 0xFFFFFF
    body = bytes(
        (
            0xF5,
            (speed_rpm >> 8) & 0xFF,
            speed_rpm & 0xFF,
            acceleration,
            (axis >> 16) & 0xFF,
            (axis >> 8) & 0xFF,
            axis & 0xFF,
        )
    )
    return CanFrame(can_id, mks_command(can_id, *body))


def stop_command(can_id: int, *, acceleration: int = 0) -> CanFrame:
    """Build an immediate (acceleration=0) or decelerated stop command."""

    return relative_motion_command(
        can_id, speed_rpm=0, acceleration=acceleration, counts=0
    )


def set_can_id_command(can_id: int, new_can_id: int) -> CanFrame:
    """Build the MKS 0x8B CAN-ID setting command.

    This is intentionally a builder only.  Changing an ID is a persistent
    configuration write and must never be performed by a discovery scan.
    """

    _validate_can_id(can_id)
    _validate_can_id(new_can_id)
    body = (0x8B, (new_can_id >> 8) & 0xFF, new_can_id & 0xFF)
    return CanFrame(can_id, mks_command(can_id, *body))


def set_response_mode_command(
    can_id: int, *, acknowledge: bool, report_completion: bool
) -> CanFrame:
    """Build 0x8C: whether F4/F5/F6 motion commands are acknowledged.

    Measured on Lyra (2026-10-07): with acknowledge=False the drives still answer
    reads, 0xF3 enable and configuration writes; only motion-command replies
    stop. The setting persists across power cycles.
    """

    _validate_can_id(can_id)
    if report_completion and not acknowledge:
        raise ValueError("completion reports require acknowledgements")
    return CanFrame(can_id, mks_command(can_id, 0x8C, int(acknowledge), int(report_completion)))


def set_mode_command(can_id: int, mode: int = 5) -> CanFrame:
    """Build the MKS work-mode command; mode 5 is serial closed-loop vFOC."""

    if not 0 <= mode <= 5:
        raise ValueError("mode must be between 0 and 5")
    return CanFrame(can_id, mks_command(can_id, 0x82, mode))


def speed_command(
    can_id: int,
    *,
    speed_rpm: int,
    clockwise: bool = False,
    acceleration: int = 32,
) -> CanFrame:
    """Build the continuous 0xF6 speed command from the 42D manual."""

    _validate_can_id(can_id)
    if not 0 <= speed_rpm <= 3000:
        raise ValueError("speed_rpm must be between 0 and 3000")
    if not 0 <= acceleration <= 255:
        raise ValueError("acceleration must be between 0 and 255")
    direction_and_high_speed = ((0x80 if clockwise else 0) | ((speed_rpm >> 8) & 0x0F))
    body = (0xF6, direction_and_high_speed, speed_rpm & 0xFF, acceleration)
    return CanFrame(can_id, mks_command(can_id, *body))


def motor_enable_command(can_id: int, *, enabled: bool = True) -> CanFrame:
    """Build 0xF3 motor enable/disable command."""

    return CanFrame(can_id, mks_command(can_id, 0xF3, 0x01 if enabled else 0x00))


def read_system_parameter_command(can_id: int, parameter_code: int) -> CanFrame:
    """Build the read-only 0x00 + parameter-code request."""

    if isinstance(parameter_code, bool) or not isinstance(parameter_code, int) or not 0 <= parameter_code <= 0xFF:
        raise ValueError("system parameter code must be an unsigned byte")
    return CanFrame(can_id, mks_command(can_id, 0x00, parameter_code))


def auto_return_command(can_id: int, parameter_code: int, period_ms: int) -> CanFrame:
    """Build 0x01 periodic read-only parameter configuration.

    A zero period disables the configured auto-return stream.  This only
    configures telemetry; it never enables or moves a motor.
    """

    _validate_can_id(can_id)
    for label, value in (("parameter_code", parameter_code), ("period_ms", period_ms)):
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueError(f"{label} must be an integer")
    if not 0 <= parameter_code <= 0xFF:
        raise ValueError("parameter_code must be an unsigned byte")
    if not 0 <= period_ms <= 0xFFFF:
        raise ValueError("period_ms must be between 0 and 65535")
    return CanFrame(
        can_id,
        mks_command(
            can_id,
            0x01,
            parameter_code,
            (period_ms >> 8) & 0xFF,
            period_ms & 0xFF,
        ),
    )


def decode_auto_return_ack(
    frame: CanFrame, *, expected_code: int
) -> AutoReturnAckStatus:
    """Decode whether a 0x01 configuration command was accepted.

    The reply's status byte acknowledges the configuration request; it does
    not report whether periodic transmission is currently enabled. In
    particular, an accepted request with a zero period is a successful disable
    acknowledgement too. The requested period determines the resulting stream
    state at the caller.
    """

    _validate_reply(frame, 0x01)
    if len(frame.data) != 4:
        raise CanProtocolError(
            f"auto-return response must be 4 bytes, got {len(frame.data)}"
        )
    if frame.data[1] != expected_code:
        raise CanProtocolError(
            f"auto-return response code mismatch: got 0x{frame.data[1]:02x}, "
            f"expected 0x{expected_code:02x}"
        )
    status = frame.data[2]
    if status not in {0, 1}:
        raise CanProtocolError(f"invalid auto-return status: {status}")
    return (
        AutoReturnAckStatus.ACCEPTED
        if status == 1
        else AutoReturnAckStatus.REJECTED
    )


def set_current_position_zero_command(can_id: int) -> CanFrame:
    """Build 0x92: set the present position as the coordinate zero."""

    return CanFrame(can_id, mks_command(can_id, 0x92))


class SlcanBus:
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

    def send(
        self,
        frame: CanFrame,
        *,
        timeout: float = 1.0,
        deadline_monotonic: float | None = None,
    ) -> None:
        self._require_open()
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("SLCAN write timeout must be positive and finite")
        if deadline_monotonic is not None and not math.isfinite(deadline_monotonic):
            raise ValueError("SLCAN write deadline must be finite")
        deadline = time.monotonic() + timeout
        if deadline_monotonic is not None:
            deadline = min(deadline, deadline_monotonic)
        lock_timeout = deadline - time.monotonic()
        if lock_timeout <= 0:
            raise TimeoutError("SLCAN write deadline expired before the transmit lock")
        if not self._tx_lock.acquire(timeout=lock_timeout):
            raise TimeoutError("SLCAN write timed out waiting for the transmit lock")
        try:
            if self._tx_route is not None:
                self._tx_route(encode_slcan(frame), frame.arbitration_id, frame.data[0] if frame.data else None, deadline)
                return
            payload = memoryview(encode_slcan(frame))
            while payload:
                remaining = max(0.0, deadline - time.monotonic())
                if not remaining:
                    raise TimeoutError("SLCAN write timed out")
                _, writable, _ = select.select([], [self._fd], [], remaining)
                if not writable:
                    raise TimeoutError("SLCAN write timed out")
                # select() may return at the deadline boundary. Recheck before
                # beginning a fresh write so stale encoder polls are dropped.
                if time.monotonic() >= deadline:
                    raise TimeoutError("SLCAN write timed out")
                try:
                    written = os.write(self._fd, payload)
                except BlockingIOError:
                    continue
                if written <= 0:
                    raise OSError("SLCAN write returned no progress")
                payload = payload[written:]
        finally:
            self._tx_lock.release()

    def receive(self, timeout: float, *, owner: object | None = None) -> CanFrame | None:
        """Read one complete CAN frame, ignoring adapter feedback lines."""

        with self._rx_read_lock:
            self._require_open()
            self._require_receive_owner(owner)
            if not math.isfinite(timeout) or timeout < 0:
                raise ValueError("SLCAN receive timeout must be finite and non-negative")
            deadline = time.monotonic() + timeout
            while True:
                while b"\r" in self._rx:
                    line, _, remainder = self._rx.partition(b"\r")
                    self._rx = bytearray(remainder)
                    line = bytes(line)
                    if not line:
                        continue
                    if line[:1] not in {b"t", b"T"}:
                        continue
                    if line[:1] == b"T":
                        continue
                    try:
                        return replace(
                            parse_slcan(line),
                            received_at_monotonic=time.monotonic(),
                        )
                    except CanProtocolError:
                        continue
                remaining = max(0.0, deadline - time.monotonic())
                readable, _, _ = select.select([self._fd], [], [], remaining)
                if not readable:
                    break
                try:
                    chunk = os.read(self._fd, 4096)
                except BlockingIOError:
                    # A non-blocking serial fd can report readable from select()
                    # and still return EAGAIN if the adapter consumed the byte
                    # between the two syscalls. Treat this as a retryable race,
                    # not as evidence that the CAN bus or motor power failed.
                    if time.monotonic() >= deadline:
                        return None
                    continue
                if chunk:
                    self._rx.extend(chunk)
                elif time.monotonic() >= deadline:
                    return None
            return None

    def claim_receive_owner(self, owner: object) -> None:
        """Reserve frame reads for one in-process dispatcher."""

        if owner is None:
            raise ValueError("receive owner cannot be None")
        with self._rx_read_lock:
            self._require_open()
            with self._rx_owner_lock:
                if self._rx_owner is not None and self._rx_owner is not owner:
                    raise CanReceiveOwnershipError("the SLCAN bus already has a receive owner")
                self._rx_owner = owner

    def release_receive_owner(self, owner: object) -> None:
        """Release a previously claimed receive path."""

        with self._rx_read_lock:
            with self._rx_owner_lock:
                if self._rx_owner is not owner:
                    raise CanReceiveOwnershipError("only the current receiver may release CAN RX")
                self._rx_owner = None

    def _require_receive_owner(self, owner: object | None) -> None:
        with self._rx_owner_lock:
            current = self._rx_owner
        if current is not None and current is not owner:
            raise CanReceiveOwnershipError(
                "CAN RX is owned by the asynchronous dispatcher; route reads through it"
            )
        if current is None and owner is not None:
            raise CanReceiveOwnershipError("the caller does not own CAN RX")

    def start_speed_readback(self, node_id: int, *, write_timeout: float = 0.02) -> float:
        """Start a 0x32 speed request without waiting for the drive response.

        This is for time-sensitive control loops that must keep writing their
        setpoints while telemetry is in flight. The caller must serialize
        access to the bus and allow only one outstanding request at a time.
        Returns the monotonic request time used for its response deadline.
        """

        owner = self._current_receive_owner()
        if owner is not None:
            return owner.start_readback(node_id, expected_code=0x32, write_timeout=write_timeout)
        self._flush_input()
        self.send(CanFrame(node_id, mks_command(node_id, 0x32)), timeout=write_timeout)
        return time.monotonic()

    def poll_speed_readback(self, node_id: int) -> SpeedReading | None:
        """Return an already-arrived 0x32 response, never waiting for CAN."""

        owner = self._current_receive_owner()
        if owner is not None:
            return owner.poll_speed_readback(node_id)

        while True:
            reply = self.receive(0.0)
            if reply is None:
                return None
            if reply.arbitration_id != node_id or not reply.data or reply.data[0] != 0x32:
                continue
            return SpeedReading(
                node_id=node_id,
                rpm=decode_speed(reply),
                raw_frame=reply,
                observed_at=time.time(),
            )

    def start_encoder_readback(self, node_id: int, *, write_timeout: float = 0.02) -> float:
        """Start a 0x31 position request without waiting for its response.

        The caller must serialize this request with other CAN reads and use
        ``poll_encoder_readback`` to collect the response without delaying a
        time-sensitive position-control loop.
        """

        owner = self._current_receive_owner()
        if owner is not None:
            return owner.start_readback(node_id, expected_code=0x31, write_timeout=write_timeout)
        self._flush_input()
        self.send(CanFrame(node_id, mks_command(node_id, 0x31)), timeout=write_timeout)
        return time.monotonic()

    def poll_encoder_readback(self, node_id: int) -> EncoderReading | None:
        """Return an already-arrived 0x31 position response without waiting."""

        owner = self._current_receive_owner()
        if owner is not None:
            return owner.poll_encoder_readback(node_id)

        while True:
            reply = self.receive(0.0)
            if reply is None:
                return None
            if reply.arbitration_id != node_id or not reply.data or reply.data[0] != 0x31:
                continue
            return EncoderReading(
                node_id=node_id,
                axis=decode_encoder(reply),
                raw_frame=reply,
                observed_at=time.time(),
            )

    def request_many(
        self,
        frame: CanFrame,
        *,
        expected_code: int,
        timeout: float = 0.25,
        collect_window: float = 0.0,
    ) -> list[CanFrame]:
        """Send one request and collect matching replies.

        Normal control/status traffic is latest-oriented: once the first
        valid reply arrives there is no benefit in holding the serial bus for
        the rest of the timeout.  ``collect_window`` is available for the
        explicit collision/discovery paths that need to observe duplicate
        responders.
        """

        owner = self._current_receive_owner()
        if owner is not None:
            return owner.request_many(
                frame,
                expected_code=expected_code,
                timeout=timeout,
                collect_window=collect_window,
                # A synchronous caller waits out an ambiguous earlier request
                # (bounded by its own timeout) instead of failing the motion.
                wait_for_quarantine=True,
            )
        self._flush_input()
        request_started_at = time.monotonic()
        self.send(frame)
        deadline = time.monotonic() + timeout
        replies: list[CanFrame] = []
        first_reply_at: float | None = None
        while time.monotonic() < deadline:
            wait_until = deadline
            if first_reply_at is not None:
                wait_until = min(deadline, first_reply_at + max(0.0, collect_window))
            reply = self.receive(max(0.0, wait_until - time.monotonic()))
            if reply is None:
                break
            if reply.arbitration_id != frame.arbitration_id:
                continue
            if not reply.data or reply.data[0] != expected_code:
                continue
            _validate_reply(reply, expected_code)
            replies.append(replace(
                reply,
                request_started_at_monotonic=request_started_at,
            ))
            if first_reply_at is None:
                first_reply_at = time.monotonic()
                if collect_window <= 0:
                    break
        return replies

    def read_encoder(
        self,
        node_id: int,
        *,
        timeout: float = 0.6,
        retry_timeouts: int = 0,
    ) -> EncoderReading:
        if isinstance(retry_timeouts, bool) or not isinstance(retry_timeouts, int) or retry_timeouts < 0:
            raise ValueError("encoder timeout retries must be a non-negative integer")
        frame = CanFrame(node_id, mks_command(node_id, 0x31))
        for attempt in range(1, retry_timeouts + 2):
            replies = self.request_many(frame, expected_code=0x31, timeout=timeout, collect_window=0.012)
            unique = {reply.data for reply in replies}
            if not replies:
                if attempt <= retry_timeouts:
                    continue
                raise CanTimeout(f"no encoder response from CAN ID 0x{node_id:03x}")
            if len(unique) > 1:
                values = ", ".join(f"0x{decode_encoder(CanFrame(node_id, data)):012x}" for data in unique)
                raise CanCollision(
                    f"CAN ID 0x{node_id:03x} has {len(unique)} distinct encoder responders: {values}"
                )
            reply = replies[0]
            return EncoderReading(
                node_id=node_id,
                axis=decode_encoder(reply),
                raw_frame=reply,
                observed_at=time.time(),
                request_attempts=attempt,
            )
        raise AssertionError("unreachable encoder retry state")

    def read_multi_turn_encoder(
        self, node_id: int, *, timeout: float = 0.6
    ) -> MultiTurnEncoderReading:
        """Read 0x30: single-turn absolute value plus signed turn carry."""

        frame = CanFrame(node_id, mks_command(node_id, 0x30))
        replies = self.request_many(frame, expected_code=0x30, timeout=timeout, collect_window=0.012)
        unique = {reply.data for reply in replies}
        if not replies:
            raise CanTimeout(f"no multi-turn encoder response from CAN ID 0x{node_id:03x}")
        if len(unique) > 1:
            raise CanCollision(
                f"CAN ID 0x{node_id:03x} has {len(unique)} distinct 0x30 encoder responders"
            )
        reply = replies[0]
        carry, value = decode_multi_turn_encoder(reply)
        return MultiTurnEncoderReading(
            node_id=node_id,
            carry=carry,
            value=value,
            raw_frame=reply,
            observed_at=time.time(),
        )

    def read_raw_encoder(self, node_id: int, *, timeout: float = 0.6) -> EncoderReading:
        """Read 0x35: cumulative encoder value unaffected by 0x92 zeroing."""

        frame = CanFrame(node_id, mks_command(node_id, 0x35))
        replies = self.request_many(frame, expected_code=0x35, timeout=timeout, collect_window=0.012)
        unique = {reply.data for reply in replies}
        if not replies:
            raise CanTimeout(f"no raw encoder response from CAN ID 0x{node_id:03x}")
        if len(unique) > 1:
            raise CanCollision(
                f"CAN ID 0x{node_id:03x} has {len(unique)} distinct 0x35 encoder responders"
            )
        reply = replies[0]
        return EncoderReading(
            node_id=node_id,
            axis=decode_raw_encoder(reply),
            raw_frame=reply,
            observed_at=time.time(),
        )

    def read_speed(
        self,
        node_id: int,
        *,
        timeout: float = 0.6,
        collect_window: float = 0.012,
    ) -> SpeedReading:
        """Read 0x32 real-time speed in signed RPM.

        The default collection window checks for duplicate CAN responders.
        A caller that has already qualified the node can set this to zero for
        a latest-oriented sample without blocking on duplicate collection.
        """

        frame = CanFrame(node_id, mks_command(node_id, 0x32))
        replies = self.request_many(
            frame,
            expected_code=0x32,
            timeout=timeout,
            collect_window=collect_window,
        )
        unique = {reply.data for reply in replies}
        if not replies:
            raise CanTimeout(f"no speed response from CAN ID 0x{node_id:03x}")
        if len(unique) > 1:
            raise CanCollision(
                f"CAN ID 0x{node_id:03x} has {len(unique)} distinct speed responders"
            )
        reply = replies[0]
        return SpeedReading(
            node_id=node_id,
            rpm=decode_speed(reply),
            raw_frame=reply,
            observed_at=time.time(),
        )

    def read_system_parameter(
        self,
        node_id: int,
        parameter_code: int,
        *,
        timeout: float = 0.25,
    ) -> int:
        """Read one unsigned driver parameter through the existing CAN owner.

        MKS system-parameter replies encode their value in one or two bytes.
        An all-0xFF payload denotes an unsupported parameter on older firmware.
        """

        frame = read_system_parameter_command(node_id, parameter_code)
        replies = self.request_many(
            frame,
            expected_code=parameter_code,
            timeout=timeout,
            collect_window=0.012,
        )
        if not replies:
            raise CanTimeout(
                f"no response reading system parameter 0x{parameter_code:02x} "
                f"from CAN ID 0x{node_id:03x}"
            )
        reply = replies[0]
        payload = reply.data[1:-1]
        if len(payload) not in {1, 2}:
            raise CanProtocolError(
                f"system parameter 0x{parameter_code:02x} response must contain one or two value bytes"
            )
        if all(value == 0xFF for value in payload):
            raise CanProtocolError(
                f"system parameter 0x{parameter_code:02x} is unsupported by the driver"
            )
        return int.from_bytes(payload, byteorder="big", signed=False)

    def read_subdivision(self, node_id: int, *, timeout: float = 0.25) -> int:
        """Read and validate the driver's active microstep subdivision."""

        subdivision = self.read_system_parameter(node_id, 0x84, timeout=timeout)
        if not 1 <= subdivision <= 256:
            raise CanProtocolError(
                f"driver returned an invalid subdivision for CAN ID 0x{node_id:03x}: {subdivision}"
            )
        return subdivision

    def read_enable(self, node_id: int, *, timeout: float = 0.6) -> bool:
        """Read 0x3A motor enable state without changing it."""

        frame = CanFrame(node_id, mks_command(node_id, 0x3A))
        replies = self.request_many(frame, expected_code=0x3A, timeout=timeout, collect_window=0.012)
        unique = {reply.data for reply in replies}
        if not replies:
            raise CanTimeout(f"no enable-status response from CAN ID 0x{node_id:03x}")
        if len(unique) > 1:
            raise CanCollision(
                f"CAN ID 0x{node_id:03x} has {len(unique)} distinct enable responders"
            )
        return decode_enable(replies[0])

    def read_angle_error(self, node_id: int, *, timeout: float = 0.6) -> float:
        frame = CanFrame(node_id, mks_command(node_id, 0x39))
        replies = self.request_many(frame, expected_code=0x39, timeout=timeout, collect_window=0.012)
        unique = {reply.data for reply in replies}
        if not replies:
            raise CanTimeout(f"no angle-error response from CAN ID 0x{node_id:03x}")
        if len(unique) > 1:
            raise CanCollision(
                f"CAN ID 0x{node_id:03x} has {len(unique)} distinct angle-error responders"
            )
        return decode_angle_error(replies[0]) * 360.0 / 51200.0

    def scan_encoder(self, node_id: int, *, timeout: float = 0.25) -> list[EncoderReading]:
        """Return every distinct encoder value observed for one node ID."""

        frame = CanFrame(node_id, mks_command(node_id, 0x31))
        replies = self.request_many(frame, expected_code=0x31, timeout=timeout, collect_window=max(0.012, timeout))
        seen: set[bytes] = set()
        readings: list[EncoderReading] = []
        for reply in replies:
            if reply.data in seen:
                continue
            seen.add(reply.data)
            readings.append(
                EncoderReading(
                    node_id=node_id,
                    axis=decode_encoder(reply),
                    raw_frame=reply,
                    observed_at=time.time(),
                )
            )
        return readings

    def move_relative(
        self,
        node_id: int,
        *,
        counts: int,
        speed_rpm: int = 30,
        acceleration: int = 32,
        timeout: float = 5.0,
        require_acknowledgement: bool = True,
    ) -> list[int]:
        """Move only after proving that the target ID is unambiguous.

        Pass ``require_acknowledgement=False`` for a drive configured not to
        acknowledge motion commands (0x8C); the caller must then verify motion
        from encoder readback.
        """

        # This read is an intentional safety interlock.  Two drivers sharing an
        # ID would both receive the motion frame.
        self.read_encoder(node_id, timeout=0.6)
        command = relative_motion_command(
            node_id,
            speed_rpm=speed_rpm,
            acceleration=acceleration,
            counts=counts,
        )
        if not require_acknowledgement:
            self.send(command)
            return []
        replies = self.request_many(command, expected_code=0xF4, timeout=timeout)
        statuses = [reply.data[1] for reply in replies if len(reply.data) >= 3]
        if not statuses:
            raise CanTimeout(f"no motion acknowledgement from CAN ID 0x{node_id:03x}")
        return statuses

    def stop(self, node_id: int, *, acceleration: int = 0) -> list[int]:
        command = stop_command(node_id, acceleration=acceleration)
        replies = self.request_many(command, expected_code=0xF4, timeout=1.0)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def set_speed(
        self,
        node_id: int,
        *,
        speed_rpm: int,
        clockwise: bool = False,
        acceleration: int = 64,
        timeout: float = 1.0,
    ) -> list[int]:
        """Run continuously at a signed direction and RPM using 0xF6."""

        command = speed_command(
            node_id,
            speed_rpm=speed_rpm,
            clockwise=clockwise,
            acceleration=acceleration,
        )
        replies = self.request_many(command, expected_code=0xF6, timeout=timeout)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def send_speed(
        self,
        node_id: int,
        *,
        speed_rpm: int,
        clockwise: bool = False,
        acceleration: int = 64,
        write_timeout: float = 1.0,
    ) -> None:
        """Send a continuous-speed command without waiting for its ACK.

        SERVO42D can emit a response with the same CAN ID as the next 0xF6
        command.  High-rate speed streams therefore use a one-way command and
        verify liveness through a separate 0x32 speed readback, matching the
        reference ESP32 implementation.
        """

        command = speed_command(
            node_id,
            speed_rpm=speed_rpm,
            clockwise=clockwise,
            acceleration=acceleration,
        )
        if self._current_receive_owner() is None:
            self._flush_input()
        self.send(command, timeout=write_timeout)

    def send_absolute_position(
        self,
        node_id: int,
        *,
        speed_rpm: int,
        acceleration: int,
        counts: int,
        write_timeout: float = 1.0,
    ) -> None:
        """Send one 0xF5 absolute target without waiting for its same-ID ACK.

        High-rate command streams must not synchronously consume 0xF5 ACKs:
        replies share the motor's CAN ID and can be mistaken for the following
        transaction. Callers should verify motion independently from encoder
        and speed readback. The caller is responsible for confirming that the
        motor's coordinate zero is valid and the target is mechanically safe.
        Preserve queued input here: the control loop demultiplexes 0xF5
        acknowledgements from an in-flight 0x32 speed response immediately
        after each write. Flushing on every setpoint would discard that
        telemetry before it can be read.
        """

        command = absolute_motion_command(
            node_id,
            speed_rpm=speed_rpm,
            acceleration=acceleration,
            counts=counts,
        )
        self.send(command, timeout=write_timeout)

    def enable(
        self, node_id: int, *, enabled: bool = True, timeout: float = 1.0
    ) -> list[int]:
        command = motor_enable_command(node_id, enabled=enabled)
        replies = self.request_many(command, expected_code=0xF3, timeout=timeout)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def set_current_position_zero(self, node_id: int) -> list[int]:
        command = set_current_position_zero_command(node_id)
        replies = self.request_many(command, expected_code=0x92, timeout=1.0)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def set_can_id(self, node_id: int, new_can_id: int) -> list[int]:
        """Persist a new CAN ID and return the driver's acknowledgement status."""

        command = set_can_id_command(node_id, new_can_id)
        replies = self.request_many(command, expected_code=0x8B, timeout=1.0)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def set_response_mode(
        self, node_id: int, *, acknowledge: bool, report_completion: bool
    ) -> list[int]:
        command = set_response_mode_command(
            node_id, acknowledge=acknowledge, report_completion=report_completion
        )
        replies = self.request_many(command, expected_code=0x8C, timeout=1.0)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def read_response_mode(self, node_id: int, *, timeout: float = 0.25) -> tuple[bool, bool]:
        """Return (acknowledge, report_completion) from the 0x8C parameter."""

        value = self.read_system_parameter(node_id, 0x8C, timeout=timeout)
        return bool(value >> 8), bool(value & 0xFF)

    def set_mode(self, node_id: int, mode: int = 5) -> list[int]:
        command = set_mode_command(node_id, mode=mode)
        replies = self.request_many(command, expected_code=0x82, timeout=1.0)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def _configure_serial(self) -> None:
        self._require_open()
        attrs = termios.tcgetattr(self._fd)
        baud = getattr(termios, f"B{self.serial_baud}", None)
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


def encoder_delta(before: EncoderReading, after: EncoderReading) -> int:
    if before.node_id != after.node_id:
        raise ValueError("encoder readings belong to different CAN IDs")
    return after.axis - before.axis


def counts_for_degrees(
    degrees: float, *, counts_per_revolution: int = DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
) -> int:
    return round(degrees * counts_per_revolution / 360.0)


def unique_readings(readings: Iterable[EncoderReading]) -> list[EncoderReading]:
    result: list[EncoderReading] = []
    seen: set[int] = set()
    for reading in readings:
        if reading.axis not in seen:
            seen.add(reading.axis)
            result.append(reading)
    return result
