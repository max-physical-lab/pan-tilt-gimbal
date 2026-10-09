"""MKS SERVO42D CAN codec: checksums, SLCAN encoding, command builders, reply decoders and encoder arithmetic."""

from __future__ import annotations

from gimbalctl.can.errors import CanProtocolError
from gimbalctl.can.frames import AutoReturnAckStatus, CanFrame, DEFAULT_ENCODER_COUNTS_PER_REVOLUTION, EncoderReading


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


def encoder_delta(before: EncoderReading, after: EncoderReading) -> int:
    if before.node_id != after.node_id:
        raise ValueError("encoder readings belong to different CAN IDs")
    return after.axis - before.axis


def counts_for_degrees(
    degrees: float, *, counts_per_revolution: int = DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
) -> int:
    return round(degrees * counts_per_revolution / 360.0)
