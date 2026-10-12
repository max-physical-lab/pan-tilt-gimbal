from __future__ import annotations

import os
import pty
import time

import pytest

from gimbalctl.can.bus import SlcanBus, find_canable_channel
from gimbalctl.can.codec import (
    absolute_motion_command,
    counts_for_degrees,
    decode_angle_error,
    decode_enable,
    decode_encoder,
    decode_multi_turn_encoder,
    decode_raw_encoder,
    decode_speed,
    encode_slcan,
    mks_command,
    motor_enable_command,
    parse_slcan,
    read_system_parameter_command,
    relative_motion_command,
    set_can_id_command,
    set_current_position_zero_command,
    set_mode_command,
    speed_command,
)
from gimbalctl.can.errors import CanProtocolError, GimbalCanError
from gimbalctl.can.frames import CAN_BITRATE_COMMANDS, CanFrame


def test_canable_discovery_never_falls_back_to_generic_tty(monkeypatch) -> None:
    monkeypatch.delenv("GIMBAL_CAN_CHANNEL", raising=False)
    monkeypatch.setattr("gimbalctl.can.bus.os.path.exists", lambda path: path == "/dev/ttyACM0")
    monkeypatch.setattr("gimbalctl.can.bus.glob.glob", lambda _pattern: [])

    with pytest.raises(RuntimeError, match="refusing generic /dev/ttyACM0 fallback"):
        find_canable_channel()


def test_canable_discovery_honors_explicit_stable_channel(monkeypatch) -> None:
    configured = "/dev/serial/by-id/usb-Openlight_Labs_CANable2-if00"
    monkeypatch.setenv("GIMBAL_CAN_CHANNEL", configured)
    monkeypatch.setattr("gimbalctl.can.bus.os.path.exists", lambda path: path == configured)

    assert find_canable_channel() == configured


def test_slcan_send_timeout_includes_waiting_for_tx_lock(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    monkeypatch.setattr(bus, "_require_open", lambda: None)
    assert bus._tx_lock.acquire(timeout=0.1)
    started_at = time.monotonic()
    try:
        with pytest.raises(TimeoutError, match="transmit lock"):
            bus.send(CanFrame(1, b"\x35\0\0\0\0\0\0\0"), timeout=0.02)
    finally:
        bus._tx_lock.release()
    assert time.monotonic() - started_at < 0.2


def test_slcan_send_does_not_write_after_absolute_deadline(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 17
    monkeypatch.setattr(bus, "_require_open", lambda: None)
    monkeypatch.setattr(
        "gimbalctl.can.bus_io.select.select",
        lambda _read, write, _error, _timeout: ([], write, []),
    )
    writes: list[bytes] = []
    monkeypatch.setattr("gimbalctl.can.bus.os.write", lambda _fd, payload: writes.append(bytes(payload)) or len(payload))

    with pytest.raises(TimeoutError, match="deadline expired"):
        bus.send(
            CanFrame(1, b"\x35\0\0\0\0\0\0\0"),
            timeout=0.1,
            deadline_monotonic=time.monotonic() - 0.001,
        )
    assert writes == []


def test_slcan_rechecks_shared_deadline_after_tx_lock_and_select(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 17
    monkeypatch.setattr(bus, "_require_open", lambda: None)
    assert bus._tx_lock.acquire(timeout=0.1)
    writes: list[bytes] = []
    monkeypatch.setattr("gimbalctl.can.bus.os.write", lambda _fd, payload: writes.append(bytes(payload)) or len(payload))
    started_at = time.monotonic()
    try:
        with pytest.raises(TimeoutError, match="transmit lock"):
            bus.send(
                CanFrame(1, b"\x35\0\0\0\0\0\0\0"),
                timeout=0.1,
                deadline_monotonic=started_at + 0.01,
            )
    finally:
        bus._tx_lock.release()
    assert time.monotonic() - started_at < 0.2
    assert writes == []

    deadline = time.monotonic() + 0.01

    def select_after_deadline(_read, write, _error, _timeout):
        time.sleep(max(0.0, deadline - time.monotonic()) + 0.002)
        return [], write, []

    monkeypatch.setattr("gimbalctl.can.bus_io.select.select", select_after_deadline)
    with pytest.raises(TimeoutError, match="timed out"):
        bus.send(
            CanFrame(1, b"\x35\0\0\0\0\0\0\0"),
            timeout=0.1,
            deadline_monotonic=deadline,
        )
    assert writes == []


def test_slcan_clients_take_exclusive_lock_before_tty_configuration(monkeypatch) -> None:
    master_fd, slave_fd = pty.openpty()
    channel = os.ttyname(slave_fd)
    configured: list[tuple[int, str]] = []
    monkeypatch.setattr(SlcanBus, "_claim_exclusive", lambda self: setattr(self, "_exclusive_claimed", True))
    monkeypatch.setattr(SlcanBus, "_configure_serial", lambda _self: None)
    monkeypatch.setattr(SlcanBus, "_flush_input", lambda _self: None)
    monkeypatch.setattr(
        SlcanBus,
        "_slcan_command",
        lambda self, command: configured.append((id(self), command)),
    )
    first = SlcanBus(channel)
    second = SlcanBus(channel)
    try:
        first.__enter__()
        first_commands = [command for owner, command in configured if owner == id(first)]
        assert first_commands == ["C", CAN_BITRATE_COMMANDS[first.can_bitrate], "O", "V", "F"]

        with pytest.raises(GimbalCanError, match="locked by another gimbal process"):
            second.__enter__()
        assert second._fd is None
        assert not [command for owner, command in configured if owner == id(second)]
    finally:
        first.close()
        second.close()
        os.close(master_fd)
        os.close(slave_fd)


def test_failed_tty_exclusive_claim_never_sends_slcan_commands(monkeypatch) -> None:
    master_fd, slave_fd = pty.openpty()
    commands: list[str] = []

    def fail_claim(_self: SlcanBus) -> None:
        raise GimbalCanError("tty owner conflict")

    monkeypatch.setattr(SlcanBus, "_claim_exclusive", fail_claim)
    monkeypatch.setattr(SlcanBus, "_slcan_command", lambda _self, command: commands.append(command))
    bus = SlcanBus(os.ttyname(slave_fd))
    try:
        with pytest.raises(GimbalCanError, match="tty owner conflict"):
            bus.__enter__()
        assert bus._fd is None
        assert commands == []
    finally:
        bus.close()
        os.close(master_fd)
        os.close(slave_fd)


def test_nonblocking_receive_retries_eagain(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 17
    reads = iter(["eagain", b"t00123132\r"])

    monkeypatch.setattr("gimbalctl.can.bus_io.select.select", lambda *_args: ([17], [], []))
    def fake_read(*_args):
        value = next(reads)
        if value == "eagain":
            raise BlockingIOError()
        return value

    monkeypatch.setattr("gimbalctl.can.bus.os.read", fake_read)

    frame = bus.receive(timeout=0.05)

    assert frame == CanFrame(0x001, bytes.fromhex("31 32"))


def test_zero_timeout_receive_polls_buffered_can_frame(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 17
    monkeypatch.setattr("gimbalctl.can.bus_io.select.select", lambda *_args: ([17], [], []))
    monkeypatch.setattr(
        "gimbalctl.can.bus.os.read",
        lambda *_args: b"t001432FFF628\r",
    )

    frame = bus.receive(timeout=0.0)

    assert frame == CanFrame(0x01, bytes.fromhex("32 FFF6 28"))


def test_zero_timeout_receive_returns_on_spurious_readiness(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 17
    monkeypatch.setattr("gimbalctl.can.bus_io.select.select", lambda *_args: ([17], [], []))

    def no_data(_fd, _size):
        raise BlockingIOError()

    monkeypatch.setattr("gimbalctl.can.bus.os.read", no_data)

    assert bus.receive(timeout=0.0) is None


def test_mks_checksum_and_encoder_request_match_manual_example() -> None:
    assert mks_command(0x01, 0x31) == bytes.fromhex("31 32")
    assert encode_slcan(CanFrame(0x01, bytes.fromhex("31 32"))) == b"t00123132\r"


def test_read_system_parameter_command_uses_vendor_read_opcode_and_checksum() -> None:
    assert read_system_parameter_command(0x01, 0x84) == CanFrame(
        0x01,
        bytes.fromhex("00 84 85"),
    )


@pytest.mark.parametrize(
    ("response", "expected"),
    [
        (bytes.fromhex("84 0C 92"), 12),
        (bytes.fromhex("84 00 0C 91"), 12),
    ],
)
def test_read_subdivision_accepts_one_or_two_byte_parameter_values(
    monkeypatch: pytest.MonkeyPatch,
    response: bytes,
    expected: int,
) -> None:
    bus = SlcanBus(channel="/dev/fake")
    calls: list[tuple[CanFrame, int]] = []

    def request_many(frame, *, expected_code, timeout, collect_window):
        calls.append((frame, expected_code))
        return [CanFrame(frame.arbitration_id, response)]

    monkeypatch.setattr(bus, "request_many", request_many)

    assert bus.read_subdivision(0x01) == expected
    assert calls == [(CanFrame(0x01, bytes.fromhex("00 84 85")), 0x84)]


def test_read_subdivision_rejects_unsupported_or_out_of_range_values(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    responses = iter(
        [
            CanFrame(0x01, bytes.fromhex("84 FF FF 83")),
            CanFrame(0x01, bytes.fromhex("84 00 00 85")),
        ]
    )
    monkeypatch.setattr(
        bus,
        "request_many",
        lambda *_args, **_kwargs: [next(responses)],
    )

    with pytest.raises(CanProtocolError, match="unsupported"):
        bus.read_subdivision(0x01)
    with pytest.raises(CanProtocolError, match="invalid subdivision"):
        bus.read_subdivision(0x01)


def test_parse_and_decode_encoder_addition_response() -> None:
    frame = parse_slcan(b"t001831000000000B9BD8\r")
    assert frame == CanFrame(0x01, bytes.fromhex("31 000000000B9B D8"))
    assert decode_encoder(frame) == 0x0B9B


def test_position_encoder_read_can_retry_one_missing_reply(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    replies = [[], [CanFrame(0x01, bytes.fromhex("31 000000000B9B D8"))]]
    calls = []

    def request_many(frame, *, expected_code, timeout, collect_window):
        calls.append((frame, expected_code, timeout, collect_window))
        return replies.pop(0)

    monkeypatch.setattr(bus, "request_many", request_many)

    reading = bus.read_encoder(0x01, timeout=0.25, retry_timeouts=1)

    assert reading.axis == 0x0B9B
    assert reading.request_attempts == 2
    assert len(calls) == 2
    assert all(call[1:] == (0x31, 0.25, 0.012) for call in calls)


def test_position_encoder_read_retry_is_bounded_and_opt_in(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    calls = []

    def no_reply(frame, *, expected_code, timeout, collect_window):
        calls.append(frame)
        return []

    monkeypatch.setattr(bus, "request_many", no_reply)

    with pytest.raises(GimbalCanError, match="no encoder response from CAN ID 0x001"):
        bus.read_encoder(0x01, timeout=0.25)
    assert len(calls) == 1

    calls.clear()
    with pytest.raises(GimbalCanError, match="no encoder response from CAN ID 0x001"):
        bus.read_encoder(0x01, timeout=0.25, retry_timeouts=1)
    assert len(calls) == 2


@pytest.mark.parametrize("retry_timeouts", [-1, True, 1.5])
def test_encoder_read_rejects_invalid_retry_count(retry_timeouts) -> None:
    bus = SlcanBus(channel="/dev/fake")

    with pytest.raises(ValueError, match="non-negative integer"):
        bus.read_encoder(0x01, retry_timeouts=retry_timeouts)


def test_negative_encoder_response_is_signed() -> None:
    frame = CanFrame(0x01, bytes.fromhex("31 FFFFFFFFFFD2 FF"))
    assert decode_encoder(frame) == -0x2E


def test_angle_error_response_is_decoded_in_encoder_units() -> None:
    frame = CanFrame(0x01, bytes.fromhex("39 00 00 38 00 72"))
    assert decode_angle_error(frame) == 0x3800


def test_multi_turn_encoder_exposes_absolute_value_and_carry() -> None:
    frame = CanFrame(0x01, bytes.fromhex("30 00000002 1234 79"))
    assert decode_multi_turn_encoder(frame) == (2, 0x1234)


def test_raw_encoder_and_speed_are_decoded_from_manual_formats() -> None:
    raw = CanFrame(0x01, bytes.fromhex("35 000000000001 37"))
    speed = CanFrame(0x01, bytes.fromhex("32 FFF6 28"))
    assert decode_raw_encoder(raw) == 1
    assert decode_speed(speed) == -10


def test_speed_read_can_skip_duplicate_collection_after_node_qualification(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    calls = []

    def read_reply(frame, *, expected_code, timeout, collect_window):
        calls.append((frame, expected_code, timeout, collect_window))
        return [CanFrame(frame.arbitration_id, bytes.fromhex("32 FFF6 28"))]

    monkeypatch.setattr(bus, "request_many", read_reply)

    default_reading = bus.read_speed(0x01, timeout=0.25)
    fast_reading = bus.read_speed(0x01, timeout=0.05, collect_window=0.0)

    assert default_reading.rpm == -10
    assert fast_reading.rpm == -10
    assert [call[1:] for call in calls] == [
        (0x32, 0.25, 0.012),
        (0x32, 0.05, 0.0),
    ]


def test_asynchronous_speed_feedback_polls_without_waiting(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    sent = []
    replies = iter([None, CanFrame(0x01, bytes.fromhex("32 FFF6 28"))])
    monkeypatch.setattr(bus, "_flush_input", lambda: None)
    monkeypatch.setattr(bus, "send", lambda frame, *, timeout: sent.append((frame, timeout)))
    monkeypatch.setattr(bus, "receive", lambda timeout: next(replies))

    requested_at = bus.start_speed_readback(0x01, write_timeout=0.02)

    assert requested_at > 0
    assert sent == [(CanFrame(0x01, bytes.fromhex("32 33")), 0.02)]
    assert bus.poll_speed_readback(0x01) is None
    response = bus.poll_speed_readback(0x01)
    assert response is not None
    assert response.rpm == -10


def test_asynchronous_encoder_feedback_polls_without_waiting(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    sent = []
    replies = iter([
        CanFrame(0x01, bytes.fromhex("F5 00")),
        CanFrame(0x01, bytes.fromhex("31 000000000B9B D8")),
    ])
    monkeypatch.setattr(bus, "_flush_input", lambda: None)
    monkeypatch.setattr(bus, "send", lambda frame, *, timeout: sent.append((frame, timeout)))
    monkeypatch.setattr(bus, "receive", lambda timeout: next(replies, None))

    requested_at = bus.start_encoder_readback(0x01, write_timeout=0.02)

    assert requested_at > 0
    assert sent == [(CanFrame(0x01, bytes.fromhex("31 32")), 0.02)]
    response = bus.poll_encoder_readback(0x01)
    assert response is not None
    assert response.axis == 0x0B9B


def test_speed_enable_and_zero_commands_match_checksum_rule() -> None:
    assert speed_command(0x01, speed_rpm=0x140, acceleration=2).data == bytes.fromhex("F6 01 40 02 3A")
    assert speed_command(0x01, speed_rpm=0x140, clockwise=True, acceleration=2).data == bytes.fromhex("F6 81 40 02 BA")
    assert speed_command(0x01, speed_rpm=3000, acceleration=64).data == bytes.fromhex("F6 0B B8 40 FA")
    assert motor_enable_command(0x01, enabled=True).data == bytes.fromhex("F3 01 F5")
    assert set_current_position_zero_command(0x01).data == bytes.fromhex("92 93")


def test_send_speed_is_one_way_and_does_not_wait_for_f6_ack(monkeypatch) -> None:
    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 17
    flushed: list[bool] = []
    sent: list[CanFrame] = []
    monkeypatch.setattr(bus, "_flush_input", lambda: flushed.append(True))
    write_timeouts: list[float] = []
    monkeypatch.setattr(bus, "send", lambda frame, *, timeout: (sent.append(frame), write_timeouts.append(timeout)))

    bus.send_speed(0x01, speed_rpm=3000, acceleration=64)

    assert flushed == [True]
    assert sent == [CanFrame(0x01, bytes.fromhex("F6 0B B8 40 FA"))]
    assert write_timeouts == [1.0]


def test_send_absolute_position_preserves_inflight_speed_readback(
    monkeypatch,
) -> None:
    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 17
    flushed: list[bool] = []
    sent: list[CanFrame] = []

    def flush_input() -> None:
        flushed.append(True)
        bus._rx.clear()

    monkeypatch.setattr(bus, "_flush_input", flush_input)
    write_timeouts: list[float] = []
    monkeypatch.setattr(
        bus,
        "send",
        lambda frame, *, timeout: (sent.append(frame), write_timeouts.append(timeout)),
    )
    bus._rx.extend(b"t0012F500\rt001432FFF628\r")

    bus.send_absolute_position(
        0x01, speed_rpm=600, acceleration=2, counts=-0x4000, write_timeout=0.02
    )

    assert flushed == []
    assert sent == [CanFrame(0x01, bytes.fromhex("F5 02 58 02 FF C0 00 11"))]
    assert write_timeouts == [0.02]
    speed = bus.poll_speed_readback(0x01)
    assert speed is not None
    assert speed.rpm == -10


def test_enable_status_and_disable_command_match_manual() -> None:
    enabled = CanFrame(0x01, bytes.fromhex("3A 01 3C"))
    disabled = CanFrame(0x01, bytes.fromhex("3A 00 3B"))
    assert decode_enable(enabled) is True
    assert decode_enable(disabled) is False
    assert motor_enable_command(0x01, enabled=False).data == bytes.fromhex("F3 00 F4")


def test_relative_motion_command_is_signed_24_bit_and_checksummed() -> None:
    frame = relative_motion_command(0x01, speed_rpm=600, acceleration=2, counts=0x4000)
    assert frame.data == bytes.fromhex("F4 02 58 02 00 40 00 91")
    negative = relative_motion_command(0x01, speed_rpm=600, acceleration=2, counts=-0x4000)
    # The manual's worked negative example prints 0x09, but that does not
    # satisfy its own checksum rule; the arithmetic checksum is 0x10.
    assert negative.data == bytes.fromhex("F4 02 58 02 FF C0 00 10")


def test_absolute_motion_command_encodes_positive_and_negative_targets() -> None:
    positive = absolute_motion_command(
        0x01, speed_rpm=600, acceleration=2, counts=0x4000
    )
    negative = absolute_motion_command(
        0x01, speed_rpm=600, acceleration=2, counts=-0x4000
    )

    assert positive == CanFrame(0x01, bytes.fromhex("F5 02 58 02 00 40 00 92"))
    assert negative == CanFrame(0x01, bytes.fromhex("F5 02 58 02 FF C0 00 11"))


@pytest.mark.parametrize(
    ("kwargs", "message"),
    [
        ({"speed_rpm": 3001, "acceleration": 2, "counts": 0}, "speed_rpm"),
        ({"speed_rpm": 1, "acceleration": 256, "counts": 0}, "acceleration"),
        ({"speed_rpm": 1, "acceleration": 2, "counts": -(1 << 23)}, "counts"),
        ({"speed_rpm": 1, "acceleration": 2, "counts": 1 << 23}, "counts"),
    ],
)
def test_absolute_motion_command_rejects_out_of_range_values(
    kwargs: dict[str, int], message: str
) -> None:
    with pytest.raises(ValueError, match=message):
        absolute_motion_command(0x01, **kwargs)


def test_set_id_is_a_builder_only() -> None:
    frame = set_can_id_command(0x01, 0x02)
    assert frame.arbitration_id == 0x01
    assert frame.data == bytes.fromhex("8B 00 02 8E")


def test_serial_closed_loop_mode_command() -> None:
    frame = set_mode_command(0x01, mode=5)
    assert frame.data == bytes.fromhex("82 05 88")


def test_parser_rejects_bad_dlc() -> None:
    with pytest.raises(CanProtocolError, match="DLC"):
        parse_slcan("t001231\r")


def test_counts_for_degrees() -> None:
    assert counts_for_degrees(90) == 0x1000
    assert counts_for_degrees(-1) == -46


def test_response_mode_command_encodes_acknowledgement_flags() -> None:
    from gimbalctl.can.codec import set_response_mode_command

    assert set_response_mode_command(1, acknowledge=False, report_completion=False).data == bytes([0x8C, 0, 0, 0x8D])
    assert set_response_mode_command(2, acknowledge=True, report_completion=True).data == bytes([0x8C, 1, 1, 0x90])
    with pytest.raises(ValueError):
        set_response_mode_command(1, acknowledge=False, report_completion=True)


def test_read_response_mode_decodes_both_flag_bytes(monkeypatch) -> None:
    bus = SlcanBus("/dev/null")
    monkeypatch.setattr(bus, "read_system_parameter", lambda node_id, code, timeout=0.25: 0x0100)
    assert bus.read_response_mode(1) == (True, False)
    monkeypatch.setattr(bus, "read_system_parameter", lambda node_id, code, timeout=0.25: 0x0000)
    assert bus.read_response_mode(1) == (False, False)


def test_unacknowledged_relative_move_sends_once_without_waiting(monkeypatch) -> None:
    bus = SlcanBus("/dev/null")
    sent = []
    monkeypatch.setattr(bus, "read_encoder", lambda node_id, timeout=0.6: None)
    monkeypatch.setattr(bus, "send", lambda frame, **_: sent.append(frame))
    monkeypatch.setattr(bus, "request_many", lambda *a, **k: pytest.fail("must not wait for an ACK"))
    assert bus.move_relative(1, counts=100, require_acknowledgement=False) == []
    assert len(sent) == 1 and sent[0].data[0] == 0xF4
