from __future__ import annotations

import queue
import threading
import time

import pytest

from gimbalctl.encoder_feedback import EncoderFeedback
from gimbalctl.gimbal_can import (
    CanFrame,
    CanProtocolError,
    CanReceiveOwnershipError,
    CanTimeout,
    GimbalCanError,
    auto_return_command,
    decode_auto_return_status,
    decode_raw_encoder,
    mks_command,
)


def _reply(node_id: int, code: int, body: bytes = b"") -> CanFrame:
    payload = bytes((code,)) + body
    return CanFrame(node_id, payload + bytes(((node_id + sum(payload)) & 0xFF,)))


def _encoder_reply(node_id: int, counts: int) -> CanFrame:
    return _reply(node_id, 0x35, counts.to_bytes(6, byteorder="big", signed=True))


class FakeCanBus:
    """In-memory transport with one receive owner and deterministic responses."""

    def __init__(self) -> None:
        self.frames: queue.Queue[CanFrame] = queue.Queue()
        self.sent: list[CanFrame] = []
        self.owner: object | None = None
        self.respond_to_poll = True
        self.auto_return_status = 1
        self.drop_auto_return_ack = False
        self.drop_disable_ack = False
        self.lock = threading.Lock()

    def claim_receive_owner(self, owner: object) -> None:
        with self.lock:
            if self.owner is not None:
                raise CanReceiveOwnershipError("already claimed")
            self.owner = owner

    def release_receive_owner(self, owner: object) -> None:
        with self.lock:
            if self.owner is not owner:
                raise CanReceiveOwnershipError("wrong owner")
            self.owner = None

    def send(self, frame: CanFrame, *, timeout: float = 1.0) -> None:
        del timeout
        self.sent.append(frame)
        code = frame.data[0]
        if code == 0x35 and self.respond_to_poll:
            self.frames.put(_encoder_reply(frame.arbitration_id, len(self.sent) * 10))
        elif code == 0x01:
            period_ms = int.from_bytes(frame.data[2:4], "big")
            if self.drop_auto_return_ack and period_ms > 0:
                return
            if self.drop_disable_ack and period_ms == 0:
                return
            response = bytes((0x01, frame.data[1], self.auto_return_status))
            self.frames.put(_reply(frame.arbitration_id, 0x01, response[1:]))
        elif code == 0x32:
            self.frames.put(_reply(frame.arbitration_id, 0x32, bytes.fromhex("00 00")))
        elif code == 0x31:
            self.frames.put(_reply(frame.arbitration_id, 0x31, bytes(6)))
        else:
            self.frames.put(_reply(frame.arbitration_id, code, b"\x01"))

    def receive(self, timeout: float, *, owner: object | None = None) -> CanFrame | None:
        if owner is not self.owner:
            raise CanReceiveOwnershipError("only receive owner can read")
        try:
            return self.frames.get(timeout=timeout)
        except queue.Empty:
            return None


def _wait_for(predicate, timeout: float = 0.5) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.002)
    assert predicate(), "condition did not become true before deadline"


def test_auto_return_command_and_ack_protocol() -> None:
    command = auto_return_command(1, 0x35, 20)
    assert command == CanFrame(1, bytes.fromhex("01 35 00 14 4B"))
    assert auto_return_command(2, 0x35, 0).data == bytes.fromhex("01 35 00 00 38")
    assert decode_auto_return_status(_reply(1, 0x01, bytes.fromhex("35 01")), expected_code=0x35)
    assert not decode_auto_return_status(_reply(1, 0x01, bytes.fromhex("35 00")), expected_code=0x35)
    with pytest.raises(ValueError, match="period_ms"):
        auto_return_command(1, 0x35, 65_536)


def test_polling_tracks_latest_samples_rate_and_backpressure() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, ring_capacity=2, receive_timeout=0.005)
    feedback.start()
    try:
        first = feedback.request_poll(1)
        assert first is not None
        assert feedback.request_poll(1) is None
        _wait_for(lambda: feedback.latest(1) is not None)
        first_sample = feedback.latest(1)
        assert first_sample is not None
        assert first_sample.source == "poll"
        assert first_sample.request_sequence == first.request_sequence

        second = feedback.request_poll(1)
        assert second is not None
        _wait_for(lambda: feedback.latest(1).sequence == 2)
        third = feedback.request_poll(1)
        assert third is not None
        _wait_for(lambda: feedback.latest(1).sequence == 3)

        retained = feedback.samples(1)
        assert [sample.sequence for sample in retained] == [2, 3]
        assert retained[-1].period_seconds is not None
        metrics = feedback.metrics().axes[1]
        assert metrics.sample_count == 3
        assert metrics.latest_sequence == 3
        assert metrics.latest_age_seconds is not None
        assert metrics.mean_period_seconds is not None
        assert metrics.measured_rate_hz is not None
        assert metrics.poll_requests == 3
        assert metrics.poll_responses == 3
        assert metrics.backpressure_events == 1
        assert metrics.ring_overwrites == 1
    finally:
        feedback.close()


def test_timed_out_poll_is_quarantined_against_late_response() -> None:
    bus = FakeCanBus()
    bus.respond_to_poll = False
    feedback = EncoderFeedback(
        bus,
        axis_to_node={1: 1},
        receive_timeout=0.003,
        poll_response_timeout=0.02,
    )
    feedback.start()
    try:
        assert feedback.request_poll(1) is not None
        _wait_for(lambda: feedback.metrics().axes[1].poll_timeouts == 1)
        assert feedback.request_poll(1) is None

        bus.frames.put(_encoder_reply(1, 123))
        _wait_for(lambda: feedback.latest(1) is not None)
        assert feedback.latest(1).source == "late_poll_response"
        assert feedback.metrics().axes[1].late_poll_responses == 1
    finally:
        feedback.close()


def test_dispatcher_rejects_corrupt_encoder_frames_and_counts_them() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.003)
    feedback.start()
    try:
        valid = _encoder_reply(1, 123)
        invalid = CanFrame(1, valid.data[:-1] + bytes((valid.data[-1] ^ 0x01,)))
        bus.frames.put(invalid)
        _wait_for(lambda: feedback.metrics().receive.invalid_frames == 1)
        assert feedback.latest(1) is None
        with pytest.raises(CanProtocolError, match="checksum mismatch"):
            decode_raw_encoder(invalid)
    finally:
        feedback.close()


def test_auto_return_is_acknowledged_and_disabled_during_close() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.005)
    feedback.start()
    feedback.configure_auto_return(1, period_ms=20)
    assert bus.sent[-1] == auto_return_command(1, 0x35, 20)
    bus.frames.put(_encoder_reply(1, 0x1234))
    _wait_for(lambda: feedback.latest(1) is not None)
    sample = feedback.latest(1)
    assert sample is not None
    assert sample.source == "auto_return"
    assert sample.raw_counts == 0x1234
    assert feedback.metrics().axes[1].auto_return_period_ms == 20

    feedback.close()
    assert bus.sent[-1] == auto_return_command(1, 0x35, 0)
    assert bus.owner is None


def test_auto_return_rejection_restores_state_and_timeout_still_disables_on_cleanup() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(
        bus,
        axis_to_node={1: 1},
        receive_timeout=0.003,
    )
    feedback.start()
    bus.auto_return_status = 0
    with pytest.raises(GimbalCanError, match="rejected"):
        feedback.configure_auto_return(1, period_ms=25, timeout=0.1)
    bus.auto_return_status = 1
    bus.drop_auto_return_ack = True
    with pytest.raises(CanTimeout, match="no CAN response"):
        feedback.configure_auto_return(1, period_ms=25, timeout=0.02)
    assert feedback.metrics().axes[1].auto_return_period_ms == 25
    bus.drop_auto_return_ack = False
    feedback.configure_auto_return(1, period_ms=25)
    feedback.close()
    assert bus.sent[-1] == auto_return_command(1, 0x35, 0)


def test_unconfirmed_disable_keeps_rx_owned_and_can_be_retried() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.003)
    feedback.start()
    feedback.configure_auto_return(1, period_ms=20)
    bus.drop_disable_ack = True
    with pytest.raises(GimbalCanError, match="RX ownership remains active"):
        feedback.close()
    assert feedback.running
    assert bus.owner is feedback.dispatcher
    bus.drop_disable_ack = False
    feedback.close()
    assert not feedback.running
    assert bus.owner is None


def test_sync_request_api_routes_through_dispatcher_and_preserves_readback_api() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.005)
    feedback.start()
    try:
        requested_at = feedback.dispatcher.start_readback(
            1, expected_code=0x32, write_timeout=0.02
        )
        assert requested_at > 0
        _wait_for(lambda: feedback.dispatcher.poll_speed_readback(1) is not None)

        reply = feedback.dispatcher.request_many(
            CanFrame(1, mks_command(1, 0x3A)), expected_code=0x3A, timeout=0.1
        )
        assert reply[0].data[0] == 0x3A
    finally:
        feedback.close()


def test_only_one_receive_owner_can_read_and_sync_bus_api_routes_to_it(monkeypatch) -> None:
    from gimbalctl.gimbal_can import SlcanBus

    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 7
    sent: list[CanFrame] = []
    received: queue.Queue[CanFrame] = queue.Queue()

    def send(frame: CanFrame, *, timeout: float = 1.0) -> None:
        del timeout
        sent.append(frame)
        if frame.data[0] == 0x32:
            received.put(_reply(frame.arbitration_id, 0x32, bytes.fromhex("00 00")))
        elif frame.data[0] == 0x31:
            received.put(_reply(frame.arbitration_id, 0x31, bytes(6)))

    def receive(timeout: float, *, owner: object | None = None) -> CanFrame | None:
        bus._require_receive_owner(owner)
        try:
            return received.get(timeout=timeout)
        except queue.Empty:
            return None

    monkeypatch.setattr(bus, "send", send)
    monkeypatch.setattr(bus, "receive", receive)
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.005)
    feedback.start()
    try:
        with pytest.raises(CanReceiveOwnershipError, match="owned by the asynchronous"):
            bus.receive(0)

        bus.start_speed_readback(1, write_timeout=0.02)
        speed_readback = None
        deadline = time.monotonic() + 0.1
        while speed_readback is None and time.monotonic() < deadline:
            speed_readback = bus.poll_speed_readback(1)
            time.sleep(0.001)
        assert speed_readback is not None and speed_readback.rpm == 0

        bus.start_encoder_readback(1, write_timeout=0.02)
        encoder_readback = None
        deadline = time.monotonic() + 0.1
        while encoder_readback is None and time.monotonic() < deadline:
            encoder_readback = bus.poll_encoder_readback(1)
            time.sleep(0.001)
        assert encoder_readback is not None and encoder_readback.axis == 0

        speed = bus.read_speed(1, timeout=0.1, collect_window=0)
        assert speed.rpm == 0
        assert sent[-1].data[0] == 0x32
        with pytest.raises(GimbalCanError, match="reserved for an unsequenced telemetry stream"):
            bus.read_raw_encoder(1, timeout=0.1)
        encoder = bus.read_encoder(1, timeout=0.1)
        assert encoder.axis == 0
        assert sent[-1].data[0] == 0x31
    finally:
        feedback.close()
        bus._rx_owner = None
        bus._fd = None
