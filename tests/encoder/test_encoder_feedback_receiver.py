"""Tests for receive ownership, synchronization, and multi-owner arbitration."""

from __future__ import annotations

import queue
import threading
import time

import pytest
from encoder.encoder_feedback_support import FakeCanBus, _reply, _wait_for
from gimbalctl.can import bus_io
from gimbalctl.can.codec import encode_slcan, mks_command
from gimbalctl.can.errors import CanReceiveOwnershipError, GimbalCanError
from gimbalctl.can.frames import CanFrame
from gimbalctl.encoder.feedback import EncoderFeedback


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
    from gimbalctl.can.bus import SlcanBus

    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 7
    sent: list[CanFrame] = []
    received: queue.Queue[CanFrame] = queue.Queue()

    def send(
        frame: CanFrame,
        *,
        timeout: float = 1.0,
        deadline_monotonic: float | None = None,
    ) -> None:
        del timeout, deadline_monotonic
        sent.append(frame)
        if frame.data[0] == 0x01:
            received.put(_reply(frame.arbitration_id, 0x01, bytes((frame.data[1], 1))))
        elif frame.data[0] == 0x32:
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


@pytest.mark.parametrize("mutation", ["claim", "release"])
def test_slcan_owner_mutation_waits_for_inflight_receive(monkeypatch, mutation: str) -> None:
    from gimbalctl.can import bus as gimbal_can
    from gimbalctl.can.bus import SlcanBus

    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 7
    owner = object()
    if mutation == "release":
        bus.claim_receive_owner(owner)

    select_entered = threading.Event()
    allow_read = threading.Event()
    mutation_started = threading.Event()
    mutation_finished = threading.Event()
    result: list[CanFrame | None] = []
    frame = _reply(1, 0x31, bytes(6))

    def blocking_select(read_fds, write_fds, error_fds, timeout):
        del write_fds, error_fds, timeout
        assert read_fds == [7]
        select_entered.set()
        if not allow_read.wait(1):
            raise AssertionError("test did not release the simulated SLCAN read")
        return [7], [], []

    monkeypatch.setattr(bus_io.select, "select", blocking_select)
    monkeypatch.setattr(gimbal_can.os, "read", lambda _fd, _size: encode_slcan(frame))

    receiver = threading.Thread(
        target=lambda: result.append(bus.receive(0.5, owner=owner if mutation == "release" else None))
    )
    receiver.start()
    assert select_entered.wait(0.5)

    def mutate_owner() -> None:
        mutation_started.set()
        if mutation == "claim":
            bus.claim_receive_owner(owner)
        else:
            bus.release_receive_owner(owner)
        mutation_finished.set()

    mutator = threading.Thread(target=mutate_owner)
    mutator.start()
    assert mutation_started.wait(0.5)
    time.sleep(0.01)
    assert not mutation_finished.is_set()

    allow_read.set()
    receiver.join(timeout=0.5)
    mutator.join(timeout=0.5)
    assert not receiver.is_alive()
    assert not mutator.is_alive()
    assert result == [frame]
    assert mutation_finished.is_set()
    if mutation == "claim":
        assert bus._current_receive_owner() is owner
    else:
        assert bus._current_receive_owner() is None
