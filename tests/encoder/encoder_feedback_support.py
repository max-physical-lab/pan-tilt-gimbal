"""Fake bus, clock, and test utilities for encoder feedback tests."""

from __future__ import annotations

import queue
import threading
import time

from gimbalctl.can.errors import CanReceiveOwnershipError
from gimbalctl.can.frames import CanFrame
from gimbalctl.encoder.feedback import EncoderFeedback


def _reply(node_id: int, code: int, body: bytes = b"") -> CanFrame:
    payload = bytes((code,)) + body
    return CanFrame(node_id, payload + bytes(((node_id + sum(payload)) & 0xFF,)))


def _encoder_reply(node_id: int, counts: int) -> CanFrame:
    return _reply(node_id, 0x35, counts.to_bytes(6, byteorder="big", signed=True))


class FakeMonotonicClock:
    def __init__(self, initial_seconds: float = 10.0) -> None:
        self.now = initial_seconds

    def monotonic(self) -> float:
        return self.now

    def monotonic_ns(self) -> int:
        return int(self.now * 1_000_000_000)

    def advance(self, seconds: float) -> None:
        self.now += seconds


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
        self.malformed_auto_return_ack = False
        self.short_auto_return_ack = False
        self.raise_after_auto_return_send = False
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

    def send(
        self,
        frame: CanFrame,
        *,
        timeout: float = 1.0,
        deadline_monotonic: float | None = None,
    ) -> None:
        del timeout, deadline_monotonic
        self.sent.append(frame)
        code = frame.data[0]
        if code == 0x35 and self.respond_to_poll:
            self.frames.put(_encoder_reply(frame.arbitration_id, len(self.sent) * 10))
        elif code == 0x01:
            period_ms = int.from_bytes(frame.data[2:4], "big")
            if self.raise_after_auto_return_send and period_ms > 0:
                raise OSError("simulated partial CAN write")
            if self.malformed_auto_return_ack and period_ms > 0:
                reply = _reply(frame.arbitration_id, 0x01, bytes((frame.data[1], self.auto_return_status)))
                self.frames.put(CanFrame(reply.arbitration_id, reply.data[:-1] + bytes((reply.data[-1] ^ 1,))))
                return
            if self.short_auto_return_ack and period_ms > 0:
                self.frames.put(_reply(frame.arbitration_id, 0x01, bytes((frame.data[1],))))
                return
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


def _mark_disable_acknowledged_for_poll_test(feedback: EncoderFeedback) -> None:
    """Prime polling tests after a separately tested 0x01 disable ACK."""

    with feedback._condition:
        for state in feedback._axis_state.values():
            state.auto_return_state = "disabled"
            state.auto_return_period_ms = None
            state.auto_return_uncertain = False
            state.auto_return_drain_until = 0.0
