"""Fake CAN bus implementations, monotonic clocks, and test helpers for owner runtime tests."""

from __future__ import annotations

import queue
import threading
import time

from gimbalctl.can.errors import CanReceiveOwnershipError
from gimbalctl.can.frames import CanFrame
from gimbalctl.can.owner_runtime import CanOwnerRuntime


def _encoder_reply(node_id: int, raw_counts: int) -> CanFrame:
    body = raw_counts.to_bytes(6, byteorder="big", signed=True)
    payload = bytes((0x35,)) + body
    return CanFrame(node_id, payload + bytes(((node_id + sum(payload)) & 0xFF,)))


def _position_reply(node_id: int, coordinate_counts: int) -> CanFrame:
    payload = bytes((0x31,)) + coordinate_counts.to_bytes(6, "big", signed=True)
    return CanFrame(node_id, payload + bytes(((node_id + sum(payload)) & 0xFF,)))


class FakeCanBus:
    def __init__(self) -> None:
        self.frames: queue.Queue[CanFrame] = queue.Queue()
        self.sent: list[CanFrame] = []
        self.write_log: list[str] = []
        self.send_timeouts: list[float] = []
        self.send_deadlines: list[float | None] = []
        self.receive_owner: object | None = None
        self.position_write_started = threading.Event()
        self.allow_position_write = threading.Event()
        self.block_position_write = False
        self.auto_return_ack_enabled = True
        self.closed = False

    def __enter__(self) -> "FakeCanBus":
        return self

    def close(self) -> None:
        if self.receive_owner is not None:
            raise CanReceiveOwnershipError("cannot close with an active receive owner")
        self.closed = True

    def claim_receive_owner(self, owner: object) -> None:
        if self.receive_owner is not None:
            raise CanReceiveOwnershipError("receive owner already claimed")
        self.receive_owner = owner

    def release_receive_owner(self, owner: object) -> None:
        if self.receive_owner is not owner:
            raise CanReceiveOwnershipError("wrong receive owner")
        self.receive_owner = None

    def send(
        self,
        frame: CanFrame,
        *,
        timeout: float = 1.0,
        deadline_monotonic: float | None = None,
    ) -> None:
        self.sent.append(frame)
        self.send_timeouts.append(timeout)
        self.send_deadlines.append(deadline_monotonic)
        self.write_log.append(f"0x{frame.data[0]:02x}")
        if frame.data[0] == 0x01 and self.auto_return_ack_enabled:
            payload = bytes((0x01, frame.data[1], 0x01))
            response = payload + bytes(((frame.arbitration_id + sum(payload)) & 0xFF,))
            self.frames.put(CanFrame(frame.arbitration_id, response))
    def receive(self, timeout: float, *, owner: object | None = None) -> CanFrame | None:
        if owner is not self.receive_owner:
            raise CanReceiveOwnershipError("only the RX dispatcher may receive")
        try:
            return self.frames.get(timeout=timeout)
        except queue.Empty:
            return None

    def send_absolute_position(
        self,
        node_id: int,
        *,
        speed_rpm: int,
        acceleration: int,
        counts: int,
        write_timeout: float,
    ) -> None:
        del node_id, speed_rpm, acceleration, counts, write_timeout
        self.write_log.append("F5")
        self.position_write_started.set()
        if self.block_position_write and not self.allow_position_write.wait(timeout=1.0):
            raise TimeoutError("test did not release the F5 write")


class FakeMonotonicClock:
    def __init__(self, initial_seconds: float = 100.0) -> None:
        self._nanoseconds = int(initial_seconds * 1_000_000_000)

    def monotonic(self) -> float:
        return self._nanoseconds / 1_000_000_000

    def monotonic_ns(self) -> int:
        return self._nanoseconds

    def advance(self, seconds: float) -> None:
        self._nanoseconds += int(seconds * 1_000_000_000)


def _mark_disable_acknowledged_for_poll_test(owner: CanOwnerRuntime) -> None:
    owner.reconcile_auto_return_disabled()
    with owner.encoder_feedback._condition:
        for state in owner.encoder_feedback._axis_state.values():
            state.auto_return_drain_until = 0.0
    owner.bus.sent.clear()
    owner.bus.write_log.clear()
    owner.bus.send_timeouts.clear()
    owner.bus.send_deadlines.clear()


def _wait_until(predicate, *, timeout: float = 1.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.001)
    raise AssertionError("condition did not become true before deadline")


def _auto_return_ack(node_id: int, parameter_code: int = 0x35) -> CanFrame:
    payload = bytes((0x01, parameter_code, 0x01))
    return CanFrame(node_id, payload + bytes(((node_id + sum(payload)) & 0xFF,)))


def _capture_exception(callback, errors: list[BaseException]) -> None:
    try:
        callback()
    except BaseException as error:
        errors.append(error)


class DelayedRecoveryBus(FakeCanBus):
    """Drops the first ACK, emits it during quarantine, then ACKs retry."""

    def __init__(self) -> None:
        super().__init__()
        self.node1_config_count = 0
        self.node2_config_sent = threading.Event()
        self.release_node2_ack = threading.Event()
        self.timers: list[threading.Timer] = []

    def send(self, frame: CanFrame, *, timeout: float = 1.0, deadline_monotonic: float | None = None) -> None:
        if frame.data[0] != 0x01:
            return super().send(frame, timeout=timeout, deadline_monotonic=deadline_monotonic)
        self.sent.append(frame)
        self.send_timeouts.append(timeout)
        self.send_deadlines.append(deadline_monotonic)
        self.write_log.append(f"0x{frame.data[0]:02x}")
        if frame.arbitration_id == 1:
            self.node1_config_count += 1
            if self.node1_config_count == 1:
                timer = threading.Timer(0.55, lambda: self.frames.put(_auto_return_ack(1)))
                self.timers.append(timer)
                timer.start()
            else:
                self.frames.put(_auto_return_ack(1))
            return
        self.node2_config_sent.set()
        timer = threading.Timer(
            0.2,
            lambda: self.frames.put(_auto_return_ack(2)) if self.release_node2_ack.is_set() else None,
        )
        self.timers.append(timer)
        timer.start()


def _wait_for_tx_waiters(owner: CanOwnerRuntime, *, positions: int, auto_return: int) -> None:
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:
        if (
            owner.tx._position_waiters == positions
            and owner.tx._auto_return_waiters == auto_return
        ):
            return
        time.sleep(0.001)
    raise AssertionError("TX scheduler waiters did not reach the expected state")
