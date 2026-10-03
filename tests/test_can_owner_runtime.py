from __future__ import annotations

import queue
import threading
import time

from gimbalctl.can_owner_runtime import (
    CanOwnerRuntime,
    read_raw_encoder_observation,
    send_position_setpoint,
)
from gimbalctl.can_tx_scheduler import PositionSetpoint
from gimbalctl.encoder_velocity import EncoderVelocityEstimator, EncoderVelocityTracker
from gimbalctl.gimbal_can import CanFrame, CanReceiveOwnershipError
from gimbal_control_api import ApiState


def _encoder_reply(node_id: int, raw_counts: int) -> CanFrame:
    body = raw_counts.to_bytes(6, byteorder="big", signed=True)
    payload = bytes((0x35,)) + body
    return CanFrame(node_id, payload + bytes(((node_id + sum(payload)) & 0xFF,)))


class FakeCanBus:
    def __init__(self) -> None:
        self.frames: queue.Queue[CanFrame] = queue.Queue()
        self.sent: list[CanFrame] = []
        self.receive_owner: object | None = None
        self.position_write_started = threading.Event()
        self.allow_position_write = threading.Event()
        self.block_position_write = False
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

    def send(self, frame: CanFrame, *, timeout: float = 1.0) -> None:
        del timeout
        self.sent.append(frame)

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
        self.position_write_started.set()
        if self.block_position_write and not self.allow_position_write.wait(timeout=1.0):
            raise TimeoutError("test did not release the F5 write")


def _wait_until(predicate, *, timeout: float = 1.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.001)
    raise AssertionError("condition did not become true before deadline")


def test_rx_receives_0x35_while_f5_write_is_blocked_and_records_timestamps() -> None:
    bus = FakeCanBus()
    bus.block_position_write = True
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    try:
        ticket = owner.request_encoder_poll_if_due(1, interval_seconds=0.02, write_timeout=0.02)
        assert ticket is not None
        assert owner.request_encoder_poll_if_due(
            1,
            now_monotonic=ticket.requested_at_monotonic + 0.005,
            interval_seconds=0.02,
            write_timeout=0.02,
        ) is None

        write_result: list[object] = []
        writer = threading.Thread(
            target=lambda: write_result.append(
                owner.tx.send_latest_position(
                    PositionSetpoint(
                        node_id=1,
                        target_counts=1234,
                        speed_rpm=100,
                        acceleration=64,
                        write_timeout_seconds=0.02,
                    )
                )
            )
        )
        writer.start()
        assert bus.position_write_started.wait(timeout=1.0)

        # Simulate the drive replying while the serial TX call is still in progress.
        bus.frames.put(_encoder_reply(1, 987_654))
        _wait_until(lambda: owner.encoder_feedback.latest(1) is not None)
        sample = owner.encoder_feedback.latest(1)
        assert sample is not None
        assert sample.raw_counts == 987_654
        assert sample.source == "poll"
        assert sample.sequence == 1
        assert sample.received_at_monotonic > 0
        assert sample.received_at_utc > 0
        assert writer.is_alive(), "F5 test write should still be blocked while RX records the reply"

        bus.allow_position_write.set()
        writer.join(timeout=1.0)
        assert not writer.is_alive()
        assert len(write_result) == 1
        receipt = write_result[0]
        snapshot = owner.feedback_snapshot()
        assert snapshot["state"] == "running"
        assert snapshot["receive"]["received_frames"] == 1
        assert snapshot["axes"]["1"]["latest"]["raw_counts_0x35"] == 987_654
        assert snapshot["axes"]["1"]["latest"]["received_at_unix_ms"] > 0
        assert snapshot["axes"]["1"]["latest"]["age_seconds"] >= 0
        assert snapshot["tx"]["position"]["count"] == 1
        assert snapshot["tx"]["encoder_poll"]["count"] == 1
        assert receipt.write_completed_at_monotonic_ns >= receipt.write_started_at_monotonic_ns
    finally:
        bus.allow_position_write.set()
        owner.close()
    assert bus.receive_owner is None


def test_monolithic_api_bus_session_composes_exactly_one_can_owner() -> None:
    bus = FakeCanBus()
    state = object.__new__(ApiState)
    state._bus = None
    state._can_owner = None
    state.channel = "fake"
    state._transport_lock = threading.Lock()
    state._can_reopen_count = 0
    state._can_transport_state = "not_required"
    state.open_bus = lambda: bus

    with state.bus_session() as session_bus:
        owner = state._can_owner
        assert session_bus is bus
        assert owner is not None and owner.running
        assert owner.bus is session_bus
        assert bus.receive_owner is owner.dispatcher
        receipt = state._send_position_setpoint(
            session_bus,
            node_id=2,
            target_counts=-456,
            speed_rpm=80,
            acceleration=32,
            write_timeout=0.02,
        )
        assert receipt is not None

    state._drop_bus()
    assert state._can_owner is None
    assert state._bus is None
    assert state._can_reopen_count == 1
    assert bus.closed


def test_composed_owner_never_falls_back_to_direct_can_access_when_stopped() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus)
    receipt = send_position_setpoint(
        bus,
        owner,
        node_id=1,
        target_counts=234,
        speed_rpm=60,
        acceleration=32,
        write_timeout=0.02,
    )
    assert receipt is not None

    def forbidden_direct_read(*_args, **_kwargs):
        raise AssertionError("composed CAN owner must retain all 0x35 reads")

    bus.read_raw_encoder = forbidden_direct_read  # type: ignore[attr-defined]
    sample = read_raw_encoder_observation(
        bus,
        owner,
        1,
        timeout=0.02,
        request_next=False,
        poll_interval_seconds=0.02,
        poll_write_timeout=0.02,
    )
    assert sample is None


def test_tx_scheduler_bounds_waiting_for_its_serialized_write_slot() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus)
    assert owner.tx._write_lock.acquire(timeout=0.1)
    started_at = time.monotonic()
    try:
        try:
            owner.send_latest_position(
                node_id=1,
                target_counts=123,
                speed_rpm=60,
                acceleration=32,
                write_timeout=0.02,
            )
        except TimeoutError as exc:
            assert "write slot" in str(exc)
        else:
            raise AssertionError("TX scheduler must respect the caller's bounded wait")
    finally:
        owner.tx._write_lock.release()

    assert time.monotonic() - started_at < 0.2
    tx = owner.tx.snapshot().position
    assert tx.errors == 1
    assert tx.last_queue_wait_ms is not None and tx.last_queue_wait_ms >= 10


def test_velocity_tracker_does_not_turn_repeated_sample_into_a_new_measurement() -> None:
    tracker = EncoderVelocityTracker({1: EncoderVelocityEstimator()})
    first = tracker.update_sample(1, sequence=1, observed_at=5.0, raw_counts=100)
    duplicate = tracker.update_sample(1, sequence=1, observed_at=5.0, raw_counts=9_000)
    second = tracker.update_sample(1, sequence=2, observed_at=5.5, raw_counts=16_484)

    assert first["state"] == "warming"
    assert duplicate == first
    assert tracker.latest_result(1) == second
    assert second["state"] == "valid"
    assert second["delta_counts"] == 16_384
