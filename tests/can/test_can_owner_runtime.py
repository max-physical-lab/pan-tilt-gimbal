from __future__ import annotations

import queue
import threading
import time
from types import SimpleNamespace

import pytest

from gimbalctl.can.owner_runtime import (
    CanOwnerRuntime,
    encoder_poll_write_budget_seconds,
    read_raw_encoder_observation,
    send_position_setpoint,
)
from gimbalctl.can.tx_scheduler import PositionSetpoint
from gimbalctl.encoder.velocity import EncoderVelocityEstimator, EncoderVelocityTracker
from gimbalctl.can.errors import CanReceiveOwnershipError, CanTimeout
from gimbalctl.can.frames import CanFrame
from gimbalctl.motion.runtime import PlannedMotionRuntime
from gimbal_control_api import ApiState
from control_runtime.can_bus_session import CanBusSessionPorts, CanBusSessionService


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


def test_reconciliation_retries_after_quarantine_and_holds_global_poll_barrier(monkeypatch) -> None:
    import gimbalctl.can.owner_runtime as can_owner_runtime

    # This test covers retry/quarantine/barrier behavior; the separate deadline
    # test owns the two-second budget contract.
    monkeypatch.setattr(can_owner_runtime, "AUTO_RETURN_RECONCILIATION_MAX_TOTAL_SECONDS", 5.0)
    bus = DelayedRecoveryBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    failure: list[BaseException] = []
    worker = threading.Thread(target=_capture_exception, args=(owner.reconcile_auto_return_disabled, failure))
    worker.start()
    try:
        assert bus.node2_config_sent.wait(timeout=2.5)
        assert owner.encoder_feedback.metrics().axes[1].auto_return_state == "disabled"
        assert owner.encoder_feedback.metrics().axes[2].auto_return_state == "uncertain"
        skipped = owner.request_encoder_poll_attempt(1, write_timeout=0.01)
        assert skipped.reason == "auto_return_reconciliation_incomplete"
        assert not any(frame.data[0] == 0x35 for frame in bus.sent)
        bus.release_node2_ack.set()
        worker.join(timeout=1.0)
        assert not worker.is_alive()
        assert not failure
        assert bus.node1_config_count == 2
        assert owner.dispatcher.metrics().quarantined_frames >= 1
        assert owner.encoder_feedback.metrics().axes[2].auto_return_state == "disabled"
        with owner.encoder_feedback._condition:
            for state in owner.encoder_feedback._axis_state.values():
                state.auto_return_drain_until = 0.0
        available = owner.request_encoder_poll_attempt(1, write_timeout=0.01)
        assert available.ticket is not None
    finally:
        bus.release_node2_ack.set()
        for timer in bus.timers:
            timer.cancel()
        worker.join(timeout=0.5)
        owner.close()


def test_second_axis_timeout_keeps_both_axis_polling_blocked_at_deadline(monkeypatch) -> None:
    import gimbalctl.can.owner_runtime as can_owner_runtime

    monkeypatch.setattr(can_owner_runtime, "AUTO_RETURN_RECONCILIATION_MAX_TOTAL_SECONDS", 0.12)
    monkeypatch.setattr(can_owner_runtime, "AUTO_RETURN_RECONCILIATION_ACK_TIMEOUT_SECONDS", 0.5)

    class FirstAxisOnlyAckBus(FakeCanBus):
        def send(self, frame: CanFrame, *, timeout: float = 1.0, deadline_monotonic: float | None = None) -> None:
            if frame.data[0] != 0x01:
                return super().send(frame, timeout=timeout, deadline_monotonic=deadline_monotonic)
            self.sent.append(frame)
            self.send_timeouts.append(timeout)
            self.send_deadlines.append(deadline_monotonic)
            self.write_log.append(f"0x{frame.data[0]:02x}")
            if frame.arbitration_id == 1:
                self.frames.put(_auto_return_ack(1))

    bus = FirstAxisOnlyAckBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    started = time.monotonic()
    try:
        with pytest.raises(CanTimeout, match="quarantine|deadline|response"):
            owner.reconcile_auto_return_disabled()
        assert time.monotonic() - started < 0.3
        states = owner.encoder_feedback.metrics().axes
        assert states[1].auto_return_state == "disabled"
        assert states[2].auto_return_state == "uncertain"
        skipped = owner.request_encoder_poll_attempt(1, write_timeout=0.01)
        assert skipped.reason == "auto_return_reconciliation_incomplete"
        assert not any(frame.data[0] == 0x35 for frame in bus.sent)
    finally:
        owner.close(auto_return_disable_required=False)


def test_repeated_reconcile_of_known_disabled_axes_does_not_raise_poll_barrier() -> None:
    owner = CanOwnerRuntime(FakeCanBus(), receive_timeout=0.002)
    owner.start()
    try:
        owner.reconcile_auto_return_disabled()
        with owner.encoder_feedback._condition:
            for state in owner.encoder_feedback._axis_state.values():
                state.auto_return_drain_until = 0.0
        owner.reconcile_auto_return_disabled()
        assert owner._auto_return_reconciliation_incomplete is False
        assert owner.request_encoder_poll_attempt(1, write_timeout=0.01).reason != (
            "auto_return_reconciliation_incomplete"
        )
    finally:
        owner.close(auto_return_disable_required=False)


def test_rx_receives_0x35_while_f5_write_is_blocked_and_records_timestamps() -> None:
    bus = FakeCanBus()
    bus.block_position_write = True
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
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
        assert snapshot["receive"]["received_frames"] == 3  # two 0x01 ACKs + this 0x35 sample
        assert snapshot["axes"]["1"]["latest"]["raw_counts_0x35"] == 987_654
        assert snapshot["axes"]["1"]["latest"]["received_at_unix_ms"] > 0
        assert snapshot["axes"]["1"]["latest"]["age_seconds"] >= 0
        assert snapshot["axes"]["1"]["sample_count"] == 1
        assert snapshot["axes"]["1"]["measured_rate_hz"] is None
        assert snapshot["axes"]["1"]["poll_requests"] == 1
        assert snapshot["axes"]["1"]["poll_responses"] == 1
        assert snapshot["tx"]["position"]["count"] == 1
        assert snapshot["tx"]["encoder_poll"]["count"] == 1
        assert "last_write_duration_ms" in snapshot["tx"]["position"]
        assert "skipped_deadline" in snapshot["tx"]["encoder_poll"]
        assert receipt.write_completed_at_monotonic_ns >= receipt.write_started_at_monotonic_ns
    finally:
        bus.allow_position_write.set()
        owner.close()
    assert bus.receive_owner is None


def test_detailed_poll_attempt_classifies_rate_limit_tx_busy_and_deadline() -> None:
    owner = CanOwnerRuntime(FakeCanBus(), receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    try:
        accepted = owner.request_encoder_poll_attempt(
            1, interval_seconds=0.05, write_timeout=0.02
        )
        assert accepted.ticket is not None

        pending = owner.request_encoder_poll_attempt(
            1,
            now_monotonic=accepted.ticket.requested_at_monotonic + 0.06,
            interval_seconds=0.05,
            write_timeout=0.02,
        )
        assert pending.reason == "response_pending"

        rate_limited = owner.request_encoder_poll_attempt(
            1, interval_seconds=0.05, write_timeout=0.02
        )
        assert rate_limited.reason == "rate_limit_not_due"

        owner.tx._write_lock.acquire()
        try:
            busy = owner.request_encoder_poll_attempt(
                2, interval_seconds=0.05, write_timeout=0.02
            )
        finally:
            owner.tx._write_lock.release()
        assert busy.reason == "tx_busy"

        deadline = owner.request_encoder_poll_attempt(
            2,
            interval_seconds=0.05,
            write_timeout=0.02,
            deadline_monotonic=time.monotonic() - 1,
        )
        assert deadline.reason == "owner_poll_deadline"

        tx_deadline = owner.tx.request_encoder_poll_attempt(
            2,
            write_timeout=0.02,
            deadline_monotonic=time.monotonic() - 1,
        )
        assert tx_deadline.reason == "tx_deadline"
    finally:
        owner.close(auto_return_disable_required=False)


def test_owner_shares_injected_clock_across_tx_deadline_rx_quarantine_and_encoder_age() -> None:
    clock = FakeMonotonicClock()
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002, clock=clock)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    try:
        ticket = owner.request_encoder_poll_if_due(1, write_timeout=0.02)
        assert ticket is not None
        assert ticket.requested_at_monotonic == clock.monotonic()
        assert bus.send_deadlines == [clock.monotonic() + 0.02]

        clock.advance(0.251)
        late_at = clock.monotonic()
        owner.dispatcher._dispatch(_encoder_reply(1, 123_456), late_at)

        sample = owner.encoder_feedback.latest(1)
        assert sample is not None
        assert sample.received_at_monotonic == late_at
        assert sample.source == "late_poll_response"
        assert owner.encoder_feedback.metrics().axes[1].late_poll_responses == 1
        snapshot = owner.latest_encoder_snapshot(1)
        assert snapshot is not None
        assert snapshot["age_seconds"] == 0

        receipt = owner.send_latest_position(
            node_id=1,
            target_counts=456,
            speed_rpm=30,
            acceleration=16,
            write_timeout=0.01,
        )
        assert receipt.requested_at_monotonic_ns == clock.monotonic_ns()
        assert receipt.write_started_at_monotonic_ns == clock.monotonic_ns()
        assert receipt.write_completed_at_monotonic_ns == clock.monotonic_ns()

        owner.dispatcher.quarantine_response_key(1, 0x35)
        quarantined_at = clock.monotonic()
        owner.dispatcher._dispatch(_encoder_reply(1, 222_222), quarantined_at + 0.01)
        assert owner.dispatcher.metrics().quarantined_frames == 1
        assert owner.encoder_feedback.latest(1).raw_counts == 123_456

        clock.advance(0.25)
        owner.dispatcher._dispatch(_encoder_reply(1, 333_333), clock.monotonic())
        assert owner.encoder_feedback.latest(1).raw_counts == 333_333
    finally:
        owner.close()


def test_synchronous_can_read_frames_retain_dispatcher_request_and_receive_times() -> None:
    clock = FakeMonotonicClock(25.0)
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002, clock=clock)
    owner.start()
    response: queue.Queue[list[CanFrame] | BaseException] = queue.Queue()

    def request() -> None:
        try:
            response.put(owner.dispatcher.request_many(
                CanFrame(1, bytes((0x31, 0x00))),
                expected_code=0x31,
                timeout=1.0,
            ))
        except BaseException as error:
            response.put(error)

    thread = threading.Thread(target=request)
    thread.start()
    try:
        _wait_until(lambda: bool(bus.sent))
        clock.advance(0.125)
        bus.frames.put(_position_reply(1, 123_456))
        result = response.get(timeout=1.0)
        assert isinstance(result, list)
        assert len(result) == 1
        assert result[0].request_started_at_monotonic == pytest.approx(25.0)
        assert result[0].received_at_monotonic == pytest.approx(25.125)
    finally:
        thread.join(timeout=1.0)
        owner.close(auto_return_disable_required=False)


def test_motion_tick_records_previous_encoder_snapshot_before_planner_feedback() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    try:
        bus.frames.put(_encoder_reply(1, 765_432))
        _wait_until(lambda: owner.encoder_feedback.latest(1) is not None)
        sample = owner.encoder_feedback.latest(1)
        assert sample is not None

        tick_time = sample.received_at_monotonic - 0.01
        first = owner.record_motion_tick_snapshot({1}, observed_at_monotonic=tick_time)
        second = owner.record_motion_tick_snapshot({1}, observed_at_monotonic=sample.received_at_monotonic + 0.02)

        assert first["1"]["encoder_sample_sequence"] == sample.sequence
        assert first["1"]["encoder_sample_new_since_previous_tick"] is True
        assert first["1"]["tick_monotonic_seconds"] == tick_time
        assert first["1"]["encoder_snapshot_observed_at_monotonic_seconds"] >= sample.received_at_monotonic
        assert first["1"]["encoder_sample_age_seconds"] >= 0
        assert second["1"]["encoder_sample_sequence"] == sample.sequence
        assert second["1"]["encoder_sample_new_since_previous_tick"] is False
        assert second["1"]["planner_feedback"] is False
        assert owner.motion_tick_snapshot(1) == second["1"]
        assert owner.motion_tick_history(1) == [first["1"], second["1"]]
    finally:
        owner.close()


@pytest.mark.parametrize("source", ["poll", "auto_return"])
def test_monolithic_motion_ingest_records_owner_sample_once_with_rx_time(source: str) -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    api = object.__new__(ApiState)
    api.motion_runtime = PlannedMotionRuntime()
    api._position_setpoint_gate = threading.Lock()
    api.motion_runtime.capture_reference(
        1,
        coordinate_counts=10_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    api.motion_runtime.set_target(1, 10.0, now=0.0)
    api.motion_runtime.step(0.01, now=0.01)
    cursors = {1: 0, 2: 0}
    try:
        if source == "auto_return":
            owner.encoder_feedback.configure_auto_return(1, period_ms=20)
        else:
            assert owner.request_encoder_poll_if_due(
                1,
                interval_seconds=0.02,
                write_timeout=0.02,
            ) is not None
        bus.frames.put(_encoder_reply(1, 987_654))
        _wait_until(
            lambda: owner.encoder_feedback.latest(1) is not None
            and owner.encoder_feedback.latest(1).source == source
        )
        sample = owner.encoder_feedback.latest(1)
        assert sample is not None

        api._ingest_position_encoder_telemetry(
            owner,
            {1},
            cursors,
            stream_generation=3,
        )
        api._ingest_position_encoder_telemetry(
            owner,
            {1},
            cursors,
            stream_generation=3,
        )

        rows = [
            row
            for row in api.motion_runtime.encoder_trace_snapshot(1)["samples"]
            if row["sample_kind"] == "raw_encoder_0x35_telemetry"
        ]
        assert len(rows) == 1
        assert rows[0]["source"] == source
        assert rows[0]["source_sequence"] == sample.sequence
        assert rows[0]["received_at_monotonic_seconds"] == sample.received_at_monotonic
        assert rows[0]["observed_at_monotonic_seconds"] >= sample.received_at_monotonic
        assert rows[0]["sample_age_seconds"] >= 0
        assert rows[0]["raw_encoder_counts_0x35"] == sample.raw_counts
        assert cursors[1] == sample.sequence
    finally:
        owner.close()


def test_encoder_poll_drops_when_tx_port_is_busy_and_does_not_queue_ahead_of_f5() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus)
    assert owner.tx._write_lock.acquire(timeout=0.1)
    started_at = time.monotonic()
    try:
        ticket = owner.tx.request_encoder_poll(1, write_timeout=0.02)
        assert ticket is None
        assert time.monotonic() - started_at < 0.01
        assert owner.tx.snapshot().encoder_poll.skipped_busy == 1
        assert bus.write_log == []
    finally:
        owner.tx._write_lock.release()

    owner.send_latest_position(
        node_id=1,
        target_counts=123,
        speed_rpm=60,
        acceleration=32,
        write_timeout=0.02,
    )
    assert bus.write_log == ["F5"]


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


def test_blocked_f5_is_not_bypassed_by_waiting_auto_return_write() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    config_errors: list[Exception] = []
    position_errors: list[Exception] = []
    assert owner.tx._write_lock.acquire(timeout=0.1)
    try:
        config = threading.Thread(
            target=lambda: _capture_exception(
                lambda: owner.encoder_feedback.configure_auto_return(
                    1, period_ms=20, timeout=0.4
                ),
                config_errors,
            )
        )
        config.start()
        _wait_for_tx_waiters(owner, positions=0, auto_return=1)
        position = threading.Thread(
            target=lambda: _capture_exception(
                lambda: owner.send_latest_position(
                    node_id=1,
                    target_counts=100,
                    speed_rpm=60,
                    acceleration=32,
                    write_timeout=0.4,
                ),
                position_errors,
            )
        )
        position.start()
        _wait_for_tx_waiters(owner, positions=1, auto_return=1)
    finally:
        owner.tx._write_lock.release()
        with owner.tx._write_condition:
            owner.tx._write_condition.notify_all()
    config.join(timeout=1)
    position.join(timeout=1)
    try:
        assert not config.is_alive() and not position.is_alive()
        assert config_errors == [] and position_errors == []
        assert bus.write_log[:2] == ["F5", "0x01"]
    finally:
        owner.close()


def test_f5_can_write_while_auto_return_waits_for_acknowledgement() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    bus.auto_return_ack_enabled = False
    config_result: list[Exception] = []
    config = threading.Thread(
        target=lambda: _capture_exception(
            lambda: owner.encoder_feedback.configure_auto_return(1, period_ms=20, timeout=0.5),
            config_result,
        )
    )
    config.start()
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline and "0x01" not in bus.write_log:
        time.sleep(0.001)
    assert "0x01" in bus.write_log
    try:
        owner.send_latest_position(
            node_id=1,
            target_counts=200,
            speed_rpm=60,
            acceleration=32,
            write_timeout=0.1,
        )
        assert bus.write_log == ["0x01", "F5"]
        payload = bytes((0x01, 0x35, 0x01))
        bus.frames.put(CanFrame(1, payload + bytes(((1 + sum(payload)) & 0xFF,))))
        config.join(timeout=1)
        assert not config.is_alive()
        assert config_result == []
    finally:
        bus.auto_return_ack_enabled = True
        if config.is_alive():
            config.join(timeout=1)
        owner.close()


def test_auto_return_write_slot_timeout_preserves_uncertain_state_and_quarantines_ack() -> None:
    bus = FakeCanBus()
    frozen_clock = FakeMonotonicClock()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002, clock=frozen_clock)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    assert owner.tx._write_lock.acquire(timeout=0.1)
    failures: list[Exception] = []
    config = threading.Thread(
        target=lambda: _capture_exception(
            lambda: owner.encoder_feedback.configure_auto_return(1, period_ms=20, timeout=0.03),
            failures,
        )
    )
    config.start()
    started_at = time.monotonic()
    try:
        config.join(timeout=0.5)
    finally:
        owner.tx._write_lock.release()
        with owner.tx._write_condition:
            owner.tx._write_condition.notify_all()
    try:
        assert not config.is_alive()
        assert time.monotonic() - started_at < 0.15
        assert frozen_clock.monotonic() == 100.0
        assert len(failures) == 1 and isinstance(failures[0], TimeoutError)
        metrics = owner.encoder_feedback.metrics().axes[1]
        assert metrics.auto_return_state == "uncertain"
        assert metrics.auto_return_uncertain is True
        assert "0x01" not in bus.write_log
        assert owner.dispatcher.metrics().active_quarantines >= 1
    finally:
        frozen_clock.advance(1.0)
        owner.close()


def test_auto_return_transport_honors_original_deadline_after_delayed_slot_release() -> None:
    class BoundaryDelayBus(FakeCanBus):
        def __init__(self) -> None:
            super().__init__()
            self.simulate_boundary_delay = False
            self.observed_deadline: float | None = None

        def send(
            self,
            frame: CanFrame,
            *,
            timeout: float = 1.0,
            deadline_monotonic: float | None = None,
        ) -> None:
            if frame.data[0] == 0x01 and self.simulate_boundary_delay:
                self.observed_deadline = deadline_monotonic
                # Model descheduling after the scheduler computes its remaining
                # budget but before the transport turns timeout into a deadline.
                time.sleep(0.07)
                effective_deadline = time.monotonic() + timeout
                if deadline_monotonic is not None:
                    effective_deadline = min(effective_deadline, deadline_monotonic)
                remaining = effective_deadline - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                raise TimeoutError("simulated SLCAN write deadline expired")
            super().send(
                frame,
                timeout=timeout,
                deadline_monotonic=deadline_monotonic,
            )

    bus = BoundaryDelayBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    bus.simulate_boundary_delay = True
    budget = 0.24
    failures: list[Exception] = []
    assert owner.tx._write_lock.acquire(timeout=0.1)
    started_at = time.monotonic()
    config = threading.Thread(
        target=lambda: _capture_exception(
            lambda: owner.encoder_feedback.configure_auto_return(1, period_ms=20, timeout=budget),
            failures,
        )
    )
    try:
        config.start()
        _wait_for_tx_waiters(owner, positions=0, auto_return=1)
        time.sleep(0.08)
    finally:
        owner.tx._write_lock.release()
        with owner.tx._write_condition:
            owner.tx._write_condition.notify_all()
    config.join(timeout=0.5)
    try:
        elapsed = time.monotonic() - started_at
        assert not config.is_alive()
        assert len(failures) == 1 and isinstance(failures[0], TimeoutError)
        assert bus.observed_deadline is not None
        assert budget - 0.03 <= bus.observed_deadline - started_at <= budget + 0.03
        assert elapsed <= budget + 0.04
        assert "0x01" not in bus.write_log
        assert owner.encoder_feedback.metrics().axes[1].auto_return_state == "uncertain"
    finally:
        bus.simulate_boundary_delay = False
        owner.close()


def test_motion_poll_budget_stays_below_period_and_skips_infeasible_short_ticks() -> None:
    for rate_hz in (100, 500):
        period = 1.0 / rate_hz
        per_axis = encoder_poll_write_budget_seconds(
            motion_period_seconds=period,
            seconds_until_next_tick=period,
            due_axis_count=2,
        )
        assert 0 < per_axis < period
        assert 2 * per_axis <= period * 0.10

    assert encoder_poll_write_budget_seconds(
        motion_period_seconds=1.0 / 1000,
        seconds_until_next_tick=1.0 / 1000,
        due_axis_count=2,
    ) == 0

    short_remaining = encoder_poll_write_budget_seconds(
        motion_period_seconds=1.0 / 500,
        seconds_until_next_tick=0.0002,
        due_axis_count=2,
    )
    assert short_remaining == 0


def test_poll_scheduler_passes_its_small_write_budget_to_the_slcan_transport() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    try:
        budget = 0.05
        deadline = time.monotonic() + budget
        ticket = owner.request_encoder_poll_if_due(
            1,
            interval_seconds=0.02,
            write_timeout=budget,
            deadline_monotonic=deadline,
        )
        assert ticket is not None
        assert len(bus.send_timeouts) == 1
        assert 0 < bus.send_timeouts[0] <= budget
        assert bus.send_deadlines[0] == deadline
    finally:
        owner.close()


def test_feedback_condition_contention_expires_poll_before_transport_write() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    result: list[object] = []
    try:
        with owner.encoder_feedback._condition:
            poller = threading.Thread(
                target=lambda: result.append(owner.tx.request_encoder_poll(1, write_timeout=0.02))
            )
            poller.start()
            poller.join(timeout=0.05)
        poller.join(timeout=0.5)

        assert not poller.is_alive()
        assert result == [None]
        assert bus.sent == []
        assert owner.tx.snapshot().encoder_poll.skipped_deadline == 1
        assert owner.encoder_feedback.metrics().axes[1].poll_requests == 0
    finally:
        owner.close()


def test_owner_poll_lock_wait_consumes_the_callers_deadline() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    deadline = time.monotonic() + 0.04
    result: list[object] = []
    assert owner._poll_lock.acquire(timeout=0.1)
    try:
        poller = threading.Thread(
            target=lambda: result.append(
                owner.request_encoder_poll_if_due(
                    1,
                    interval_seconds=0.02,
                    write_timeout=0.1,
                    deadline_monotonic=deadline,
                )
            )
        )
        poller.start()
        time.sleep(0.005)
    finally:
        owner._poll_lock.release()
    poller.join(timeout=0.5)
    try:
        assert not poller.is_alive()
        assert result and result[0] is not None
        assert bus.send_deadlines == [deadline]
    finally:
        owner.close()


def test_owner_poll_lock_contention_drops_expired_poll_without_transport_write() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    result: list[object] = []
    assert owner._poll_lock.acquire(timeout=0.1)
    try:
        poller = threading.Thread(
            target=lambda: result.append(
                owner.request_encoder_poll_if_due(
                    1,
                    interval_seconds=0.02,
                    write_timeout=0.02,
                )
            )
        )
        poller.start()
        poller.join(timeout=0.05)
    finally:
        owner._poll_lock.release()
    poller.join(timeout=0.5)
    try:
        assert not poller.is_alive()
        assert result == [None]
        assert bus.sent == []
        assert owner.encoder_feedback.metrics().axes[1].poll_requests == 0
    finally:
        owner.close()


def test_expired_deadline_is_not_replaced_with_a_fresh_write_timeout() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    try:
        ticket = owner.encoder_feedback.request_poll(
            1,
            write_timeout=0.02,
            deadline_monotonic=time.monotonic() - 0.001,
        )
        assert ticket is None
        assert bus.sent == []
        assert owner.encoder_feedback.metrics().axes[1].poll_requests == 0
    finally:
        owner.close()


def test_monolithic_api_bus_session_composes_exactly_one_can_owner() -> None:
    bus = FakeCanBus()
    state = object.__new__(ApiState)
    state.channel = "fake"
    state._transport_lock = threading.Lock()
    state._can_reopen_count = 0
    state._can_transport_state = "not_required"
    state.motor_power = SimpleNamespace(read=lambda: SimpleNamespace(logical_on=False))
    state._record_event = lambda *_args, **_kwargs: None
    state.open_bus = lambda: bus
    state._can_session = CanBusSessionService(
        CanBusSessionPorts(
            open_bus=state.open_bus,
            motor_power_is_on=lambda: state.motor_power.read().logical_on,
            record_event=state._record_event,
            mark_transport_recovering=lambda: setattr(
                state,
                "_can_reopen_count",
                state._can_reopen_count + 1,
            ),
        )
    )

    with state.bus_session() as session_bus:
        owner = state.current_can_owner()
        assert session_bus is bus
        assert owner is not None and owner.running
        assert owner.bus is session_bus
        assert bus.receive_owner is owner.dispatcher
        assert owner.feedback_snapshot()["axes"]["1"]["auto_return_state"] == "unknown"
        assert not any(frame.data[0] == 0x01 for frame in bus.sent)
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
    assert state.current_can_owner() is None
    assert state.current_can_bus() is None
    assert state._can_reopen_count == 1
    assert bus.closed


def test_powered_bus_session_reconciles_unknown_before_resuming_polling() -> None:
    bus = FakeCanBus()
    state = object.__new__(ApiState)
    state.channel = "fake"
    state._transport_lock = threading.Lock()
    state._can_reopen_count = 0
    state._can_transport_state = "not_required"
    state.motor_power = SimpleNamespace(read=lambda: SimpleNamespace(logical_on=True))
    state._record_event = lambda *_args, **_kwargs: None
    state.open_bus = lambda: bus
    state._can_session = CanBusSessionService(
        CanBusSessionPorts(
            open_bus=state.open_bus,
            motor_power_is_on=lambda: state.motor_power.read().logical_on,
            record_event=state._record_event,
            mark_transport_recovering=lambda: setattr(
                state,
                "_can_reopen_count",
                state._can_reopen_count + 1,
            ),
        )
    )

    with state.bus_session() as session_bus:
        owner = state.current_can_owner()
        assert session_bus is bus
        assert owner is not None
        snapshot = owner.feedback_snapshot()
        assert snapshot["axes"]["1"]["auto_return_state"] == "disabled"
        assert snapshot["axes"]["2"]["auto_return_state"] == "disabled"
        assert [frame.data[0] for frame in bus.sent] == [0x01, 0x01]
        assert owner.encoder_feedback.request_poll(1) is None
        assert [frame.data[0] for frame in bus.sent] == [0x01, 0x01]

    state._drop_bus()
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


def test_slcan_synchronous_request_waits_out_quarantine_instead_of_failing() -> None:
    from gimbalctl.can.bus import SlcanBus
    from gimbalctl.can.frames import CanFrame

    seen: dict[str, object] = {}

    class Owner:
        def request_many(self, frame, **kwargs):
            seen.update(kwargs)
            return []

    bus = SlcanBus.__new__(SlcanBus)
    bus._current_receive_owner = lambda: Owner()  # type: ignore[method-assign]
    bus.request_many(CanFrame(2, b"\x02\x32\x00"), expected_code=0x32, timeout=0.1)
    assert seen["wait_for_quarantine"] is True
