"""Tests for clock injection, deadline management, and auto-return timeout handling."""

from __future__ import annotations

import queue
import threading
import time

import pytest
from can.can_owner_runtime_support import (
    FakeCanBus,
    FakeMonotonicClock,
    _capture_exception,
    _encoder_reply,
    _mark_disable_acknowledged_for_poll_test,
    _position_reply,
    _wait_for_tx_waiters,
)
from gimbalctl.can.frames import CanFrame
from gimbalctl.can.owner_runtime import CanOwnerRuntime
from waiting import LONGER_THAN_A_STOP, join, wait_until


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
        wait_until(lambda: bool(bus.sent))
        clock.advance(0.125)
        bus.frames.put(_position_reply(1, 123_456))
        result = response.get(timeout=LONGER_THAN_A_STOP)
        assert isinstance(result, list)
        assert len(result) == 1
        assert result[0].request_started_at_monotonic == pytest.approx(25.0)
        assert result[0].received_at_monotonic == pytest.approx(25.125)
    finally:
        join(thread)
        owner.close(auto_return_disable_required=False)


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
        join(config)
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
    join(config)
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
