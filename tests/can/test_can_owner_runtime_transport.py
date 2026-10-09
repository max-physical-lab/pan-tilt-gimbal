"""Tests for write control, poll scheduling, lock contention, and bus session composition."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace

from can.can_owner_runtime_support import (
    FakeCanBus,
    _capture_exception,
    _mark_disable_acknowledged_for_poll_test,
    _wait_for_tx_waiters,
)
from control_runtime.can_bus_session import CanBusSessionPorts, CanBusSessionService
from gimbal_control_api import ApiState
from gimbalctl.can.frames import CanFrame
from gimbalctl.can.owner_runtime import (
    CanOwnerRuntime,
    encoder_poll_write_budget_seconds,
    read_raw_encoder_observation,
    send_position_setpoint,
)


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
