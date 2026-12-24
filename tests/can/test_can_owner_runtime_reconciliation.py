"""Tests for reconciliation, recovery from disabled axes, and session establishment."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace

import pytest
from can.can_owner_runtime_support import DelayedRecoveryBus, FakeCanBus, _auto_return_ack, _capture_exception
from control_runtime.can_bus_session import CanBusSessionPorts, CanBusSessionService
from gimbal_control_api import ApiState
from gimbalctl.can.errors import CanTimeout
from gimbalctl.can.frames import CanFrame
from gimbalctl.can.owner_runtime import CanOwnerRuntime
from waiting import join, wait_until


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
        wait_until(bus.node2_config_sent.is_set, 2.5)
        assert owner.encoder_feedback.metrics().axes[1].auto_return_state == "disabled"
        assert owner.encoder_feedback.metrics().axes[2].auto_return_state == "uncertain"
        skipped = owner.request_encoder_poll_attempt(1, write_timeout=0.01)
        assert skipped.reason == "auto_return_reconciliation_incomplete"
        assert not any(frame.data[0] == 0x35 for frame in bus.sent)
        bus.release_node2_ack.set()
        join(worker)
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
        join(worker)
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
