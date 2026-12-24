"""Status sweep and health observation timeout/backoff behavior tests."""

from __future__ import annotations

import time
from contextlib import contextmanager
from types import SimpleNamespace

import pytest
from control.control_safety_support import bare_state, claimed, speed_state_with_fake_bus
from control_runtime.state_constants import (
    AXES,
    OFFLINE_AXIS_PROBE_TIMEOUT,
    OFFLINE_AXIS_RETRY_INTERVAL,
    SPEED_VERIFY_ATTEMPTS,
    SPEED_VERIFY_FAILURE_LIMIT,
)
from control_runtime.state_helpers import StatusBusy


def test_offline_idle_axis_uses_backoff_but_active_axis_stays_fully_observed() -> None:
    class StatusBus:
        def __init__(self) -> None:
            self.enable_reads: list[tuple[int, float]] = []

        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            self.enable_reads.append((node_id, timeout))
            if node_id == 2:
                from gimbalctl.can.errors import CanTimeout

                raise CanTimeout("axis not connected")
            return True

        def read_multi_turn_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(value=4, carry=0, cumulative_counts=4, cumulative_degrees=0.088)

        def read_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(axis=4, motor_degrees=0.088)

        def read_raw_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(axis=4, motor_degrees=0.088)

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(rpm=0)

        def read_angle_error(self, node_id: int, *, timeout: float) -> float:
            return 0.0

    bus = StatusBus()
    state = bare_state()
    state.channel = "fake"
    state._can_enabled_cache = {node_id: None for node_id in AXES}
    state.motor_power = type(
        "FakePower",
        (),
        {
            "read": lambda self: SimpleNamespace(
                pin=17,
                physical_level=1,
                logical_on=True,
                raw="17: op -- pd | hi",
            )
        },
    )()

    @contextmanager
    def fake_session():
        yield bus

    state.bus_session = fake_session

    first = state.motor_status()
    assert first["axes"][1]["online"] is False
    assert state._axis_retry_after[2] >= time.monotonic() + OFFLINE_AXIS_RETRY_INTERVAL - 0.05
    first_axis2_reads = sum(node_id == 2 for node_id, _ in bus.enable_reads)

    second = state.motor_status()
    assert second["axes"][1]["online"] is False
    assert sum(node_id == 2 for node_id, _ in bus.enable_reads) == first_axis2_reads

    state._axis_retry_after[2] = time.monotonic() - 0.01
    state.motor_status()
    assert bus.enable_reads[-1] == (2, OFFLINE_AXIS_PROBE_TIMEOUT)

    state._set_speed_lease(2, 1)
    state.motor_status()
    assert bus.enable_reads[-1] == (2, 0.25)


def test_status_sweep_yields_between_can_reads_when_control_arrives() -> None:
    class InterruptingStatusBus:
        def __init__(self) -> None:
            self.reads: list[str] = []

        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            self.reads.append("read_enable")
            state._control_priority.set()
            return True

        def read_multi_turn_encoder(self, node_id: int, *, timeout: float) -> object:
            self.reads.append("read_multi_turn_encoder")
            raise AssertionError("status sweep should yield before its next CAN request")

    state = bare_state()
    state.channel = "fake"
    state._can_enabled_cache = {node_id: None for node_id in AXES}
    state.motor_power = type(
        "FakePower",
        (),
        {
            "read": lambda self: SimpleNamespace(
                pin=17,
                physical_level=1,
                logical_on=True,
                raw="17: op -- pd | hi",
            )
        },
    )()
    bus = InterruptingStatusBus()

    @contextmanager
    def fake_session():
        yield bus

    state.bus_session = fake_session

    with pytest.raises(StatusBusy, match="yielded"):
        state.motor_status()

    assert bus.reads == ["read_enable"]
    assert not state.io_lock.locked()


def test_repeated_speed_readback_loss_attempts_stop_but_keeps_power_on() -> None:
    class AlwaysFails:
        def send_speed(self, node_id: int, **kwargs: object) -> None:
            return None

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            from gimbalctl.can.errors import CanTimeout

            raise CanTimeout("injected persistent readback loss")

    state = speed_state_with_fake_bus(AlwaysFails())
    stops: list[dict[str, object]] = []
    state._stop_and_hold_power = lambda *args, **kwargs: stops.append(kwargs) or (False, {})

    results = [state._set_speed(1, 120, operator_claim=claimed(state)) for _ in range(SPEED_VERIFY_FAILURE_LIMIT)]

    assert [result["status"] for result in results[:-1]] == ["degraded"] * (SPEED_VERIFY_FAILURE_LIMIT - 1)
    assert results[-1]["status"] == "speed_verification_stop_unconfirmed"
    assert len(stops) == 1
    assert stops[0]["reason"] == "speed_verification_lost"
    assert state.motor_power.read().logical_on is True


def test_threshold_prefers_verified_stop_and_keeps_power_on() -> None:
    class LossThenZero:
        def __init__(self) -> None:
            self.reads = 0

        def send_speed(self, node_id: int, **kwargs: object) -> None:
            return None

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            from gimbalctl.can.errors import CanTimeout

            self.reads += 1
            if self.reads <= SPEED_VERIFY_ATTEMPTS * SPEED_VERIFY_FAILURE_LIMIT:
                raise CanTimeout("injected readback outage before stop recovery")
            return SimpleNamespace(rpm=0)

    state = speed_state_with_fake_bus(LossThenZero())
    result = [state._set_speed(1, 120, operator_claim=claimed(state)) for _ in range(SPEED_VERIFY_FAILURE_LIMIT)][-1]

    assert result["status"] == "speed_verification_stopped"
    assert result["recovery"] == "verified_zero_motor_power_kept_on"
    assert state.motor_power.read().logical_on is True
