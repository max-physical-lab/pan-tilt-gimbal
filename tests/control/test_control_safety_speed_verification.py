"""Speed readback verification, lost readbacks and CAN relax tests."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from control.control_safety_support import claimed, speed_state_with_fake_bus
from control_runtime.state_constants import SPEED_VERIFY_ATTEMPTS


def test_can_relax_is_blocked_until_speed_readback_is_near_zero() -> None:
    class MovingBus:
        def __init__(self) -> None:
            self.disable_calls: list[int] = []

        def send_speed(self, _node_id: int, **_kwargs: object) -> None:
            return None

        def read_speed(self, _node_id: int, *, timeout: float) -> object:
            assert timeout > 0
            return SimpleNamespace(rpm=3)

        def enable(self, node_id: int, *, enabled: bool, timeout: float) -> list[bool]:
            if not enabled:
                self.disable_calls.append(node_id)
            return [True]

    bus = MovingBus()
    state = speed_state_with_fake_bus(bus)
    state._record_event = lambda *_args, **_kwargs: None
    state._mark_can_failure = lambda _message: None

    result = state.set_can_enable(1, False)

    assert result["status"] == "blocked"
    assert result["reason"] == "motor_is_still_moving"
    assert result["stop_readback_rpm"] == 3
    assert bus.disable_calls == []
    assert state.motor_power.read().logical_on is True


def test_one_lost_speed_readback_does_not_cut_motor_power() -> None:
    class ReadbackFailsOnce:
        def __init__(self) -> None:
            self.sent: list[int] = []
            self.reads = 0

        def send_speed(self, node_id: int, **kwargs: object) -> None:
            self.sent.append(node_id)

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            self.reads += 1
            if self.reads <= SPEED_VERIFY_ATTEMPTS:
                from gimbalctl.can.errors import CanTimeout

                raise CanTimeout("injected one-shot readback loss")
            return SimpleNamespace(rpm=120)

    bus = ReadbackFailsOnce()
    state = speed_state_with_fake_bus(bus)
    result = state._set_speed(1, 120, operator_claim=claimed(state))

    assert result["status"] == "degraded"
    assert result["verification"] == "unverified"
    assert state._motion_health[1].verification_failure_streak == 1
    assert state._active_speed_nodes()
    recovered = state._set_speed(1, 120, operator_claim=claimed(state))
    assert recovered["status"] == "ok"
    assert state._motion_health[1].verification_failure_streak == 0


def _speed_rows(faults: list[str]) -> tuple[object, list[tuple[str, dict]]]:
    """A state whose bus fails each command as ``faults`` says ("write", "readback" or ""), and its speed command rows."""

    from gimbalctl.can.errors import CanTimeout

    class Bus:
        def __init__(self) -> None:
            self.fault = ""
            self.rpm = 0

        def send_speed(self, _node_id: int, *, speed_rpm: int, **_kwargs: object) -> None:
            self.fault = faults.pop(0) if faults else ""
            if self.fault == "write":
                raise CanTimeout("injected write loss")
            self.rpm = speed_rpm

        def read_speed(self, _node_id: int, *, timeout: float) -> object:
            if self.fault == "readback":
                raise CanTimeout("injected readback loss")
            return SimpleNamespace(rpm=self.rpm)

    state = speed_state_with_fake_bus(Bus())
    rows: list[tuple[str, dict]] = []
    state._record_event = lambda name, *, details=None, **_kwargs: name.startswith("speed_command") and rows.append((name, details))
    return state, rows


@pytest.mark.parametrize("fault", ["readback", "write"])
def test_the_first_speed_command_the_drive_answers_again_closes_the_unverified_rows(fault: str) -> None:
    state, rows = _speed_rows(["", fault, fault, "", ""])
    claim = claimed(state)
    for _ in range(5):
        state._set_speed(1, 120, operator_claim=claim)

    assert [name for name, _ in rows] == ["speed_command_unverified"] * 2 + ["speed_command_recovered"]
    assert rows[-1][1]["previous_failure_streak"] == 2


def test_a_verified_safety_stop_already_closed_the_unverified_rows() -> None:
    state, rows = _speed_rows(["readback"])
    state._set_speed(1, 120, operator_claim=claimed(state))
    assert state._stop_nodes_and_verify([1])[0]
    state._set_speed(1, 120, operator_claim=claimed(state))

    assert [name for name, _ in rows] == ["speed_command_unverified"]
