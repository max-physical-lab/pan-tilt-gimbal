"""Experiment control API surface and motion command safety tests."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from control.control_safety_support import claimed, speed_state_with_fake_bus
from control_runtime.state_constants import SPEED_VERIFY_ATTEMPTS


def test_experiment_position_writer_uses_f5_and_bounds_coordinates() -> None:
    class PositionBus:
        def __init__(self) -> None:
            self.sent: list[tuple[int, dict[str, object]]] = []

        def send_absolute_position(self, node_id: int, **kwargs: object) -> None:
            self.sent.append((node_id, kwargs))

    bus = PositionBus()
    state = speed_state_with_fake_bus(bus)
    state._experiment_session_id = "session-position"
    state._experiment_motion_mode = None
    state._mark_can_success = lambda: None

    result = state._experiment_send_position(
        "session-position", coordinate_counts=-4000, speed_rpm=120, acceleration=255
    )

    assert result["write_duration_ms"] >= 0
    assert state._experiment_motion_mode == "position"
    assert bus.sent == [
        (
            1,
            {
                "speed_rpm": 120,
                "acceleration": 255,
                "counts": -4000,
                "write_timeout": 0.020,
            },
        )
    ]
    with pytest.raises(ValueError, match="24-bit"):
        state._experiment_send_position(
            "session-position", coordinate_counts=1 << 23, speed_rpm=120, acceleration=255
        )
    assert len(bus.sent) == 1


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


def test_experiment_terminal_relaxation_disables_can_but_never_gpio17() -> None:
    class FakePower:
        def __init__(self) -> None:
            self.enabled = True
            self.set_calls: list[bool] = []

        def read(self) -> SimpleNamespace:
            return SimpleNamespace(
                pin=17,
                physical_level=int(self.enabled),
                logical_on=self.enabled,
                raw=f"17: op -- pd | {'hi' if self.enabled else 'lo'}",
            )

        def set(self, enabled: bool) -> SimpleNamespace:
            self.set_calls.append(enabled)
            self.enabled = enabled
            return self.read()

    state = speed_state_with_fake_bus(object())
    power = FakePower()
    state.motor_power = power
    state._experiment_session_id = "session-relax"
    events: list[tuple[str, dict[str, object]]] = []
    state._record_event = lambda event, **kwargs: events.append((event, kwargs))
    calls: list[tuple[int, bool]] = []
    state.set_can_enable = lambda node_id, enabled: calls.append((node_id, enabled)) or {
        "status": "ok",
        "node_id": node_id,
        "enabled": False,
        "stop_readback_rpm": 0,
    }

    result = state._experiment_relax_after_use(
        "session-relax",
        {"confirmed": True, "speed_readback_rpm": 0, "stable_delta_counts": 0},
    )

    assert result["state"] == "relaxed"
    assert result["can_enabled"] is False
    assert result["gpio17_enabled"] is True
    assert result["gpio17_changed"] is False
    assert result["physical_power_cut"] is False
    assert calls == [(1, False)]
    assert power.set_calls == []
    assert power.enabled is True
    assert events[-1][0] == "pan_relaxed_after_experiment"


def test_experiment_watchdog_stops_position_mode_with_f5_without_cutting_gpio() -> None:
    class PositionStopBus:
        def __init__(self) -> None:
            self.position_stops: list[tuple[int, dict[str, object]]] = []
            self.speed_stops: list[int] = []

        def send_absolute_position(self, node_id: int, **kwargs: object) -> None:
            self.position_stops.append((node_id, kwargs))

        def send_speed(self, node_id: int, **_kwargs: object) -> None:
            self.speed_stops.append(node_id)

        def read_speed(self, _node_id: int, *, timeout: float) -> object:
            assert timeout > 0
            return SimpleNamespace(rpm=0)

    bus = PositionStopBus()
    state = speed_state_with_fake_bus(bus)
    state._experiment_session_id = "session-position"
    state._experiment_motion_mode = "position"
    state._mark_can_success = lambda: None

    stopped, details = state._stop_nodes_and_verify([1])

    assert stopped is True
    assert details["readbacks_rpm"] == {"1": 0}
    assert bus.position_stops == [
        (
            1,
            {
                "speed_rpm": 0,
                "acceleration": 255,
                "counts": 0,
                "write_timeout": 0.020,
            },
        )
    ]
    assert bus.speed_stops == []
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
