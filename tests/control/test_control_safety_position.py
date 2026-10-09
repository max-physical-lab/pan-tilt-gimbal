"""Position reference capture and speed command arbitration tests."""

from __future__ import annotations

import time
from contextlib import contextmanager
from http import HTTPStatus
from types import SimpleNamespace

from control.control_safety_support import bare_state


def test_position_reference_capture_reads_encoder_without_zero_or_motion_command() -> None:
    class ReferenceBus:
        calls: list[str]

        def __init__(self) -> None:
            self.calls = []

        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            self.calls.append("read_enable")
            return True

        def read_encoder(self, node_id: int, *, timeout: float) -> object:
            self.calls.append("read_encoder")
            return SimpleNamespace(axis=150_000)

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            self.calls.append("read_speed")
            return SimpleNamespace(rpm=0)

        def read_subdivision(self, node_id: int, *, timeout: float) -> int:
            self.calls.append("read_subdivision")
            return 16

        def set_current_position_zero(self, node_id: int) -> None:
            raise AssertionError("position reference must not send 0x92")

        def send_absolute_position(self, node_id: int, **kwargs: object) -> None:
            raise AssertionError("capturing a reference must not move the motor")

    state = bare_state()
    bus = ReferenceBus()
    state._can_enabled_cache[2] = True

    @contextmanager
    def fake_session():
        yield bus

    state.bus_session = fake_session
    result = state.capture_position_reference(
        2,
        minimum_angle_deg=-180,
        maximum_angle_deg=180,
    )

    assert result["status"] == "ok"
    assert result["motion"]["reference_coordinate_counts"] == 150_000
    assert bus.calls == ["read_enable", "read_encoder", "read_speed", "read_subdivision"]
    assert state.speed_lease_registry.snapshot(2).expires_at == 0.0


def test_speed_zero_is_arbitrated_to_planned_stop_and_nonzero_speed_is_blocked() -> None:
    state = bare_state()
    state.motion_runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=1.0,
    )
    state.motion_runtime.set_target(1, 10, now=1.0)
    sent: list[bool] = []

    stop_status, stop = state.dispatch_motor_command(
        "/api/motor/speed",
        1,
        lambda: sent.append(True) or {"status": "sent"},
        speed_rpm=0,
    )
    speed_status, blocked = state.dispatch_motor_command(
        "/api/motor/speed",
        1,
        lambda: sent.append(True) or {"status": "sent"},
        speed_rpm=12,
    )

    assert stop_status == HTTPStatus.ACCEPTED
    assert stop["status"] == "stopping"
    assert speed_status == HTTPStatus.CONFLICT
    assert "planned-position mode" in blocked["message"]
    assert sent == []


def test_experiment_zero_rpm_clears_motion_lease() -> None:
    state = bare_state()
    state._experiment_session_id = "session-1"

    state._experiment_renew_lease("session-1", 5)
    assert state.speed_lease_registry.snapshot(1).expires_at > time.monotonic()

    state._experiment_renew_lease("session-1", 0)
    assert state.speed_lease_registry.snapshot(1).speed_rpm == 0
    assert state.speed_lease_registry.snapshot(1).expires_at == 0.0

    state._experiment_renew_lease("session-1", None)
    assert state.speed_lease_registry.snapshot(1).expires_at == 0.0
