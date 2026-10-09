from __future__ import annotations

import threading
from contextlib import contextmanager
from dataclasses import dataclass
from typing import Any

from gimbalctl.hardware.gpio import GpioError, GpioState
from control_runtime.motor_power_service import MotorPowerService, MotorPowerServicePorts
from tools.control_runtime.speed_lease_registry import SpeedLeaseRegistry


@dataclass
class FakePowerLine:
    enabled: bool = True
    fail_set: bool = False

    def read(self) -> GpioState:
        return GpioState(pin=17, physical_level=int(self.enabled), logical_on=self.enabled, raw="fake")

    def set(self, enabled: bool) -> GpioState:
        if self.fail_set:
            raise GpioError("gpio write failed")
        self.enabled = enabled
        return self.read()


class FakeStudyService:
    def __init__(self, events: list[tuple[Any, ...]], gate: threading.RLock, power: FakePowerLine) -> None:
        self.events = events
        self.gate = gate
        self.power = power

    def prepare_power_off(self, *, timeout_seconds: float) -> dict[str, Any]:
        assert not self.gate._is_owned()
        self.events.append(("prepare", timeout_seconds))
        return {"session_id": "phase1-1", "cancel_error": "cancel warning"}

    def confirm_power_cut(
        self,
        session_id: str,
        *,
        timeout_seconds: float,
        pre_cut_can_results: list[dict[str, Any]] | None = None,
    ) -> dict[str, Any]:
        assert not self.power.enabled
        self.events.append(("confirm", session_id, timeout_seconds, pre_cut_can_results))
        return {"resolved": True}


def make_service(
    *,
    gpio: FakePowerLine | None = None,
    capture_reserved: bool = False,
    power_off_in_progress: bool = False,
    can_cleanup: tuple[list[dict[str, Any]], dict[str, Any] | None] | None = None,
    power_on_reconcile_error: Exception | None = None,
    with_study: bool = False,
) -> tuple[MotorPowerService, dict[str, Any]]:
    power = gpio or FakePowerLine()
    command_gate = threading.RLock()
    io_lock = threading.Lock()
    events: list[tuple[Any, ...]] = []
    state = {"capture_reserved": capture_reserved, "power_off_in_progress": power_off_in_progress}
    observations: list[GpioState] = []
    event_records: list[tuple[Any, ...]] = []
    lease_registry = SpeedLeaseRegistry((1, 2), lease_seconds=1.5)
    sample_window_clears: list[str] = []
    can_calls: list[str] = []
    study = FakeStudyService(events, command_gate, power) if with_study else None

    @contextmanager
    def bus_session():
        can_calls.append("reconcile")
        if power_on_reconcile_error is not None:
            raise power_on_reconcile_error
        yield

    ports = MotorPowerServicePorts(
        motor_power=power,
        motor_command_gate=command_gate,
        io_lock=io_lock,
        capture_reserved=lambda: state["capture_reserved"],
        power_off_in_progress=lambda: state["power_off_in_progress"],
        set_power_off_in_progress=lambda value: state.__setitem__("power_off_in_progress", value),
        phase1_study_service=lambda: study,
        prepare_runtime_power_off=lambda: events.append(("quiesce",)),
        speed_lease_registry=lease_registry,
        clear_motion_sample_window=lambda: sample_window_clears.append("clear"),
        best_effort_power_cut_can_cleanup=lambda: (
            can_calls.append("cleanup") or can_cleanup or ([{"node_id": 1}], {"state": "disabled_acknowledged"})
        ),
        publish_motor_power_observation=observations.append,
        record_event=lambda name, **kwargs: event_records.append((name, kwargs)),
        clear_can_enabled_cache=lambda: events.append(("invalidate_can_cache",)),
        bus_session=bus_session,
        gpio_payload=lambda state: {
            "pin": state.pin,
            "physical_level": state.physical_level,
            "enabled": state.logical_on,
            "raw": state.raw,
        },
        manual_power_cut_confirmation_field="manual_confirmation",
        automatic_motor_power_cut=False,
        axes=(1, 2),
        power_cut_io_lock_timeout=0.01,
        phase1_prepare_timeout_seconds=35.0,
        phase1_confirm_timeout_seconds=5.0,
    )
    return MotorPowerService(ports), {
        "power": power,
        "gate": command_gate,
        "events": events,
        "state": state,
        "observations": observations,
        "event_records": event_records,
        "speed_lease_registry": lease_registry,
        "sample_window_clears": sample_window_clears,
        "can_calls": can_calls,
        "io_lock": io_lock,
    }


def test_unconfirmed_power_cut_is_rejected_without_gpio_change() -> None:
    service, context = make_service()

    result = service.set_power(False)

    assert result["status"] == "manual_confirmation_required"
    assert context["power"].enabled is True
    assert context["event_records"][0][0] == "motor_power_off_rejected"


def test_capture_reservation_and_existing_power_off_both_block_transition() -> None:
    service, context = make_service(capture_reserved=True)
    reserved = service.set_power(True)
    assert reserved["status"] == "capture_owns_can"
    assert context["power"].enabled is True

    context["state"]["capture_reserved"] = False
    context["state"]["power_off_in_progress"] = True
    in_progress = service.set_power(False, manual_confirmation=True)
    assert in_progress["status"] == "power_off_in_progress"
    assert context["power"].enabled is True


def test_manual_power_off_preserves_phase1_handshake_and_gate_order() -> None:
    service, context = make_service(with_study=True)
    registry = context["speed_lease_registry"]
    generations = {}
    for axis in (1, 2):
        generations[axis] = registry.claim(axis)
        registry.set_command(axis, 10, now=10.0, angular_velocity_rad_s=0.1)

    result = service.set_power(False, manual_confirmation=True)

    assert result["status"] == "ok"
    assert result["phase1_study_power_cut_resolution"] == {"resolved": True}
    assert result["phase1_study_cancel_error"] == "cancel warning"
    assert context["power"].enabled is False
    assert context["state"]["power_off_in_progress"] is False
    assert all(registry.snapshot(axis).generation == generations[axis] + 1 for axis in (1, 2))
    assert all(registry.snapshot(axis).expires_at == 0 for axis in (1, 2))
    assert context["sample_window_clears"] == ["clear"]
    assert context["events"] == [
        ("prepare", 35.0),
        ("quiesce",),
        ("confirm", "phase1-1", 5.0, [{"node_id": 1}]),
    ]


def test_power_off_continues_to_gpio_when_can_io_lock_is_unavailable() -> None:
    service, context = make_service()
    context["io_lock"].acquire()
    try:
        result = service.set_power(False, manual_confirmation=True)
    finally:
        context["io_lock"].release()

    assert context["power"].enabled is False
    assert result["can_before_manual_power_cut"] == [
        {
            "node_id": 1,
            "status": "can_io_lock_timeout_hardware_cut_continues",
            "stop_command": "not_sent",
            "stop_readback_rpm": None,
            "disable_ack_statuses": None,
        },
        {
            "node_id": 2,
            "status": "can_io_lock_timeout_hardware_cut_continues",
            "stop_command": "not_sent",
            "stop_readback_rpm": None,
            "disable_ack_statuses": None,
        },
    ]
    assert result["encoder_auto_return_disable"]["state"] == "unknown"


def test_power_on_reconciliation_failure_is_reported_unknown() -> None:
    service, context = make_service(gpio=FakePowerLine(enabled=False), power_on_reconcile_error=OSError("owner unavailable"))

    result = service.set_power(True)

    assert result["status"] == "power_on_encoder_state_unknown"
    assert result["encoder_auto_return_reconciliation"]["state"] == "unknown"
    assert context["power"].enabled is True
    assert any(name == "encoder_auto_return_reconcile_unconfirmed" for name, _ in context["event_records"])


def test_gpio_change_error_is_recorded_and_reraised() -> None:
    service, context = make_service(gpio=FakePowerLine(fail_set=True))

    try:
        service.set_power(False, manual_confirmation=True)
    except GpioError:
        pass
    else:
        raise AssertionError("GPIO failure must propagate")

    assert context["event_records"][-1][0] == "motor_power_change_failed"
    assert context["event_records"][-1][1]["power_transition"] is True
    assert context["state"]["power_off_in_progress"] is False
