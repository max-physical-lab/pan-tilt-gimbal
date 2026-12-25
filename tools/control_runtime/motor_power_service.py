"""Coordinate explicit GPIO17 motor-power transitions.

This application service sequences the existing GPIO and CAN owner;
it never creates or replaces a CAN owner. Hardware-specific CAN commands remain
behind the injected ports so the transition policy can be tested independently.
"""

from __future__ import annotations

from collections.abc import Callable
from contextlib import AbstractContextManager
from dataclasses import dataclass
from typing import Any, Protocol

from gimbalctl.hardware.gpio import GpioError, GpioState
from gimbalctl.can.errors import GimbalCanError
from control_runtime.speed_lease_registry import SpeedLeaseRegistry


class MotorPowerLine(Protocol):
    def read(self) -> GpioState: ...

    def set(self, enabled: bool) -> GpioState: ...


class LockPort(Protocol):
    def acquire(self, blocking: bool = True, timeout: float = -1) -> bool: ...

    def release(self) -> None: ...

    def __enter__(self) -> LockPort: ...

    def __exit__(self, exc_type: Any, exc_value: Any, traceback: Any) -> None: ...


@dataclass(frozen=True)
class MotorPowerServicePorts:
    """Narrow resources and effects needed to sequence a power transition."""

    motor_power: MotorPowerLine
    motor_command_gate: LockPort
    io_lock: LockPort
    prepare_runtime_power_off: Callable[[], None]
    speed_lease_registry: SpeedLeaseRegistry
    clear_motion_sample_window: Callable[[], None]
    best_effort_power_cut_can_cleanup: Callable[
        [], tuple[list[dict[str, Any]], dict[str, Any] | None]
    ]
    publish_motor_power_observation: Callable[[GpioState], None]
    record_event: Callable[..., Any]
    clear_can_enabled_cache: Callable[[], None]
    bus_session: Callable[[], AbstractContextManager[Any]]
    gpio_payload: Callable[[GpioState], dict[str, Any]]
    manual_power_cut_confirmation_field: str
    automatic_motor_power_cut: bool
    axes: tuple[int, ...]
    power_cut_io_lock_timeout: float


class MotorPowerService:
    """Own the sequencing for explicit motor-supply on/off transitions."""

    def __init__(self, ports: MotorPowerServicePorts) -> None:
        self._ports = ports

    def set_power(self, enabled: bool, *, manual_confirmation: bool = False) -> dict[str, Any]:
        with self._ports.motor_command_gate:
            return self._set_power_unlocked(enabled, manual_confirmation=manual_confirmation)

    def _set_power_unlocked(self, enabled: bool, *, manual_confirmation: bool) -> dict[str, Any]:
        ports = self._ports
        if not enabled and not manual_confirmation:
            gpio = ports.motor_power.read()
            ports.record_event(
                "motor_power_off_rejected",
                source="api",
                reason="manual_confirmation_required_power_unchanged",
                details={
                    "requested_enabled": False,
                    "physical_power_cut": "manual_only",
                    "confirmation_field": ports.manual_power_cut_confirmation_field,
                },
                gpio=gpio,
            )
            return {
                "status": "manual_confirmation_required",
                "enabled": gpio.logical_on,
                "gpio": ports.gpio_payload(gpio),
                "reason": "physical motor power cut requires explicit manual confirmation",
            }

        if not enabled:
            ports.prepare_runtime_power_off()
            ports.speed_lease_registry.supersede_many_with_zero(ports.axes)
            ports.clear_motion_sample_window()

        can_results: list[dict[str, Any]] = []
        encoder_auto_return_disable: dict[str, Any] | None = None
        if not enabled:
            if ports.io_lock.acquire(timeout=ports.power_cut_io_lock_timeout):
                try:
                    can_results, encoder_auto_return_disable = ports.best_effort_power_cut_can_cleanup()
                    return self._complete_transition(
                        enabled,
                        manual_confirmation=manual_confirmation,
                        can_results=can_results,
                        encoder_auto_return_disable=encoder_auto_return_disable,
                    )
                finally:
                    ports.io_lock.release()
            can_results = [
                {
                    "node_id": node_id,
                    "status": "can_io_lock_timeout_hardware_cut_continues",
                    "stop_command": "not_sent",
                    "stop_readback_rpm": None,
                    "disable_ack_statuses": None,
                }
                for node_id in ports.axes
            ]
            encoder_auto_return_disable = {
                "state": "unknown",
                "error": "CAN I/O lock was unavailable before the bounded power-cut deadline",
            }
        if enabled:
            with ports.io_lock:
                return self._complete_transition(
                    enabled,
                    manual_confirmation=manual_confirmation,
                    can_results=can_results,
                    encoder_auto_return_disable=encoder_auto_return_disable,
                )
        return self._complete_transition(
            enabled,
            manual_confirmation=manual_confirmation,
            can_results=can_results,
            encoder_auto_return_disable=encoder_auto_return_disable,
        )

    def _complete_transition(
        self,
        enabled: bool,
        *,
        manual_confirmation: bool,
        can_results: list[dict[str, Any]],
        encoder_auto_return_disable: dict[str, Any] | None,
    ) -> dict[str, Any]:
        ports = self._ports
        try:
            gpio = ports.motor_power.set(enabled)
        except GpioError as exc:
            ports.record_event(
                "motor_power_change_failed",
                source="api",
                reason="explicit_motor_power_command",
                details={"enabled": enabled, "error": f"{type(exc).__name__}: {exc}"},
                power_transition=True,
            )
            raise
        ports.publish_motor_power_observation(gpio)
        ports.record_event(
            "motor_power_on" if enabled else "motor_power_off",
            source="api",
            reason="explicit_motor_power_command" if enabled else "explicit_manual_power_cut",
            details={
                "requested_enabled": enabled,
                "manual_confirmation": manual_confirmation,
                "automatic_motor_power_cut": ports.automatic_motor_power_cut,
                "encoder_auto_return_state": "unknown" if not gpio.logical_on else "reconcile_pending",
                "encoder_auto_return_disable": encoder_auto_return_disable,
            },
            gpio=gpio,
            power_transition=True,
        )
        if enabled:
            ports.speed_lease_registry.clear(ports.axes)
            ports.clear_can_enabled_cache()
        power_on_reconciliation: dict[str, Any] | None = None
        if gpio.logical_on:
            try:
                # bus_session starts/reuses the sole owner and reconciles unknown
                # axes before yielding; this service never opens another bus.
                with ports.bus_session():
                    pass
                power_on_reconciliation = {"state": "disabled_acknowledged"}
            except (GimbalCanError, GpioError, OSError) as exc:
                power_on_reconciliation = {
                    "state": "unknown",
                    "error": f"{type(exc).__name__}: {exc}",
                }
                ports.record_event(
                    "encoder_auto_return_reconcile_unconfirmed",
                    source="motor_power_on",
                    reason="polling_remains_inhibited_until_disable_ack",
                    details=power_on_reconciliation,
                )
        return {
            "status": (
                "ok"
                if not gpio.logical_on or power_on_reconciliation is None
                or power_on_reconciliation["state"] == "disabled_acknowledged"
                else "power_on_encoder_state_unknown"
            ),
            "enabled": gpio.logical_on,
            "gpio": ports.gpio_payload(gpio),
            "can_before_manual_power_cut": can_results,
            "encoder_auto_return_disable": encoder_auto_return_disable,
            "encoder_auto_return_reconciliation": power_on_reconciliation,
            "meaning": "LR7843 GPIO17 motor supply" if enabled else "LR7843 GPIO17 motor supply manually cut",
        }
