"""Coordinate explicit GPIO17 motor-power transitions.

This application service sequences the existing GPIO and monolithic CAN owner;
it never creates or replaces a CAN owner. Hardware-specific CAN commands remain
behind the injected ports so the transition policy can be tested independently.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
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


class Phase1PowerOffPort(Protocol):
    def prepare_power_off(self, *, timeout_seconds: float) -> Mapping[str, Any] | None: ...

    def confirm_power_cut(
        self,
        session_id: str,
        *,
        timeout_seconds: float,
        pre_cut_can_results: list[dict[str, Any]] | None = None,
    ) -> Mapping[str, Any]: ...


@dataclass(frozen=True)
class MotorPowerServicePorts:
    """Narrow resources and effects needed to sequence a power transition."""

    motor_power: MotorPowerLine
    motor_command_gate: LockPort
    io_lock: LockPort
    capture_reserved: Callable[[], bool]
    power_off_in_progress: Callable[[], bool]
    set_power_off_in_progress: Callable[[bool], None]
    phase1_study_service: Callable[[], Phase1PowerOffPort | None]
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
    phase1_prepare_timeout_seconds: float = 35.0
    phase1_confirm_timeout_seconds: float = 5.0


class MotorPowerService:
    """Own the sequencing for explicit motor-supply on/off transitions."""

    def __init__(self, ports: MotorPowerServicePorts) -> None:
        self._ports = ports

    def set_power(self, enabled: bool, *, manual_confirmation: bool = False) -> dict[str, Any]:
        ports = self._ports
        with ports.motor_command_gate:
            if ports.capture_reserved():
                return {
                    "status": "capture_owns_can",
                    "enabled": ports.motor_power.read().logical_on,
                    "reason": "finish or cancel the stationary Encoder capture before changing GPIO17",
                }
            if ports.power_off_in_progress():
                return {
                    "status": "power_off_in_progress",
                    "enabled": ports.motor_power.read().logical_on,
                    "reason": "motor power transition is being coordinated",
                }
            if enabled or not manual_confirmation:
                return self._set_power_unlocked(
                    enabled,
                    manual_confirmation=manual_confirmation,
                )
            ports.set_power_off_in_progress(True)

        study_service = ports.phase1_study_service()
        preparation: Mapping[str, Any] | None = None
        try:
            # Phase 1 cleanup must acquire motor_command_gate to stop/disable the
            # drives, so cancellation and join happen after releasing that gate.
            if study_service is not None:
                preparation = study_service.prepare_power_off(
                    timeout_seconds=ports.phase1_prepare_timeout_seconds
                )
            try:
                with ports.motor_command_gate:
                    result = self._set_power_unlocked(
                        False,
                        manual_confirmation=manual_confirmation,
                    )
            except Exception:
                if preparation is not None and study_service is not None:
                    session_id = preparation.get("session_id")
                    try:
                        power_is_off = not ports.motor_power.read().logical_on
                    except Exception:
                        power_is_off = False
                    if isinstance(session_id, str) and power_is_off:
                        study_service.confirm_power_cut(
                            session_id,
                            timeout_seconds=ports.phase1_confirm_timeout_seconds,
                        )
                raise
            if preparation is not None and study_service is not None:
                session_id = preparation.get("session_id")
                if isinstance(session_id, str) and not ports.motor_power.read().logical_on:
                    result["phase1_study_power_cut_resolution"] = study_service.confirm_power_cut(
                        session_id,
                        timeout_seconds=ports.phase1_confirm_timeout_seconds,
                        pre_cut_can_results=result.get("can_before_manual_power_cut"),
                    )
                if preparation.get("cancel_error") is not None:
                    result["phase1_study_cancel_error"] = preparation["cancel_error"]
            return result
        finally:
            with ports.motor_command_gate:
                ports.set_power_off_in_progress(False)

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
