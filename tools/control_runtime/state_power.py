"""Motor power observation and power cut management."""

from __future__ import annotations

import time
from typing import Any

from control_runtime.motor_power_service import MotorPowerService, MotorPowerServicePorts
from control_runtime.state_constants import (
    AUTOMATIC_MOTOR_POWER_CUT,
    AXES,
    MANUAL_POWER_CUT_CONFIRMATION_FIELD,
    MOTION_POWER_OBSERVATION_MAX_AGE_SECONDS,
    MOTOR_POWER_OBSERVATION_INTERVAL_SECONDS,
    POWER_CUT_CAN_TIMEOUT,
    POWER_CUT_IO_LOCK_TIMEOUT,
    SPEED_ACCELERATION,
)
from control_runtime.state_helpers import _gpio_payload
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.hardware.gpio import GpioError, GpioState


class ApiStatePowerMixin:
    """Power observation loops and emergency power-off handling."""

    def _publish_motor_power_observation(
        self,
        state: GpioState | None,
        *,
        error: str | None = None,
        observed_at: float | None = None,
    ) -> None:
        sample_time = time.monotonic() if observed_at is None else observed_at
        lock = getattr(self, "_motor_power_observation_lock", None)
        if lock is None:
            self._motor_power_observation = state
            self._motor_power_observed_at = sample_time
            self._motor_power_observation_error = error
            return
        power_went_off = False
        with lock:
            if sample_time < self._motor_power_observed_at:
                return
            previous = self._motor_power_observation
            power_went_off = (
                previous is not None
                and previous.logical_on
                and state is not None
                and not state.logical_on
            )
            self._motor_power_observation = state
            self._motor_power_observed_at = sample_time
            self._motor_power_observation_error = error
        if power_went_off:
            owner = self.current_can_owner()
            if owner is not None:
                owner.encoder_feedback.mark_auto_return_unknown()

    def _motion_motor_power_state(
        self,
        *,
        now: float | None = None,
    ) -> tuple[bool | None, str | None]:
        now = time.monotonic() if now is None else now
        with self._motor_power_observation_lock:
            state = self._motor_power_observation
            observed_at = self._motor_power_observed_at
            error = self._motor_power_observation_error
        if state is None:
            return None, error or "GPIO17 power state is unavailable"
        age = now - observed_at
        if age < 0.0 or age > MOTION_POWER_OBSERVATION_MAX_AGE_SECONDS:
            return None, "GPIO17 power observation is stale"
        return state.logical_on, None

    def _session_motor_power_is_on(self) -> bool:
        """Power state for every bus-session entry (once per motion tick).

        A fresh cached 'on' observation is trusted; anything else (off, stale,
        unavailable) pays one real `pinctrl` read, because a wrongly assumed 'off'
        would skip the drive 0x01 reconcile while a wrongly assumed 'on' only
        retries it.
        """

        try:
            on, _ = self._motion_motor_power_state()
        except AttributeError:  # observation state not built yet (construction)
            on = None
        if on is True:
            return True
        return self.motor_power.read().logical_on

    def _motor_power_observation_loop(self) -> None:
        while not self._motor_power_stop.wait(MOTOR_POWER_OBSERVATION_INTERVAL_SECONDS):
            try:
                state = self.motor_power.read()
                error = None
            except GpioError as exc:
                state = None
                error = f"{type(exc).__name__}: {exc}"
            # `pinctrl` runs as a subprocess and may be delayed by the OS.
            # Timestamp the completed observation, not the start of that
            # subprocess, or a valid read can already exceed the freshness
            # limit before it is published.
            self._publish_motor_power_observation(
                state,
                error=error,
                observed_at=time.monotonic(),
            )

    def set_motor_power(
        self,
        enabled: bool,
        *,
        manual_confirmation: bool = False,
    ) -> dict[str, Any]:
        """Preserve the public API while delegating transition ownership."""
        return self._motor_power_service.set_power(
            enabled,
            manual_confirmation=manual_confirmation,
        )

    def _build_motor_power_service(self) -> MotorPowerService:
        """Compose the transition service from narrow API-owned hardware ports."""
        return MotorPowerService(
            MotorPowerServicePorts(
                motor_power=self.motor_power,
                motor_command_gate=self._motor_command_gate,
                io_lock=self.io_lock,
                capture_reserved=self.encoder_capture_coordinator.is_reserved,
                power_off_in_progress=lambda: getattr(self, "_power_off_in_progress", False),
                set_power_off_in_progress=lambda value: setattr(self, "_power_off_in_progress", value),
                phase1_study_service=lambda: getattr(self, "phase1_study_service", None),
                prepare_runtime_power_off=self._prepare_runtime_for_power_off,
                speed_lease_registry=self.speed_lease_registry,
                clear_motion_sample_window=self._clear_motion_sample_window,
                best_effort_power_cut_can_cleanup=self._best_effort_power_cut_can_cleanup,
                publish_motor_power_observation=self._publish_motor_power_observation,
                record_event=self._record_event,
                clear_can_enabled_cache=self._clear_can_enabled_cache,
                bus_session=self.bus_session,
                gpio_payload=_gpio_payload,
                manual_power_cut_confirmation_field=MANUAL_POWER_CUT_CONFIRMATION_FIELD,
                automatic_motor_power_cut=AUTOMATIC_MOTOR_POWER_CUT,
                axes=tuple(AXES),
                power_cut_io_lock_timeout=POWER_CUT_IO_LOCK_TIMEOUT,
            )
        )

    def _prepare_runtime_for_power_off(self) -> None:
        for runtime_name in ("experiment_runtime",):
            runtime = getattr(self, runtime_name, None)
            if runtime is not None:
                runtime.cancel()
        motion_runtime = getattr(self, "motion_runtime", None)
        if motion_runtime is not None:
            with self._position_setpoint_gate:
                motion_runtime.deactivate_all(ended_by="api")
            self._record_path_ends()

    def _clear_can_enabled_cache(self) -> None:
        with self._can_enabled_lock:
            for node_id in AXES:
                self._can_enabled_cache[node_id] = None

    def _best_effort_power_cut_can_cleanup(self) -> tuple[list[dict[str, Any]], dict[str, Any] | None]:
        """Try CAN stop/disable while bounded by the power-off I/O lock wait.

        GPIO17 is still cut when the CAN owner is unavailable; the caller owns
        and performs that physical isolation after this best-effort attempt.
        """
        can_results: list[dict[str, Any]] = []
        encoder_auto_return_disable: dict[str, Any] | None = None
        try:
            with self.bus_session() as bus:
                owner = self.current_can_owner()
                if owner is not None and owner.bus is bus and owner.running:
                    try:
                        owner.reconcile_auto_return_disabled(force=True)
                        encoder_auto_return_disable = {
                            "state": "disabled_acknowledged",
                            "axes": [1, 2],
                        }
                    except (GimbalCanError, OSError) as exc:
                        encoder_auto_return_disable = {
                            "state": "unknown",
                            "error": f"{type(exc).__name__}: {exc}",
                        }
                for node_id in AXES:
                    try:
                        bus.send_speed(
                            node_id,
                            speed_rpm=0,
                            clockwise=False,
                            acceleration=SPEED_ACCELERATION,
                        )
                        stop_readback, stop_attempts = self._read_speed_with_retries(bus, node_id)
                        disable_statuses = bus.enable(
                            node_id,
                            enabled=False,
                            timeout=POWER_CUT_CAN_TIMEOUT,
                        )
                        self._set_can_enabled(node_id, False if disable_statuses else None)
                        result = {
                            "node_id": node_id,
                            "stop_command": "one_way_f6",
                            "stop_readback_rpm": stop_readback.rpm,
                            "stop_verification_attempts": stop_attempts,
                            "disable_ack_statuses": disable_statuses,
                        }
                        if stop_readback.rpm != 0 or not disable_statuses:
                            result["status"] = "can_ack_unavailable_hardware_cut_continues"
                        can_results.append(result)
                    except (GimbalCanError, OSError) as exc:
                        can_results.append(
                            {
                                "node_id": node_id,
                                "status": "can_relax_outcome_unknown",
                                "error": f"{type(exc).__name__}: {exc}",
                                "stop_command": "unknown",
                                "stop_readback_rpm": None,
                                "disable_ack_statuses": None,
                            }
                        )
        except (GimbalCanError, OSError) as exc:
            can_results.append({"status": "can_bus_unavailable", "error": str(exc)})
            encoder_auto_return_disable = {
                "state": "unknown",
                "error": f"{type(exc).__name__}: {exc}",
            }
        return can_results, encoder_auto_return_disable
