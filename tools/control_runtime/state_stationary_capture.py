"""Stationary encoder capture coordination and conflict resolution."""

from __future__ import annotations

import threading
import time
from datetime import datetime, timezone
from typing import Any

from control_runtime.state_constants import AXES, CAN_COMMAND_TIMEOUT, CAN_STATUS_TIMEOUT
from gimbalctl.encoder.stationary_preflight_evidence import PreflightFailureCode
from gimbalctl.encoder.stationary_preflight_probe import collect_stationary_preflight_probe


class ApiStateStationaryCaptureMixin:
    """Stationary capture lifecycle and experiment conflict handling."""

    def _stationary_encoder_capture_preflight(self) -> dict[str, Any]:
        """Verify relaxed, stationary drives and disabled auto-return via the sole owner."""
        observed_at_utc = datetime.now(timezone.utc).isoformat()
        observed_started_ns = time.monotonic_ns()

        def result(
            ready: bool,
            reason: str | None = None,
            reason_code: PreflightFailureCode | None = None,
            **fields: Any,
        ) -> dict[str, Any]:
            return {
                "ready": ready,
                "reason": reason,
                "reason_code": None if reason_code is None else reason_code.value,
                "observation_started_at_utc": observed_at_utc,
                "observation_started_monotonic_ns": observed_started_ns,
                "observation_finished_monotonic_ns": time.monotonic_ns(),
                "motor_commands_sent": False,
                **fields,
            }

        if not self.motor_power.read().logical_on:
            return result(False, "motor_power_gpio17_is_off", PreflightFailureCode.MOTOR_POWER_OFF)
        if self.motion_runtime.has_active_motion() or any(
            self.motion_runtime.has_reference(node_id) for node_id in AXES
        ):
            return result(
                False,
                "planned_motion_or_reference_is_active",
                PreflightFailureCode.MOTION_ACTIVE,
            )
        if self._active_speed_nodes():
            return result(False, "speed_control_lease_is_active", PreflightFailureCode.SPEED_LEASE_ACTIVE)
        with self._experiment_lock:
            if self._experiment_session_id is not None:
                return result(False, "another_experiment_owns_can", PreflightFailureCode.EXPERIMENT_ACTIVE)
        if not self.io_lock.acquire(timeout=CAN_COMMAND_TIMEOUT):
            return result(False, "can_control_channel_busy", PreflightFailureCode.CAN_CHANNEL_BUSY)
        try:
            with self.bus_session() as bus:
                owner = self.current_can_owner()
                if owner is None or not owner.running:
                    return result(False, "existing_can_owner_not_running", PreflightFailureCode.OWNER_NOT_RUNNING)
                axis_to_node = dict(owner.encoder_feedback.axis_to_node)
                probe = collect_stationary_preflight_probe(
                    bus,
                    owner.encoder_feedback,
                    axis_to_node,
                    status_timeout=CAN_STATUS_TIMEOUT,
                )
                if probe.failure_reason is not None:
                    failure_code = PreflightFailureCode(probe.failure_code)
                    return result(
                        False,
                        probe.failure_reason,
                        failure_code,
                        axes_to_node=axis_to_node,
                        axes=probe.axes,
                        auto_return=probe.auto_return,
                    )
                return result(
                    True,
                    axes_to_node=axis_to_node,
                    axes=probe.axes,
                    auto_return=probe.auto_return,
                    motor_power_gpio17_on=True,
                )
        finally:
            self.io_lock.release()

    def start_stationary_encoder_capture(
        self,
        poll_interval_ms: int | None = None,
        *,
        poll_interval_us: int | None = None,
    ) -> dict[str, Any]:
        return self.encoder_capture_coordinator.start_polling(
            poll_interval_ms,
            poll_interval_us=poll_interval_us,
        )

    def start_auto_return_encoder_capture(self, period_ms: int = 50) -> dict[str, Any]:
        return self.encoder_capture_coordinator.start_auto_return(period_ms)

    def finish_auto_return_encoder_capture(self, *, cancel: bool) -> dict[str, Any]:
        return self.encoder_capture_coordinator.finish_auto_return(cancel=cancel)

    def finish_stationary_encoder_capture(
        self, *, cancel: bool, emergency_stop: bool = False
    ) -> dict[str, Any]:
        return self.encoder_capture_coordinator.finish_polling(
            cancel=cancel,
            emergency_stop=emergency_stop,
        )

    def stationary_capture_experiment_conflict(self) -> dict[str, str] | None:
        """Reject experiment starts while either stationary capture owns feedback."""
        return self.encoder_capture_coordinator.experiment_conflict()

    def _invalidate_stationary_capture_for_emergency_stop(
        self, *, source: str = "emergency_stop"
    ) -> None:
        """Compatibility entrypoint; the coordinator owns capture cancellation."""
        self.encoder_capture_coordinator.request_cancel_for_stop(source=source)

    def stationary_capture_reserved(self) -> bool:
        """Return whether either stationary Encoder mode owns shared feedback."""
        coordinator = getattr(self, "encoder_capture_coordinator", None)
        if coordinator is not None:
            return coordinator.is_reserved()
        return self._stationary_encoder_capture_reserved

    @property
    def _stationary_encoder_capture_reserved(self) -> bool:
        """Deprecated field compatibility; production callers use the coordinator."""
        coordinator = getattr(self, "encoder_capture_coordinator", None)
        if coordinator is not None:
            return coordinator.is_reserved()
        return False

    @_stationary_encoder_capture_reserved.setter
    def _stationary_encoder_capture_reserved(self, value: bool) -> None:
        coordinator = getattr(self, "encoder_capture_coordinator", None)
        if coordinator is not None:
            coordinator.set_reservation_for_compatibility(value)

    @property
    def _stationary_capture_finalize_thread(self) -> threading.Thread | None:
        """Compatibility access for bounded shutdown/reaper tests."""
        return self.encoder_capture_coordinator.finalizer_thread
