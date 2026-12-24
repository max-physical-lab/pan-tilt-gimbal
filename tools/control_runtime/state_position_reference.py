"""Position reference capture, encoder feedback, and waypoint planning."""

from __future__ import annotations

import time
from http import HTTPStatus
from typing import Any

from control_runtime.position_control_service import PositionControlService, PositionControlServicePorts
from control_runtime.state_constants import (
    AXES,
    CAN_COMMAND_TIMEOUT,
    CAN_STATUS_TIMEOUT,
    ENCODER_AUTO_RETURN_MIN_PERIOD_MS,
    POSITION_ENCODER_TIMEOUT_RETRIES,
)
from control_runtime.state_helpers import _validate_axis
from gimbalctl.can.errors import CanProtocolError, CanTimeout, GimbalCanError
from gimbalctl.hardware.gpio import GpioError
from gimbalctl.motion.feedback_cycle import MotionReadbackCycleStatus
from gimbalctl.motion.feedback_cycle_capture import capture_motion_feedback_cycle
from gimbalctl.motion.position_controller import POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS


class ApiStatePositionReferenceMixin:
    """Position capture lifecycle, encoder observation, and motion planning."""

    def capture_position_reference(
        self,
        node_id: int,
        *,
        minimum_angle_deg: float | None = None,
        maximum_angle_deg: float | None = None,
    ) -> dict[str, Any]:
        """Capture 0x31 as a temporary reference without homing or zeroing."""

        _validate_axis(node_id)
        if not self.motor_power.read().logical_on:
            return {"status": "blocked", "node_id": node_id, "reason": "motor_power_gpio17_is_off"}
        can_enabled = self._get_can_enabled(node_id)
        if can_enabled is not True:
            return {
                "status": "blocked",
                "node_id": node_id,
                "reason": "CAN enable must be confirmed before capturing a planned-position reference",
            }
        with self._control_command():
            if not self.io_lock.acquire(timeout=CAN_COMMAND_TIMEOUT):
                return {"status": "busy", "node_id": node_id, "reason": "CAN control channel is busy"}
            try:
                if not self.motor_power.read().logical_on:
                    return {"status": "blocked", "node_id": node_id, "reason": "motor_power_gpio17_is_off"}
                with self.bus_session() as bus:
                    enabled = bus.read_enable(node_id, timeout=CAN_STATUS_TIMEOUT)
                    if enabled is not True:
                        self._set_can_enabled(node_id, enabled)
                        return {
                            "status": "blocked",
                            "node_id": node_id,
                            "can_enabled": enabled,
                            "reason": "CAN enable could not be confirmed",
                        }
                    coordinate = bus.read_encoder(node_id, timeout=CAN_STATUS_TIMEOUT)
                    speed = bus.read_speed(node_id, timeout=CAN_STATUS_TIMEOUT)
                    subdivision = bus.read_subdivision(node_id, timeout=CAN_STATUS_TIMEOUT)
                self._set_can_enabled(node_id, True)
                with self._position_setpoint_gate:
                    result = self.motion_runtime.capture_reference(
                        node_id,
                        coordinate_counts=int(coordinate.axis),
                        speed_rpm=int(speed.rpm),
                        motor_subdivision=subdivision,
                        minimum_angle_deg=minimum_angle_deg,
                        maximum_angle_deg=maximum_angle_deg,
                    )
                result["measured_speed_rpm"] = int(speed.rpm)
                self._claim_speed(node_id)
                self._set_speed_lease(node_id, 0)
                self.speed_lease_registry.end_claim(node_id)
            finally:
                self.io_lock.release()
        self._record_event(
            "planned_position_reference_captured",
            source="operator_panel",
            reason="captured_current_encoder_coordinate_without_homing_or_zeroing",
            details={"node_id": node_id, **result},
        )
        return {"status": "ok", "motion": result}

    def read_motor_subdivision(self, node_id: int) -> dict[str, Any]:
        """Read subdivision through the monolithic CAN owner while the drive is relaxed."""

        _validate_axis(node_id)
        if not self.motor_power.read().logical_on:
            return {"status": "blocked", "node_id": node_id, "reason": "motor_power_gpio17_is_off"}
        with self._motor_command_gate:
            if self.stationary_capture_reserved():
                return {
                    "status": "blocked",
                    "node_id": node_id,
                    "reason": "stationary_encoder_capture_owns_can_polling",
                }
            with self._experiment_lock:
                if self._experiment_session_id is not None:
                    return {"status": "busy", "node_id": node_id, "reason": "experiment_owns_can"}
            if self.motion_runtime.has_active_motion() or self._active_speed_nodes():
                return {"status": "busy", "node_id": node_id, "reason": "motion_or_speed_lease_active"}
            if not self.io_lock.acquire(timeout=CAN_COMMAND_TIMEOUT):
                return {"status": "busy", "node_id": node_id, "reason": "can_control_channel_busy"}
            try:
                with self.bus_session() as bus:
                    enabled = bus.read_enable(node_id, timeout=CAN_STATUS_TIMEOUT)
                    speed = bus.read_speed(
                        node_id,
                        timeout=CAN_STATUS_TIMEOUT,
                        collect_window=0.0,
                    )
                    if enabled or speed.rpm != 0:
                        return {
                            "status": "blocked",
                            "node_id": node_id,
                            "can_enabled": enabled,
                            "speed_rpm": speed.rpm,
                            "reason": "driver_must_be_disabled_and_stopped_for_diagnostic",
                        }
                    subdivision = bus.read_subdivision(node_id, timeout=CAN_STATUS_TIMEOUT)
                return {
                    "status": "ok",
                    "node_id": node_id,
                    "motor_subdivision": subdivision,
                    "can_enabled": False,
                    "speed_rpm": 0,
                    "motion": self.motion_runtime.snapshot()["axes"][str(node_id)],
                }
            finally:
                self.io_lock.release()

    def can_enabled_snapshot(self) -> dict[int, bool | None]:
        with self._can_enabled_lock:
            return dict(self._can_enabled_cache)

    def can_enabled(self, node_id: int) -> bool | None:
        return self._get_can_enabled(node_id)

    def _get_can_enabled(self, node_id: int) -> bool | None:
        with self._can_enabled_lock:
            return self._can_enabled_cache.get(node_id)

    def _set_can_enabled(self, node_id: int, enabled: bool | None) -> None:
        with self._can_enabled_lock:
            self._can_enabled_cache[node_id] = enabled

    def _build_position_control_service(self) -> PositionControlService:
        """Compose the request service from this ApiState's current resources."""

        return PositionControlService(
            PositionControlServicePorts(
                motion_runtime=self.motion_runtime,
                motor_command_gate=self._motor_command_gate,
                position_setpoint_gate=self._position_setpoint_gate,
                experiment_gate=self._experiment_lock,
                power_is_on=lambda: self.motor_power.read().logical_on,
                power_off_in_progress=lambda: getattr(self, "_power_off_in_progress", False),
                can_enabled_snapshot=self.can_enabled_snapshot,
                experiment_owner=lambda: (
                    self._experiment_session_id,
                    self._experiment_motion_mode,
                ),
                speed_lease_registry=self.speed_lease_registry,
                record_event=self._record_event,
                record_path_ends=self._record_path_ends,
                request_status_refresh=self.request_status_refresh,
                get_t_ref_diagnostics=lambda: self._t_ref_path_diagnostics,
                set_t_ref_diagnostics=self._set_t_ref_path_diagnostics,
                refresh_settled_feedback=self._refresh_settled_axis_feedback,
                axes=tuple(AXES),
                set_slot_polling=self._set_slot_polling,
            )
        )

    def _refresh_settled_axis_feedback(self) -> None:
        """Take one fresh encoder/speed read of idle settled axes before a path is admitted.

        Settled axes are not polled by the (motion-only) position loop, so their
        feedback age otherwise only grows and every follow-up path would be blocked.
        """

        motion_axes = self.motion_runtime.snapshot()["axes"]
        due = [
            node_id
            for node_id in AXES
            if motion_axes[str(node_id)]["state"] == "settled"
            and (
                motion_axes[str(node_id)]["feedback_age_seconds"] is None
                or motion_axes[str(node_id)]["feedback_age_seconds"] > POSITION_STOPPED_FEEDBACK_MAX_AGE_SECONDS / 2
            )
        ]
        if not due or not self.io_lock.acquire(timeout=CAN_COMMAND_TIMEOUT):
            return
        try:
            owner = self.current_can_owner()
            owner_id = str(getattr(owner, "instance_id", self.runtime_identity["process_instance_id"]))
            with self.bus_session() as bus:
                for node_id in due:
                    coordinate, speed, cycle = capture_motion_feedback_cycle(
                        self.motion_runtime,
                        bus,
                        node_id,
                        owner_instance_id=owner_id,
                        timeout_seconds=CAN_STATUS_TIMEOUT,
                        encoder_timeout_retries=POSITION_ENCODER_TIMEOUT_RETRIES,
                    )
                    with self._position_setpoint_gate:
                        self.motion_runtime.update_feedback(
                            node_id,
                            coordinate_counts=coordinate.axis,
                            speed_rpm=int(speed.rpm),
                            now=time.monotonic(),
                            readback_cycle=cycle if cycle.status is MotionReadbackCycleStatus.COMPLETE else None,
                        )
        except (GimbalCanError, GpioError, OSError, TimeoutError, ValueError):
            return  # admission then reports the stale feedback itself
        finally:
            self.io_lock.release()

    def _set_t_ref_path_diagnostics(self, diagnostics: dict[str, Any] | None) -> None:
        self._t_ref_path_diagnostics = diagnostics

    def set_planned_position_target(
        self, node_id: int, target_degrees: float, *, start_by: float | None = None
    ) -> dict[str, Any]:
        return self.position_control_service.set_planned_position_target(node_id, target_degrees, start_by=start_by)

    def set_planned_waypoints(
        self,
        waypoints: list[dict[int, float]],
        *,
        require_active_retarget: bool = False,
    ) -> dict[str, Any]:
        return self.position_control_service.set_planned_waypoints(
            waypoints,
            require_active_retarget=require_active_retarget,
        )

    def set_latest_planned_pose(
        self, waypoints: list[dict[int, float]], *, start_by: float | None = None
    ) -> dict[str, Any]:
        return self.position_control_service.set_latest_planned_pose(waypoints, start_by=start_by)

    def motion_path_status_snapshot(self) -> dict[str, Any]:
        return self.position_control_service.motion_path_status_snapshot()

    def set_planned_t_ref_path(
        self,
        waypoints: list[dict[int, float]],
        *,
        t_ref_seconds: float,
        update_rate_hz: int,
        experiment_session_id: str | None = None,
        encoder_poll_hz: int | None = None,
        start_by: float | None = None,
    ) -> dict[str, Any]:
        return self.position_control_service.set_planned_t_ref_path(
            waypoints,
            t_ref_seconds=t_ref_seconds,
            update_rate_hz=update_rate_hz,
            experiment_session_id=experiment_session_id,
            encoder_poll_hz=encoder_poll_hz,
            start_by=start_by,
        )

    def set_planned_position_update_rate(self, update_rate_hz: int) -> dict[str, Any]:
        return self.position_control_service.set_planned_position_update_rate(update_rate_hz)

    def motion_limits_snapshot(self) -> dict[str, Any]:
        return self.position_control_service.motion_limits_snapshot()

    def set_motion_limits(self, node_id: int, limits: dict[str, float]) -> dict[str, Any]:
        return self.position_control_service.set_motion_limits(node_id, limits)

    def preview_t_ref_path(
        self,
        waypoints: list[dict[int, float]],
        *,
        t_ref_seconds: float,
        update_rate_hz: int,
        points: int,
    ) -> dict[str, Any]:
        return self.position_control_service.preview_t_ref_path(
            waypoints, t_ref_seconds=t_ref_seconds, update_rate_hz=update_rate_hz, points=points
        )

    def stop_planned_position(self, node_id: int, *, source: str = "operator_panel") -> dict[str, Any]:
        return self.position_control_service.stop_planned_position(node_id, source=source)

    def release_position_reference(self, node_id: int, *, source: str = "operator_panel") -> dict[str, Any]:
        return self.position_control_service.release_position_reference(node_id, source=source)

    def _update_encoder_velocity(
        self,
        node_id: int,
        *,
        observed_at: float,
        raw_counts: int,
        sequence: int | None,
    ) -> dict[str, Any]:
        tracker = getattr(self, "_encoder_velocity_tracker", None)
        if sequence is not None and tracker is not None:
            return tracker.update_sample(
                node_id,
                sequence=sequence,
                observed_at=observed_at,
                raw_counts=raw_counts,
            )
        result = self._encoder_velocity_estimators[node_id].update(observed_at, raw_counts)
        return result

    def _encoder_feedback_payload(self) -> dict[str, Any]:
        owner = self.current_can_owner()
        if owner is None:
            return {
                "state": "not_started",
                "receive": None,
                "axes": {
                    str(node_id): {
                        "axis": node_id,
                        "node_id": node_id,
                        "sample_count": 0,
                        "latest_sequence": 0,
                        "latest_age_seconds": None,
                        "mean_period_seconds": None,
                        "minimum_period_seconds": None,
                        "maximum_period_seconds": None,
                        "measured_rate_hz": None,
                        "poll_requests": 0,
                        "poll_responses": 0,
                        "poll_timeouts": 0,
                        "late_poll_responses": 0,
                        "request_errors": 0,
                        "protocol_errors": 0,
                        "backpressure_events": 0,
                        "ring_overwrites": 0,
                        "auto_return_state": "unknown",
                        "auto_return_period_ms": None,
                        "auto_return_uncertain": True,
                        "auto_return_sample_count": 0,
                        "auto_return_latest_age_seconds": None,
                        "auto_return_mean_period_seconds": None,
                        "auto_return_measured_rate_hz": None,
                        "latest": None,
                        "motion_tick_latest": None,
                        "motion_tick_dropped": 0,
                    }
                    for node_id in AXES
                },
                "tx": None,
            }
        return owner.feedback_snapshot()

    def set_encoder_auto_return(
        self,
        node_id: int,
        period_ms: int,
        allow_unsafe_period: bool = False,
    ) -> tuple[HTTPStatus, dict[str, Any]]:
        """Configure one axis's 0x35 stream through the existing CAN owner; ``allow_unsafe_period`` lifts the 4 ms floor for a deliberate bus-failure reproduction."""

        if isinstance(node_id, bool) or not isinstance(node_id, int):
            raise ValueError("node_id must be the integer 1 or 2")
        _validate_axis(node_id)
        if isinstance(period_ms, bool) or not isinstance(period_ms, int) or not 0 <= period_ms <= 0xFFFF:
            raise ValueError("period_ms must be an integer from 0 to 65535; zero disables auto-return")
        if 0 < period_ms < ENCODER_AUTO_RETURN_MIN_PERIOD_MS:
            if allow_unsafe_period is not True:
                raise ValueError(
                    f"period_ms {period_ms} would make the servo's 0x35 frames collide with the F5 frames on their shared CAN ID; "
                    f"use 0 (off) or at least {ENCODER_AUTO_RETURN_MIN_PERIOD_MS}"
                )
            self._record_event("encoder_auto_return_unsafe_period", source="encoder_auto_return_api", reason="allow_unsafe_period", details={"node_id": node_id, "period_ms": period_ms})

        with self._motor_command_gate:
            if self.stationary_capture_reserved():
                return HTTPStatus.CONFLICT, {
                    "status": "blocked",
                    "node_id": node_id,
                    "reason": "stationary_encoder_capture_owns_can_polling",
                }
            with self._experiment_lock:
                if self._experiment_session_id is not None:
                    return HTTPStatus.CONFLICT, {
                        "status": "blocked",
                        "node_id": node_id,
                        "reason": "a CAN experiment owns the control channel",
                    }
            if self.motion_runtime.has_active_motion():
                return HTTPStatus.CONFLICT, {
                    "status": "blocked",
                    "node_id": node_id,
                    "reason": "planned_position_motion_is_active",
                }
            active_speed_nodes = self._active_speed_nodes()
            if active_speed_nodes:
                return HTTPStatus.CONFLICT, {
                    "status": "blocked",
                    "node_id": node_id,
                    "active_speed_nodes": sorted(active_speed_nodes),
                    "reason": "release_active_speed_leases_before_changing_encoder_feedback_mode",
                }
            if not self.motor_power.read().logical_on:
                return HTTPStatus.CONFLICT, {
                    "status": "blocked",
                    "node_id": node_id,
                    "reason": "motor_power_gpio17_is_off",
                }

            priority_was_set = self._control_priority.is_set()
            self._control_priority.set()
            io_lock_acquired = False
            try:
                if not self.io_lock.acquire(timeout=CAN_COMMAND_TIMEOUT):
                    return HTTPStatus.CONFLICT, {
                        "status": "busy",
                        "node_id": node_id,
                        "reason": "can_bus_is_busy",
                    }
                io_lock_acquired = True
                try:
                    if not self.motor_power.read().logical_on:
                        return HTTPStatus.CONFLICT, {
                            "status": "blocked",
                            "node_id": node_id,
                            "reason": "motor_power_gpio17_is_off",
                        }
                    with self.bus_session() as bus:
                        owner = self.current_can_owner()
                        if owner is None or owner.bus is not bus or not owner.running:
                            return HTTPStatus.SERVICE_UNAVAILABLE, {
                                "status": "error",
                                "node_id": node_id,
                                "reason": "monolithic_can_owner_not_running",
                                "outcome_unknown": False,
                            }
                        try:
                            owner.encoder_feedback.configure_auto_return(
                                node_id,
                                period_ms=period_ms,
                            )
                        except GimbalCanError as error:
                            message = str(error)
                            if "rejected encoder auto-return" in message:
                                return HTTPStatus.CONFLICT, {
                                    "status": "rejected",
                                    "node_id": node_id,
                                    "period_ms": period_ms,
                                    "outcome_unknown": False,
                                    "message": message,
                                    "encoder_feedback": owner.feedback_snapshot(),
                                }
                            if "poll is in flight" in message:
                                return HTTPStatus.CONFLICT, {
                                    "status": "busy",
                                    "node_id": node_id,
                                    "period_ms": period_ms,
                                    "outcome_unknown": False,
                                    "message": message,
                                    "encoder_feedback": owner.feedback_snapshot(),
                                }
                            raise
                        feedback = owner.feedback_snapshot()
                except (CanProtocolError, CanTimeout, GimbalCanError, OSError) as error:
                    feedback = self._encoder_feedback_payload()
                    self._record_event(
                        "encoder_auto_return_configuration_unconfirmed",
                        source="api",
                        reason="auto_return_acknowledgement_or_transport_unconfirmed",
                        details={
                            "node_id": node_id,
                            "period_ms": period_ms,
                            "error": f"{type(error).__name__}: {error}",
                            "outcome_unknown": True,
                        },
                    )
                    return HTTPStatus.SERVICE_UNAVAILABLE, {
                        "status": "unknown",
                        "node_id": node_id,
                        "period_ms": period_ms,
                        "outcome_unknown": True,
                        "error": type(error).__name__,
                        "message": str(error),
                        "recovery": "read /api/status before retrying; reuse this Idempotency-Key to reconcile",
                        "encoder_feedback": feedback,
                    }
                finally:
                    if io_lock_acquired:
                        self.io_lock.release()
            finally:
                if not priority_was_set:
                    self._control_priority.clear()

            axis = feedback["axes"][str(node_id)]
            sample_count = axis["auto_return_sample_count"]
            measured_rate_hz = axis["auto_return_measured_rate_hz"]
            if period_ms == 0:
                measurement_state = "disabled"
            elif measured_rate_hz is not None:
                measurement_state = "measured"
            elif sample_count == 0:
                measurement_state = "waiting_for_first_auto_return_sample"
            else:
                measurement_state = "waiting_for_second_auto_return_sample"
            measurement = {
                "state": measurement_state,
                "sample_count": sample_count,
                "measured_rate_hz": measured_rate_hz,
                "mean_period_seconds": axis["auto_return_mean_period_seconds"],
                "latest_age_seconds": axis["auto_return_latest_age_seconds"],
                "latest": axis["latest"],
            }
            self._record_event(
                "encoder_auto_return_configured" if period_ms else "encoder_auto_return_disabled",
                source="api",
                reason="acknowledged_encoder_auto_return_configuration",
                details={
                    "node_id": node_id,
                    "period_ms": period_ms,
                    "rx_measurement": measurement,
                },
            )
            return HTTPStatus.OK, {
                "status": "ok",
                "node_id": node_id,
                "period_ms": period_ms,
                "enabled": period_ms > 0,
                "configuration_acknowledged": True,
                "rx_measurement": measurement,
                "encoder_feedback": feedback,
            }
