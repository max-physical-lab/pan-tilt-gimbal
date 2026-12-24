"""Speed safety, lease tracking, motion health, and emergency stop."""

from __future__ import annotations

import time
from typing import Any

from control_runtime.speed_motion_trace import SpeedMotionTrace, SpeedMotionTraceConfig, SpeedMotionTracePorts
from control_runtime.state_constants import (
    AUTOMATIC_MOTOR_POWER_CUT,
    AXES,
    CAN_STATUS_TIMEOUT,
    EXPERIMENT_CAN_WRITE_TIMEOUT,
    MOTION_TRACE_MAX_SAMPLES,
    MOTION_TRACE_READ_ERROR_BACKOFF_SECONDS,
    MOTION_TRACE_SAMPLE_INTERVAL,
    MOTION_TRACE_STOP_TAIL_SECONDS,
    SPEED_ACCELERATION,
    SPEED_LEASE_SECONDS,
    SPEED_VERIFY_ATTEMPTS,
    SPEED_VERIFY_FAILURE_LIMIT,
    SPEED_VERIFY_STALE_SECONDS,
    SPEED_WATCHDOG_INTERVAL,
    STOP_VERIFY_ATTEMPTS,
)
from control_runtime.state_helpers import MotionHealth, _validate_axis
from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.can.frames import DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
from gimbalctl.hardware.gpio import GpioError
from gimbalctl.motion.axis_calibration import motor_rpm_to_platform_degrees_per_second, platform_scale_payload
from gimbalctl.motion.speed_units import motor_rpm_to_platform_rad_s
from gimbalctl.sweep.runtime_limits import F5_ACCELERATION, F6_ACCELERATION


class ApiStateSpeedSafetyMixin:
    """Speed lease registry, motion health monitoring, and safety enforcement."""

    def _claim_speed(self, node_id: int) -> int:
        return self.speed_lease_registry.claim(node_id)

    def _speed_is_current(self, node_id: int, generation: int) -> bool:
        return self.speed_lease_registry.is_current(node_id, generation)

    def _set_speed_lease(
        self,
        node_id: int,
        speed_rpm: int,
        *,
        angular_velocity_rad_s: float | None = None,
    ) -> None:
        now = time.monotonic()
        self.speed_lease_registry.set_command(
            node_id,
            speed_rpm,
            now=now,
            angular_velocity_rad_s=(
                motor_rpm_to_platform_rad_s(node_id, speed_rpm)
                if angular_velocity_rad_s is None
                else angular_velocity_rad_s
            ),
        )
        if speed_rpm:
            self._speed_trace.extend_sample_window(node_id, now)
        else:
            self._speed_trace.wake()

    def _clear_speed_leases(self, *, stop_trace: bool = False) -> None:
        self.speed_lease_registry.clear(AXES)
        if stop_trace:
            self._clear_motion_sample_window()

    def _clear_motion_sample_window(self) -> None:
        self._speed_trace.clear_sample_window()

    def _active_speed_nodes(self, now: float | None = None) -> list[int]:
        now = time.monotonic() if now is None else now
        return self.speed_lease_registry.active_axes(now=now)

    def _speed_safety_payload(self, now: float | None = None) -> dict[str, Any]:
        now = time.monotonic() if now is None else now
        axes = self.speed_lease_registry.safety_payload(now=now)
        return {
            "speed_lease_seconds": SPEED_LEASE_SECONDS,
            "watchdog": "armed",
            "physical_power_cut_policy": "manual_only",
            "automatic_motor_power_cut": AUTOMATIC_MOTOR_POWER_CUT,
            "manual_power_cut_confirmation_required": True,
            "status_failure_streak": self._status_failure_streak,
            "axes": axes,
            "motion_health": self._motion_health_payload(now),
        }

    def _motion_health_payload(self, now: float | None = None) -> dict[str, Any]:
        now = time.monotonic() if now is None else now
        with self._motion_health_lock:
            return {
                str(node_id): {
                    "command_sequence": health.command_sequence,
                    "last_requested_speed_rpm": health.last_requested_speed_rpm,
                    "last_requested_angular_velocity_rad_s": (
                        health.last_requested_angular_velocity_rad_s
                    ),
                    "last_verified_speed_rpm": health.last_verified_speed_rpm,
                    "verification_state": health.verification_state,
                    "verification_failure_streak": health.verification_failure_streak,
                    "write_failure_streak": health.write_failure_streak,
                    "last_error": health.last_error,
                    "last_command_age_seconds": (
                        None
                        if not health.last_command_at
                        else round(max(0.0, now - health.last_command_at), 3)
                    ),
                    "last_verified_age_seconds": (
                        None
                        if not health.last_verified_at
                        else round(max(0.0, now - health.last_verified_at), 3)
                    ),
                    "last_command_latency_ms": health.last_command_latency_ms,
                    "command_timing": self._command_timing_summary(health),
                    "last_request_id": health.last_request_id,
                    "last_client": health.last_client,
                }
                for node_id, health in self._motion_health.items()
            }

    @staticmethod
    def _command_timing_summary(health: MotionHealth) -> dict[str, Any]:
        samples = list(health.command_timing_samples)
        return {
            "last_bus_lock_wait_ms": health.last_bus_lock_wait_ms,
            "last_can_write_ms": health.last_can_write_ms,
            "last_speed_readback_ms": health.last_speed_readback_ms,
            "recent_sample_count": len(samples),
            "recent_max_total_ms": max((sample["total_ms"] for sample in samples), default=None),
            "recent_max_bus_lock_wait_ms": max(
                (sample["bus_lock_wait_ms"] for sample in samples if sample["bus_lock_wait_ms"] is not None),
                default=None,
            ),
            "recent_slow_or_unverified_count": sum(
                not sample["verified"] or sample["total_ms"] >= 100.0 for sample in samples
            ),
        }

    def _record_command_timing(
        self,
        node_id: int,
        *,
        total_ms: float,
        bus_lock_wait_ms: float | None,
        can_write_ms: float | None,
        speed_readback_ms: float | None,
        verified: bool,
    ) -> dict[str, Any]:
        sample = {
            "total_ms": round(total_ms, 1),
            "bus_lock_wait_ms": None if bus_lock_wait_ms is None else round(bus_lock_wait_ms, 1),
            "can_write_ms": None if can_write_ms is None else round(can_write_ms, 1),
            "speed_readback_ms": None if speed_readback_ms is None else round(speed_readback_ms, 1),
            "verified": verified,
        }
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            health.last_command_latency_ms = sample["total_ms"]
            health.last_bus_lock_wait_ms = sample["bus_lock_wait_ms"]
            health.last_can_write_ms = sample["can_write_ms"]
            health.last_speed_readback_ms = sample["speed_readback_ms"]
            health.command_timing_samples.append(sample)
        if total_ms >= 100.0 or (bus_lock_wait_ms is not None and bus_lock_wait_ms >= 80.0):
            self._record_event(
                "speed_command_slow",
                source="control_timing",
                reason="speed_command_path_exceeded_100ms",
                details={"node_id": node_id, **sample},
            )
        return sample

    def _build_speed_motion_trace(self) -> SpeedMotionTrace:
        return SpeedMotionTrace(
            SpeedMotionTracePorts(
                axes=tuple(AXES),
                lease_snapshot=lambda node_id: self.speed_lease_registry.snapshot(node_id),
                experiment_active=self._experiment_active,
                motion_active=lambda: self.motion_runtime.has_active_motion(),
                control_priority_is_set=lambda: self._control_priority.is_set(),
                io_lock=self.io_lock,
                bus_session=lambda: self.bus_session(),
                raw_encoder_observation=lambda *args, **kwargs: self._raw_encoder_observation(
                    *args, **kwargs
                ),
                rpm_to_platform_degrees_per_second=motor_rpm_to_platform_degrees_per_second,
                platform_scale_payload=platform_scale_payload,
                validate_axis=_validate_axis,
            ),
            SpeedMotionTraceConfig(
                sample_interval_seconds=MOTION_TRACE_SAMPLE_INTERVAL,
                stop_tail_seconds=MOTION_TRACE_STOP_TAIL_SECONDS,
                speed_lease_seconds=SPEED_LEASE_SECONDS,
                read_error_backoff_seconds=MOTION_TRACE_READ_ERROR_BACKOFF_SECONDS,
                max_samples=MOTION_TRACE_MAX_SAMPLES,
                can_status_timeout_seconds=CAN_STATUS_TIMEOUT,
                encoder_counts_per_revolution=DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
            ),
        )

    def _experiment_active(self) -> bool:
        with self._experiment_lock:
            return self._experiment_session_id is not None

    def motion_trace_snapshot(self, *, limit: int = 512, node_id: int | None = None) -> dict[str, Any]:
        return self._speed_trace.snapshot(limit=limit, node_id=node_id)

    def _begin_speed_command(
        self,
        node_id: int,
        speed_rpm: int,
        *,
        requested_angular_velocity_rad_s: float | None = None,
        request_id: str | None = None,
        client: str | None = None,
    ) -> tuple[int, float]:
        started_at = time.monotonic()
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            health.command_sequence += 1
            health.last_command_at = started_at
            health.last_requested_speed_rpm = speed_rpm
            health.last_requested_angular_velocity_rad_s = (
                requested_angular_velocity_rad_s
            )
            health.verification_state = "sending"
            health.last_error = None
            health.last_request_id = request_id
            health.last_client = client
            return health.command_sequence, started_at

    def _record_speed_sent(
        self,
        node_id: int,
        *,
        command_sequence: int,
        started_at: float,
    ) -> float:
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            if health.command_sequence != command_sequence:
                return time.monotonic()
            now = time.monotonic()
            health.last_command_sent_at = now
            health.last_command_latency_ms = round((now - started_at) * 1000.0, 1)
            health.write_failure_streak = 0
            health.verification_state = "pending"
            return now

    def _record_speed_failure(
        self,
        node_id: int,
        *,
        command_sequence: int,
        error: str,
        phase: str,
        requested_speed_rpm: int,
        request_id: str | None = None,
        client: str | None = None,
    ) -> tuple[int, int]:
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            if phase == "command_write":
                health.write_failure_streak += 1
                streak = health.write_failure_streak
            else:
                health.verification_failure_streak += 1
                streak = health.verification_failure_streak
            health.unverified_commands += 1
            health.verification_state = "unverified"
            health.last_error = error
            write_streak = health.write_failure_streak
            verify_streak = health.verification_failure_streak
        self._record_event(
            "speed_command_unverified",
            source="command_guard",
            reason=f"speed_{phase}_failed",
            details={
                "node_id": node_id,
                "command_sequence": command_sequence,
                "requested_speed_rpm": requested_speed_rpm,
                "failure_phase": phase,
                "failure_streak": streak,
                "write_failure_streak": write_streak,
                "verification_failure_streak": verify_streak,
                "error": error,
                "escalated_stop_threshold": SPEED_VERIFY_FAILURE_LIMIT,
                "request_id": request_id,
                "client": client,
            },
        )
        return write_streak, verify_streak

    def _record_speed_verified(
        self,
        node_id: int,
        *,
        command_sequence: int,
        requested_speed_rpm: int,
        readback_rpm: int,
        started_at: float,
        verification_attempts: int,
    ) -> None:
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            previous_failures = health.unverified_commands
            health.unverified_commands = 0
            health.last_verified_speed_rpm = readback_rpm
            health.last_verified_at = time.monotonic()
            health.verification_failure_streak = 0
            health.write_failure_streak = 0
            health.verification_state = "verified"
            health.last_error = None
            health.last_command_latency_ms = round(
                (health.last_verified_at - started_at) * 1000.0, 1
            )
        if previous_failures:
            self._record_event(
                "speed_command_recovered",
                source="transport",
                reason="speed_readback_restored",
                details={
                    "node_id": node_id,
                    "command_sequence": command_sequence,
                    "requested_speed_rpm": requested_speed_rpm,
                    "speed_readback_rpm": readback_rpm,
                    "verification_attempts": verification_attempts,
                    "previous_failure_streak": previous_failures,
                },
            )

    def _motion_requires_escalated_stop(self, node_id: int) -> bool:
        now = time.monotonic()
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            if health.write_failure_streak >= SPEED_VERIFY_FAILURE_LIMIT:
                return True
            if health.verification_failure_streak < SPEED_VERIFY_FAILURE_LIMIT:
                return False
            if not health.last_verified_at:
                return True
            return now - health.last_verified_at >= SPEED_VERIFY_STALE_SECONDS

    @staticmethod
    def _read_speed_with_retries(bus: SlcanBus, node_id: int) -> tuple[Any, int]:
        last_error: GimbalCanError | OSError | None = None
        for attempt in range(1, SPEED_VERIFY_ATTEMPTS + 1):
            try:
                return bus.read_speed(node_id, timeout=CAN_STATUS_TIMEOUT), attempt
            except (GimbalCanError, OSError) as exc:
                last_error = exc
        assert last_error is not None
        raise last_error

    def _motion_evidence_is_stale(self, node_ids: set[int]) -> bool:
        now = time.monotonic()
        with self._motion_health_lock:
            for node_id in node_ids:
                health = self._motion_health[node_id]
                if health.verification_failure_streak < SPEED_VERIFY_FAILURE_LIMIT:
                    return False
                if health.last_verified_at and now - health.last_verified_at < SPEED_VERIFY_STALE_SECONDS:
                    return False
        return bool(node_ids)

    def _stop_nodes_and_verify(self, node_ids: list[int]) -> tuple[bool, dict[str, Any]]:
        """Stop nodes with one-way F6 and verify zero through independent 0x32 reads.

        The reference ESP32 implementation deliberately does not wait for an
        F6 ACK: the response uses the same CAN ID and can collide with the
        next speed frame.  The old Pi watchdog used the ACK path for a stop,
        which turned a harmless missing ACK into a physical power cut.
        """

        last_error: str | None = None
        experiment_lock = getattr(self, "_experiment_lock", None)
        if experiment_lock is None:
            experiment_active = bool(getattr(self, "_experiment_session_id", None))
        else:
            with experiment_lock:
                experiment_active = bool(getattr(self, "_experiment_session_id", None))
        if experiment_lock is None:
            experiment_motion_mode = getattr(self, "_experiment_motion_mode", None)
        else:
            with experiment_lock:
                experiment_motion_mode = getattr(self, "_experiment_motion_mode", None)
        position_experiment_active = experiment_active and experiment_motion_mode == "position"
        stop_acceleration = F6_ACCELERATION if experiment_active and 1 in node_ids else SPEED_ACCELERATION
        for attempt in range(1, STOP_VERIFY_ATTEMPTS + 1):
            try:
                with self.io_lock:
                    with self.bus_session() as bus:
                        for node_id in node_ids:
                            if position_experiment_active and node_id == 1:
                                self._send_position_setpoint(
                                    bus,
                                    node_id=node_id,
                                    target_counts=0,
                                    speed_rpm=0,
                                    acceleration=F5_ACCELERATION,
                                    write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                                )
                            else:
                                bus.send_speed(
                                    node_id,
                                    speed_rpm=0,
                                    clockwise=False,
                                    acceleration=stop_acceleration,
                                )
                        readbacks = {
                            node_id: self._read_speed_with_retries(bus, node_id)[0]
                            for node_id in node_ids
                        }
                nonzero = {
                    node_id: reading.rpm
                    for node_id, reading in readbacks.items()
                    if reading.rpm != 0
                }
                if not nonzero:
                    for node_id in node_ids:
                        self._set_speed_lease(node_id, 0)
                        with self._motion_health_lock:
                            health = self._motion_health[node_id]
                            health.last_verified_speed_rpm = 0
                            health.last_verified_at = time.monotonic()
                            health.verification_failure_streak = 0
                            health.write_failure_streak = 0
                            health.unverified_commands = 0
                            health.verification_state = "stopped_verified"
                            health.last_error = None
                    self._mark_can_success()
                    return True, {"attempts": attempt, "readbacks_rpm": {str(k): v.rpm for k, v in readbacks.items()}}
                last_error = f"nonzero speed readback: {nonzero}"
            except (GimbalCanError, OSError) as exc:
                last_error = f"{type(exc).__name__}: {exc}"
            if attempt < STOP_VERIFY_ATTEMPTS:
                time.sleep(0.03)
        return False, {"attempts": STOP_VERIFY_ATTEMPTS, "error": last_error or "stop verification failed"}

    def _stop_and_hold_power(
        self,
        node_ids: list[int],
        *,
        source: str,
        reason: str,
        details: dict[str, Any],
    ) -> tuple[bool, dict[str, Any]]:
        """Serialize watchdog stop actions against operator mode handoffs."""

        with self._motor_command_gate:
            eligible = [
                node_id
                for node_id in node_ids
                if not self.motion_runtime.has_reference(node_id)
            ]
            if not eligible:
                return True, {
                    **details,
                    "skipped_nodes": list(node_ids),
                    "reason": "planned_position_controller_owns_the_axis",
                }
            return self._stop_and_hold_power_locked(
                eligible,
                source=source,
                reason=reason,
                details=details,
            )

    def _stop_and_hold_power_locked(
        self,
        node_ids: list[int],
        *,
        source: str,
        reason: str,
        details: dict[str, Any],
    ) -> tuple[bool, dict[str, Any]]:
        """Try a verified CAN stop and never change GPIO17 automatically.

        A failed CAN stop is intentionally left visible as an unresolved
        condition.  The operator may then choose the explicit manual GPIO17
        power cut.  Keeping this decision out of the watchdog/command paths is
        the central protection against another surprise motor power loss.
        """

        stopped, stop_details = self._stop_nodes_and_verify(node_ids)
        combined = {**details, "stop_recovery": stop_details}
        if stopped:
            self._record_event(
                "motion_safety_stop_confirmed",
                source=source,
                reason=f"{reason}_stop_verified",
                details=combined,
            )
            return True, combined
        self._clear_speed_leases()
        unresolved = {
            **combined,
            "physical_power_cut": "manual_only",
            "automatic_motor_power_cut": AUTOMATIC_MOTOR_POWER_CUT,
            "manual_action": "POST /api/power/motor with enabled=false and manual_confirmation=true",
        }
        self._record_event(
            "motion_safety_stop_unconfirmed",
            source=source,
            reason=f"{reason}_stop_unconfirmed_power_kept_on",
            details=unresolved,
        )
        return False, combined

    def _safety_loop(self) -> None:
        """Expire lost leases and try CAN stop without cutting GPIO17."""

        while not self._safety_stop.wait(SPEED_WATCHDOG_INTERVAL):
            now = time.monotonic()
            expired = self.speed_lease_registry.expired_axes(now=now)
            try:
                motor_power_on = self.motor_power.read().logical_on
            except GpioError as exc:
                self._clear_speed_leases()
                self._record_event(
                    "motor_power_observation_failed",
                    source="safety_watchdog",
                    reason="gpio_read_failed_power_unchanged",
                    details={"error": f"{type(exc).__name__}: {exc}"},
                )
                continue
            if not expired or not motor_power_on:
                continue
            self._record_event(
                "speed_lease_expired",
                source="safety_watchdog",
                reason="browser_or_api_heartbeat_missing",
                details={"expired_nodes": expired},
            )
            self._stop_and_hold_power(
                expired,
                source="safety_watchdog",
                reason="speed_lease_expired",
                details={"expired_nodes": expired},
            )
