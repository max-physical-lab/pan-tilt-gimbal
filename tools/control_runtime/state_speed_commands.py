"""High-level speed command APIs and lease renewal."""

from __future__ import annotations

import time
from typing import Any

from control_runtime.state_constants import (
    MAX_SPEED_RPM,
    SPEED_ACCELERATION,
    SPEED_LEASE_SECONDS,
    SPEED_VERIFY_STALE_SECONDS,
)
from control_runtime.state_helpers import _validate_axis
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.motion.axis_calibration import motor_rpm_to_platform_degrees_per_second
from gimbalctl.motion.value_types import CommandRefused, refuse_expired
from gimbalctl.motion.speed_units import F6SpeedCommand, motor_rpm_to_platform_rad_s, platform_rad_s_to_f6


class ApiStateSpeedCommandsMixin:
    """Speed command dispatch and lease renewal."""

    def set_speed(
        self,
        node_id: int,
        speed_rpm: int,
        *,
        request_id: str | None = None,
        client: str | None = None,
        acceleration: int = SPEED_ACCELERATION,
        start_by: float | None = None,
        operator_claim: str | None = None,
    ) -> dict[str, Any]:
        """Compatibility entry point for callers that still provide motor RPM."""
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int):
            raise ValueError("legacy speed_rpm must be an integer")
        rate = motor_rpm_to_platform_rad_s(node_id, speed_rpm)
        return self.set_platform_angular_velocity_rad_s(
            node_id,
            rate,
            request_id=request_id,
            client=client,
            acceleration=acceleration,
            start_by=start_by,
            operator_claim=operator_claim,
        )

    def claim_speed_operator(
        self, node_id: int, *, replaces: str | None, start_by: float | None = None
    ) -> dict[str, Any]:
        """Hand the axis to a new operator, who names the claim they saw on the status page."""

        _validate_axis(node_id)
        refuse_expired(start_by)
        claim = self.speed_lease_registry.take_over(node_id, replaces)
        if claim is None:
            raise CommandRefused(
                "operator_claim_changed", "the axis has changed hands since this claim was made; read the status and claim again"
            )
        return {"status": "ok", "node_id": node_id, "operator_claim": claim}

    def _set_speed(
        self,
        node_id: int,
        speed_rpm: int,
        *,
        requested_angular_velocity_rad_s: float | None = None,
        request_id: str | None = None,
        client: str | None = None,
        acceleration: int = SPEED_ACCELERATION,
        start_by: float | None = None,
        operator_claim: str | None = None,
    ) -> dict[str, Any]:
        _validate_axis(node_id)
        if requested_angular_velocity_rad_s is None:
            requested_angular_velocity_rad_s = motor_rpm_to_platform_rad_s(
                node_id, speed_rpm
            )
        motion_runtime = getattr(self, "motion_runtime", None)
        if motion_runtime is not None and motion_runtime.has_reference(node_id):
            raise ValueError("release planned-position mode before issuing a speed command")
        if not -MAX_SPEED_RPM <= speed_rpm <= MAX_SPEED_RPM:
            raise ValueError(f"speed_rpm must be between {-MAX_SPEED_RPM} and {MAX_SPEED_RPM}")
        if isinstance(acceleration, bool) or not isinstance(acceleration, int) or not 0 <= acceleration <= 255:
            raise ValueError("acceleration must be an integer from 0 to 255")
        motor_power = self.motor_power.read()
        if not motor_power.logical_on:
            self._clear_speed_leases()
            return {
                "status": "blocked",
                "node_id": node_id,
                "requested_speed_rpm": speed_rpm,
                "reason": "motor_power_gpio17_is_off",
            }
        if speed_rpm != 0 and not self.speed_lease_registry.is_operator(node_id, operator_claim):
            raise CommandRefused(
                "not_axis_operator", "another operator took this axis over or it was stopped; claim it before commanding a speed"
            )
        generation = self._claim_speed(node_id)
        with self._can_enabled_lock:
            can_enabled = self._can_enabled_cache[node_id]
        if can_enabled is None and speed_rpm != 0:
            can_enabled = self._refresh_can_enabled(node_id)
        if can_enabled is False and speed_rpm == 0:
            self._set_speed_lease(node_id, 0)
            return {
                "status": "ok",
                "node_id": node_id,
                "requested_speed_rpm": 0,
                "meaning": "CAN motor already relaxed",
            }
        if can_enabled is not True and speed_rpm != 0:
            if can_enabled is None:
                self._record_event(
                    "speed_command_blocked",
                    source="command_guard",
                    reason="can_status_unknown_after_sync_readback",
                    details={"node_id": node_id, "requested_speed_rpm": speed_rpm},
                )
                return {
                    "status": "can_status_unknown",
                    "node_id": node_id,
                    "requested_speed_rpm": speed_rpm,
                    "reason": "can_status_not_confirmed",
                    "recovery": "retry_after_can_transport_recovers",
                }
            return {
                "status": "blocked",
                "node_id": node_id,
                "requested_speed_rpm": speed_rpm,
                "reason": "can_motor_is_disabled",
            }
        clockwise = speed_rpm < 0
        magnitude = abs(speed_rpm)
        command_sequence, started_at = self._begin_speed_command(
            node_id,
            speed_rpm,
            requested_angular_velocity_rad_s=requested_angular_velocity_rad_s,
            request_id=request_id,
            client=client,
        )
        speed_readback: Any | None = None
        verification_attempts = 0
        command_error: str | None = None
        verification_error: str | None = None
        bus_lock_wait_ms: float | None = None
        can_write_ms: float | None = None
        speed_readback_ms: float | None = None
        command_sent_monotonic: float | None = None
        with self.io_lock:
            lock_acquired_at = time.monotonic()
            bus_lock_wait_ms = (lock_acquired_at - started_at) * 1000.0
            try:
                with self.bus_session() as bus:
                    if not self._speed_is_current(node_id, generation):
                        return {
                            "status": "superseded",
                            "node_id": node_id,
                            "requested_speed_rpm": speed_rpm,
                            "reason": "a newer speed command is pending",
                        }
                    refuse_expired(start_by)
                    write_started_at = time.monotonic()
                    try:
                        bus.send_speed(
                            node_id,
                            speed_rpm=magnitude,
                            clockwise=clockwise,
                            acceleration=acceleration,
                        )
                    finally:
                        can_write_ms = (time.monotonic() - write_started_at) * 1000.0
                    command_sent_monotonic = self._record_speed_sent(
                        node_id,
                        command_sequence=command_sequence,
                        started_at=started_at,
                    )
                    # A successful local write is enough to renew the browser
                    # lease.  Readback is evidence, not a prerequisite for
                    # keeping a command stream alive during one lost frame.
                    self._set_speed_lease(
                        node_id,
                        speed_rpm,
                        angular_velocity_rad_s=requested_angular_velocity_rad_s,
                    )
                    readback_started_at = time.monotonic()
                    try:
                        speed_readback, verification_attempts = self._read_speed_with_retries(
                            bus, node_id
                        )
                    except (GimbalCanError, OSError) as exc:
                        verification_error = f"{type(exc).__name__}: {exc}"
                    finally:
                        speed_readback_ms = (time.monotonic() - readback_started_at) * 1000.0
            except (GimbalCanError, OSError) as exc:
                command_error = f"{type(exc).__name__}: {exc}"

        command_timing = self._record_command_timing(
            node_id,
            total_ms=(time.monotonic() - started_at) * 1000.0,
            bus_lock_wait_ms=bus_lock_wait_ms,
            can_write_ms=can_write_ms,
            speed_readback_ms=speed_readback_ms,
            verified=command_error is None and verification_error is None,
        )

        if command_error is not None:
            self._mark_can_failure(command_error)
            write_streak, verify_streak = self._record_speed_failure(
                node_id,
                command_sequence=command_sequence,
                error=command_error,
                phase="command_write",
                requested_speed_rpm=speed_rpm,
                request_id=request_id,
                client=client,
            )
            if self._motion_requires_escalated_stop(node_id):
                stopped, stop_details = self._stop_and_hold_power(
                    [node_id],
                    source="command_guard",
                    reason="speed_command_transport_lost",
                    details={
                        "node_id": node_id,
                        "command_sequence": command_sequence,
                        "requested_speed_rpm": speed_rpm,
                        "write_failure_streak": write_streak,
                        "verification_failure_streak": verify_streak,
                        "error": command_error,
                        "request_id": request_id,
                        "client": client,
                    },
                )
                return {
                    "status": "speed_transport_stopped" if stopped else "speed_transport_stop_unconfirmed",
                    "node_id": node_id,
                    "requested_speed_rpm": speed_rpm,
                    "command_sequence": command_sequence,
                    "error": command_error,
                    "command_timing": command_timing,
                    "command_sent_monotonic": command_sent_monotonic,
                    "stop_recovery": stop_details,
                    "recovery": "verified_zero_motor_power_kept_on" if stopped else "can_stop_unconfirmed; motor_power_kept_on; manual_power_cut_available",
                }
            return {
                "status": "speed_transport_degraded",
                "node_id": node_id,
                "requested_speed_rpm": speed_rpm,
                "command_sequence": command_sequence,
                "error": command_error,
                "command_timing": command_timing,
                "command_sent_monotonic": command_sent_monotonic,
                "verification": "unverified",
                "failure_streak": write_streak,
                "recovery": "retry_latest_command; motor_power_kept_on",
            }

        if verification_error is not None:
            self._mark_can_failure(verification_error)
            write_streak, verify_streak = self._record_speed_failure(
                node_id,
                command_sequence=command_sequence,
                error=verification_error,
                phase="readback",
                requested_speed_rpm=speed_rpm,
                request_id=request_id,
                client=client,
            )
            if self._motion_requires_escalated_stop(node_id):
                stopped, stop_details = self._stop_and_hold_power(
                    [node_id],
                    source="command_guard",
                    reason="speed_verification_lost",
                    details={
                        "node_id": node_id,
                        "command_sequence": command_sequence,
                        "requested_speed_rpm": speed_rpm,
                        "write_failure_streak": write_streak,
                        "verification_failure_streak": verify_streak,
                        "error": verification_error,
                        "last_verified_age_seconds": SPEED_VERIFY_STALE_SECONDS,
                        "request_id": request_id,
                        "client": client,
                    },
                )
                return {
                    "status": "speed_verification_stopped" if stopped else "speed_verification_stop_unconfirmed",
                    "node_id": node_id,
                    "requested_speed_rpm": speed_rpm,
                    "command_sequence": command_sequence,
                    "error": verification_error,
                    "command_timing": command_timing,
                    "command_sent_monotonic": command_sent_monotonic,
                    "request_id": request_id,
                    "client": client,
                    "verification": "unverified",
                    "stop_recovery": stop_details,
                    "recovery": "verified_zero_motor_power_kept_on" if stopped else "can_stop_unconfirmed; motor_power_kept_on; manual_power_cut_available",
                }
            return {
                "status": "degraded",
                "node_id": node_id,
                "requested_speed_rpm": speed_rpm,
                "command_sequence": command_sequence,
                "command_transport": "one_way_f6_sent",
                "command_timing": command_timing,
                "command_sent_monotonic": command_sent_monotonic,
                "lease_generation": generation if speed_rpm else None,
                "verification": "unverified",
                "verification_failure_streak": verify_streak,
                "error": verification_error,
                "recovery": "command_transmitted; retrying_readback; motor_power_kept_on",
            }

        self._record_speed_verified(
            node_id,
            command_sequence=command_sequence,
            requested_speed_rpm=speed_rpm,
            readback_rpm=speed_readback.rpm,
            started_at=started_at,
            verification_attempts=verification_attempts,
        )
        self._mark_can_success()
        return {
            "status": "ok",
            "node_id": node_id,
            "requested_speed_rpm": speed_rpm,
            "command_sequence": command_sequence,
            "requested_angular_velocity_degrees_per_second": speed_rpm * 6.0,
            "requested_angular_velocity_rad_s": requested_angular_velocity_rad_s,
            "requested_platform_angular_velocity_degrees_per_second": (
                motor_rpm_to_platform_degrees_per_second(node_id, speed_rpm)
            ),
            "command_transport": "one_way_f6_verified_by_0x32_readback",
            "command_timing": command_timing,
            "command_sent_monotonic": command_sent_monotonic,
            "verification": "verified",
            "verification_attempts": verification_attempts,
            "speed_readback_rpm": speed_readback.rpm,
            "speed_lease_seconds": SPEED_LEASE_SECONDS if speed_rpm else 0,
            "lease_generation": generation if speed_rpm else None,
            "request_id": request_id,
        }

    def renew_speed_lease(
        self,
        node_id: int,
        speed_rpm: int,
        lease_generation: int,
    ) -> dict[str, Any]:
        """Compatibility heartbeat for a legacy motor-RPM caller."""
        rate = motor_rpm_to_platform_rad_s(node_id, speed_rpm)
        return self.renew_platform_speed_lease_rad_s(node_id, rate, lease_generation)

    def renew_platform_speed_lease_rad_s(
        self,
        node_id: int,
        angular_velocity_rad_s: float,
        lease_generation: int,
        *,
        f6_command: F6SpeedCommand | None = None,
    ) -> dict[str, Any]:
        """Renew a lease only for the exact requested rate and generation."""
        _validate_axis(node_id)
        command = f6_command or platform_rad_s_to_f6(node_id, angular_velocity_rad_s)
        if (
            command.node_id != node_id
            or command.requested_platform_rad_s != angular_velocity_rad_s
        ):
            raise ValueError("precomputed F6 command does not match angular_velocity_rad_s")
        speed_rpm = command.motor_rpm
        if speed_rpm == 0 or abs(speed_rpm) > MAX_SPEED_RPM:
            raise ValueError("heartbeat requires a nonzero in-range F6 speed field")
        if lease_generation < 1:
            raise ValueError("lease_generation must be positive")
        if not self.motor_power.read().logical_on:
            self._clear_speed_leases()
            return {
                "status": "blocked",
                "node_id": node_id,
                "reason": "motor_power_gpio17_is_off",
            }

        now = time.monotonic()
        lease_result, remaining = self.speed_lease_registry.renew(
            node_id,
            angular_velocity_rad_s,
            speed_rpm,
            lease_generation,
            now=now,
        )
        if lease_result == "stale_generation":
            return {
                "status": "stale",
                "node_id": node_id,
                "reason": "a_newer_speed_command_exists",
            }
        if lease_result == "stale_target":
            return {
                "status": "stale",
                "node_id": node_id,
                "reason": "speed_target_changed",
            }
        if lease_result == "expired":
            return {
                "status": "expired",
                "node_id": node_id,
                "reason": "speed_lease_expired",
            }
        self._speed_trace.extend_sample_window(node_id, now)

        return {
            "status": "renewed",
            "node_id": node_id,
            "requested_angular_velocity_rad_s": angular_velocity_rad_s,
            "f6_speed_field_rpm": abs(speed_rpm),
            "effective_commanded_platform_angular_velocity_rad_s": (
                command.effective_platform_rad_s
            ),
            "lease_generation": lease_generation,
            "remaining_seconds": round(remaining, 3),
            "can_command_sent": False,
        }

    def stop(self, node_id: int) -> dict[str, Any]:
        self.speed_lease_registry.end_claim(node_id)  # a speed still on its way must not start the axis again
        return self.set_speed(node_id, 0)
