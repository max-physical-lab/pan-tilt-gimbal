"""Experiment session management and IMU/encoder data capture."""

from __future__ import annotations

import json
import time
import uuid
from datetime import datetime, timezone
from typing import Any

from control_runtime.state_constants import (
    CAN_COMMAND_TIMEOUT,
    EXPERIMENT_CAN_READ_TIMEOUT,
    EXPERIMENT_CAN_WRITE_TIMEOUT,
    EXPERIMENT_CAPTURE_COMMAND_TIMEOUT,
    EXPERIMENT_CAPTURE_POLL_SECONDS,
    EXPERIMENT_IO_LOCK_TIMEOUT,
    IMU_EXPERIMENT_CAPTURE_REQUEST_PATH,
    IMU_EXPERIMENT_CAPTURE_STATUS_PATH,
    MAX_SPEED_RPM,
)
from control_runtime.state_diagnostics import _read_imu_observer_status
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.can.frames import DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
from gimbalctl.motion.axis_calibration import PAN_GEAR_REDUCTION_RATIO
from gimbalctl.motion.speed_units import motor_rpm_to_platform_rad_s
from gimbalctl.sweep.runtime_limits import EXPERIMENT_SPEED_LEASE_SECONDS
from gimbalctl.sweep.runtime_records import SweepRuntimeError


class ApiStateExperimentCaptureMixin:
    """Experiment lifecycle, encoder reads, speed commands, and IMU capture."""

    def _experiment_set_active(self, session_id: str | None) -> None:
        # The gate serializes ownership changes against each complete manual
        # motor command, not merely against a preceding state snapshot.
        with self._motor_command_gate, self._experiment_lock:
            if session_id is None:
                self._experiment_session_id = None
                self._experiment_motion_mode = None
                self.speed_lease_registry.clear((1,))
                self._speed_trace.clear_sample_window((1,))
                self._control_priority.clear()
                return
            if self._experiment_session_id not in {None, session_id}:
                raise SweepRuntimeError("another Pan experiment already owns the CAN control channel")
            self._experiment_session_id = session_id
            self._control_priority.set()

    def _set_motion_study_active(self, session_id: str | None, mode: str) -> None:
        """Reserve or release the CAN control channel for a workflow session."""

        with self._motor_command_gate, self._experiment_lock:
            if session_id is None:
                if self._experiment_motion_mode != mode:
                    raise SweepRuntimeError(f"{mode} session no longer owns the control channel")
                self._experiment_session_id = None
                self._experiment_motion_mode = None
                self._clear_speed_leases(stop_trace=True)
                return
            if self._experiment_session_id not in {None, session_id}:
                raise SweepRuntimeError("another experiment already owns the CAN control channel")
            self._experiment_session_id = session_id
            self._experiment_motion_mode = mode

    def _experiment_relax_after_use(
        self,
        session_id: str,
        stop_result: dict[str, Any],
    ) -> dict[str, Any]:
        """Release Pan holding torque only after a confirmed stop; never cut GPIO17."""
        with self._motor_command_gate, self._experiment_lock:
            self._assert_experiment_owner(session_id)
            gpio_before = self.motor_power.read()
            if stop_result.get("confirmed") is not True:
                return {
                    "state": "skipped",
                    "reason": "stop_not_confirmed",
                    "can_enabled": None,
                    "gpio17_enabled": gpio_before.logical_on,
                    "gpio17_changed": False,
                    "physical_power_cut": False,
                }
            if not gpio_before.logical_on:
                result = {
                    "state": "unconfirmed",
                    "reason": "motor_power_was_already_off",
                    "can_enabled": None,
                    "gpio17_enabled": False,
                    "gpio17_changed": False,
                    "physical_power_cut": False,
                }
                self._record_event(
                    "pan_relax_after_experiment_unconfirmed",
                    source="experiment_runner",
                    reason="gpio17_not_on_before_relaxation",
                    details={"stop": stop_result, **result},
                    gpio=gpio_before,
                )
                return result

            can_result = self.set_can_enable(1, False)
            gpio_after = self.motor_power.read()
            relaxed = (
                can_result.get("status") == "ok"
                and can_result.get("enabled") is False
                and gpio_after.logical_on is True
            )
            result = {
                "state": "relaxed" if relaxed else "unconfirmed",
                "reason": "experiment_terminal_stop_verified",
                "can_enabled": can_result.get("enabled"),
                "can_result": can_result,
                "gpio17_enabled": gpio_after.logical_on,
                "gpio17_changed": False,
                "physical_power_cut": False,
                "stop_verification": {
                    "confirmed": stop_result.get("confirmed"),
                    "speed_readback_rpm": stop_result.get("speed_readback_rpm"),
                    "stable_delta_counts": stop_result.get("stable_delta_counts"),
                },
            }
            self._record_event(
                "pan_relaxed_after_experiment" if relaxed else "pan_relax_after_experiment_unconfirmed",
                source="experiment_runner",
                reason="experiment_terminal_stop_verified",
                details=result,
                gpio=gpio_after,
            )
            return result

    def _assert_experiment_owner(self, session_id: str) -> None:
        with self._experiment_lock:
            if not session_id or self._experiment_session_id != session_id:
                raise SweepRuntimeError("experiment no longer owns the Pan control channel")

    def _experiment_monitor(self) -> dict[str, Any]:
        power = self.motor_power.read()
        imu = _read_imu_observer_status()
        health = self.system_health_snapshot()
        return {
            "motor_power_enabled": power.logical_on,
            "imu_state": imu.get("state"),
            "imu_sample_age_seconds": imu.get("sample_age_seconds"),
            "imu_stream_hz": imu.get("stream_hz"),
            "health_age_seconds": health.get("age_seconds"),
            "undervoltage_now": health.get("undervoltage_now"),
            "throttled_now": health.get("throttled_now"),
            "temperature_c": health.get("temperature_c"),
        }

    def _experiment_preflight(self) -> dict[str, Any]:
        state = self._experiment_monitor()
        if self.motion_runtime.has_reference(1) or self.motion_runtime.has_reference(2):
            return {
                **state,
                "pan_online": False,
                "pan_can_enabled": False,
                "error": "release planned-position mode on both axes before starting an experiment",
            }
        if state["motor_power_enabled"] is not True:
            return {**state, "pan_online": False, "pan_can_enabled": False}
        if not self.io_lock.acquire(timeout=CAN_COMMAND_TIMEOUT):
            return {**state, "pan_online": False, "pan_can_enabled": False, "error": "CAN control lock busy"}
        try:
            with self.bus_session() as bus:
                enabled = bus.read_enable(1, timeout=EXPERIMENT_CAN_READ_TIMEOUT)
                coordinate = bus.read_encoder(1, timeout=EXPERIMENT_CAN_READ_TIMEOUT)
                speed = bus.read_speed(1, timeout=EXPERIMENT_CAN_READ_TIMEOUT)
                self._set_can_enabled(1, enabled)
                return {
                    **state,
                    "pan_online": True,
                    "pan_can_enabled": enabled,
                    "pan_speed_rpm": speed.rpm,
                    "pan_zero_relative_platform_degrees": (
                        coordinate.axis * 360.0
                        / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
                        / PAN_GEAR_REDUCTION_RATIO
                    ),
                    "pan_coordinate_counts": coordinate.axis,
                    "status_observed_at_utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                }
        except (GimbalCanError, OSError, TimeoutError) as exc:
            return {
                **state,
                "pan_online": False,
                "pan_can_enabled": False,
                "error": f"{type(exc).__name__}: {exc}",
            }
        finally:
            self.io_lock.release()

    def _experiment_read_encoder(self, session_id: str, include_raw: bool = True) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        if not self.motor_power.read().logical_on:
            raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
        if not self.io_lock.acquire(timeout=EXPERIMENT_IO_LOCK_TIMEOUT):
            raise TimeoutError("Pan encoder could not acquire the CAN channel within 20 ms")
        started_ns = time.monotonic_ns()
        try:
            self._assert_experiment_owner(session_id)
            if not self.motor_power.read().logical_on:
                raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
            with self.bus_session() as bus:
                coordinate = bus.read_encoder(1, timeout=EXPERIMENT_CAN_READ_TIMEOUT)
                coordinate_received_ns = time.monotonic_ns()
                speed = bus.read_speed(1, timeout=EXPERIMENT_CAN_READ_TIMEOUT)
                speed_received_ns = time.monotonic_ns()
                raw_observation = None
                if include_raw:
                    raw_observation = self._raw_encoder_observation(
                        bus,
                        1,
                        timeout=EXPERIMENT_CAN_READ_TIMEOUT,
                        request_next=True,
                    )
            observed_monotonic_ns = time.monotonic_ns()
            coordinate_counts = int(coordinate.axis)
            result = {
                "observed_at_utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                "observed_monotonic_ns": observed_monotonic_ns,
                "coordinate_received_monotonic_ns": coordinate_received_ns,
                "speed_received_monotonic_ns": speed_received_ns,
                "read_duration_ms": (observed_monotonic_ns - started_ns) / 1e6,
                "node_id": 1,
                "coordinate_counts": coordinate_counts,
                "coordinate_motor_degrees": coordinate_counts * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
                "zero_relative_platform_degrees": (
                    coordinate_counts * 360.0
                    / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
                    / PAN_GEAR_REDUCTION_RATIO
                ),
                "speed_rpm": int(speed.rpm),
            }
            if include_raw:
                if raw_observation is None:
                    result["raw_encoder_counts_0x35"] = None
                    result["raw_encoder_sample_available"] = False
                elif isinstance(raw_observation, dict):
                    result["raw_encoder_counts_0x35"] = int(raw_observation["raw_counts_0x35"])
                    result["raw_encoder_sample_available"] = True
                    result["raw_encoder_sample_sequence"] = int(raw_observation["sequence"])
                    result["raw_encoder_sample_source"] = raw_observation["source"]
                    result["raw_encoder_received_at_utc"] = raw_observation["received_at_utc"]
                    result["raw_encoder_received_monotonic_ns"] = int(
                        raw_observation["received_at_monotonic_seconds"] * 1_000_000_000
                    )
                    result["raw_encoder_age_seconds"] = raw_observation["age_seconds"]
                else:
                    # Fake-bus and compatibility callers without the composed
                    # RX owner retain their direct isolated read behavior.
                    result["raw_encoder_counts_0x35"] = int(raw_observation.axis)
                    result["raw_encoder_sample_available"] = True
                    result["raw_encoder_received_monotonic_ns"] = observed_monotonic_ns
                result["include_raw"] = True
            self._mark_can_success()
            return result
        finally:
            self.io_lock.release()

    def _experiment_send_speed(self, session_id: str, speed_rpm: int, acceleration: int) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int) or abs(speed_rpm) > MAX_SPEED_RPM:
            raise ValueError(f"experiment speed must be an integer within ±{MAX_SPEED_RPM} RPM")
        if isinstance(acceleration, bool) or not isinstance(acceleration, int) or not 1 <= acceleration <= 255:
            raise ValueError("experiment acceleration must be an integer from 1 to 255")
        if not self.motor_power.read().logical_on:
            raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
        with self._experiment_lock:
            self._experiment_motion_mode = "speed"
        if not self.io_lock.acquire(timeout=EXPERIMENT_IO_LOCK_TIMEOUT):
            raise TimeoutError("CAN control channel busy for more than 20 ms")
        started_ns = time.monotonic_ns()
        try:
            self._assert_experiment_owner(session_id)
            if not self.motor_power.read().logical_on:
                raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
            with self.bus_session() as bus:
                bus.send_speed(
                    1,
                    speed_rpm=abs(speed_rpm),
                    clockwise=speed_rpm < 0,
                    acceleration=acceleration,
                    write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                )
            self._mark_can_success()
            return {"write_done_monotonic_ns": time.monotonic_ns(), "write_duration_ms": (time.monotonic_ns() - started_ns) / 1e6}
        except (GimbalCanError, OSError, TimeoutError) as exc:
            self._mark_can_failure(f"{type(exc).__name__}: {exc}")
            raise
        finally:
            self.io_lock.release()

    def _experiment_send_position(
        self,
        session_id: str,
        coordinate_counts: int,
        speed_rpm: int,
        acceleration: int,
    ) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        if isinstance(coordinate_counts, bool) or not isinstance(coordinate_counts, int):
            raise ValueError("experiment position must be an integer encoder coordinate")
        if not -(1 << 23) < coordinate_counts < (1 << 23):
            raise ValueError("experiment position is outside the signed 24-bit F5 range")
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int) or not 0 <= speed_rpm <= MAX_SPEED_RPM:
            raise ValueError(f"F5 speed limit must be an integer from 0 to {MAX_SPEED_RPM} RPM")
        if isinstance(acceleration, bool) or not isinstance(acceleration, int) or not 1 <= acceleration <= 255:
            raise ValueError("F5 acceleration must be an integer from 1 to 255")
        if not self.motor_power.read().logical_on:
            raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
        with self._experiment_lock:
            self._experiment_motion_mode = "position"
        if not self.io_lock.acquire(timeout=EXPERIMENT_IO_LOCK_TIMEOUT):
            raise TimeoutError("CAN control channel busy for more than 20 ms")
        started_ns = time.monotonic_ns()
        try:
            self._assert_experiment_owner(session_id)
            if not self.motor_power.read().logical_on:
                raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
            with self.bus_session() as bus:
                receipt = self._send_position_setpoint(
                    bus,
                    node_id=1,
                    target_counts=coordinate_counts,
                    speed_rpm=speed_rpm,
                    acceleration=acceleration,
                    write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                )
            self._mark_can_success()
            write_done_at = time.monotonic_ns() if receipt is None else receipt.write_completed_at_monotonic_ns
            write_duration_ms = (
                (write_done_at - started_ns) / 1e6
                if receipt is None
                else receipt.write_duration_ms
            )
            return {
                "write_done_monotonic_ns": write_done_at,
                "write_duration_ms": write_duration_ms,
            }
        except (GimbalCanError, OSError, TimeoutError) as exc:
            self._mark_can_failure(f"{type(exc).__name__}: {exc}")
            raise
        finally:
            self.io_lock.release()

    def _experiment_renew_lease(self, session_id: str, speed_rpm: int | None) -> None:
        self._assert_experiment_owner(session_id)
        now = time.monotonic()
        self.speed_lease_registry.set_command(
            1,
            int(speed_rpm or 0),
            now=now,
            angular_velocity_rad_s=motor_rpm_to_platform_rad_s(1, int(speed_rpm or 0)),
            lease_seconds=EXPERIMENT_SPEED_LEASE_SECONDS,
        )
        self._speed_trace.clear_sample_window((1,))

    def _experiment_imu_capture(
        self,
        action: str,
        run_id: str,
        session_id: str,
        metadata: dict[str, Any],
    ) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        if action not in {"start", "stop"}:
            raise ValueError("IMU capture action must be start or stop")
        request_id = str(uuid.uuid4())
        request = {
            "request_id": request_id,
            "action": action,
            "run_id": run_id,
            "session_id": session_id,
            "metadata": metadata,
        }
        request_path = IMU_EXPERIMENT_CAPTURE_REQUEST_PATH
        request_path.parent.mkdir(parents=True, exist_ok=True)
        temporary = request_path.with_name(f".{request_path.name}.{request_id}.tmp")
        temporary.write_text(json.dumps(request, ensure_ascii=False, sort_keys=True) + "\n", encoding="utf-8")
        temporary.replace(request_path)
        expected_state = "capturing" if action == "start" else "complete"
        deadline = time.monotonic() + EXPERIMENT_CAPTURE_COMMAND_TIMEOUT
        while time.monotonic() < deadline:
            try:
                status = json.loads(IMU_EXPERIMENT_CAPTURE_STATUS_PATH.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                status = None
            if isinstance(status, dict) and status.get("request_id") == request_id:
                if status.get("state") == "error":
                    raise SweepRuntimeError(f"IMU observer rejected capture request: {status.get('error')}")
                if status.get("state") == expected_state and status.get("run_id") == run_id:
                    return status
            time.sleep(EXPERIMENT_CAPTURE_POLL_SECONDS)
        raise SweepRuntimeError(
            f"IMU observer did not acknowledge {action} capture for run {run_id} within {EXPERIMENT_CAPTURE_COMMAND_TIMEOUT}s"
        )
