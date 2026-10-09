"""Comprehensive motor state snapshot and axis diagnostics."""

from __future__ import annotations

import copy
import time
from typing import Any

from control_runtime.state_constants import (
    AXES,
    CAN_STATUS_TIMEOUT,
    MAX_SPEED_RPM,
    OFFLINE_AXIS_PROBE_TIMEOUT,
    OFFLINE_AXIS_RETRY_INTERVAL,
    STATUS_LOCK_WAIT,
)
from control_runtime.state_helpers import StatusBusy, _fan_payload, _gpio_payload, _power_off_axis, _readiness_payload
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.can.frames import DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
from gimbalctl.motion.axis_calibration import (
    motor_degrees_to_platform_degrees,
    motor_rpm_to_platform_degrees_per_second,
    platform_scale_payload,
)


class ApiStateMotorStatusMixin:
    """Motor health and comprehensive axis state queries."""

    def motor_status(self) -> dict[str, Any]:
        axes: list[dict[str, Any]] = []
        motor_power = self.motor_power.read()
        fan = _fan_payload()
        if not motor_power.logical_on:
            tracker = getattr(self, "_encoder_velocity_tracker", None)
            for node_id, estimator in self._encoder_velocity_estimators.items():
                if tracker is None:
                    estimator.reset()
                else:
                    tracker.reset(node_id)
            with self._can_enabled_lock:
                for node_id in AXES:
                    self._can_enabled_cache[node_id] = None
            with self._axis_status_lock:
                self._axis_status_cache.clear()
                for node_id in AXES:
                    self._axis_retry_after[node_id] = 0.0
            motor_power_payload = _gpio_payload(motor_power)
            axes = [_power_off_axis(node_id, metadata) for node_id, metadata in AXES.items()]
            return {
                "channel": self.channel or "auto",
                "max_speed_rpm": MAX_SPEED_RPM,
                "motor_power": motor_power_payload,
                "fan": fan,
                "axes": axes,
                "readiness": _readiness_payload(motor_power_payload, axes),
                "safety": self._speed_safety_payload(),
                "can_transport": self._can_transport_payload(),
                "encoder_feedback": self._encoder_feedback_payload(),
            }
        if (
            self._control_priority.is_set()
            or self.motion_runtime.has_active_motion()
            or not self.io_lock.acquire(timeout=STATUS_LOCK_WAIT)
        ):
            raise StatusBusy("CAN bus is reserved for an explicit control command")
        try:
            with self.bus_session() as bus:
                def read_status_value(reader, *args, **kwargs):
                    # Do not let a best-effort telemetry sweep monopolize the
                    # serialized SLCAN bus after motion control has arrived.
                    # Each individual CAN transaction remains bounded by its
                    # own timeout; yield between transactions and keep the
                    # last complete status snapshot until the next sweep.
                    if self._control_priority.is_set():
                        raise StatusBusy("CAN bus yielded to an explicit control command")
                    return reader(*args, **kwargs)

                active_nodes = set(self._active_speed_nodes())
                for node_id, metadata in AXES.items():
                    calibration = platform_scale_payload(node_id)
                    now = time.monotonic()
                    with self._axis_status_lock:
                        retry_after = self._axis_retry_after[node_id]
                        cached_axis = copy.deepcopy(self._axis_status_cache.get(node_id))
                    if (
                        node_id not in active_nodes
                        and retry_after > now
                        and cached_axis is not None
                    ):
                        axes.append(cached_axis)
                        continue
                    is_offline_probe = node_id not in active_nodes and retry_after > 0.0
                    try:
                        can_enabled = read_status_value(
                            bus.read_enable,
                            node_id,
                            timeout=OFFLINE_AXIS_PROBE_TIMEOUT if is_offline_probe else CAN_STATUS_TIMEOUT,
                        )
                        self._set_can_enabled(node_id, can_enabled)
                        # 0x30: absolute single-turn encoder + MCU turn carry.
                        absolute = read_status_value(
                            bus.read_multi_turn_encoder, node_id, timeout=CAN_STATUS_TIMEOUT
                        )
                        # 0x31: coordinate value affected by 0x92 zeroing.
                        coordinate = read_status_value(
                            bus.read_encoder, node_id, timeout=CAN_STATUS_TIMEOUT
                        )
                        # 0x35 is reserved to the RX subscriber while the owner
                        # session is active. Consume its newest received sample,
                        # then request the next without waiting for a reply.
                        raw = self._raw_encoder_observation(
                            bus,
                            node_id,
                            timeout=CAN_STATUS_TIMEOUT,
                            request_next=not self._control_priority.is_set(),
                        )
                        if raw is None:
                            raw_counts = None
                            raw_motor_degrees = None
                            raw_received_at = None
                            raw_sequence = None
                            tracker = getattr(self, "_encoder_velocity_tracker", None)
                            encoder_velocity = (
                                tracker.latest_result(node_id)
                                if tracker is not None
                                else {
                                    "state": "warming",
                                    "sample_count": 0,
                                    "window_seconds": 0.0,
                                    "delta_counts": None,
                                    "rpm": None,
                                    "degrees_per_second": None,
                                }
                            )
                        elif isinstance(raw, dict):
                            raw_counts = int(raw["raw_counts_0x35"])
                            raw_motor_degrees = raw_counts * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
                            raw_received_at = raw["received_at_monotonic_seconds"]
                            raw_sequence = raw["sequence"]
                            encoder_velocity = self._update_encoder_velocity(
                                node_id,
                                observed_at=raw_received_at,
                                raw_counts=raw_counts,
                                sequence=raw_sequence,
                            )
                        else:
                            raw_counts = int(raw.axis)
                            raw_motor_degrees = raw.motor_degrees
                            raw_received_at = time.monotonic()
                            raw_sequence = None
                            encoder_velocity = self._update_encoder_velocity(
                                node_id,
                                observed_at=raw_received_at,
                                raw_counts=raw_counts,
                                sequence=None,
                            )
                        speed = read_status_value(
                            bus.read_speed, node_id, timeout=CAN_STATUS_TIMEOUT
                        )
                        try:
                            error = read_status_value(
                                bus.read_angle_error, node_id, timeout=CAN_STATUS_TIMEOUT
                            )
                        except GimbalCanError as exc:
                            error = None
                            error_message = f"{type(exc).__name__}: {exc}"
                        else:
                            error_message = None
                        axis_payload = {
                                "node_id": node_id,
                                "name": metadata["name"],
                                **calibration,
                                "online": True,
                                "can_enabled": can_enabled,
                                "speed_rpm": speed.rpm,
                                "angular_velocity_degrees_per_second": speed.rpm * 6.0,
                                "platform_angular_velocity_degrees_per_second": (
                                    motor_rpm_to_platform_degrees_per_second(node_id, speed.rpm)
                                ),
                                "encoder_absolute_value": absolute.value,
                                "encoder_absolute_max": DEFAULT_ENCODER_COUNTS_PER_REVOLUTION - 1,
                                "encoder_turn_carry": absolute.carry,
                                "encoder_cumulative_counts": absolute.cumulative_counts,
                                "encoder_cumulative_degrees": absolute.cumulative_degrees,
                                "platform_angle_degrees": (
                                    motor_degrees_to_platform_degrees(
                                        node_id, absolute.cumulative_degrees
                                    )
                                ),
                                "raw_encoder_counts": raw_counts,
                                "raw_encoder_degrees": raw_motor_degrees,
                                "raw_encoder_sequence": raw_sequence,
                                "raw_encoder_received_monotonic_seconds": raw_received_at,
                                "raw_encoder_age_seconds": (
                                    None
                                    if raw_received_at is None
                                    else max(0.0, time.monotonic() - raw_received_at)
                                ),
                                "encoder_velocity_state": encoder_velocity["state"],
                                "encoder_velocity_sample_count": encoder_velocity["sample_count"],
                                "encoder_velocity_window_seconds": encoder_velocity["window_seconds"],
                                "encoder_velocity_delta_counts": encoder_velocity["delta_counts"],
                                "encoder_velocity_rpm": encoder_velocity["rpm"],
                                "encoder_angular_velocity_degrees_per_second": encoder_velocity[
                                    "degrees_per_second"
                                ],
                                "encoder_platform_angular_velocity_degrees_per_second": (
                                    motor_rpm_to_platform_degrees_per_second(
                                        node_id, encoder_velocity["rpm"]
                                    )
                                ),
                                "zero_relative_counts": coordinate.axis,
                                "zero_relative_degrees": coordinate.motor_degrees,
                                "platform_zero_relative_degrees": (
                                    motor_degrees_to_platform_degrees(
                                        node_id, coordinate.motor_degrees
                                    )
                                ),
                                "angle_error_degrees": error,
                                "angle_error_message": error_message,
                                "collision": False,
                            }
                        axes.append(axis_payload)
                        with self._axis_status_lock:
                            self._axis_status_cache[node_id] = copy.deepcopy(axis_payload)
                            self._axis_retry_after[node_id] = 0.0
                    except GimbalCanError as exc:
                        tracker = getattr(self, "_encoder_velocity_tracker", None)
                        if tracker is None:
                            self._encoder_velocity_estimators[node_id].reset()
                        else:
                            tracker.reset(node_id)
                        self._set_can_enabled(node_id, None)
                        axis_payload = {
                                "node_id": node_id,
                                "name": metadata["name"],
                                **calibration,
                                "online": False,
                                "can_enabled": None,
                                "speed_rpm": None,
                                "angular_velocity_degrees_per_second": None,
                                "platform_angular_velocity_degrees_per_second": None,
                                "encoder_absolute_value": None,
                                "encoder_turn_carry": None,
                                "encoder_cumulative_counts": None,
                                "encoder_cumulative_degrees": None,
                                "platform_angle_degrees": None,
                                "raw_encoder_counts": None,
                                "raw_encoder_degrees": None,
                                "encoder_velocity_state": "unavailable",
                                "encoder_velocity_sample_count": 0,
                                "encoder_velocity_window_seconds": None,
                                "encoder_velocity_delta_counts": None,
                                "encoder_velocity_rpm": None,
                                "encoder_angular_velocity_degrees_per_second": None,
                                "encoder_platform_angular_velocity_degrees_per_second": None,
                                "zero_relative_counts": None,
                                "zero_relative_degrees": None,
                                "platform_zero_relative_degrees": None,
                                "angle_error_degrees": None,
                                "collision": type(exc).__name__ == "CanCollision",
                                "error": f"{type(exc).__name__}: {exc}",
                            }
                        axes.append(axis_payload)
                        with self._axis_status_lock:
                            self._axis_status_cache[node_id] = copy.deepcopy(axis_payload)
                            self._axis_retry_after[node_id] = time.monotonic() + OFFLINE_AXIS_RETRY_INTERVAL
            motor_power_payload = _gpio_payload(motor_power)
            return {
                "channel": self.channel or "auto",
                "max_speed_rpm": MAX_SPEED_RPM,
                "motor_power": motor_power_payload,
                "fan": fan,
                "axes": axes,
                "readiness": _readiness_payload(motor_power_payload, axes),
                "safety": self._speed_safety_payload(),
                "can_transport": self._can_transport_payload(),
                "encoder_feedback": self._encoder_feedback_payload(),
            }
        finally:
            self.io_lock.release()
