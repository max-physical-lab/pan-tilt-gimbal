"""Payload builders, validation, and utility functions for state queries."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Any

from control_runtime.state_constants import (
    AXES,
    CONTROL_MUTATION_PATHS,
    CONTROL_MUTATION_PATH_PREFIXES,
    SPEED_RAMP_SECONDS_PER_RPM,
    STATUS_REFRESH_INTERVAL,
)
from control_runtime.encoder_poll_grid import poll_every_slots
from gimbalctl.hardware.gpio import GpioState
from gimbalctl.motion.axis_calibration import motor_rpm_to_platform_degrees_per_second, platform_scale_payload


class MissingIdempotencyKey(ValueError):
    """A motor-control mutation omitted its owner-bound replay key."""


def _is_control_mutation_path(path: str) -> bool:
    return path in CONTROL_MUTATION_PATHS or path.startswith(CONTROL_MUTATION_PATH_PREFIXES)


def _next_due_position_speed_axis(
    due_axes: list[int],
    last_selected_axis: int | None,
) -> int | None:
    """Choose a due axis after the previous poll, wrapping at the end."""

    ordered_axes = sorted(set(due_axes))
    if not ordered_axes:
        return None
    if last_selected_axis is None:
        return ordered_axes[0]
    return next(
        (node_id for node_id in ordered_axes if node_id > last_selected_axis),
        ordered_axes[0],
    )


def _status_refreshing_snapshot(
    cached_refreshing: object,
    age_seconds: float | None,
    motion_active: bool,
) -> bool:
    """Do not present cached CAN axes as current while they cannot be refreshed."""

    return (
        cached_refreshing is True
        or motion_active
        or age_seconds is None
        or age_seconds > STATUS_REFRESH_INTERVAL
    )


@dataclass
class MotionHealth:
    """Per-axis evidence for the latest speed stream command."""

    command_sequence: int = 0
    last_command_at: float = 0.0
    last_command_sent_at: float = 0.0
    last_requested_speed_rpm: int = 0
    last_requested_angular_velocity_rad_s: float = 0.0
    last_verified_speed_rpm: int | None = None
    last_verified_at: float = 0.0
    verification_failure_streak: int = 0
    write_failure_streak: int = 0
    # speed_command_unverified rows since the drive last answered; the state below is overwritten by each new command.
    unverified_commands: int = 0
    verification_state: str = "idle"
    last_error: str | None = None
    last_command_latency_ms: float | None = None
    last_bus_lock_wait_ms: float | None = None
    last_can_write_ms: float | None = None
    last_speed_readback_ms: float | None = None
    command_timing_samples: deque[dict[str, Any]] = field(
        default_factory=lambda: deque(maxlen=64), repr=False
    )
    last_request_id: str | None = None
    last_client: str | None = None


class StatusBusy(RuntimeError):
    """The CAN bus is reserved for an explicit control command."""


def _validate_axis(node_id: int) -> None:
    if node_id not in AXES:
        raise ValueError("node_id must be 1 or 2")


def _parse_motion_waypoints(raw_waypoints: object) -> list[dict[int, float]]:
    if not isinstance(raw_waypoints, list) or not 1 <= len(raw_waypoints) <= 64:
        raise ValueError("waypoints must be an array containing 1 to 64 targets")
    waypoints: list[dict[int, float]] = []
    for index, waypoint in enumerate(raw_waypoints):
        if not isinstance(waypoint, dict) or set(waypoint) != {"pan_degrees", "tilt_degrees"}:
            raise ValueError(
                f"waypoint {index + 1} must contain exactly pan_degrees and tilt_degrees"
            )
        pan = waypoint["pan_degrees"]
        tilt = waypoint["tilt_degrees"]
        if (
            isinstance(pan, bool)
            or not isinstance(pan, (int, float))
            or isinstance(tilt, bool)
            or not isinstance(tilt, (int, float))
        ):
            raise ValueError(f"waypoint {index + 1} coordinates must be finite numbers")
        try:
            pan_degrees = float(pan)
            tilt_degrees = float(tilt)
        except OverflowError as exc:
            raise ValueError(f"waypoint {index + 1} coordinates must be finite numbers") from exc
        if not math.isfinite(pan_degrees) or not math.isfinite(tilt_degrees):
            raise ValueError(f"waypoint {index + 1} coordinates must be finite numbers")
        waypoints.append({1: pan_degrees, 2: tilt_degrees})
    return waypoints


def _parse_t_ref_seconds(raw_value: object) -> float:
    if isinstance(raw_value, bool) or not isinstance(raw_value, (int, float)):
        raise ValueError("t_ref_seconds must be a finite positive number")
    try:
        value = float(raw_value)
    except OverflowError as exc:
        raise ValueError("t_ref_seconds must be a finite positive number") from exc
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError("t_ref_seconds must be a finite positive number")
    return value


def _parse_path_rates(payload: dict[str, Any]) -> tuple[int, int | None]:
    """``update_rate_hz`` and the optional ``encoder_poll_hz`` (absent or null: no slot polling) of a path start."""

    update_rate_hz = payload.get("update_rate_hz")
    if isinstance(update_rate_hz, bool) or not isinstance(update_rate_hz, int):
        raise ValueError("update_rate_hz must be an integer")
    encoder_poll_hz = payload.get("encoder_poll_hz")
    if encoder_poll_hz is not None:
        poll_every_slots(encoder_poll_hz, update_rate_hz)
    return update_rate_hz, encoder_poll_hz


def _slows_down(first: tuple[float, int], now: tuple[float, int]) -> bool:
    """Two (time, rpm) readings after a stop: did the speed fall by at least half of what the drive's ramp takes off?"""

    return abs(first[1]) - abs(now[1]) > (now[0] - first[0]) / SPEED_RAMP_SECONDS_PER_RPM / 2


def _gpio_payload(state: GpioState) -> dict[str, Any]:
    return {
        "pin": state.pin,
        "physical_level": state.physical_level,
        "enabled": state.logical_on,
        "raw": state.raw,
    }


def _readiness_payload(motor_power: dict[str, Any], axes: list[dict[str, Any]]) -> dict[str, Any]:
    online_nodes = [int(axis["node_id"]) for axis in axes if axis.get("online")]
    offline_nodes = [int(axis["node_id"]) for axis in axes if not axis.get("online")]
    power_on = bool(motor_power.get("enabled"))
    all_online = power_on and len(online_nodes) == len(AXES)
    if not power_on:
        state = "off"
        reason = "motor_power_gpio17_is_off"
    elif all_online:
        state = "ready"
        reason = "all_configured_axes_online"
    elif online_nodes:
        state = "partial"
        reason = "waiting_for_remaining_axes"
    else:
        state = "starting"
        reason = "waiting_for_servo42d_boot_and_can_response"
    if not power_on:
        power_evidence = {
            "state": "off",
            "gpio17_high": False,
            "can_response_seen": False,
            "meaning": "GPIO17 is low; motor supply was explicitly cut",
        }
    elif online_nodes:
        power_evidence = {
            "state": "can_confirmed",
            "gpio17_high": True,
            "can_response_seen": True,
            "meaning": "GPIO17 is high and at least one SERVO42D answers; this confirms the control path, not a voltage measurement",
        }
    else:
        power_evidence = {
            "state": "gpio_high_can_silent",
            "gpio17_high": True,
            "can_response_seen": False,
            "meaning": "GPIO17 is high, but no SERVO42D answers; measure LR7843 +/LOAD and CAN wiring",
        }
    return {
        "state": state,
        "ready_for_motion": all_online,
        "online_nodes": online_nodes,
        "offline_nodes": offline_nodes,
        "reason": reason,
        "power_evidence": power_evidence,
    }


def _fan_payload() -> dict[str, Any]:
    """Identify the cooling controller without inventing its live state."""

    return {
        "pin": 26,
        "physical_level": None,
        "enabled": None,
        "mode": "external_controller",
        "software_controlled": None,
        "control_owner": "pan-tilt-gimbal-fan-api",
        "status_path": "/api/fan/status",
    }


def _gpio_error_payload(pin: int, error: Exception) -> dict[str, Any]:
    return {
        "pin": pin,
        "physical_level": None,
        "enabled": False,
        "raw": f"GPIO read failed: {type(error).__name__}: {error}",
    }


def _power_off_axis(node_id: int, metadata: dict[str, Any]) -> dict[str, Any]:
    return {
        "node_id": node_id,
        "name": metadata["name"],
        **platform_scale_payload(node_id),
        "online": False,
        "can_enabled": None,
        "speed_rpm": 0,
        "angular_velocity_degrees_per_second": 0.0,
        "platform_angular_velocity_degrees_per_second": (
            motor_rpm_to_platform_degrees_per_second(node_id, 0)
        ),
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
        "collision": False,
        "error": "motor power GPIO17 is off",
    }


def _loading_axis(node_id: int, metadata: dict[str, Any]) -> dict[str, Any]:
    return {
        "node_id": node_id,
        "name": metadata["name"],
        **platform_scale_payload(node_id),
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
        "encoder_velocity_state": "warming",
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
        "collision": False,
        "error": "status refresh in progress",
    }


def _error_axis(node_id: int, metadata: dict[str, Any], error: Exception) -> dict[str, Any]:
    axis = _loading_axis(node_id, metadata)
    axis["error"] = f"status refresh failed: {type(error).__name__}: {error}"
    return axis
