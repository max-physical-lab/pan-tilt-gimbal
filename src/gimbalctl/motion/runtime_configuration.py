"""Position controller configuration: update rates and axis motion limits."""

from __future__ import annotations

import math
from typing import Any

from gimbalctl.motion.axis_profiles import (
    DRIVER_MAX_MOTOR_RPM,
    F5_SPEED_PARAMETER_BASE_SUBDIVISION,
    _f5_speed_limit_rpm,
)
from gimbalctl.motion.runtime_model import (
    POSITION_F5_ACCELERATION,
    SUPPORTED_POSITION_UPDATE_RATES_HZ,
    _AxisMotionState,
)
from gimbalctl.motion.value_types import AxisLimits


class PlannedMotionConfigurationMixin:
    """Mixin for update rate and motion axis limit configuration."""

    @staticmethod
    def _validate_update_rate(update_rate_hz: int) -> None:
        if (
            isinstance(update_rate_hz, bool)
            or not isinstance(update_rate_hz, int)
            or update_rate_hz not in SUPPORTED_POSITION_UPDATE_RATES_HZ
        ):
            choices = ", ".join(str(rate) for rate in SUPPORTED_POSITION_UPDATE_RATES_HZ)
            raise ValueError(f"update_rate_hz must be one of {choices}")

    @property
    def update_rate_hz(self) -> int:
        with self._lock:
            return self._update_rate_hz

    @property
    def update_period_seconds(self) -> float:
        # Read once per control tick; a plain int read is atomic, and taking the
        # runtime lock here would stall the loop behind every status snapshot.
        return 1.0 / self._update_rate_hz

    def set_update_rate(self, update_rate_hz: int) -> dict[str, Any]:
        """Set the Pi planner tick while idle; F6 speed control is unaffected."""

        self._validate_update_rate(update_rate_hz)
        with self._lock:
            if any(state.state in {"moving", "stopping", "settling"} for state in self._axes.values()):
                raise ValueError("position update rate can only change while both axes are idle")
            previous = self._update_rate_hz
            self._update_rate_hz = update_rate_hz
            return {
                "previous_update_rate_hz": previous,
                "requested_update_rate_hz": update_rate_hz,
                "update_period_seconds": 1.0 / update_rate_hz,
                "applies_to": "planned-position F5 update loop only",
            }

    def set_velocity_cap(
        self,
        node_id: int,
        max_velocity_dps: float,
        *,
        f5_speed_command_scale: float | None = None,
    ) -> dict[str, Any]:
        """Change one referenced axis velocity cap while it is safely idle."""

        return self.set_axis_limits(
            node_id,
            max_velocity_dps=max_velocity_dps,
            f5_speed_command_scale=f5_speed_command_scale,
        )

    @staticmethod
    def _positive_limit(name: str, value: object) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a finite positive number")
        number = float(value)
        if not math.isfinite(number) or number <= 0.0:
            raise ValueError(f"{name} must be a finite positive number")
        return number

    def set_axis_limits(
        self,
        node_id: int,
        *,
        max_velocity_dps: float | None = None,
        max_acceleration_dps2: float | None = None,
        max_jerk_dps3: float | None = None,
        f5_speed_command_scale: float | None = None,
    ) -> dict[str, Any]:
        """Change planner limits and the F5 speed scale of one axis while it is idle.

        Omitted fields keep their current value. Changes live until the axis reference is released
        (which restores the profile defaults), never past a service restart.
        """

        self._axis(node_id)
        with self._lock:
            state = self._axes[node_id]
            previous = state.limits
            if state.reference_coordinate_counts is None or state.planner is None or previous is None:
                raise ValueError("capture the position reference before changing its limits")
            if state.state not in {"ready", "settled"} or self._position_controller.owns_path:
                raise ValueError("limits can only change while the axis is idle and settled")
            velocity = previous.max_velocity_dps if max_velocity_dps is None else self._positive_limit("max_velocity_dps", max_velocity_dps)
            acceleration = previous.max_acceleration_dps2 if max_acceleration_dps2 is None else self._positive_limit("max_acceleration_dps2", max_acceleration_dps2)
            jerk = previous.max_jerk_dps3 if max_jerk_dps3 is None else self._positive_limit("max_jerk_dps3", max_jerk_dps3)
            scale = state.f5_speed_command_scale if f5_speed_command_scale is None else f5_speed_command_scale
            if (
                isinstance(scale, bool)
                or not isinstance(scale, (int, float))
                or not math.isfinite(float(scale))
                or not 0.0 < float(scale) <= 1.0
            ):
                raise ValueError("f5_speed_command_scale must be finite and in (0, 1]")
            scale = float(scale)
            current_position = (
                state.last_reference.position_deg
                if state.last_reference is not None
                else state.planner.position_deg
            )
            limits = AxisLimits(
                max_velocity_dps=velocity,
                max_acceleration_dps2=acceleration,
                max_jerk_dps3=jerk,
                minimum_angle_deg=previous.minimum_angle_deg,
                maximum_angle_deg=previous.maximum_angle_deg,
            )
            limits.validate_angle(current_position)
            speed_command_value = _f5_speed_limit_rpm(
                velocity,
                state.profile.gear_reduction_ratio,
                motor_subdivision=state.motor_subdivision,
                speed_command_scale=scale,
            )
            if speed_command_value > DRIVER_MAX_MOTOR_RPM:
                raise ValueError(
                    f"max_velocity_dps needs an F5 speed field of {speed_command_value}, above the "
                    f"driver's {DRIVER_MAX_MOTOR_RPM} rpm limit"
                )
            state.configure_velocity_cap(
                limits=limits,
                speed_command_scale=scale,
                current_position=current_position,
            )
            effective_rpm = speed_command_value * F5_SPEED_PARAMETER_BASE_SUBDIVISION / state.motor_subdivision
            return {
                "node_id": node_id,
                "previous_max_velocity_dps": previous.max_velocity_dps,
                "previous_max_acceleration_dps2": previous.max_acceleration_dps2,
                "previous_max_jerk_dps3": previous.max_jerk_dps3,
                "max_velocity_dps": velocity,
                "max_acceleration_dps2": acceleration,
                "max_jerk_dps3": jerk,
                "f5_speed_limit_rpm": speed_command_value,
                "f5_speed_command_value": speed_command_value,
                "f5_speed_command_scale": state.f5_speed_command_scale,
                "motor_subdivision": state.motor_subdivision,
                "f5_effective_speed_limit_motor_rpm": effective_rpm,
                "f5_effective_speed_limit_degrees_per_second": effective_rpm * 6.0 / state.profile.gear_reduction_ratio,
            }

    def limits_overview(self) -> dict[str, Any]:
        """Current, default and ceiling values per axis, with the F5 granularity they imply."""

        with self._lock:
            axes: dict[str, Any] = {}
            for node_id, state in self._axes.items():
                current = state.limits or state.profile.limits
                default = state.profile.limits
                speed_rpm = self._position_speed_limit_rpm(state)
                ratio = state.profile.gear_reduction_ratio
                axes[str(node_id)] = {
                    "node_id": node_id,
                    "editable": (
                        state.reference_coordinate_counts is not None
                        and state.state in {"ready", "settled"}
                        and not self._position_controller.owns_path
                    ),
                    "reference_captured": state.reference_coordinate_counts is not None,
                    "current": {
                        "max_velocity_dps": current.max_velocity_dps,
                        "max_acceleration_dps2": current.max_acceleration_dps2,
                        "max_jerk_dps3": current.max_jerk_dps3,
                        "f5_speed_command_scale": state.f5_speed_command_scale,
                    },
                    "defaults": {
                        "max_velocity_dps": default.max_velocity_dps,
                        "max_acceleration_dps2": default.max_acceleration_dps2,
                        "max_jerk_dps3": default.max_jerk_dps3,
                        "f5_speed_command_scale": state.profile.f5_speed_command_scale,
                    },
                    # Only the drive's own 3000 rpm F5 limit bounds velocity; a and j have no ceiling.
                    "ceilings": {
                        "max_velocity_dps": (
                            DRIVER_MAX_MOTOR_RPM * 6.0 / ratio / state.f5_speed_command_scale
                            * state.motor_subdivision / F5_SPEED_PARAMETER_BASE_SUBDIVISION
                        ),
                        "max_acceleration_dps2": None,
                        "max_jerk_dps3": None,
                        "f5_speed_command_scale": 1.0,
                    },
                    "f5": {
                        "speed_field_rpm": speed_rpm,
                        "effective_motor_rpm": speed_rpm * F5_SPEED_PARAMETER_BASE_SUBDIVISION / state.motor_subdivision,
                        "effective_platform_dps": speed_rpm * F5_SPEED_PARAMETER_BASE_SUBDIVISION / state.motor_subdivision * 6.0 / ratio,
                        "one_rpm_step_platform_dps": 6.0 / ratio,
                        "driver_max_motor_rpm": 3000,
                        "gear_reduction_ratio": ratio,
                        "acceleration_parameter": POSITION_F5_ACCELERATION,
                    },
                }
            return {"axes": axes}

    @staticmethod
    def _position_speed_limit_rpm(state: _AxisMotionState) -> int:
        limits = state.limits or state.profile.limits
        return _f5_speed_limit_rpm(
            limits.max_velocity_dps,
            state.profile.gear_reduction_ratio,
            motor_subdivision=state.motor_subdivision,
            speed_command_scale=state.f5_speed_command_scale,
        )
