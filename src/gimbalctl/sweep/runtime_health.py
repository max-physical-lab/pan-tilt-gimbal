"""Health and state monitoring for sweep runtime."""

from __future__ import annotations

import math
from typing import Any

from gimbalctl.sweep.runtime_limits import MAX_CPU_TEMPERATURE_C, MAX_SENSOR_SAMPLE_AGE_SECONDS
from gimbalctl.sweep.runtime_records import SweepRuntimeError


class SineSweepHealthMonitoringMixin:
    """Health checks and sensor status monitoring."""

    def _check_health(
        self,
        state: dict[str, Any],
        *,
        allow_stale_imu: bool = False,
    ) -> dict[str, Any]:
        """Check fast host/sensor interlocks without issuing CAN reads."""
        if state.get("motor_power_enabled") is not True:
            raise SweepRuntimeError("GPIO17 motor power is off; experiment will not enable it automatically")
        if not allow_stale_imu and not self._imu_health_is_fresh(state):
            raise SweepRuntimeError("IMU sample is stale or observer is not sampling")
        health_age = state.get("health_age_seconds", math.inf)
        if (
            not isinstance(health_age, (int, float))
            or isinstance(health_age, bool)
            or not math.isfinite(health_age)
            or health_age < 0
            or health_age > 6.0
        ):
            raise SweepRuntimeError("system voltage/temperature observation is stale")
        if state.get("undervoltage_now") is not False or state.get("throttled_now") is not False:
            raise SweepRuntimeError("Pi reports or cannot rule out undervoltage/throttling")
        temperature = state.get("temperature_c")
        if (
            not isinstance(temperature, (int, float))
            or isinstance(temperature, bool)
            or not math.isfinite(temperature)
            or temperature >= MAX_CPU_TEMPERATURE_C
        ):
            raise SweepRuntimeError("Pi temperature is unavailable or at/above 75 C")
        return state

    @staticmethod
    def _imu_health_is_fresh(state: dict[str, Any]) -> bool:
        age = state.get("imu_sample_age_seconds")
        return (
            state.get("imu_state") == "sampling_52hz"
            and isinstance(age, (int, float))
            and not isinstance(age, bool)
            and math.isfinite(age)
            and 0.0 <= age <= MAX_SENSOR_SAMPLE_AGE_SECONDS
        )

    def _check_runtime_health(self, state: dict[str, Any]) -> bool:
        """Check all interlocks and apply the documented two-sample IMU stale gate."""
        imu_fresh = self._imu_health_is_fresh(state)
        if imu_fresh:
            self._consecutive_stale_imu_checks = 0
        else:
            self._consecutive_stale_imu_checks += 1
        self._check_health(state, allow_stale_imu=True)
        if self._consecutive_stale_imu_checks >= 2:
            raise SweepRuntimeError("IMU sample is stale or observer is not sampling on two consecutive health checks")
        return imu_fresh
