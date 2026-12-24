"""Configuration constants and fundamental sensor data types."""

from __future__ import annotations

from dataclasses import dataclass


NODE_ID = 1
MUTATING_API_PATHS = frozenset(
    {
        "/api/motor/speed",
        "/api/motor/speed/claim",
        "/api/motor/speed/heartbeat",
        "/api/motor/stop",
        "/api/motor/zero",
        "/api/motor/enable",
        "/api/power/motor",
        "/api/experiment/sine-matrix",
    }
)
IMU_ADDRESS = "0x6b"
GYRO_SENSITIVITY_DPS_PER_LSB = 0.00875
ACCEL_SENSITIVITY_G_PER_LSB = 0.000061
MAX_ALLOWED_ANGLE_DEG = 85.0
SAMPLE_GAP_LIMIT_SECONDS = 0.2
ENCODER_MOTION_THRESHOLD_COUNTS = 3
IMU_GYRO_CHANGE_THRESHOLD_DPS = 2.0
IMU_GRAVITY_DIRECTION_THRESHOLD_DEG = 3.0
IMU_ACCEL_MAGNITUDE_THRESHOLD_G = 0.12
PLATFORM_TEST_SOFT_LIMIT_DEG = 80.0
STEADY_TEST_MAX_TRAVEL_DEG = 60.0
STEADY_HEARTBEAT_INTERVAL_SECONDS = 0.35
STEADY_MAX_STATUS_AGE_SECONDS = 2.5


@dataclass(frozen=True)
class Sample:
    timestamp: float
    gyro_dps: tuple[float, float, float]
    accel_g: tuple[float, float, float]
