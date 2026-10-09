"""Continuous, non-actuating IMU/encoder observer for the Pan-Tilt Gimbal.

This package owns the LSM6DS3 I2C sensor and performs GET requests to the
gimbal API for encoder context. It never opens CAN, writes motor commands, or
changes GPIO. The sensor is sampled at its configured 52 Hz output rate; only
motion transitions and a low-rate health heartbeat are persisted."""
