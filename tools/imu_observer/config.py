"""Configuration constants for IMU observer hardware, timing, and thresholds."""

from __future__ import annotations

from gimbalctl.hardware import imu as imu_domain


TILT_ACTIVITY_DEGREES = imu_domain.TILT_ACTIVITY_DEGREES


I2C_RDWR = 0x0707
I2C_M_RD = 0x0001
I2C_ADDRESS = 0x6B
WHO_AM_I_REGISTER = 0x0F
CTRL1_XL = 0x10
CTRL2_G = 0x11
CTRL3_C = 0x12
STATUS_REGISTER = 0x1E
OUTX_L_G = 0x22
OUTX_L_XL = 0x28
WHO_AM_I_LSM6DS3 = 0x69
IMU_CONFIGURATION = {CTRL1_XL: 0x30, CTRL2_G: 0x30, CTRL3_C: 0x44}
FIFO_CTRL1 = 0x06
FIFO_CTRL2 = 0x07
FIFO_CTRL3 = 0x08
FIFO_CTRL4 = 0x09
FIFO_CTRL5 = 0x0A
FIFO_STATUS1 = 0x3A
FIFO_DATA_OUT_L = 0x3E
FIFO_REGISTERS = (FIFO_CTRL1, FIFO_CTRL2, FIFO_CTRL3, FIFO_CTRL4, FIFO_CTRL5)
FIFO_REGISTER_RESET_VALUE = 0x00
FIFO_NO_DECIMATION = 0x09  # gyro and accelerometer both stored at every output sample
FIFO_MODE_CONTINUOUS = 0b110
FIFO_OVERRUN_FLAG = 0x40  # FIFO_STATUS2 bit 6; stays set until the FIFO is reset
FIFO_DIFF_HIGH_MASK = 0x0F
FIFO_MAX_SETS_PER_READ = 80  # bounds how long one backlog read can hold the shared bus
RAW_CAPTURE_MAX_SECONDS = 60
API_POLL_SECONDS = 0.8
API_TIMEOUT_SECONDS = 1.5
BASELINE_WINDOW_SECONDS = 5.0
BASELINE_MIN_SAMPLES = 150
GRAVITY_EDGE_SAMPLES = 40  # the 52 Hz default; the observer scales it with the stream rate
JOURNAL_MAX_BYTES = 4 * 1024 * 1024
JOURNAL_KEEP_RECORDS = 256
