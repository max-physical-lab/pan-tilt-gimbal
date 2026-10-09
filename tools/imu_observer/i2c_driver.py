"""I2C communication and LSM6DS3 IMU sensor driver."""

from __future__ import annotations

import ctypes
import errno
import json
import os
import time
from pathlib import Path
from typing import Any

from gimbalctl.hardware.imu import ImuSample, decode_ready_sample
from imu_observer.config import (
    CTRL1_XL,
    CTRL2_G,
    CTRL3_C,
    I2C_ADDRESS,
    I2C_M_RD,
    I2C_RDWR,
    IMU_CONFIGURATION,
    OUTX_L_G,
    OUTX_L_XL,
    STATUS_REGISTER,
    WHO_AM_I_LSM6DS3,
    WHO_AM_I_REGISTER,
)


class I2CMessage(ctypes.Structure):
    _fields_ = [
        ("addr", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("length", ctypes.c_uint16),
        ("buffer", ctypes.POINTER(ctypes.c_uint8)),
    ]


class I2CRdwrData(ctypes.Structure):
    _fields_ = [("messages", ctypes.POINTER(I2CMessage)), ("count", ctypes.c_uint32)]


_LIBC = ctypes.CDLL(None, use_errno=True)


class I2CDevice:
    """Minimal I2C_RDWR access, using only Python's standard library."""

    def __init__(self, path: str = "/dev/i2c-1", address: int = I2C_ADDRESS) -> None:
        self.path = path
        self.address = address
        self.fd = os.open(path, os.O_RDWR | os.O_CLOEXEC)

    def _transfer(self, messages: Any) -> None:
        request = I2CRdwrData(messages, len(messages))
        result = _LIBC.ioctl(self.fd, I2C_RDWR, ctypes.byref(request))
        if result < 0:
            error = ctypes.get_errno()
            raise OSError(error, os.strerror(error), self.path)
        if result != len(messages):
            raise OSError(errno.EIO, f"short I2C transfer: {result}/{len(messages)}", self.path)

    def read_registers(self, register: int, length: int) -> bytes:
        address_buffer = (ctypes.c_uint8 * 1)(register)
        read_buffer = (ctypes.c_uint8 * length)()
        messages = (I2CMessage * 2)(
            I2CMessage(self.address, 0, 1, address_buffer),
            I2CMessage(self.address, I2C_M_RD, length, read_buffer),
        )
        self._transfer(messages)
        return bytes(read_buffer)

    def write_register(self, register: int, value: int) -> None:
        write_buffer = (ctypes.c_uint8 * 2)(register, value)
        messages = (I2CMessage * 1)(I2CMessage(self.address, 0, 2, write_buffer))
        self._transfer(messages)

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


class LSM6DS3:
    def __init__(self, i2c: I2CDevice, runtime_dir: Path) -> None:
        self.i2c = i2c
        self.runtime_dir = runtime_dir
        self.state_path = runtime_dir / "saved-registers.json"
        self.original_registers: dict[int, int] = {}
        self.identity: int | None = None
        self.configured = False

    def configure(self) -> None:
        self.identity = self.i2c.read_registers(WHO_AM_I_REGISTER, 1)[0]
        if self.identity != WHO_AM_I_LSM6DS3:
            raise RuntimeError(f"unexpected LSM6DS3 WHO_AM_I: 0x{self.identity:02x}")
        self.runtime_dir.mkdir(parents=True, exist_ok=True)
        if self.state_path.exists():
            saved = json.loads(self.state_path.read_text(encoding="utf-8"))
            if saved.get("who_am_i") != WHO_AM_I_LSM6DS3:
                raise RuntimeError("saved IMU register state has a different sensor identity")
            self.original_registers = {
                int(register): int(value) for register, value in saved["registers"].items()
            }
        else:
            self.original_registers = {
                register: self.i2c.read_registers(register, 1)[0]
                for register in IMU_CONFIGURATION
            }
            temporary = self.state_path.with_suffix(".tmp")
            temporary.write_text(
                json.dumps({
                    "who_am_i": self.identity,
                    "registers": {str(key): value for key, value in self.original_registers.items()},
                }) + "\n",
                encoding="utf-8",
            )
            temporary.replace(self.state_path)
        # Enable block-data-update and address auto-increment, then 52 Hz
        # accelerometer (±2 g) and gyroscope (±245 dps) sampling.
        for register in (CTRL3_C, CTRL1_XL, CTRL2_G):
            self.i2c.write_register(register, IMU_CONFIGURATION[register])
        actual = {
            register: self.i2c.read_registers(register, 1)[0]
            for register in IMU_CONFIGURATION
        }
        if actual != IMU_CONFIGURATION:
            raise RuntimeError(f"IMU configuration readback mismatch: {actual}")
        self.configured = True

    def read_sample(self) -> ImuSample | None:
        started = time.monotonic()
        status = self.i2c.read_registers(STATUS_REGISTER, 1)[0]
        gyro_block = self.i2c.read_registers(OUTX_L_G, 6) if status & 0x02 else None
        gyro_time = time.monotonic() if gyro_block is not None else None
        accel_block = self.i2c.read_registers(OUTX_L_XL, 6) if status & 0x01 else None
        accel_time = time.monotonic() if accel_block is not None else None
        finished = time.monotonic()
        return decode_ready_sample(
            status,
            gyro_block,
            accel_block,
            gyro_monotonic=gyro_time,
            accel_monotonic=accel_time,
            i2c_read_seconds=finished - started,
        )

    def restore(self) -> None:
        if not self.original_registers:
            return
        # Stop new measurements before returning CTRL3_C to its original mode.
        for register in (CTRL1_XL, CTRL2_G, CTRL3_C):
            if register in self.original_registers:
                self.i2c.write_register(register, self.original_registers[register])
        self.state_path.unlink(missing_ok=True)
        self.configured = False
