"""I2C communication and LSM6DS3 IMU sensor driver."""

from __future__ import annotations

import ctypes
import errno
import json
import os
import time
from pathlib import Path
from typing import Any

from dataclasses import dataclass

from gimbalctl.hardware.imu import ImuSample, decode_ready_sample
from gimbalctl.hardware.imu_fifo import FIFO_ACCEL_FS_BITS, ImuRateSettings, decode_fifo_sets, sets_in
from imu_observer.config import (
    CTRL1_XL,
    CTRL2_G,
    CTRL3_C,
    FIFO_CTRL3,
    FIFO_CTRL4,
    FIFO_CTRL5,
    FIFO_DATA_OUT_L,
    FIFO_DIFF_HIGH_MASK,
    FIFO_MAX_SETS_PER_READ,
    FIFO_MODE_CONTINUOUS,
    FIFO_NO_DECIMATION,
    FIFO_OVERRUN_FLAG,
    FIFO_REGISTER_RESET_VALUE,
    FIFO_REGISTERS,
    FIFO_STATUS1,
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


@dataclass(frozen=True)
class FifoBatch:
    """One drained FIFO read: whole sets, when the read finished, and the hardware's own loss flag."""

    sets: list[tuple[int, int, int, int, int, int]]
    read_done: float
    read_seconds: float
    overrun: bool
    backlog_sets: int


class LSM6DS3:
    def __init__(
        self,
        i2c: I2CDevice,
        runtime_dir: Path,
        settings: ImuRateSettings | None = None,
    ) -> None:
        self.i2c = i2c
        self.runtime_dir = runtime_dir
        self.settings = settings or ImuRateSettings()
        self.state_path = runtime_dir / "saved-registers.json"
        self.original_registers: dict[int, int] = {}
        self.identity: int | None = None
        self.configured = False

    @property
    def mode(self) -> str:
        return self.settings.mode

    def _tracked_registers(self) -> tuple[int, ...]:
        return (*IMU_CONFIGURATION, *FIFO_REGISTERS) if self.mode == "fifo" else tuple(IMU_CONFIGURATION)

    def fifo_enable_value(self) -> int:
        return (self.settings.odr_code << 3) | FIFO_MODE_CONTINUOUS

    def target_configuration(self) -> dict[int, int]:
        odr = self.settings.odr_code << 4
        if self.mode == "poll":
            return dict(IMU_CONFIGURATION)
        return {
            CTRL3_C: IMU_CONFIGURATION[CTRL3_C],
            CTRL1_XL: odr | FIFO_ACCEL_FS_BITS,
            CTRL2_G: odr,
            FIFO_CTRL3: FIFO_NO_DECIMATION,
            FIFO_CTRL4: 0x00,
        }

    def configure(self) -> None:
        self.identity = self.i2c.read_registers(WHO_AM_I_REGISTER, 1)[0]
        if self.identity != WHO_AM_I_LSM6DS3:
            raise RuntimeError(f"unexpected LSM6DS3 WHO_AM_I: 0x{self.identity:02x}")
        self.runtime_dir.mkdir(parents=True, exist_ok=True)
        tracked = self._tracked_registers()
        if self.state_path.exists():
            saved = json.loads(self.state_path.read_text(encoding="utf-8"))
            if saved.get("who_am_i") != WHO_AM_I_LSM6DS3:
                raise RuntimeError("saved IMU register state has a different sensor identity")
            self.original_registers = {
                int(register): int(value) for register, value in saved["registers"].items()
            }
            missing = [register for register in tracked if register not in self.original_registers]
            if missing:
                # A state file from an older run may not know the FIFO registers; they were
                # never touched then, so the datasheet reset value is the original.
                for register in missing:
                    self.original_registers[register] = FIFO_REGISTER_RESET_VALUE
                self._save_state()
        else:
            self.original_registers = {
                register: self.i2c.read_registers(register, 1)[0]
                for register in tracked
            }
            self._save_state()
        self._apply_configuration()
        self.configured = True

    def _save_state(self) -> None:
        temporary = self.state_path.with_suffix(".tmp")
        temporary.write_text(
            json.dumps({
                "who_am_i": self.identity,
                "registers": {str(key): value for key, value in self.original_registers.items()},
            }) + "\n",
            encoding="utf-8",
        )
        temporary.replace(self.state_path)

    def _apply_configuration(self) -> None:
        target = self.target_configuration()
        if self.mode == "fifo":
            # Bypass first: it empties the FIFO and clears a stale overrun flag.
            self.i2c.write_register(FIFO_CTRL5, 0x00)
        # Enable block-data-update and address auto-increment before the data rate.
        order = [CTRL3_C] + [register for register in target if register != CTRL3_C]
        for register in order:
            self.i2c.write_register(register, target[register])
        if self.mode == "fifo":
            target[FIFO_CTRL5] = self.fifo_enable_value()
            self.i2c.write_register(FIFO_CTRL5, target[FIFO_CTRL5])
        actual = {register: self.i2c.read_registers(register, 1)[0] for register in target}
        if actual != target:
            raise RuntimeError(f"IMU configuration readback mismatch: {actual}")

    def reset_fifo(self) -> None:
        """Drop buffered sets and any overrun state, then resume continuous capture."""
        self.i2c.write_register(FIFO_CTRL5, 0x00)
        self.i2c.write_register(FIFO_CTRL5, self.fifo_enable_value())

    def read_fifo_batch(self) -> FifoBatch:
        started = time.monotonic()
        status = self.i2c.read_registers(FIFO_STATUS1, 2)
        diff_words = status[0] | ((status[1] & FIFO_DIFF_HIGH_MASK) << 8)
        overrun = bool(status[1] & FIFO_OVERRUN_FLAG)
        available = sets_in(diff_words)
        if overrun or available == 0:
            now = time.monotonic()
            return FifoBatch([], now, now - started, overrun, available)
        count = min(available, FIFO_MAX_SETS_PER_READ)
        block = self.i2c.read_registers(FIFO_DATA_OUT_L, count * 12)
        done = time.monotonic()
        return FifoBatch(decode_fifo_sets(block), done, done - started, False, available - count)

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
        if FIFO_CTRL5 in self.original_registers:
            # Stop FIFO writes first, then stop new measurements, then restore the bus mode.
            self.i2c.write_register(FIFO_CTRL5, self.original_registers[FIFO_CTRL5])
        for register in (CTRL1_XL, CTRL2_G, CTRL3_C, *(r for r in FIFO_REGISTERS if r != FIFO_CTRL5)):
            if register in self.original_registers:
                self.i2c.write_register(register, self.original_registers[register])
        self.state_path.unlink(missing_ok=True)
        self.configured = False
