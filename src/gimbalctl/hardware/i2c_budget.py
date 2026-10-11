"""I2C-1 bus-time budget shared by the IMU observer and the INA3221 power monitor.

Both devices sit on one Pi 4 bus whose clock is a boot-time device-tree setting
(`dtparam=i2c_arm_baudrate`). Each service validates only its own share against
the measured clock, so neither needs to know the other's current rate: a request
that cannot fit is refused with the reason instead of silently overrunning the
FIFO or starving the other device.

Bit costs are protocol-level estimates (address, register and data bytes at 9
clocks each plus start/stop). Kernel and Python overhead is not bus time and is
deliberately excluded; it is measured on the Pi instead.
"""

from __future__ import annotations

from pathlib import Path

BUS_CLOCK_PATH = Path("/sys/class/i2c-dev/i2c-1/device/of_node/clock-frequency")
DEFAULT_BUS_CLOCK_HZ = 100_000  # the Raspberry Pi default when the property is absent
LSM6DS3_MAX_BUS_HZ = 400_000

IMU_BUS_SHARE = 0.55
INA3221_BUS_SHARE = 0.35

_BYTE_BITS = 9
_TRANSACTION_OVERHEAD_BITS = 2  # start + stop
FIFO_SET_BYTES = 12  # three gyro and three accelerometer words
FIFO_STATUS_BYTES = 2
INA3221_SLOW_REGISTER_HZ = 20  # bus-voltage registers are read far slower than shunt current


def read_bus_clock_hz(path: Path = BUS_CLOCK_PATH) -> int:
    """Measured I2C clock in Hz; the conservative default when the property is not exposed."""
    try:
        raw = path.read_bytes()
    except OSError:
        return DEFAULT_BUS_CLOCK_HZ
    if len(raw) != 4:
        return DEFAULT_BUS_CLOCK_HZ
    value = int.from_bytes(raw, "big")
    return value if value > 0 else DEFAULT_BUS_CLOCK_HZ


def register_read_bits(data_bytes: int) -> int:
    """Write-pointer plus repeated-start read of `data_bytes` from one device."""
    return _BYTE_BITS * (3 + data_bytes) + _TRANSACTION_OVERHEAD_BITS


def imu_fifo_occupancy(odr_hz: float, batch_ms: float, bus_hz: int) -> float:
    """Fraction of the bus the FIFO reader needs: payload plus two transactions per batch."""
    batches_per_second = 1000.0 / batch_ms
    payload_bits = odr_hz * FIFO_SET_BYTES * _BYTE_BITS
    per_batch_bits = register_read_bits(FIFO_STATUS_BYTES) + register_read_bits(0)
    return (payload_bits + batches_per_second * per_batch_bits) / bus_hz


def imu_poll_occupancy(odr_hz: float, bus_hz: int) -> float:
    """Fraction of the bus the legacy status-plus-data polling loop needs at 2x oversampling."""
    status = register_read_bits(1)
    gyro = accel = register_read_bits(6)
    return (2 * odr_hz * status + odr_hz * (gyro + accel)) / bus_hz


def ina3221_occupancy(read_hz: float, bus_hz: int) -> float:
    """Fraction of the bus needed: three shunt registers per cycle, bus voltages at a slow rate."""
    word = register_read_bits(2)
    return (3 * word * (read_hz + min(read_hz, INA3221_SLOW_REGISTER_HZ))) / bus_hz


def require_share(name: str, occupancy: float, share: float, bus_hz: int) -> None:
    if occupancy > share:
        raise ValueError(
            f"{name} needs {occupancy:.0%} of the {bus_hz / 1000:g} kHz I2C bus; "
            f"its limit is {share:.0%}. Raise i2c_arm_baudrate or lower the rate."
        )
