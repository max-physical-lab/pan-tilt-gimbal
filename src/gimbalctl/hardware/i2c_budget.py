"""I2C-1 bus-time budget shared by the IMU observer and the INA3221 power monitor.

Both devices sit on one Pi 4 bus whose clock is a boot-time device-tree setting
(`dtparam=i2c_arm_baudrate`). Each service validates only its own share against
the measured clock, so neither needs to know the other's current rate: a request
that cannot fit is refused with the reason instead of silently overrunning the
FIFO or starving the other device.

Wire time is estimated from protocol bits (address, register and data bytes at 9 clocks each
plus start/stop). Each transfer also holds the adapter for a fixed driver/kernel overhead that
the bcm2835 controller spends idle on the wire (about 80 microseconds, measured as the gap
between the 47-bit wire time of a register read and its ~0.2 ms wall time at 400 kHz); a share
that ignored it would promise rates the shared bus cannot deliver.
"""

from __future__ import annotations

from pathlib import Path

BUS_CLOCK_PATH = Path("/sys/class/i2c-dev/i2c-1/device/of_node/clock-frequency")
DEFAULT_BUS_CLOCK_HZ = 100_000  # the Raspberry Pi default when the property is absent
LSM6DS3_MAX_BUS_HZ = 400_000

IMU_BUS_SHARE = 0.55
INA3221_BUS_SHARE = 0.40
TRANSFER_OVERHEAD_SECONDS = 80e-6

_BYTE_BITS = 9
_TRANSACTION_OVERHEAD_BITS = 2  # start + stop
FIFO_SET_BYTES = 12  # three gyro and three accelerometer words
FIFO_STATUS_BYTES = 2
INA3221_SLOW_REGISTER_HZ = 20  # bus voltages and any channel marked not fast are read at this rate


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


def _seconds(bits: float, bus_hz: int, transfers: float) -> float:
    return bits / bus_hz + transfers * TRANSFER_OVERHEAD_SECONDS


def imu_fifo_occupancy(odr_hz: float, batch_ms: float, bus_hz: int) -> float:
    """Fraction of the bus the FIFO reader needs: payload plus two transfers per batch."""
    batches_per_second = 1000.0 / batch_ms
    payload_bits = odr_hz * FIFO_SET_BYTES * _BYTE_BITS
    per_batch_bits = register_read_bits(FIFO_STATUS_BYTES) + register_read_bits(0)
    return _seconds(payload_bits + batches_per_second * per_batch_bits, bus_hz, 2 * batches_per_second)


def imu_poll_occupancy(odr_hz: float, bus_hz: int) -> float:
    """Fraction of the bus the legacy status-plus-data polling loop needs at 2x oversampling."""
    bits = 2 * odr_hz * register_read_bits(1) + odr_hz * 2 * register_read_bits(6)
    return _seconds(bits, bus_hz, 4 * odr_hz)


def ina3221_occupancy(read_hz: float, bus_hz: int, fast_channels: int = 3) -> float:
    """Fraction of the bus needed: `fast_channels` shunt registers per cycle, everything else slowly.

    Above the slow rate the not-fast channels and all three bus voltages are read together at
    `INA3221_SLOW_REGISTER_HZ`; at or below it every register is read every cycle.
    """
    word = register_read_bits(2)
    if read_hz <= INA3221_SLOW_REGISTER_HZ:
        reads = 6 * read_hz
    else:
        reads = fast_channels * read_hz + (3 - fast_channels + 3) * INA3221_SLOW_REGISTER_HZ
    return _seconds(reads * word, bus_hz, reads)


def require_share(name: str, occupancy: float, share: float, bus_hz: int) -> None:
    if occupancy > share:
        raise ValueError(
            f"{name} needs {occupancy:.0%} of the {bus_hz / 1000:g} kHz I2C bus; "
            f"its limit is {share:.0%}. Raise i2c_arm_baudrate or lower the rate."
        )
