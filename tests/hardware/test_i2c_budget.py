from __future__ import annotations

import pytest

from gimbalctl.hardware import i2c_budget
from gimbalctl.hardware.imu_fifo import ImuRateSettings


def test_bus_clock_is_read_big_endian_and_defaults_conservatively(tmp_path) -> None:
    clock = tmp_path / "clock-frequency"
    clock.write_bytes((400_000).to_bytes(4, "big"))
    assert i2c_budget.read_bus_clock_hz(clock) == 400_000
    assert i2c_budget.read_bus_clock_hz(tmp_path / "missing") == i2c_budget.DEFAULT_BUS_CLOCK_HZ
    clock.write_bytes(b"\x01\x02")
    assert i2c_budget.read_bus_clock_hz(clock) == i2c_budget.DEFAULT_BUS_CLOCK_HZ


def test_full_rate_imu_and_power_monitor_fit_together_only_at_400khz() -> None:
    imu = ImuRateSettings(odr_hz=1660)
    imu.validate_for_bus(400_000)
    ina = i2c_budget.ina3221_occupancy(800, 400_000, fast_channels=2)
    assert ina <= i2c_budget.INA3221_BUS_SHARE
    assert imu.occupancy(400_000) + ina < 0.9  # headroom for retries and the other service's bursts
    with pytest.raises(ValueError, match="100 kHz"):
        imu.validate_for_bus(100_000)
    assert i2c_budget.ina3221_occupancy(800, 100_000, fast_channels=2) > i2c_budget.INA3221_BUS_SHARE
    # Reading all three channels at 800 Hz would not leave room for the IMU at 1660 Hz.
    assert i2c_budget.ina3221_occupancy(800, 400_000, fast_channels=3) > i2c_budget.INA3221_BUS_SHARE


def test_legacy_polling_at_52hz_fits_the_default_bus() -> None:
    settings = ImuRateSettings()
    settings.validate_for_bus(100_000)
    assert 0.10 < settings.occupancy(100_000) < 0.17  # matches the ~14% measured before this change


def test_register_read_cost_is_address_pointer_and_data_bytes() -> None:
    assert i2c_budget.register_read_bits(2) == 9 * 5 + 2
    assert i2c_budget.register_read_bits(0) == 9 * 3 + 2


def test_unsupported_bus_clock_is_refused_for_the_imu() -> None:
    with pytest.raises(ValueError, match="400 kHz"):
        ImuRateSettings(odr_hz=208).validate_for_bus(1_000_000)


def test_transfer_overhead_is_counted_so_small_reads_are_not_free() -> None:
    wire_only = i2c_budget.register_read_bits(2) / 400_000
    assert i2c_budget.ina3221_occupancy(200, 400_000, fast_channels=2) > 2 * 200 * wire_only
    assert i2c_budget.ina3221_occupancy(2, 400_000) == pytest.approx(
        6 * 2 * (wire_only + i2c_budget.TRANSFER_OVERHEAD_SECONDS)
    )  # at or below 20 Hz every register is read each cycle
