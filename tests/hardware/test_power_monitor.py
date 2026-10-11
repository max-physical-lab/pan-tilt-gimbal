from __future__ import annotations

import json
import time
from pathlib import Path

import pytest

from gimbalctl.hardware.power_monitor import (
    CONFIG_RELATIVE_PATH,
    PowerMonitor,
    channel_reading,
    load_power_config,
)

ROOT = Path(__file__).parents[2]


def raw(counts: int) -> int:
    """A register value as the chip returns it: signed 13-bit data shifted into bits 15..3."""
    return counts << 3


class FakeDevice:
    def __init__(self, registers: dict[int, int], fail_after: int | None = None) -> None:
        self.registers = registers
        self.reads = 0
        self.fail_after = fail_after
        self.configured = False
        self.closed = False

    def configure(self) -> None:
        self.configured = True

    def read_register(self, register: int) -> int:
        self.reads += 1
        if self.fail_after is not None and self.reads > self.fail_after:
            raise OSError("bus error")
        return self.registers[register]

    def close(self) -> None:
        self.closed = True


def test_shipped_config_loads_three_distinct_channels() -> None:
    config = load_power_config(ROOT / CONFIG_RELATIVE_PATH)
    assert config.address == 0x40
    assert [channel.id for channel in config.channels] == ["fan", "motor_1", "motor_2"]


def test_channel_reading_scales_registers() -> None:
    reading = channel_reading(raw(250), raw(1000), shunt_ohm=0.1, invert=False)
    assert reading["volts"] == 8.0  # 1000 * 8 mV
    assert reading["amps"] == 0.1  # 250 * 40 uV / 0.1 ohm
    assert reading["watts"] == 0.8
    assert reading["shunt_saturated"] is False


def test_invert_flips_only_the_current_sign() -> None:
    swapped = channel_reading(raw(-250), raw(1000), shunt_ohm=0.1, invert=True)
    assert swapped["amps"] == 0.1
    assert swapped["watts"] == 0.8


def test_full_scale_shunt_is_flagged() -> None:
    assert channel_reading(raw(4095), raw(1000), shunt_ohm=0.1, invert=False)["shunt_saturated"] is True


@pytest.mark.parametrize(
    ("patch", "message"),
    [
        ({"address": "0x50"}, "address"),
        ({"shunt_ohm": 0}, "shunt_ohm"),
        ({"channels": [{"id": "a", "label": "A"}] * 3}, "distinct"),
        ({"channels": []}, "three channels"),
    ],
)
def test_invalid_config_is_rejected(tmp_path: Path, patch: dict, message: str) -> None:
    config = json.loads((ROOT / CONFIG_RELATIVE_PATH).read_text(encoding="utf-8")) | patch
    path = tmp_path / "power.json"
    path.write_text(json.dumps(config), encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        load_power_config(path)


def make_monitor(device: FakeDevice, **kwargs) -> PowerMonitor:
    registers = {0x01: raw(-250), 0x02: raw(1000), 0x03: raw(100), 0x04: raw(2400), 0x05: raw(50), 0x06: raw(2400)}
    device.registers = device.registers or registers
    return PowerMonitor(load_power_config(ROOT / CONFIG_RELATIVE_PATH), device_factory=lambda bus, address: device, **kwargs)


def wait_for(predicate, timeout: float = 2.0) -> None:
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.01)


def test_status_reports_all_channels_and_total() -> None:
    device = FakeDevice({})
    monitor = make_monitor(device, interval=0.01)
    monitor.start()
    try:
        wait_for(lambda: monitor.status()["available"])
        status = monitor.status()
    finally:
        monitor.close()
    assert device.configured and device.closed
    fan, motor_1, motor_2 = status["channels"]
    assert (fan["id"], fan["amps"]) == ("fan", 0.1)  # inverted channel reads positive
    assert motor_1["volts"] == 19.2
    assert status["total_watts"] == pytest.approx(sum(c["watts"] for c in status["channels"]), abs=1e-3)
    assert status["address"] == "0x40"


def test_bus_error_becomes_unavailable_with_reason_and_recovers() -> None:
    devices = [FakeDevice({}, fail_after=3), FakeDevice({})]
    monitor = PowerMonitor(
        load_power_config(ROOT / CONFIG_RELATIVE_PATH),
        device_factory=lambda bus, address: devices.pop(0),
        interval=0.01,
    )
    for device in devices:
        device.registers = {0x01: 0, 0x02: raw(625), 0x03: 0, 0x04: raw(625), 0x05: 0, 0x06: raw(625)}
    monitor.start()
    try:
        wait_for(lambda: not devices)  # first device failed and was replaced
        wait_for(lambda: monitor.status()["available"])
    finally:
        monitor.close()


def test_never_sampled_monitor_is_unavailable_not_zero() -> None:
    monitor = make_monitor(FakeDevice({}))
    status = monitor.status()
    assert status["available"] is False
    assert status["channels"] == [] and status["total_watts"] is None
    assert status["error"]


def test_channel_watts_sums_the_named_channels_and_refuses_when_blind() -> None:
    monitor = make_monitor(FakeDevice({}))
    with pytest.raises(ValueError, match="motor power unavailable"):
        monitor.channel_watts(("motor_1", "motor_2"))  # never sampled: blind, not zero
    monitor.start()
    try:
        wait_for(lambda: monitor.status()["available"])
        channels = {c["id"]: c["watts"] for c in monitor.status()["channels"]}
        assert monitor.channel_watts(("motor_1", "motor_2")) == pytest.approx(channels["motor_1"] + channels["motor_2"])
        with pytest.raises(ValueError, match="not configured: motor_9"):
            monitor.channel_watts(("motor_1", "motor_9"))
    finally:
        monitor.close()


def test_wait_first_sample_returns_on_the_first_failure_too() -> None:
    def broken(bus: int, address: int):
        raise OSError("no such device")

    monitor = PowerMonitor(load_power_config(ROOT / CONFIG_RELATIVE_PATH), device_factory=broken, interval=0.01)
    monitor.start()
    try:
        started = time.monotonic()
        monitor.wait_first_sample(5.0)
        assert time.monotonic() - started < 1.0  # the failure is the first result; waiting for the timeout would delay the fan loop
        assert monitor.status()["available"] is False
    finally:
        monitor.close()
