from __future__ import annotations

import json
import os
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

    def configure(self, word: int | None = None) -> None:
        self.configured = True
        self.words = [*getattr(self, 'words', []), word]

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


# ---- operator-adjustable read rate ------------------------------------------------------


from gimbalctl.hardware import i2c_budget  # noqa: E402
from gimbalctl.hardware.power_monitor import (  # noqa: E402
    CONFIG_AVG16,
    RATE_PROFILES,
    PowerRateSettings,
    conversion_cycle_seconds,
    load_power_rate,
    save_power_rate,
)


def test_two_hertz_profile_is_the_historical_sixteen_average_word() -> None:
    assert RATE_PROFILES[2] == CONFIG_AVG16 == 0x7527
    assert PowerRateSettings().config_word == 0x7527


@pytest.mark.parametrize("read_hz", sorted(RATE_PROFILES))
def test_every_profile_converts_faster_than_it_is_read(read_hz: int) -> None:
    word = RATE_PROFILES[read_hz]
    assert word & 0x7000 == 0x7000 and word & 0x7 == 0x7  # three channels, continuous
    assert conversion_cycle_seconds(word) <= 0.9 / read_hz or read_hz == 2


def test_the_800hz_profile_is_one_conversion_per_read_with_the_longest_fitting_shunt_time() -> None:
    word = RATE_PROFILES[800]
    assert (word >> 9) & 0x7 == 0  # no averaging
    assert conversion_cycle_seconds(word) == pytest.approx(3 * (204 + 140) * 1e-6)
    assert 1 / conversion_cycle_seconds(word) > 800


@pytest.mark.parametrize("bad", [0, 1, 3, 801, -2, True, 2.0, "800"])
def test_unlisted_read_rates_are_rejected(bad) -> None:
    with pytest.raises(ValueError, match="read_hz"):
        PowerRateSettings(read_hz=bad)  # type: ignore[arg-type]


def test_settings_payloads_reject_unknown_keys_and_non_objects() -> None:
    with pytest.raises(ValueError, match="unknown"):
        PowerRateSettings.from_mapping({"read_hz": 10, "avg": 4})
    with pytest.raises(TypeError):
        PowerRateSettings.from_mapping([10])


def test_800hz_needs_the_fast_bus_and_only_two_fast_channels() -> None:
    fast = load_power_config(ROOT / CONFIG_RELATIVE_PATH).fast_count
    assert fast == 2  # the motors; the fan channel is slow
    PowerRateSettings(read_hz=800).validate_for_bus(400_000, fast)
    with pytest.raises(ValueError, match="I2C bus"):
        PowerRateSettings(read_hz=800).validate_for_bus(100_000, fast)
    with pytest.raises(ValueError, match="I2C bus"):
        PowerRateSettings(read_hz=800).validate_for_bus(400_000, 3)  # all three would starve the IMU
    PowerRateSettings(read_hz=200).validate_for_bus(100_000, fast)
    assert PowerRateSettings(read_hz=800).occupancy(400_000, fast) <= i2c_budget.INA3221_BUS_SHARE


def test_rate_persists_atomically_and_defaults_when_absent(tmp_path: Path) -> None:
    path = tmp_path / "state" / "power-monitor-rate.json"
    assert load_power_rate(path) == PowerRateSettings()
    save_power_rate(path, PowerRateSettings(read_hz=200))
    assert load_power_rate(path).read_hz == 200
    assert oct(path.stat().st_mode & 0o777) == "0o600"
    path.write_text("{", encoding="utf-8")
    with pytest.raises(json.JSONDecodeError):
        load_power_rate(path)


def test_update_settings_reconfigures_the_chip_without_restarting_and_reports_sampling(tmp_path: Path) -> None:
    device = FakeDevice({})
    path = tmp_path / "rate.json"
    monitor = make_monitor(device, settings_path=path, bus_hz=400_000, interval=0.002)
    monitor.start()
    try:
        wait_for(lambda: monitor.status()["available"])
        view = monitor.update_settings({"read_hz": 800})
        assert view["read_hz"] == 800 and view["config_word"] == "0x700f"
        wait_for(lambda: 0x700F in device.words)
        assert load_power_rate(path).read_hz == 800
        with pytest.raises(ValueError):
            monitor.update_settings({"read_hz": 7})
        assert monitor.settings.read_hz == 800  # a rejected request changes nothing
        wait_for(lambda: monitor.status()["sampling"]["cycles"] > 20)
        sampling = monitor.status()["sampling"]
    finally:
        monitor.close()
    assert sampling["target_hz"] == 800 and sampling["missed_deadlines"] >= 0
    assert device.words[0] == 0x7527 and device.words[-1] == 0x700F


def test_bus_voltages_are_read_far_less_often_than_shunt_current() -> None:
    device = FakeDevice({})
    monitor = make_monitor(device, bus_hz=400_000, settings=PowerRateSettings(read_hz=800), interval=0.002)
    reads: list[int] = []
    original = device.read_register
    device.read_register = lambda register: (reads.append(register), original(register))[1]  # type: ignore[method-assign]
    monitor.start()
    try:
        wait_for(lambda: monitor.status()["sampling"]["cycles"] > 100)
    finally:
        monitor.close()
    shunt = sum(1 for register in reads if register in (0x01, 0x03, 0x05))
    bus = sum(1 for register in reads if register in (0x02, 0x04, 0x06))
    assert shunt > 5 * bus > 0


def test_recent_samples_returns_a_bounded_window_of_shunt_counts() -> None:
    device = FakeDevice({})
    monitor = make_monitor(device, interval=0.002)
    monitor.start()
    try:
        wait_for(lambda: monitor.status()["sampling"]["cycles"] > 30)
        window = monitor.recent_samples(10)
    finally:
        monitor.close()
    assert len(window["shunt_counts"]) == len(window["time_monotonic"]) == 10
    assert window["shunt_counts"][0] == [-250, 100, 50]
    assert window["channels"] == ["fan", "motor_1", "motor_2"] and window["invert"] == [-1, 1, 1]
    for bad in (0, 100000):
        with pytest.raises(ValueError):
            monitor.recent_samples(bad)


def test_ina3221_register_access_is_self_addressed_rdwr_transfers(monkeypatch) -> None:
    """The chip is addressed inside each transfer; a bare write(2) with no I2C_SLAVE would go to address 0."""
    import ctypes

    from gimbalctl.hardware import power_monitor

    transfers: list[list[tuple[int, int, int, bytes]]] = []

    class FakeLibc:
        def ioctl(self, fd, request, pointer):
            transfer = pointer._obj
            messages = [transfer.messages[index] for index in range(transfer.count)]
            for message in messages:
                if message.flags & power_monitor.I2C_M_RD:
                    message.buffer[0], message.buffer[1] = 0xFA, 0x10
            transfers.append([(m.addr, m.flags, m.length, bytes(m.buffer[:m.length])) for m in messages])
            assert request == power_monitor.I2C_RDWR
            return transfer.count

    monkeypatch.setattr(ctypes, "CDLL", lambda *_a, **_k: FakeLibc())
    monkeypatch.setattr(os, "open", lambda *_a, **_k: 99)
    monkeypatch.setattr(os, "close", lambda _fd: None)
    device = power_monitor.Ina3221(1, 0x40)
    device.configure(0x700F)
    assert device.read_register(0x01) == -1520  # 0xFA10 as signed 16-bit
    assert transfers[0] == [(0x40, 0, 3, bytes((0x00, 0x70, 0x0F)))]
    assert transfers[1] == [(0x40, 0, 1, b"\x01"), (0x40, power_monitor.I2C_M_RD, 2, b"\xfa\x10")]


def test_a_brief_stall_is_caught_up_but_a_long_one_reanchors_the_schedule() -> None:
    class StallingDevice(FakeDevice):
        def __init__(self) -> None:
            super().__init__({0x01: raw(5), 0x02: raw(1000), 0x03: raw(5), 0x04: raw(1000), 0x05: raw(5), 0x06: raw(1000)})
            self.cycle = 0

        def read_register(self, register):
            if register == 0x03:  # the first fast channel, read every cycle
                self.cycle += 1
                if self.cycle == 20:
                    time.sleep(0.008)  # four periods at 500 Hz, half the catch-up limit: catch up even on a loaded machine
                if self.cycle == 60:
                    time.sleep(0.2)  # far beyond the catch-up limit: re-anchor
            return super().read_register(register)

    device = StallingDevice()
    monitor = make_monitor(device, bus_hz=400_000, settings=PowerRateSettings(read_hz=200), interval=0.002)
    monitor.start()
    try:
        wait_for(lambda: monitor.status()["sampling"]["cycles"] > 150, timeout=5)
        sampling = monitor.status()["sampling"]
    finally:
        monitor.close()
    assert sampling["late_cycles"] >= 1
    assert sampling["missed_deadlines"] == 1


def test_slow_channel_is_refreshed_at_the_slow_rate_while_fast_channels_are_read_every_cycle() -> None:
    device = FakeDevice({})
    monitor = make_monitor(device, bus_hz=400_000, settings=PowerRateSettings(read_hz=800), interval=0.002)
    reads: list[int] = []
    original = device.read_register
    device.read_register = lambda register: (reads.append(register), original(register))[1]  # type: ignore[method-assign]
    monitor.start()
    try:
        wait_for(lambda: monitor.status()["sampling"]["cycles"] > 100)
        status = monitor.status()
    finally:
        monitor.close()
    fan, motor_1, motor_2 = (reads.count(register) for register in (0x01, 0x03, 0x05))
    assert motor_1 > 5 * fan > 0 and motor_2 > 5 * fan
    assert [channel["id"] for channel in status["channels"]] == ["fan", "motor_1", "motor_2"]
    assert status["channels"][0]["amps"] == 0.1  # the held slow value still reaches the status
    assert status["rate"]["fast_channels"] == ["motor_1", "motor_2"]


def test_config_marks_the_fan_channel_slow_and_defaults_the_rest_fast() -> None:
    config = load_power_config(ROOT / CONFIG_RELATIVE_PATH)
    assert [(c.id, c.fast) for c in config.channels] == [("fan", False), ("motor_1", True), ("motor_2", True)]


# ---- chart history ---------------------------------------------------------------------------


def test_history_reports_every_channel_with_watts_equal_to_volts_times_amps() -> None:
    monitor = make_monitor(FakeDevice({}), interval=0.002)
    monitor.start()
    try:
        wait_for(lambda: monitor.status()["sampling"]["cycles"] > 40)
        amps = monitor.history(window=60, max_points=20, since=None, signal="amps")
        watts = monitor.history(window=60, max_points=20, since=None, signal="watts")
    finally:
        monitor.close()
    assert amps["channels"] == ["fan", "motor_1", "motor_2"] and amps["source_id"] == monitor.source_id
    assert amps["series"]["fan"]["mean"][0] == pytest.approx(0.1)  # -250 counts, inverted wiring
    assert amps["series"]["motor_1"]["mean"][0] == pytest.approx(0.04)
    assert watts["series"]["motor_1"]["mean"][0] == pytest.approx(0.04 * 2400 * 8e-3)
    assert amps["cursor"] == pytest.approx(amps["t"][-1], abs=0.01) and len(amps["t"]) <= 20
    assert amps["series"]["fan"]["min"][0] <= amps["series"]["fan"]["mean"][0] <= amps["series"]["fan"]["max"][0]


def test_history_cursor_returns_only_newer_rows() -> None:
    monitor = make_monitor(FakeDevice({}), interval=0.002)
    monitor.start()
    try:
        wait_for(lambda: monitor.status()["sampling"]["cycles"] > 20)
        first = monitor.history(window=60, max_points=500, since=None, signal="amps")
        wait_for(lambda: monitor.status()["sampling"]["cycles"] > len(first["t"]) + 20)
        newer = monitor.history(window=60, max_points=500, since=first["cursor"], signal="amps")
    finally:
        monitor.close()
    assert newer["t"] and newer["t"][0] > first["cursor"]


@pytest.mark.parametrize(
    "kwargs",
    [{"signal": "ohms"}, {"max_points": 0}, {"max_points": 5000}, {"window": 0}, {"window": 99999},
     {"window": float("nan")}, {"since": float("inf")}],
)
def test_history_rejects_bad_requests(kwargs) -> None:
    monitor = make_monitor(FakeDevice({}), interval=0.5)
    request = {"window": 60, "max_points": 10, "since": None, "signal": "amps", **kwargs}
    with pytest.raises(ValueError):
        monitor.history(**request)


def test_a_history_failure_is_counted_and_never_stops_the_sampler() -> None:
    monitor = make_monitor(FakeDevice({}), interval=0.002)

    def broken(*_args):
        raise RuntimeError("history bug")

    monitor._tiers.append = broken  # type: ignore[method-assign]
    monitor.start()
    try:
        wait_for(lambda: monitor.status()["sampling"]["history_errors"] > 5)
        cycles = monitor.status()["sampling"]["cycles"]
        wait_for(lambda: monitor.status()["sampling"]["cycles"] > cycles + 10)
        assert monitor.status()["available"]
    finally:
        monitor.close()


def test_a_second_rate_change_inside_the_interval_is_refused() -> None:
    now = [100.0]
    monitor = make_monitor(FakeDevice({}), interval=0.5, clock=lambda: now[0])
    assert monitor.update_settings({"read_hz": 10})["read_hz"] == 10
    with pytest.raises(PermissionError, match="wait"):
        monitor.update_settings({"read_hz": 50})
    assert monitor.update_settings({"read_hz": 10})["read_hz"] == 10  # an unchanged request is never refused
    now[0] += 2.5
    assert monitor.update_settings({"read_hz": 50})["read_hz"] == 50
