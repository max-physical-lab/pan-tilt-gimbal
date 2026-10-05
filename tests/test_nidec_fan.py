from __future__ import annotations

import json
from collections import deque
from pathlib import Path
from types import SimpleNamespace
import time

import pytest

from gimbalctl.fan import (
    NIDEC_TACH_GPIO,
    NIDEC_TACH_PULSES_PER_REVOLUTION,
    NidecFanController,
    NidecFanOutput,
    TachometerMonitor,
    W1TemperatureSource,
)
from gimbalctl.gpio import GpioError, GpioState


class FakePwm:
    driver = "fake_pwm"
    variable_speed = True

    def __init__(self, events: list[str]) -> None:
        self.events = events
        self.duty = 255
        self.duty_ns = 40_000

    def set_duty(self, duty: int) -> int:
        self.events.append(f"pwm:{duty}")
        self.duty = duty
        return duty

    def read_duty(self) -> int:
        return self.duty

    def set_duty_ns(self, duty_ns: int) -> int:
        self.events.append(f"pwm_ns:{duty_ns}")
        self.duty_ns = duty_ns
        self.duty = round(duty_ns * 255 / 40_000)
        return duty_ns

    def read_duty_ns(self) -> int:
        return self.duty_ns


class FakePowerGate:
    def __init__(self, events: list[str], *, enabled: bool = True) -> None:
        self.events = events
        self.enabled = enabled

    def set(self, enabled: bool) -> GpioState:
        self.events.append(f"gpio21:{'on' if enabled else 'off'}")
        self.enabled = enabled
        return self.read()

    def read(self) -> GpioState:
        return GpioState(
            pin=21,
            physical_level=int(self.enabled),
            logical_on=self.enabled,
            raw=f"GPIO21={'high' if self.enabled else 'low'}",
        )


class FakeTachometer:
    def start(self) -> None:
        pass

    def close(self) -> None:
        pass

    def status(self) -> dict[str, object]:
        return {"gpio": NIDEC_TACH_GPIO, "available": False, "rpm": None, "error": None}


class FakeControllerOutput:
    driver = "test_pwm"
    variable_speed = True

    def __init__(self) -> None:
        self.duty = 0
        self.writes: list[int] = []
        self.duty_ns = 0

    def set_duty(self, duty: int) -> int:
        self.duty = duty
        self.writes.append(duty)
        return duty

    def read_duty(self) -> int:
        return self.duty

    def set_pwm_duty_ns(self, duty_ns: int) -> int:
        self.duty_ns = duty_ns
        return duty_ns


def write_probe(root: Path, rom_id: str, temperature_c: float, *, crc: str = "YES") -> None:
    device = root / rom_id
    device.mkdir(parents=True)
    millidegrees = round(temperature_c * 1000)
    (device / "w1_slave").write_text(
        f"aa bb cc : crc=5e {crc}\naa bb t={millidegrees}\n",
        encoding="ascii",
    )


def test_q3_is_a_separate_power_cutoff_and_pwm_changes_speed() -> None:
    events: list[str] = []
    pwm = FakePwm(events)
    gate = FakePowerGate(events, enabled=True)

    output = NidecFanOutput(pwm=pwm, power_gate=gate, speed_control="pwm_wire")  # type: ignore[arg-type]
    assert events == ["gpio21:off", "pwm:0"]
    assert gate.enabled is False

    events.clear()
    assert output.set_duty(128) == 128
    assert events == ["pwm:128"]
    assert gate.enabled is False

    events.clear()
    assert output.set_pwm_duty_ns(0) == 0
    assert events == ["pwm_ns:0"]
    assert gate.enabled is False

    events.clear()
    output.set_power_enabled(True)
    assert events == ["gpio21:on"]
    assert gate.enabled is True

    events.clear()
    assert output.set_pwm_duty_ns(1) == 1
    assert events == ["pwm_ns:1"]
    assert gate.enabled is True

    events.clear()
    output.set_power_enabled(False)
    assert events == ["gpio21:off"]
    assert pwm.duty_ns == 1
    assert output.gate_status()["enabled"] is False


def test_power_gate_stays_on_for_nonzero_speed_updates() -> None:
    events: list[str] = []
    pwm = FakePwm(events)
    gate = FakePowerGate(events, enabled=False)
    output = NidecFanOutput(pwm=pwm, power_gate=gate, speed_control="pwm_wire")  # type: ignore[arg-type]

    events.clear()
    assert output.set_duty(255) == 255
    assert events == ["pwm:255"]
    assert gate.enabled is False
    events.clear()
    assert output.set_duty(64) == 64
    assert events == ["pwm:64"]


def test_manual_pwm_and_power_gate_have_independent_controls(tmp_path: Path) -> None:
    events: list[str] = []
    pwm = FakePwm(events)
    gate = FakePowerGate(events, enabled=True)
    output = NidecFanOutput(pwm=pwm, power_gate=gate, speed_control="pwm_wire")  # type: ignore[arg-type]
    output.set_power_enabled(True)
    controller = NidecFanController(
        state_path=tmp_path / "missing-profile.json",
        w1_root=tmp_path / "w1",
        output=output,
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
    )
    try:
        events.clear()
        status = controller.set_manual_pwm_duty_ns(0)
        assert events == ["pwm_ns:0"]
        assert status["power_gate"]["enabled"] is True  # type: ignore[index]
        assert status["pwm_duty_cycle_ns"] == 0
        assert status["duty_percent"] == 0

        events.clear()
        status = controller.set_manual_pwm_duty_ns(1)
        assert events == ["pwm_ns:1"]
        assert status["power_gate"]["enabled"] is True  # type: ignore[index]
        assert status["duty_percent"] == 0.0025

        events.clear()
        status = controller.set_power_enabled(False)
        assert events == ["gpio21:off"]
        assert status["pwm_duty_cycle_ns"] == 1

        events.clear()
        status = controller.set_power_enabled(True)
        assert events == ["gpio21:on"]
        assert status["pwm_duty_cycle_ns"] == 1
    finally:
        controller.close()


def test_power_gate_command_preserves_pwm_and_takes_output_out_of_auto(tmp_path: Path) -> None:
    events: list[str] = []
    pwm = FakePwm(events)
    gate = FakePowerGate(events, enabled=False)
    output = NidecFanOutput(pwm=pwm, power_gate=gate, speed_control="pwm_wire")  # type: ignore[arg-type]
    controller = NidecFanController(
        state_path=tmp_path / "missing-profile.json",
        w1_root=tmp_path / "w1",
        output=output,
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
    )
    try:
        status = controller.set_mode("auto")
        assert status["requested_duty_percent"] == 100
        assert status["power_gate"]["enabled"] is True  # type: ignore[index]
        assert pwm.duty_ns == 40_000

        events.clear()
        status = controller.set_power_enabled(False)
        assert events == ["gpio21:off"]
        assert status["mode"] == "manual"
        assert status["requested_pwm_duty_ns"] == 40_000
        assert status["power_gate"]["enabled"] is False  # type: ignore[index]

        events.clear()
        status = controller.set_power_enabled(True)
        assert events == ["gpio21:on"]
        assert status["requested_pwm_duty_ns"] == 40_000
    finally:
        controller.close()


def test_w1_source_requires_two_crc_valid_probes_and_uses_the_hottest(tmp_path: Path) -> None:
    write_probe(tmp_path, "28-000000000001", 46.25)
    write_probe(tmp_path, "28-000000000002", 52.5)
    source = W1TemperatureSource(tmp_path)

    assert source() == 52.5
    status = source.status()
    assert status["gpio"] == 12
    assert status["expected_count"] == 2
    assert status["all_available"] is True
    assert [item["temperature_c"] for item in status["readings"]] == [46.25, 52.5]


def test_w1_source_fails_safe_when_a_probe_is_missing_or_crc_fails(tmp_path: Path) -> None:
    source = W1TemperatureSource(tmp_path)
    with pytest.raises(ValueError, match="expected 2 DS18B20 probes"):
        source()
    assert source.status()["all_available"] is False

    write_probe(tmp_path, "28-000000000001", 46.25)
    write_probe(tmp_path, "28-000000000002", 52.5, crc="NO")
    with pytest.raises(ValueError, match="CRC-invalid"):
        source()
    status = source.status()
    assert status["all_available"] is False
    assert [item["available"] for item in status["readings"]] == [True, False]


def test_nidec_auto_without_profile_or_sensors_requests_full_cooling(tmp_path: Path) -> None:
    output = FakeControllerOutput()
    controller = NidecFanController(
        state_path=tmp_path / "missing-profile.json",
        w1_root=tmp_path / "w1",
        output=output,
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
    )
    try:
        controller.start()
        status = controller.status()
    finally:
        controller.close()

    assert status["mode"] == "auto"
    assert status["failsafe"] is True
    assert status["failsafe_reason"] == "temperature_curve_not_configured"
    assert status["requested_duty_percent"] == 100
    assert output.duty == 255
    assert status["temperature_available"] is False


def test_nidec_uses_saved_curve_with_hottest_sensor(tmp_path: Path) -> None:
    profile_path = tmp_path / "nidec-settings.json"
    profile_path.write_text(
        json.dumps(
            {
                "start_temperature_c": 60,
                "target_temperature_c": 90,
                "minimum_duty_percent": 30,
                "hysteresis_c": 2,
            }
        ),
        encoding="utf-8",
    )
    w1_root = tmp_path / "w1"
    w1_root.mkdir()
    write_probe(w1_root, "28-000000000001", 65)
    write_probe(w1_root, "28-000000000002", 75)
    output = FakeControllerOutput()
    controller = NidecFanController(
        state_path=profile_path,
        w1_root=w1_root,
        output=output,
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
        startup_kick_seconds=0,
    )
    try:
        controller.start()
        status = controller.status()
    finally:
        controller.close()

    assert status["automatic_profile_configured"] is True
    assert status["temperature_c"] == 75
    assert status["requested_duty_percent"] == 65
    assert status["failsafe"] is False
    assert output.duty == round(65 * 255 / 100)


def test_tachometer_uses_one_pulse_per_revolution() -> None:
    monitor = TachometerMonitor()
    assert NIDEC_TACH_PULSES_PER_REVOLUTION == 1
    monitor._events = deque(10.0 + index / 120 for index in range(31))

    status = monitor.status(now=10.25)

    assert status["available"] is True
    assert status["pulses_per_revolution"] == 1
    assert status["rpm"] == 7200
    assert status["pulse_count_2s"] == 31


def test_tachometer_requests_libgpiod_line_settings_and_reports_live_state(monkeypatch) -> None:
    timestamps = [time.monotonic_ns() - 4_000_000, time.monotonic_ns()]

    class FakeRequest:
        emitted = False

        def wait_edge_events(self, timeout) -> bool:
            del timeout
            if self.emitted:
                time.sleep(0.001)
                return False
            self.emitted = True
            return True

        def read_edge_events(self) -> list[SimpleNamespace]:
            return [SimpleNamespace(timestamp_ns=value) for value in timestamps]

        def get_value(self, line: int) -> SimpleNamespace:
            assert line == NIDEC_TACH_GPIO
            return SimpleNamespace(name="ACTIVE")

        def release(self) -> None:
            pass

    request = FakeRequest()
    requested: dict[str, object] = {}
    line_api = SimpleNamespace(
        Direction=SimpleNamespace(INPUT="input"),
        Edge=SimpleNamespace(FALLING="falling"),
        Bias=SimpleNamespace(PULL_UP="pull_up"),
        Clock=SimpleNamespace(MONOTONIC="monotonic"),
    )
    gpiod = SimpleNamespace(
        LineSettings=lambda **kwargs: kwargs,
        request_lines=lambda chip, **kwargs: requested.update(chip=chip, **kwargs) or request,
    )
    monkeypatch.setattr(
        "gimbalctl.fan.importlib.import_module",
        lambda name: gpiod if name == "gpiod" else line_api,
    )

    monitor = TachometerMonitor()
    try:
        monitor.start()
        deadline = time.monotonic() + 1.0
        status = monitor.status()
        while status["pulse_count_2s"] < 2 and time.monotonic() < deadline:
            time.sleep(0.005)
            status = monitor.status()
    finally:
        monitor.close()

    assert requested["chip"] == "/dev/gpiochip0"
    assert requested["config"] == {NIDEC_TACH_GPIO: {
        "direction": "input",
        "edge_detection": "falling",
        "bias": "pull_up",
        "event_clock": "monotonic",
    }}
    assert status["worker_alive"] is True
    assert status["line_request_active"] is True
    assert status["signal_level"] == 1
    assert status["signal_level_name"] == "HIGH"
    assert status["signal_state"] == "pulses_detected"
    assert status["measurement_window_seconds"] == 2.0
    expected_rpm = round(60_000_000_000 / (timestamps[1] - timestamps[0]))
    assert status["rpm"] == expected_rpm


def test_tachometer_distinguishes_idle_high_input_from_detected_pulses() -> None:
    monitor = TachometerMonitor()
    monitor._worker = SimpleNamespace(is_alive=lambda: True)  # type: ignore[assignment]
    monitor._request = SimpleNamespace(
        get_value=lambda line: SimpleNamespace(name="ACTIVE")
    )

    status = monitor.status(now=10.0)

    assert status["rpm"] is None
    assert status["pulse_count_2s"] == 0
    assert status["signal_level_name"] == "HIGH"
    assert status["signal_state"] == "high_without_falling_edges"


def test_tachometer_reports_unexpected_worker_exception(monkeypatch) -> None:
    line_api = SimpleNamespace(
        Direction=SimpleNamespace(INPUT="input"),
        Edge=SimpleNamespace(FALLING="falling"),
        Bias=SimpleNamespace(PULL_UP="pull_up"),
        Clock=SimpleNamespace(MONOTONIC="monotonic"),
    )
    gpiod = SimpleNamespace()  # Missing top-level LineSettings must be visible in status.
    monkeypatch.setattr(
        "gimbalctl.fan.importlib.import_module",
        lambda name: gpiod if name == "gpiod" else line_api,
    )

    monitor = TachometerMonitor()
    try:
        monitor.start()
        deadline = time.monotonic() + 1.0
        status = monitor.status()
        while status["error"] is None and time.monotonic() < deadline:
            time.sleep(0.005)
            status = monitor.status()
    finally:
        monitor.close()

    assert status["worker_alive"] is True
    assert status["line_request_active"] is False
    assert str(status["error"]).startswith("AttributeError:")
    assert "LineSettings" in str(status["error"])


def _on_off_controller(tmp_path: Path, events: list[str], *, gate_on: bool = False):
    pwm = FakePwm(events)
    gate = FakePowerGate(events, enabled=gate_on)
    output = NidecFanOutput(pwm=pwm, power_gate=gate, speed_control="on_off")  # type: ignore[arg-type]
    controller = NidecFanController(
        state_path=tmp_path / "missing-profile.json",
        w1_root=tmp_path / "w1",
        output=output,
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
    )
    return pwm, gate, controller


def test_default_nidec_output_is_on_off_with_pwm_released_to_full(tmp_path: Path) -> None:
    events: list[str] = []
    pwm, gate, controller = _on_off_controller(tmp_path, events)
    try:
        assert pwm.duty == 255 and pwm.duty_ns == 40_000  # PWM input stays released
        status = controller.set_manual_duty(0)
        assert gate.enabled is False and pwm.duty == 255
        assert status["control_capability"] == "on_off"
        assert status["speed_control_available"] is False
        assert status["duty_percent"] == 0.0 and status["enabled"] is False
        status = controller.set_manual_duty(37)
        assert gate.enabled is True and pwm.duty == 255
        assert status["duty_percent"] == 100.0 and status["enabled"] is True
        assert "not measured" in status["feedback"]
    finally:
        controller.close()


def test_on_off_nidec_rejects_nanosecond_pwm_and_power_endpoint_switches_q3(tmp_path: Path) -> None:
    events: list[str] = []
    pwm, gate, controller = _on_off_controller(tmp_path, events, gate_on=True)
    try:
        with pytest.raises(ValueError, match="speed control is unavailable"):
            controller.set_manual_pwm_duty_ns(8_000)
        assert pwm.duty_ns == 40_000
        status = controller.set_power_enabled(False)
        assert gate.enabled is False and status["mode"] == "manual"
        assert status["duty_percent"] == 0.0
        status = controller.set_power_enabled(True)
        assert gate.enabled is True and status["duty_percent"] == 100.0
        assert status["output_error"] is None
    finally:
        controller.close()


def test_on_off_nidec_auto_switches_q3_with_the_curve(tmp_path: Path) -> None:
    events: list[str] = []
    probes = tmp_path / "w1"
    write_probe(probes, "28-000000000001", 30.0)
    write_probe(probes, "28-000000000002", 31.0)
    state = tmp_path / "nidec-settings.json"
    state.write_text(
        json.dumps(
            {
                "start_temperature_c": 40.0,
                "target_temperature_c": 60.0,
                "minimum_duty_percent": 45,
                "hysteresis_c": 2.0,
            }
        ),
        encoding="utf-8",
    )
    pwm = FakePwm(events)
    gate = FakePowerGate(events, enabled=True)
    controller = NidecFanController(
        state_path=state,
        w1_root=probes,
        output=NidecFanOutput(pwm=pwm, power_gate=gate, speed_control="on_off"),  # type: ignore[arg-type]
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
        startup_kick_seconds=0.0,
    )
    try:
        status = controller.set_mode("auto")
        assert gate.enabled is False and status["power_gate"]["enabled"] is False  # type: ignore[index]
        (probes / "28-000000000001" / "w1_slave").write_text(
            "aa bb cc : crc=5e YES\naa bb t=55000\n", encoding="ascii"
        )
        status = controller.set_mode("auto")
        assert gate.enabled is True and pwm.duty == 255
    finally:
        controller.close()


def test_disabled_tachometer_reports_no_rpm() -> None:
    from gimbalctl.fan import DisabledTachometer

    status = DisabledTachometer().status()
    assert status["available"] is False and status["rpm"] is None
    assert status["signal_state"] == "disabled" and "disabled" in status["error"]


class FakeGateLine:
    def __init__(self) -> None:
        self.levels: list[bool] = []
        self.released = False
        self.fail_after: int | None = None

    def set(self, level: bool) -> None:
        if self.fail_after is not None and len(self.levels) >= self.fail_after:
            raise OSError("gpio write failed")
        self.levels.append(level)

    def release(self) -> None:
        self.released = True


def _wait_for(predicate, timeout: float = 2.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return False


def _gate_pwm(line: FakeGateLine, events: list[str] | None = None, **kwargs):
    from gimbalctl.fan import GatePwm

    return GatePwm(line, persist=FakePowerGate(events if events is not None else [], enabled=False), realtime=False, **kwargs)  # type: ignore[arg-type]


def test_gate_pwm_holds_static_levels_without_toggling() -> None:
    line = FakeGateLine()
    gate = _gate_pwm(line)
    try:
        gate.set_duty(1.0)
        assert _wait_for(lambda: line.levels[-1] is True)
        count = len(line.levels)
        time.sleep(0.15)
        assert len(line.levels) == count  # full speed costs no toggling
        gate.set_duty(0.0)
        assert _wait_for(lambda: line.levels[-1] is False)
        count = len(line.levels)
        time.sleep(0.15)
        assert len(line.levels) == count
    finally:
        gate.close()


def test_gate_pwm_toggles_at_the_requested_frequency_and_duty() -> None:
    line = FakeGateLine()
    gate = _gate_pwm(line, frequency_hz=100)
    try:
        gate.set_duty(0.5)
        start = time.monotonic()
        time.sleep(0.5)
        toggles = len(line.levels)
        elapsed = time.monotonic() - start
        # ~100 Hz means ~200 transitions per second, allowing scheduler slack
        assert 0.6 * 200 * elapsed <= toggles <= 1.1 * 200 * elapsed + 4
        status = gate.status()
        assert status["frequency_hz"] == 100 and status["duty_fraction"] == 0.5
        assert status["thread_alive"] is True and status["error"] is None
        gate.set_frequency(500)
        assert gate.status()["frequency_hz"] == 500
        assert gate.status()["frequency_choices_hz"] == [100, 200, 500, 1000, 2000]
    finally:
        gate.close()


def test_gate_pwm_validates_commands() -> None:
    from gimbalctl.fan import GatePwm

    line = FakeGateLine()
    gate = _gate_pwm(line)
    try:
        for bad in (-0.1, 1.1, True, "x"):
            with pytest.raises(ValueError):
                gate.set_duty(bad)  # type: ignore[arg-type]
        for bad in (19, 150, 2001, True, 100.0):
            with pytest.raises(ValueError):
                gate.set_frequency(bad)  # type: ignore[arg-type]
    finally:
        gate.close()
    with pytest.raises(ValueError):
        GatePwm(FakeGateLine(), frequency_hz=150, realtime=False)


def test_gate_pwm_close_leaves_the_fans_running_and_persists_the_gate() -> None:
    line = FakeGateLine()
    persist_events: list[str] = []
    gate = _gate_pwm(line, persist_events)
    gate.set_duty(0.5)
    time.sleep(0.05)
    gate.close()
    assert line.levels[-1] is True and line.released is True
    assert persist_events == ["gpio21:on"]  # the released line would otherwise fall back to off
    with pytest.raises(GpioError):
        gate.set_duty(0.3)
    gate.close()  # idempotent
    assert persist_events == ["gpio21:on"]


def test_gate_pwm_thread_failure_drives_full_and_refuses_commands() -> None:
    line = FakeGateLine()
    gate = _gate_pwm(line, frequency_hz=200)
    try:
        line.fail_after = len(line.levels) + 3
        gate.set_duty(0.5)
        assert _wait_for(lambda: gate.status()["error"] is not None)
        assert "OSError" in str(gate.status()["error"])
        assert _wait_for(lambda: gate.status()["thread_alive"] is False)
        with pytest.raises(GpioError, match="gate PWM unavailable"):
            gate.set_duty(0.2)
    finally:
        line.fail_after = None
        gate.close()


def _gate_pwm_controller(tmp_path: Path, line: FakeGateLine, *, gate_on: bool = False):
    events: list[str] = []
    pwm = FakePwm(events)
    output = NidecFanOutput(
        pwm=pwm,  # type: ignore[arg-type]
        power_gate=FakePowerGate(events, enabled=gate_on),  # type: ignore[arg-type]
        gate_pwm=_gate_pwm(line, frequency_hz=100),
    )
    controller = NidecFanController(
        state_path=tmp_path / "missing-profile.json",
        w1_root=tmp_path / "w1",
        output=output,
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
    )
    return pwm, output, controller


def test_gate_pwm_output_scales_speed_by_conduction_fraction(tmp_path: Path) -> None:
    line = FakeGateLine()
    pwm, output, controller = _gate_pwm_controller(tmp_path, line)
    try:
        assert output.speed_control == "gate_pwm" and output.variable_speed is True
        assert pwm.duty == 255  # the fan's own PWM input stays released
        status = controller.set_manual_pwm_duty_ns(10_000)
        assert controller is not None and status["mode"] == "manual"
        # manual PWM leaves the gate cut off until /power enables it
        assert status["power_gate"]["enabled"] is False  # type: ignore[index]
        assert status["duty_percent"] == 0.0
        status = controller.set_power_enabled(True)
        assert status["power_gate"]["enabled"] is True  # type: ignore[index]
        assert status["duty_percent"] == 25.0 and status["pwm_duty_cycle_ns"] == 10_000
        assert status["control_capability"] == "variable_speed"
        assert status["speed_control"] == "gate_pwm"
        assert status["power_gate"]["pwm"]["duty_fraction"] == 0.25  # type: ignore[index]
        assert "not measured" in status["feedback"]
        assert pwm.duty == 255 and pwm.duty_ns == 40_000
        status = controller.set_manual_pwm_duty_ns(40_000)
        assert status["duty_percent"] == 100.0
        status = controller.set_power_enabled(False)
        assert status["duty_percent"] == 0.0 and status["enabled"] is False
        assert output.gate_status()["pwm"]["duty_fraction"] == 0.0  # type: ignore[index]
    finally:
        controller.close()
    assert line.levels[-1] is True  # closing the service leaves the fans on


def test_gate_pwm_auto_failsafe_runs_full_and_frequency_is_adjustable(tmp_path: Path) -> None:
    line = FakeGateLine()
    _, output, controller = _gate_pwm_controller(tmp_path, line)
    try:
        status = controller.set_mode("auto")  # no probes and no curve
        assert status["failsafe"] is True
        assert status["requested_duty_percent"] == 100 and status["duty_percent"] == 100.0
        assert status["power_gate"]["pwm"]["duty_fraction"] == 1.0  # type: ignore[index]
        status = controller.set_gate_frequency(200)
        assert status["power_gate"]["pwm"]["frequency_hz"] == 200  # type: ignore[index]
        with pytest.raises(ValueError):
            controller.set_gate_frequency(250)
    finally:
        controller.close()


def test_gate_pwm_defaults_to_the_highest_frequency_choice() -> None:
    from gimbalctl.fan import GatePwm, NIDEC_GATE_PWM_HZ, NIDEC_GATE_PWM_HZ_CHOICES

    assert NIDEC_GATE_PWM_HZ == max(NIDEC_GATE_PWM_HZ_CHOICES) == 2000
    gate = GatePwm(FakeGateLine(), persist=FakePowerGate([], enabled=False), realtime=False)  # type: ignore[arg-type]
    try:
        assert gate.status()["frequency_hz"] == 2000
    finally:
        gate.close()
