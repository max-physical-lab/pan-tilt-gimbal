from __future__ import annotations

import json
from collections import deque
from pathlib import Path
from types import SimpleNamespace
import time

import pytest

from gimbalctl.hardware.fan import NIDEC_TACH_B_GPIO, NidecFanController
from gimbalctl.hardware.fan_constants import (
    NIDEC_TACH_GPIO,
    NIDEC_TACH_PULSES_PER_REVOLUTION,
    PWM_PERIOD_NS,
    TACH_EVENT_BUFFER,
)
from gimbalctl.hardware.fan_outputs import NidecFanOutput
from gimbalctl.hardware.fan_sensors import TachometerMonitor
from gimbalctl.hardware.gpio import GpioError, GpioState


IDLE_WATTS = 6.0


def blind() -> float:
    raise ValueError("motor power unavailable: no sample yet")


class FakePwm:
    driver = "fake_pwm"
    variable_speed = True

    def __init__(self, events: list[str]) -> None:
        self.events = events
        self.duty = 255
        self.duty_ns = PWM_PERIOD_NS

    def set_duty(self, duty: int) -> int:
        self.events.append(f"pwm:{duty}")
        self.duty = duty
        return duty

    def read_duty(self) -> int:
        return self.duty

    def set_duty_ns(self, duty_ns: int) -> int:
        self.events.append(f"pwm_ns:{duty_ns}")
        self.duty_ns = duty_ns
        self.duty = round(duty_ns * 255 / PWM_PERIOD_NS)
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
        power_source=lambda: IDLE_WATTS,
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
        assert status["duty_percent"] == round(100 / PWM_PERIOD_NS, 6)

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
        power_source=blind,
        output=output,
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
    )
    try:
        status = controller.set_mode("auto")
        assert status["requested_duty_percent"] == 100  # no power reading: the failsafe runs the fans at full speed
        assert status["power_gate"]["enabled"] is True  # type: ignore[index]
        assert pwm.duty_ns == PWM_PERIOD_NS  # no power reading: the failsafe is full speed

        events.clear()
        status = controller.set_power_enabled(False)
        assert events == ["gpio21:off"]
        assert status["mode"] == "manual"
        assert status["requested_pwm_duty_ns"] == PWM_PERIOD_NS
        assert status["power_gate"]["enabled"] is False  # type: ignore[index]

        events.clear()
        status = controller.set_power_enabled(True)
        assert events == ["gpio21:on"]
        assert status["requested_pwm_duty_ns"] == PWM_PERIOD_NS
    finally:
        controller.close()


def test_nidec_auto_without_a_power_reading_requests_full_cooling(tmp_path: Path) -> None:
    output = FakeControllerOutput()
    controller = NidecFanController(
        state_path=tmp_path / "nidec-power.json",
        power_source=blind,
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
    assert status["failsafe_reason"] == "power_unavailable"
    assert status["requested_duty_percent"] == 100
    assert output.duty == 255
    assert status["power_available"] is False and status["power_w"] is None
    assert "no sample yet" in status["power_error"]
    assert not any(key.startswith("temperature") for key in status)


def test_nidec_duty_follows_the_saved_curve_with_the_motor_power(tmp_path: Path) -> None:
    profile_path = tmp_path / "nidec-power.json"
    profile_path.write_text(
        json.dumps({"full_scale_watts": 40, "start_watts": 10, "minimum_duty_percent": 20, "maximum_duty_percent": 50}),
        encoding="utf-8",
    )
    output = FakeControllerOutput()
    controller = NidecFanController(
        state_path=profile_path,
        power_source=lambda: 20.0,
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
    assert status["power_w"] == 20.0 and status["power_raw_w"] == 20.0
    assert status["requested_duty_percent"] == 25  # 50 % cap x 20 W / 40 W
    assert status["failsafe"] is False
    assert output.duty == round(25 * 255 / 100)
    assert status["settings"]["maximum_duty_percent"] == 50


def _clocked_controller(tmp_path: Path, watts: list[float], now: list[float], **kwargs):
    output = FakeControllerOutput()
    controller = NidecFanController(
        state_path=tmp_path / "nidec-power.json",
        power_source=lambda: watts[0],
        output=output,
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
        clock=lambda: now[0],
        startup_kick_seconds=0,
        **kwargs,
    )
    return output, controller


def test_nidec_fan_rises_fast_and_falls_slowly_with_motor_power(tmp_path: Path) -> None:
    watts, now = [6.0], [100.0]
    output, controller = _clocked_controller(tmp_path, watts, now)
    try:
        controller.set_mode("auto")
        assert controller.status()["requested_duty_percent"] == 0  # holding torque only: fans stay off
        watts[0] = 30.0
        for _ in range(8):  # eight seconds at full motor power: the 3 s attack constant has mostly caught up
            now[0] += 1.0
            controller.set_mode("auto")
        busy = controller.status()
        assert busy["requested_duty_percent"] >= 40 and busy["power_w"] > 25
        watts[0] = 6.0
        for _ in range(5):  # five seconds idle: the 30 s release constant keeps the fans working
            now[0] += 1.0
            controller.set_mode("auto")
        assert controller.status()["requested_duty_percent"] >= 30
        for _ in range(180):
            now[0] += 1.0
            controller.set_mode("auto")
        assert controller.status()["requested_duty_percent"] == 0
    finally:
        controller.close()


def test_nidec_power_loss_falls_back_to_the_failsafe_only_after_the_reading_goes_stale(tmp_path: Path) -> None:
    watts, now, alive = [20.0], [100.0], [True]

    def source() -> float:
        if not alive[0]:
            raise ValueError("motor power unavailable: stale sample")
        return watts[0]

    output = FakeControllerOutput()
    controller = NidecFanController(
        state_path=tmp_path / "nidec-power.json", power_source=source, output=output,
        tachometer=FakeTachometer(), clock=lambda: now[0], startup_kick_seconds=0,  # type: ignore[arg-type]
    )
    try:
        controller.set_mode("auto")
        held = controller.status()["requested_duty_percent"]
        alive[0] = False
        now[0] += 2.0  # one missed read is ridden through on the last good value
        assert controller.set_mode("auto")["requested_duty_percent"] == held
        now[0] += 2.0
        status = controller.set_mode("auto")
        assert status["failsafe"] is True and status["requested_duty_percent"] == 100
    finally:
        controller.close()


def test_nidec_start_waits_for_the_power_monitor_instead_of_bursting_blind(tmp_path: Path) -> None:
    waited: list[float] = []

    class Source:
        def __call__(self) -> float:
            return 6.0 if waited else blind()

        def wait_first_sample(self, timeout: float) -> None:
            waited.append(timeout)

    output = FakeControllerOutput()
    controller = NidecFanController(
        state_path=tmp_path / "nidec-power.json", power_source=Source(), output=output,
        tachometer=FakeTachometer(), startup_kick_seconds=0,  # type: ignore[arg-type]
    )
    try:
        controller.start()
        assert waited and output.writes[0] == 0  # the first duty applied is the idle one, never the 100 % failsafe
    finally:
        controller.close()


def test_nidec_settings_round_trip_and_reject_temperature_era_keys(tmp_path: Path) -> None:
    state = tmp_path / "nidec-power.json"
    output = FakeControllerOutput()
    controller = NidecFanController(
        state_path=state, power_source=lambda: IDLE_WATTS, output=output, tachometer=FakeTachometer(),  # type: ignore[arg-type]
    )
    try:
        status = controller.update_settings({"full_scale_watts": 35, "maximum_duty_percent": 40})
        assert status["settings"]["full_scale_watts"] == 35.0 and json.loads(state.read_text())["maximum_duty_percent"] == 40
        with pytest.raises(ValueError, match="unknown fan setting"):
            controller.update_settings({"start_temperature_c": 40})
    finally:
        controller.close()
    reloaded = NidecFanController(
        state_path=state, power_source=lambda: IDLE_WATTS, output=FakeControllerOutput(), tachometer=FakeTachometer(),  # type: ignore[arg-type]
    )
    assert reloaded.status()["settings"]["full_scale_watts"] == 35.0
    reloaded.close()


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
        "gimbalctl.hardware.fan_sensors.importlib.import_module",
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
    assert requested["event_buffer_size"] == TACH_EVENT_BUFFER >= 1024  # a 16-event buffer drops edges near 600 Hz
    assert requested["consumer"] == f"pan-tilt-gimbal-nidec-tach-gpio{NIDEC_TACH_GPIO}"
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
        "gimbalctl.hardware.fan_sensors.importlib.import_module",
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
        power_source=lambda: IDLE_WATTS,
        output=output,
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
    )
    return pwm, gate, controller


def test_default_nidec_output_is_on_off_with_pwm_released_to_full(tmp_path: Path) -> None:
    events: list[str] = []
    pwm, gate, controller = _on_off_controller(tmp_path, events)
    try:
        assert pwm.duty == 255 and pwm.duty_ns == PWM_PERIOD_NS  # PWM input stays released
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
        assert pwm.duty_ns == PWM_PERIOD_NS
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
    watts = [3.0]
    state = tmp_path / "nidec-power.json"
    state.write_text(json.dumps({"start_watts": 10.0, "full_scale_watts": 30.0, "attack_seconds": 0.2}), encoding="utf-8")
    pwm = FakePwm(events)
    gate = FakePowerGate(events, enabled=True)
    now = [0.0]
    controller = NidecFanController(
        state_path=state,
        power_source=lambda: watts[0],
        output=NidecFanOutput(pwm=pwm, power_gate=gate, speed_control="on_off"),  # type: ignore[arg-type]
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
        clock=lambda: now[0],
        startup_kick_seconds=0.0,
    )
    try:
        status = controller.set_mode("auto")
        assert gate.enabled is False and status["power_gate"]["enabled"] is False  # type: ignore[index]
        watts[0] = 25.0
        now[0] += 5.0
        controller.set_mode("auto")
        assert gate.enabled is True and pwm.duty == 255
    finally:
        controller.close()


def test_each_fan_reports_its_own_tachometer(tmp_path: Path) -> None:
    class Tach:
        def __init__(self, line: int, rpm: int) -> None:
            self.line, self.rpm = line, rpm

        def start(self) -> None:
            pass

        def close(self) -> None:
            pass

        def status(self) -> dict[str, object]:
            return {"gpio": self.line, "available": True, "rpm": self.rpm, "error": None}

    assert NIDEC_TACH_GPIO != NIDEC_TACH_B_GPIO
    controller = NidecFanController(
        state_path=tmp_path / "missing-profile.json",
        power_source=lambda: IDLE_WATTS,
        output=FakeControllerOutput(),  # type: ignore[arg-type]
        tachometer=Tach(NIDEC_TACH_GPIO, 4000),  # type: ignore[arg-type]
        tachometer_b=Tach(NIDEC_TACH_B_GPIO, 5200),  # type: ignore[arg-type]
    )
    try:
        status = controller.status()
        assert (status["fan_rpm"], status["fan_b_rpm"]) == (4000, 5200)
        assert status["tachometer"]["gpio"] == NIDEC_TACH_GPIO and status["tachometer_b"]["gpio"] == NIDEC_TACH_B_GPIO
        assert status["fan_rpm_available"] is True and status["fan_b_rpm_available"] is True
    finally:
        controller.close()


def test_injected_tachometer_leaves_the_second_fan_unmonitored(tmp_path: Path) -> None:
    controller = NidecFanController(
        state_path=tmp_path / "missing-profile.json",
        power_source=lambda: IDLE_WATTS,
        output=FakeControllerOutput(),  # type: ignore[arg-type]
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
    )
    try:
        assert controller.status()["tachometer_b"]["signal_state"] == "disabled"
    finally:
        controller.close()


def test_disabled_tachometer_reports_no_rpm() -> None:
    from gimbalctl.hardware.fan_sensors import DisabledTachometer

    status = DisabledTachometer().status()
    assert status["available"] is False and status["rpm"] is None
    assert status["signal_state"] == "disabled" and "disabled" in status["error"]


class FakeLine:
    """PinctrlLine stand-in recording what the hardware PWM layer does to one pin."""

    def __init__(self, pin: int, log: list[str], functions: dict[int, str]) -> None:
        self.pin = pin
        self._log = log
        self._functions = functions

    def set(self, logical_on: bool) -> None:
        self._log.append(f"gpio{self.pin}:{'high' if logical_on else 'low'}")
        self._functions[self.pin] = "output"

    def set_alt(self, alt: int) -> None:
        self._log.append(f"gpio{self.pin}:a{alt}")
        self._functions[self.pin] = f"PWM0_{1 if self.pin in (13, 19) else 0}"

    def function(self) -> str:
        return self._functions.get(self.pin, "input")


def make_pwm(tmp_path: Path, **kwargs):
    from gimbalctl.hardware.fan_outputs import HardwarePwm

    chip = tmp_path / "pwmchip0"
    (chip / "device").mkdir(parents=True)
    driver = tmp_path / "drivers" / "bcm2835-pwm"
    driver.mkdir(parents=True)
    (chip / "device" / "driver").symlink_to(driver)
    (chip / "npwm").write_text("2\n")
    for channel in (0, 1):
        directory = chip / f"pwm{channel}"
        directory.mkdir()
        for name, value in (("period", "0"), ("duty_cycle", "0"), ("enable", "0")):
            (directory / name).write_text(value + "\n")
    log: list[str] = []
    functions: dict[int, str] = {}
    pwm = HardwarePwm(tmp_path, line_factory=lambda pin: FakeLine(pin, log, functions), **kwargs)  # type: ignore[arg-type]
    return pwm, chip, log


def read_channel(chip: Path, channel: int) -> tuple[int, int, int]:
    directory = chip / f"pwm{channel}"
    return tuple(int((directory / name).read_text()) for name in ("period", "duty_cycle", "enable"))  # type: ignore[return-value]


def test_hardware_pwm_programs_the_channel_and_routes_the_pin(tmp_path: Path) -> None:
    pwm, chip, log = make_pwm(tmp_path)
    pwm.set_pin(13, 0.25)
    assert read_channel(chip, 1) == (20_000, 5_000, 1)  # the fixed 50 kHz carrier
    assert log == ["gpio13:a0"]
    status = pwm.pin_status(13)
    assert status["mode"] == "pwm" and status["function"] == "PWM0_1" and status["channel"] == 1
    assert status["frequency_hz"] == 50_000 and status["period_ns"] == 20_000
    assert status["effective_fraction"] == 0.25 and status["error"] is None
    pwm.set_pin(13, 1.0)
    assert read_channel(chip, 1) == (20_000, 20_000, 1)
    assert log == ["gpio13:a0"]  # already routed; no extra pinctrl call


def test_hardware_pwm_forces_a_zero_request_low_and_resumes_the_channel(tmp_path: Path) -> None:
    pwm, chip, log = make_pwm(tmp_path)
    pwm.set_pin(13, 0.5)
    pwm.set_pin(13, 0.0)
    assert log == ["gpio13:a0", "gpio13:low"]
    assert pwm.pin_status(13)["mode"] == "low" and pwm.pin_status(13)["effective_fraction"] == 0.0
    assert read_channel(chip, 1)[1] == 0
    pwm.set_pin(13, 0.4)
    assert log[-1] == "gpio13:a0" and read_channel(chip, 1)[1] == 8_000


def test_pins_sharing_a_channel_run_at_the_larger_request_but_stop_independently(tmp_path: Path) -> None:
    pwm, chip, log = make_pwm(tmp_path)
    pwm.set_pin(13, 0.3)
    pwm.set_pin(19, 0.8)
    assert read_channel(chip, 1)[1] == 16_000  # the shared channel follows the larger demand
    assert pwm.pin_status(13)["shared_with"] == [19]
    assert pwm.pin_status(13)["effective_fraction"] == 0.8
    pwm.set_pin(19, 0.0)  # stopping one pin drops only that pin
    assert log[-1] == "gpio19:low" and read_channel(chip, 1)[1] == 6_000
    pwm.set_pin(13, 0.0)
    assert read_channel(chip, 1)[1] == 0 and pwm.pin_status(13)["mode"] == "low"


def test_independent_channels_keep_independent_duty(tmp_path: Path) -> None:
    pwm, chip, _ = make_pwm(tmp_path)
    pwm.set_pin(18, 0.2)  # channel 0
    pwm.set_pin(13, 0.9)  # channel 1
    assert read_channel(chip, 0)[1] == 4_000 and read_channel(chip, 1)[1] == 18_000


def test_hardware_pwm_validates_pins_and_duty_and_reports_a_missing_peripheral(tmp_path: Path) -> None:
    pwm, _, _ = make_pwm(tmp_path)
    for pin in (21, 26):
        with pytest.raises(GpioError, match="no hardware PWM"):
            pwm.set_pin(pin, 0.5)
    for bad in (-0.1, 1.1, True, "x"):
        with pytest.raises(ValueError):
            pwm.set_pin(13, bad)  # type: ignore[arg-type]
    from gimbalctl.hardware.fan_outputs import HardwarePwm

    with pytest.raises(GpioError, match="peripheral is missing"):
        HardwarePwm(tmp_path / "nothing").set_pin(13, 0.5)


def test_hardware_pwm_detects_a_channel_that_does_not_read_back(tmp_path: Path) -> None:
    pwm, chip, _ = make_pwm(tmp_path)
    pwm.set_pin(13, 0.5)
    (chip / "pwm1" / "enable").chmod(0o444)  # writes now fail
    import os

    if os.geteuid() == 0:
        pytest.skip("read-only files are writable for root")
    with pytest.raises(GpioError, match="cannot program"):
        pwm.set_pin(13, 0.7)


def test_hardware_pwm_pin_close_holds_full_output(tmp_path: Path) -> None:
    from gimbalctl.hardware.fan_outputs import HardwarePwmPin

    pwm, chip, log = make_pwm(tmp_path)
    pin = HardwarePwmPin(13, pwm)
    pin.set_duty(0.5)
    pin.close()
    assert log[-1] == "gpio13:high" and pwm.pin_status(13)["mode"] == "high"
    pin.close()  # idempotent
    with pytest.raises(GpioError, match="closed"):
        pin.set_duty(0.2)
    with pytest.raises(GpioError, match="no hardware PWM"):
        HardwarePwmPin(21, pwm)


def test_hardware_pwm_fan_output_scales_duty_and_starts_at_full(tmp_path: Path) -> None:
    from gimbalctl.hardware.fan_outputs import HardwarePwmFanOutput

    pwm, chip, log = make_pwm(tmp_path)
    output = HardwarePwmFanOutput(19, pwm)
    assert output.driver == "linux_pwm_sysfs" and output.variable_speed is True
    assert output.read_duty() == 255 and read_channel(chip, 1)[1] == 20_000
    assert output.set_duty(0) == 0 and log[-1] == "gpio19:low"
    assert output.set_duty(51) == 51 and read_channel(chip, 1)[1] == 4_000
    with pytest.raises(ValueError):
        output.set_duty(256)
    output.close()
    assert log[-1] == "gpio19:high"
