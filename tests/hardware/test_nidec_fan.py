from __future__ import annotations

import json
from collections import deque
from pathlib import Path
from types import SimpleNamespace
import time

import pytest

from gimbalctl.hardware.fan import NidecFanController
from gimbalctl.hardware.fan_outputs import (
    NIDEC_TACH_B_GPIO,
    NIDEC_TACH_GPIO,
    NIDEC_TACH_PULSES_PER_REVOLUTION,
    PWM_PERIOD_NS,
    TACH_EVENT_BUFFER,
    HardwarePwmFanOutput,
    NidecFanOutput,
    TachometerMonitor,
)
from gimbalctl.hardware.gpio import GpioError, GpioState
from waiting import wait_until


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


def test_q3_follows_the_duty_in_every_mode_and_a_dead_gate_is_reported(tmp_path: Path) -> None:
    events: list[str] = []
    pwm = FakePwm(events)
    gate = FakePowerGate(events, enabled=True)
    output = NidecFanOutput(pwm=pwm, power_gate=gate)  # type: ignore[arg-type]
    assert events == ["gpio21:off", "pwm:0"]  # nothing spins before a decision
    controller = NidecFanController(
        state_path=tmp_path / "missing-profile.json",
        power_source=blind,
        output=output,
        tachometer=FakeTachometer(),  # type: ignore[arg-type]
    )
    try:
        controller.set_mode("auto")
        assert gate.enabled is True and pwm.duty == 255
        events.clear()
        status = controller.set_manual_pwm_duty_ns(1)
        assert events == ["pwm_ns:1", "gpio21:on"]
        assert status["duty_percent"] == round(100 / PWM_PERIOD_NS, 6)
        controller.set_mode("off")
        assert gate.enabled is False
        controller.set_manual_pwm_duty_ns(PWM_PERIOD_NS // 2)  # from rest: without the gate the fan has no power
        assert gate.enabled is True
        controller.set_manual_pwm_duty_ns(0)
        assert gate.enabled is False
        gate.set = lambda enabled: gate.read()  # type: ignore[method-assign]
        assert "did not read back on" in str(controller.set_mode("on")["output_error"])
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
        "gimbalctl.hardware.fan_outputs.importlib.import_module",
        lambda name: gpiod if name == "gpiod" else line_api,
    )

    monitor = TachometerMonitor()
    try:
        monitor.start()
        wait_until(lambda: monitor.status()["pulse_count_2s"] >= 2)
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
        "gimbalctl.hardware.fan_outputs.importlib.import_module",
        lambda name: gpiod if name == "gpiod" else line_api,
    )

    monitor = TachometerMonitor()
    try:
        monitor.start()
        wait_until(lambda: monitor.status()["error"])
        status = monitor.status()
    finally:
        monitor.close()

    assert status["worker_alive"] is True
    assert status["line_request_active"] is False
    assert str(status["error"]).startswith("AttributeError:")
    assert "LineSettings" in str(status["error"])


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
        assert (status["tachometer"]["rpm"], status["tachometer_b"]["rpm"]) == (4000, 5200)
        assert status["tachometer"]["gpio"] == NIDEC_TACH_GPIO and status["tachometer_b"]["gpio"] == NIDEC_TACH_B_GPIO
    finally:
        controller.close()


class FakeLine:
    def __init__(self, log: list[str]) -> None:
        self._log = log

    def set(self, logical_on: bool) -> None:
        self._log.append("high" if logical_on else "low")

    def set_alt(self, alt: int) -> None:
        self._log.append(f"a{alt}")


def make_pwm_peripheral(tmp_path: Path) -> Path:
    chip = tmp_path / "pwmchip0"
    (chip / "device").mkdir(parents=True)
    driver = tmp_path / "drivers" / "bcm2835-pwm"
    driver.mkdir(parents=True)
    (chip / "device" / "driver").symlink_to(driver)
    (chip / "npwm").write_text("2\n")
    for channel in (0, 1):
        (chip / f"pwm{channel}").mkdir()
        for name in ("period", "duty_cycle", "enable"):
            (chip / f"pwm{channel}" / name).write_text("0\n")
    return chip


def read_channel(chip: Path, channel: int) -> tuple[int, ...]:
    return tuple(int((chip / f"pwm{channel}" / name).read_text()) for name in ("period", "duty_cycle", "enable"))


def test_board_fan_hardware_pwm_starts_at_full_stops_low_and_closes_high(tmp_path: Path) -> None:
    chip = make_pwm_peripheral(tmp_path)
    log: list[str] = []
    output = HardwarePwmFanOutput(19, tmp_path, line_factory=lambda pin: FakeLine(log))  # type: ignore[arg-type,return-value]
    assert output.read_duty() == 255 and read_channel(chip, 1) == (20_000, 20_000, 1)
    assert output.set_duty(51) == 51 and read_channel(chip, 1)[1] == 4_000
    assert log == ["a5"]  # routed to the PWM function once
    assert output.set_duty(0) == 0 and log[-1] == "low"
    with pytest.raises(ValueError):
        output.set_duty(256)
    output.close()
    assert log[-1] == "high"


def test_board_fan_hardware_pwm_reports_every_way_it_cannot_drive(tmp_path: Path) -> None:
    with pytest.raises(GpioError, match="no hardware PWM"):
        HardwarePwmFanOutput(21, tmp_path)
    with pytest.raises(GpioError, match="peripheral is missing"):
        HardwarePwmFanOutput(19, tmp_path / "nothing")
    chip = make_pwm_peripheral(tmp_path)
    (chip / "pwm1" / "duty_cycle").unlink()
    (chip / "pwm1" / "duty_cycle").mkdir()  # the write fails even for root
    with pytest.raises(GpioError, match="cannot program"):
        HardwarePwmFanOutput(19, tmp_path)
