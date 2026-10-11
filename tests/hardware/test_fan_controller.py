from __future__ import annotations

import json
from pathlib import Path
import struct

import pytest

from gimbalctl.hardware.fan import (
    DEFAULT_TARGET_TEMPERATURE_C,
    STARTUP_KICK_DUTY_PERCENT,
    FanController,
    FanSettings,
    auto_duty_percent,
    find_cpu_temperature_path,
    read_cpu_temperature,
)
from gimbalctl.hardware.fan_constants import FAN_GPIO, PWM_PERIOD_NS
from gimbalctl.hardware.fan_outputs import GpioOnOffOutput, PwmSysfsOutput, default_fan_output
from gimbalctl.hardware.gpio import GpioError


class FakePWMOutput:
    driver = "test_pwm"
    variable_speed = True

    def __init__(self, duty: int = 0, *, fail: bool = False) -> None:
        self.duty = duty
        self.writes: list[int] = []
        self.fail = fail

    def set_duty(self, duty: int) -> int:
        self.writes.append(duty)
        if self.fail:
            raise GpioError("test PWM output failure")
        self.duty = duty
        return duty

    def read_duty(self) -> int:
        if self.fail:
            raise GpioError("test PWM read failure")
        return self.duty


class FakeDigitalLine:
    def __init__(self, high: bool = False) -> None:
        self.logical_on = high
        self.writes: list[bool] = []

    def set(self, enabled: bool):
        self.logical_on = enabled
        self.writes.append(enabled)
        return type("State", (), {"logical_on": enabled})()

    def read(self):
        return type("State", (), {"logical_on": self.logical_on})()


def test_default_curve_targets_full_cooling_at_50c() -> None:
    settings = FanSettings()
    assert settings.target_temperature_c == DEFAULT_TARGET_TEMPERATURE_C == 50.0
    assert auto_duty_percent(37.9, settings, was_running=False) == 0
    assert auto_duty_percent(42.0, settings, was_running=False) == 45
    assert auto_duty_percent(46.0, settings, was_running=True) == 73
    assert auto_duty_percent(50.0, settings, was_running=True) == 100


def test_curve_has_hysteresis_below_start_temperature() -> None:
    settings = FanSettings(start_temperature_c=42, target_temperature_c=50)
    assert auto_duty_percent(40.1, settings, was_running=True) == 45
    assert auto_duty_percent(40.0, settings, was_running=True) == 0
    assert auto_duty_percent(41.0, settings, was_running=False) == 0


def test_fan_mode_is_volatile_and_manual_commands_are_clear() -> None:
    output = FakePWMOutput()
    controller = FanController(output, temperature_reader=lambda: 43.0)

    on = controller.set_mode("on")
    assert on["mode"] == "on"
    assert on["duty_percent"] == 100.0
    assert on["enabled"] is True

    off = controller.set_mode("off")
    assert off["mode"] == "off"
    assert off["duty_percent"] == 0.0
    assert off["enabled"] is False
    assert output.writes[-1] == 0


def test_on_off_output_quantizes_curve_to_real_gpio_state_without_claiming_pwm() -> None:
    line = FakeDigitalLine()
    output = GpioOnOffOutput(line)

    assert output.driver == "gpio_on_off"
    assert output.variable_speed is False
    assert output.set_duty(45) == 255
    assert output.read_duty() == 255
    assert output.set_duty(0) == 0
    assert output.read_duty() == 0
    assert line.writes == [True, False]


def test_default_fan_output_uses_verified_gpio_switch_unless_pwm_is_explicit(
    monkeypatch,
) -> None:
    monkeypatch.delenv("GIMBAL_FAN_OUTPUT", raising=False)
    assert default_fan_output().driver == "gpio_on_off"

    class FakePWM:
        driver = "test_pwm"

    monkeypatch.setattr("gimbalctl.hardware.fan_outputs.PwmSysfsOutput", FakePWM)
    monkeypatch.setenv("GIMBAL_FAN_OUTPUT", "pwm_sysfs")
    assert default_fan_output().driver == "test_pwm"

    monkeypatch.setenv("GIMBAL_FAN_OUTPUT", "unexpected")
    with pytest.raises(GpioError, match="unsupported Pi fan output mode"):
        default_fan_output()


def test_controller_reports_digital_fan_as_on_off_not_variable_speed() -> None:
    output = GpioOnOffOutput(FakeDigitalLine())
    controller = FanController(output, temperature_reader=lambda: 46.0)

    status = controller.set_mode("auto")

    assert status["driver"] == "gpio_on_off"
    assert status["control_capability"] == "on_off"
    assert status["duty_percent"] == 100.0
    assert status["enabled"] is True
    assert status["feedback"] == "GPIO output read-back; fan RPM is not measured"


def test_controller_labels_pwm_readback_without_claiming_fan_rpm() -> None:
    controller = FanController(
        FakePWMOutput(duty=255), temperature_reader=lambda: 46.0
    )

    assert controller.status()["feedback"] == "PWM duty read-back; fan RPM is not measured"


def test_controller_start_applies_the_first_sample_without_a_full_speed_burst() -> None:
    cool = FakePWMOutput()
    controller = FanController(cool, temperature_reader=lambda: 38.0)
    controller.start()
    try:
        assert cool.writes[0] == 0  # a cool Pi starts silent instead of at 100 %
        assert controller.status()["mode"] == "auto"
    finally:
        controller.close()

    warm = FakePWMOutput()
    controller = FanController(warm, temperature_reader=lambda: 42.5)
    controller.start()
    try:
        # the break-away lift is a modest floor, never full speed
        assert warm.writes[0] == round(STARTUP_KICK_DUTY_PERCENT * 255 / 100)
    finally:
        controller.close()

    unreadable = FakePWMOutput()

    def no_temperature() -> float:
        raise OSError("no sensor")

    controller = FanController(unreadable, temperature_reader=no_temperature)
    controller.start()
    try:
        assert unreadable.writes[0] == 255  # no sample: the failsafe is full speed
    finally:
        controller.close()


def test_auto_mode_uses_the_cpu_temperature_and_profile() -> None:
    output = FakePWMOutput()
    controller = FanController(output, temperature_reader=lambda: 50.0)

    status = controller.set_mode("auto")

    assert status["mode"] == "auto"
    assert status["temperature_c"] == 50.0
    assert status["duty_percent"] == 100.0
    assert status["over_target"] is True
    assert status["failsafe"] is False
    assert status["cooling_target"] == "raspberry_pi_board"
    assert status["temperature_source"] == "pi_cpu_thermal_sensor"


def test_cpu_sensor_is_discovered_by_type_not_zone_number(tmp_path: Path) -> None:
    zone0 = tmp_path / "thermal_zone0"
    zone4 = tmp_path / "thermal_zone4"
    zone0.mkdir()
    zone4.mkdir()
    (zone0 / "type").write_text("gpu-thermal\n", encoding="ascii")
    (zone0 / "temp").write_text("50000\n", encoding="ascii")
    (zone4 / "type").write_text("cpu-thermal\n", encoding="ascii")
    (zone4 / "temp").write_text("43125\n", encoding="ascii")

    sensor = find_cpu_temperature_path(tmp_path)

    assert sensor == zone4 / "temp"
    assert read_cpu_temperature(sensor) == 43.125


def test_auto_mode_fails_safe_to_full_speed_when_temperature_is_unavailable() -> None:
    output = FakePWMOutput()

    def unavailable() -> float:
        raise OSError("thermal zone unavailable")

    controller = FanController(output, temperature_reader=unavailable)
    status = controller.set_mode("auto")

    assert status["temperature_available"] is False
    assert status["failsafe"] is True
    assert status["failsafe_reason"] == "cpu_temperature_unavailable"
    assert status["duty_percent"] == 100.0


def test_invalid_temperature_value_fails_safe() -> None:
    output = FakePWMOutput()
    controller = FanController(output, temperature_reader=lambda: float("nan"))

    status = controller.set_mode("auto")

    assert status["failsafe"] is True
    assert status["duty_percent"] == 100.0


def test_manual_off_is_explicit_even_when_temperature_exceeds_target() -> None:
    output = FakePWMOutput()
    controller = FanController(output, temperature_reader=lambda: 55.0)

    status = controller.set_mode("off")

    assert status["mode"] == "off"
    assert status["over_target"] is True
    assert status["duty_percent"] == 0.0


def test_settings_are_validated_saved_and_reloaded(tmp_path: Path) -> None:
    path = tmp_path / "fan" / "settings.json"
    controller = FanController(
        FakePWMOutput(), temperature_reader=lambda: 43.0, state_path=path
    )
    status = controller.update_settings(
        {
            "start_temperature_c": 41.0,
            "target_temperature_c": 50.0,
            "minimum_duty_percent": 52,
            "hysteresis_c": 1.5,
        }
    )

    saved = json.loads(path.read_text(encoding="utf-8"))
    assert saved == status["settings"]
    assert status["start_temperature_c"] == 41.0
    assert status["minimum_duty_percent"] == 52
    reloaded = FanController(FakePWMOutput(), state_path=path)
    assert reloaded.status()["target_temperature_c"] == 50.0


@pytest.mark.parametrize(
    "settings",
    [
        {"start_temperature_c": 29},
        {"target_temperature_c": 41},
        {"minimum_duty_percent": 91},
        {"minimum_duty_percent": True},
        {"hysteresis_c": 0.1},
        {"target_temperature_c": 10**400},
        {"arbitrary": 1},
    ],
)
def test_settings_reject_invalid_or_unknown_values(settings: dict[str, object]) -> None:
    with pytest.raises(ValueError):
        FanSettings.parse(settings)


def test_controller_retries_full_speed_after_a_partial_output_failure() -> None:
    output = FakePWMOutput(fail=True)
    controller = FanController(output, temperature_reader=lambda: 42.0)

    status = controller.set_mode("auto")

    assert status["output_error"] is not None
    assert status["duty_percent"] is None
    assert output.writes[-1] == 255


def make_pwm_chip(
    root: Path,
    name: str,
    *,
    driver: str,
    gpio: int = FAN_GPIO,
    gpio_flags: int = 0,
) -> Path:
    chip = root / name
    (chip / "device").mkdir(parents=True)
    of_node = chip / "device" / "of_node"
    of_node.mkdir()
    (of_node / "gpios").write_bytes(struct.pack(">III", 1, gpio, gpio_flags))
    driver_dir = root / "drivers" / driver
    driver_dir.mkdir(parents=True, exist_ok=True)
    (chip / "device" / "driver").symlink_to(driver_dir)
    (chip / "npwm").write_text("1\n", encoding="ascii")
    (chip / "export").write_text("", encoding="ascii")
    pwm = chip / "pwm0"
    pwm.mkdir()
    (pwm / "period").write_text("20000000\n", encoding="ascii")
    (pwm / "duty_cycle").write_text("0\n", encoding="ascii")
    (pwm / "polarity").write_text("normal\n", encoding="ascii")
    (pwm / "enable").write_text("0\n", encoding="ascii")
    return pwm


def test_pwm_sysfs_output_selects_gpio_pwm_and_verifies_duty(tmp_path: Path) -> None:
    root = tmp_path / "pwm"
    root.mkdir()
    make_pwm_chip(root, "pwmchip0", driver="pwm-bcm2835")
    gpio_pwm = make_pwm_chip(root, "pwmchip4", driver="pwm-gpio")

    output = PwmSysfsOutput(root)
    assert output.read_duty() == 255
    assert (gpio_pwm / "period").read_text(encoding="ascii").strip() == str(PWM_PERIOD_NS)
    assert (gpio_pwm / "duty_cycle").read_text(encoding="ascii").strip() == str(PWM_PERIOD_NS)
    assert (gpio_pwm / "enable").read_text(encoding="ascii").strip() == "1"
    assert output.set_duty(128) == 128
    assert (gpio_pwm / "duty_cycle").read_text(encoding="ascii").strip() == str(round(PWM_PERIOD_NS * 128 / 255))
    assert output.set_duty(0) == 0
    with pytest.raises(ValueError, match="0 to 255"):
        output.set_duty(256)


def test_nidec_pwm_starts_at_zero_before_power_gate_is_enabled(tmp_path: Path) -> None:
    root = tmp_path / "pwm"
    root.mkdir()
    gpio_pwm = make_pwm_chip(
        root,
        "pwmchip0",
        driver="pwm-gpio",
        gpio=18,
        gpio_flags=0x6,
    )

    output = PwmSysfsOutput(
        root, gpio=18, initial_duty=0, require_open_drain=True
    )

    assert output.read_duty() == 0
    assert (gpio_pwm / "period").read_text(encoding="ascii").strip() == str(PWM_PERIOD_NS)
    assert (gpio_pwm / "duty_cycle").read_text(encoding="ascii").strip() == "0"
    assert (gpio_pwm / "enable").read_text(encoding="ascii").strip() == "1"


def test_pwm_sysfs_output_uses_one_nanosecond_native_duty_steps(tmp_path: Path) -> None:
    root = tmp_path / "pwm"
    root.mkdir()
    gpio_pwm = make_pwm_chip(
        root,
        "pwmchip0",
        driver="pwm-gpio",
        gpio=18,
        gpio_flags=0x6,
    )
    output = PwmSysfsOutput(root, gpio=18, initial_duty=0, require_open_drain=True)

    assert output.set_duty_ns(1) == 1
    assert output.read_duty_ns() == 1
    assert output.read_duty() == 0
    assert (gpio_pwm / "duty_cycle").read_text(encoding="ascii").strip() == "1"

    assert output.set_duty_ns(0) == 0
    assert output.read_duty_ns() == 0
    assert output.set_duty_ns(PWM_PERIOD_NS) == PWM_PERIOD_NS
    with pytest.raises(ValueError, match=f"0 to {PWM_PERIOD_NS} ns"):
        output.set_duty_ns(PWM_PERIOD_NS + 1)


def test_nidec_pwm_sysfs_output_rejects_push_pull_gpio(tmp_path: Path) -> None:
    root = tmp_path / "pwm"
    root.mkdir()
    make_pwm_chip(root, "pwmchip0", driver="pwm-gpio", gpio=18)

    with pytest.raises(GpioError, match="not configured as open drain"):
        PwmSysfsOutput(root, gpio=18, initial_duty=0, require_open_drain=True)


def test_pwm_sysfs_output_fails_closed_if_overlay_is_missing(tmp_path: Path) -> None:
    with pytest.raises(GpioError, match="verify the dedicated pwm-gpio overlay"):
        PwmSysfsOutput(tmp_path)


def test_pwm_sysfs_output_rejects_a_pwm_chip_mapped_to_the_wrong_gpio(tmp_path: Path) -> None:
    root = tmp_path / "pwm"
    root.mkdir()
    make_pwm_chip(root, "pwmchip0", driver="pwm-gpio", gpio=17)

    with pytest.raises(GpioError, match=f"GPIO{FAN_GPIO} software PWM driver is missing"):
        PwmSysfsOutput(root)

    with pytest.raises(GpioError, match="GPIO18 software PWM driver is missing"):
        PwmSysfsOutput(root, gpio=18)


def test_pwm_sysfs_output_rejects_an_unverifiable_device_tree_pin(tmp_path: Path) -> None:
    root = tmp_path / "pwm"
    root.mkdir()
    pwm = make_pwm_chip(root, "pwmchip0", driver="pwm-gpio")
    (pwm.parent / "device" / "of_node" / "gpios").write_bytes(b"bad")

    with pytest.raises(GpioError, match="unexpected gpios property size"):
        PwmSysfsOutput(root)


def test_pwm_output_recovers_external_disable_to_full_then_requested_duty(tmp_path: Path) -> None:
    root = tmp_path / "pwm"
    root.mkdir()
    pwm = make_pwm_chip(root, "pwmchip0", driver="pwm-gpio")
    output = PwmSysfsOutput(root)
    (pwm / "enable").write_text("0\n", encoding="ascii")

    assert output.set_duty(0) == 0
    assert (pwm / "enable").read_text(encoding="ascii").strip() == "1"
    assert (pwm / "duty_cycle").read_text(encoding="ascii").strip() == "0"


def test_pwm_status_rejects_an_external_period_or_polarity_change(tmp_path: Path) -> None:
    root = tmp_path / "pwm"
    root.mkdir()
    pwm = make_pwm_chip(root, "pwmchip0", driver="pwm-gpio")
    output = PwmSysfsOutput(root)
    (pwm / "period").write_text("20000000\n", encoding="ascii")

    with pytest.raises(GpioError, match="differs from configuration"):
        output.read_duty()


def test_fan_control_code_uses_the_board_fan_gpio_and_never_references_motor_gpio() -> None:
    assert FAN_GPIO == 18


def test_failsafe_duty_is_configurable_and_defaults_to_full_speed(tmp_path: Path) -> None:
    def unavailable() -> float:
        raise OSError("sensor missing")

    state = tmp_path / "settings.json"
    controller = FanController(FakePWMOutput(), temperature_reader=unavailable, state_path=state, startup_kick_seconds=0)
    assert controller.set_mode("auto")["duty_percent"] == 100.0
    assert controller.update_settings({"failsafe_duty_percent": 40})["duty_percent"] == pytest.approx(40, abs=0.5)
    status = controller.status()
    assert status["failsafe"] is True and status["settings"]["failsafe_duty_percent"] == 40

    restarted = FanController(FakePWMOutput(), temperature_reader=unavailable, state_path=state, startup_kick_seconds=0)
    assert restarted.status()["settings"]["failsafe_duty_percent"] == 40, "the choice survives a restart"
    assert restarted.set_mode("auto")["duty_percent"] == pytest.approx(40, abs=0.5)

    for bad in (19, 101, 40.5, True, "40"):
        with pytest.raises(ValueError, match="failsafe_duty_percent"):
            controller.update_settings({"failsafe_duty_percent": bad})
    assert FanSettings().failsafe_duty_percent == 100
