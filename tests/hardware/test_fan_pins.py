import json
from pathlib import Path
import subprocess
import sys

import pytest

from gimbalctl.hardware.fan_pins import FanPins, PinConfigError, load_fan_pins, parse_fan_pins
from gimbalctl.hardware import fan_constants

ROOT = Path(__file__).parents[2]
VALID = {"cpu_fan": 26, "nidec_pwm": 18, "nidec_tach": 23, "nidec_tach_b": 22, "nidec_power_gate": 21, "nidec_probes": 12}


def test_shipped_pin_map_matches_wired_defaults() -> None:
    assert load_fan_pins(ROOT / "deploy" / "config" / "fan-pins.json") == FanPins()


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"nidec_pwm": 23}, "both use GPIO23"),
        ({"nidec_tach": 17}, "motor power switch"),
        ({"nidec_tach": 2}, "IMU I2C SDA"),
        ({"nidec_tach": 28}, "from 2 to 27"),
        ({"nidec_tach": "23"}, "from 2 to 27"),
        ({"nidec_tach": True}, "from 2 to 27"),
        ({"extra": 5}, "unknown fan pin names"),
    ],
)
def test_invalid_pin_maps_are_refused(change: dict, message: str) -> None:
    with pytest.raises(PinConfigError, match=message):
        parse_fan_pins({**VALID, **change})


def test_missing_pin_name_is_refused() -> None:
    raw = dict(VALID)
    del raw["nidec_tach"]
    with pytest.raises(PinConfigError, match="missing fan pin names: nidec_tach"):
        parse_fan_pins(raw)


def test_swapping_pwm_and_tach_pins_is_a_one_line_config_change(tmp_path: Path) -> None:
    path = tmp_path / "pins.json"
    path.write_text(json.dumps({**VALID, "nidec_pwm": 23, "nidec_tach": 18}))
    code = (
        "from gimbalctl.hardware import fan;"
        "print(fan.NIDEC_PWM_GPIO, fan.NIDEC_TACH_GPIO, fan.NIDEC_POWER_GPIO)"
    )
    result = subprocess.run(
        [sys.executable, "-c", code],
        env={"GIMBAL_FAN_PINS_FILE": str(path), "PYTHONPATH": str(ROOT / "src"), "PATH": ""},
        capture_output=True,
        text=True,
        check=True,
    )
    assert result.stdout.split() == ["23", "18", "21"]


def test_explicit_pin_file_that_is_missing_fails_closed(tmp_path: Path) -> None:
    with pytest.raises(PinConfigError, match="not found"):
        load_fan_pins(tmp_path / "absent.json")


def test_every_fan_artifact_list_agrees() -> None:
    from tools.release import deploy_fan_api as gimbal_fan_api_deploy
    from tools.release import gimbal_release
    from tools.release import runtime_status as gimbal_runtime_status

    status_components = next(
        value for name, value in vars(gimbal_runtime_status).items()
        if isinstance(value, dict) and "fan-control" in value
    )
    expected = tuple(gimbal_fan_api_deploy.ARTIFACT_PATHS)
    assert tuple(gimbal_release.FAN_CONTROL_ARTIFACTS) == expected
    assert tuple(status_components["fan-control"]["artifacts"]) == expected
    assert {"src/gimbalctl/hardware/fan_pins.py", "deploy/config/fan-pins.json"} <= gimbal_release.FAN_PATHS


def test_service_and_deployer_share_one_pwm_period(tmp_path: Path) -> None:
    from gimbalctl.hardware import fan_pins
    from tools.release import deploy_fan_api as deploy

    assert fan_constants.PWM_PERIOD_NS == fan_pins.NIDEC_PWM_PERIOD_NS == 100_000_000
    deploy._set_pins(ROOT)
    assert deploy._expected_pwm_period_ns() == fan_pins.NIDEC_PWM_PERIOD_NS
    legacy = tmp_path / "legacy"
    (legacy / "src" / "gimbalctl" / "hardware").mkdir(parents=True)
    (legacy / "deploy" / "config").mkdir(parents=True)
    source = (ROOT / "src" / "gimbalctl" / "hardware" / "fan_pins.py").read_text(encoding="utf-8")
    (legacy / "src" / "gimbalctl" / "hardware" / "fan_pins.py").write_text(
        "\n".join(line for line in source.splitlines() if "NIDEC_PWM_PERIOD_NS" not in line), encoding="utf-8"
    )
    (legacy / "deploy" / "config" / "fan-pins.json").write_text((ROOT / "deploy" / "config" / "fan-pins.json").read_text(), encoding="utf-8")
    deploy._set_pins(legacy)
    assert deploy._expected_pwm_period_ns() == deploy.LEGACY_PWM_PERIOD_NS == 40_000
    deploy._set_pins(ROOT)


def test_hardware_pwm_pins_map_to_channels_and_overlay_functions(monkeypatch: pytest.MonkeyPatch) -> None:
    from gimbalctl.hardware import fan_pins
    from gimbalctl.hardware.fan_pins import HARDWARE_PWM_PINS, FanPins, hardware_pwm_overlay, hardware_pwm_pin

    assert hardware_pwm_pin(13) == (1, 0, 4) and hardware_pwm_pin(19) == (1, 5, 2)
    assert hardware_pwm_pin(12) == (0, 0, 4) and hardware_pwm_pin(18) == (0, 5, 2)
    assert hardware_pwm_pin(21) is None and set(HARDWARE_PWM_PINS) == {12, 13, 18, 19}
    pins = FanPins()
    assert (pins.cpu_fan, pins.nidec_pwm, pins.nidec_tach, pins.nidec_tach_b, pins.nidec_power_gate) == (18, 19, 21, 20, 26)
    # The Nidec fans take speed over their own open-drain PWM input; only the host fan's Q2 gate
    # (GPIO18) is routed to the PWM0 peripheral.
    assert fan_pins.NIDEC_SPEED_CONTROL == "pwm_wire"
    assert hardware_pwm_overlay(pins) == ("pwm", {"pin": 18, "func": 2})
    assert hardware_pwm_overlay(FanPins(cpu_fan=19)) == ("pwm", {"pin": 19, "func": 2})
    monkeypatch.setattr(fan_pins, "NIDEC_SPEED_CONTROL", "gate_pwm")
    assert hardware_pwm_overlay(FanPins(nidec_power_gate=13, cpu_fan=19)) == (
        "pwm-2chan",
        {"pin": 13, "func": 4, "pin2": 19, "func2": 2},
    )
    assert hardware_pwm_overlay(FanPins(nidec_power_gate=21, cpu_fan=26)) is None
    assert hardware_pwm_overlay(FanPins(nidec_power_gate=18, cpu_fan=26)) == ("pwm", {"pin": 18, "func": 2})
