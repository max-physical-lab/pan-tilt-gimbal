import json
from pathlib import Path
import subprocess
import sys

import pytest

from gimbalctl.hardware.fan_pins import FanPins, PinConfigError, hardware_pwm_pin, load_fan_pins, parse_fan_pins

ROOT = Path(__file__).parents[2]
VALID = {"cpu_fan": 26, "nidec_pwm": 18, "nidec_tach": 23, "nidec_tach_b": 22, "nidec_power_gate": 21}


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
        "from gimbalctl.hardware import fan_outputs as fan;"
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


def test_the_boot_file_routes_the_same_pins() -> None:
    pins = load_fan_pins(ROOT / "deploy" / "config" / "fan-pins.json")
    boot = (ROOT / "deploy" / "config" / "gimbal-fan-boot.txt").read_text(encoding="utf-8").splitlines()
    assert hardware_pwm_pin(pins.cpu_fan) == (0, 5)
    assert f"dtoverlay=pwm,pin={pins.cpu_fan},func=2" in boot  # func=2 is ALT5
    assert f"gpio={pins.nidec_pwm}=op,dl" in boot and f"dtoverlay=gimbal-nidec-pwm,gpio={pins.nidec_pwm}" in boot
