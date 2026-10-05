"""Single source of truth for the fan subsystem's BCM GPIO assignment.

``deploy/fan-pins.json`` is shipped inside each fan-control release. The service,
the release deployer, and the boot overlay parameters all derive their pin
numbers from it, so moving a signal to another GPIO is a one-line edit.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path

PINS_ENV = "GIMBAL_FAN_PINS_FILE"
PINS_RELATIVE_PATH = "deploy/fan-pins.json"
USABLE_GPIO = range(2, 28)
# Pins owned by something else on this gimbal: IMU I2C and INT1 (2, 3, 27),
# the TFT's SPI0, DC, RES and backlight (8-11, 24, 25), and the motor power
# switch (17). A fan signal assigned here would fight those users.
RESERVED_GPIO = {
    2: "IMU I2C SDA",
    3: "IMU I2C SCL",
    8: "TFT SPI chip select",
    9: "TFT backlight",
    10: "TFT SPI MOSI",
    11: "TFT SPI clock",
    17: "motor power switch",
    24: "TFT DC",
    25: "TFT reset",
    27: "IMU INT1",
}


# Raspberry Pi 4 hardware PWM: BCM GPIO -> (PWM0 channel, ALT function, `func=` value of the
# stock pwm/pwm-2chan overlays). GPIO12 and GPIO18 share channel 0, GPIO13 and GPIO19 channel 1;
# pins on one channel always carry the same waveform.
HARDWARE_PWM_PINS: dict[int, tuple[int, int, int]] = {
    12: (0, 0, 4),
    13: (1, 0, 4),
    18: (0, 5, 2),
    19: (1, 5, 2),
}


def hardware_pwm_pin(pin: int) -> tuple[int, int, int] | None:
    return HARDWARE_PWM_PINS.get(pin)


# How the Nidec fans' speed is commanded: ``pwm_wire`` drives the fan's own PWM input (open-drain
# software PWM on ``nidec_pwm``), ``gate_pwm`` chops the Q3 gate with hardware PWM, ``on_off`` only
# switches Q3. Bench result: the PWM input follows a 10 Hz open-drain waveform linearly.
NIDEC_SPEED_CONTROL = "pwm_wire"
# Period of the open-drain PWM on the fan's control wire: 10 Hz tracks the duty linearly and keeps
# the FG line free of PWM crosstalk. The release deployer verifies the live chip against this value.
NIDEC_PWM_PERIOD_NS = 100_000_000


def hardware_pwm_overlay(pins: "FanPins") -> tuple[str, dict[str, int]] | None:
    """Stock overlay name and parameters that route the fan pins to the PWM0 peripheral."""

    gate = (pins.nidec_power_gate,) if NIDEC_SPEED_CONTROL == "gate_pwm" else ()
    selected = [pin for pin in (*gate, pins.cpu_fan) if pin in HARDWARE_PWM_PINS]
    if not selected:
        return None
    if len(selected) == 1:
        return "pwm", {"pin": selected[0], "func": HARDWARE_PWM_PINS[selected[0]][2]}
    first, second = selected
    return "pwm-2chan", {
        "pin": first,
        "func": HARDWARE_PWM_PINS[first][2],
        "pin2": second,
        "func2": HARDWARE_PWM_PINS[second][2],
    }


# DS18B20 probes physically installed on the Nidec 1-Wire bus; the controller
# fails safe to full cooling unless exactly this many are readable.
NIDEC_PROBE_COUNT = 1


class PinConfigError(ValueError):
    """The fan pin map is malformed or collides with another user of a GPIO."""


@dataclass(frozen=True)
class FanPins:
    cpu_fan: int = 18
    nidec_pwm: int = 19
    nidec_tach: int = 21
    nidec_tach_b: int = 20
    nidec_power_gate: int = 26
    nidec_probes: int = 16

    def as_dict(self) -> dict[str, int]:
        return asdict(self)


def parse_fan_pins(raw: object) -> FanPins:
    fields = FanPins.__dataclass_fields__
    if not isinstance(raw, dict):
        raise PinConfigError("fan pin map must be a JSON object")
    unknown = sorted(set(raw) - set(fields))
    if unknown:
        raise PinConfigError(f"unknown fan pin names: {', '.join(unknown)}")
    missing = sorted(set(fields) - set(raw))
    if missing:
        raise PinConfigError(f"missing fan pin names: {', '.join(missing)}")
    seen: dict[int, str] = {}
    for name in fields:
        pin = raw[name]
        if isinstance(pin, bool) or not isinstance(pin, int) or pin not in USABLE_GPIO:
            raise PinConfigError(f"{name} must be a BCM GPIO number from 2 to 27")
        if pin in RESERVED_GPIO:
            raise PinConfigError(f"{name} cannot use GPIO{pin}: it is the {RESERVED_GPIO[pin]}")
        if pin in seen:
            raise PinConfigError(f"{name} and {seen[pin]} both use GPIO{pin}")
        seen[pin] = name
    return FanPins(**{name: raw[name] for name in fields})


def pins_file_path() -> Path:
    override = os.environ.get(PINS_ENV)
    if override:
        return Path(override)
    return Path(__file__).resolve().parents[2] / PINS_RELATIVE_PATH


def load_fan_pins(path: Path | None = None) -> FanPins:
    source = path if path is not None else pins_file_path()
    try:
        text = source.read_text(encoding="utf-8")
    except FileNotFoundError:
        if path is None and not os.environ.get(PINS_ENV):
            return FanPins()  # a bare source checkout without the deploy directory
        raise PinConfigError(f"fan pin map not found: {source}") from None
    except OSError as exc:
        raise PinConfigError(f"cannot read fan pin map {source}: {exc}") from exc
    try:
        return parse_fan_pins(json.loads(text))
    except json.JSONDecodeError as exc:
        raise PinConfigError(f"fan pin map {source} is not valid JSON: {exc}") from exc
