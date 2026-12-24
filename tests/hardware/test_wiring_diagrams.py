"""The wiring diagrams are what someone probes or rewires from, so they must show the pins and the monitor the services use."""

from __future__ import annotations

import json
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).parents[2]
CONFIG = ROOT / "deploy" / "config"
DIAGRAMS = sorted((ROOT / "docs" / "wiring").glob("*.svg"))
NETS = {
    "cpu_fan": "CPU_FAN", "nidec_pwm": "NIDEC_PWM", "nidec_tach": "NIDEC_FG_A", "nidec_tach_b": "NIDEC_FG_B", "nidec_power_gate": "NIDEC_GATE",
}
HEADER_PIN = {  # BCM number -> physical pin of the Pi's 40-pin header
    2: 3, 3: 5, 4: 7, 5: 29, 6: 31, 7: 26, 8: 24, 9: 21, 10: 19, 11: 23, 12: 32, 13: 33, 14: 8, 15: 10, 16: 36, 17: 11, 18: 12, 19: 35, 20: 38,
    21: 40, 22: 15, 23: 16, 24: 18, 25: 22, 26: 37, 27: 13,
}


def test_the_three_diagrams_are_found() -> None:
    assert [d.stem for d in DIAGRAMS] == ["wiring-all-components", "wiring-overview", "wiring-schematic"]


@pytest.mark.parametrize("diagram", DIAGRAMS, ids=lambda path: path.stem)
def test_a_diagram_puts_every_fan_signal_on_its_configured_pin(diagram: Path) -> None:
    svg = diagram.read_text(encoding="utf-8")
    pins = json.loads((CONFIG / "fan-pins.json").read_text(encoding="utf-8"))
    drawn = {  # header rows: the pin number, its wire, then the net label
        net: (int(pin), int(gpio))
        for pin, gpio, net in re.findall(r">(?:Pin )?(\d+)</text><path [^>]*/><text [^>]*>GPIO(\d+)[ /]+(\w+)", svg)
    }
    assert {net: drawn.get(net) for net in NETS.values()} == {net: (HEADER_PIN[pins[name]], pins[name]) for name, net in NETS.items()}


@pytest.mark.parametrize("diagram", DIAGRAMS, ids=lambda path: path.stem)
def test_a_diagram_pairs_header_pins_and_gpio_numbers_correctly(diagram: Path) -> None:
    pairs = re.findall(r"Pin ?(\d+) ?/ ?GPIO(\d+)", diagram.read_text(encoding="utf-8"))
    assert pairs and [(pin, gpio) for pin, gpio in pairs if HEADER_PIN[int(gpio)] != int(pin)] == []


@pytest.mark.parametrize("diagram", DIAGRAMS, ids=lambda path: path.stem)
def test_a_diagram_shows_the_configured_power_monitor(diagram: Path) -> None:
    svg = diagram.read_text(encoding="utf-8")
    monitor = json.loads((CONFIG / "power-monitor.json").read_text(encoding="utf-8"))
    assert f"INA3221（{monitor['address']}，{monitor['shunt_ohm']:g} Ω ×3）" in svg
    for number, channel in enumerate(monitor["channels"], start=1):
        assert f"CH{number} {channel['label']}" in svg
