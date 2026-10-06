"""One cooling vocabulary for the motor and host pages.

Motor cooling is commanded over the fans' own PWM wire; host cooling over the Q2 MOSFET gate.
Both controllers expose the same status/mode/duty/settings contract here; Q3 is not part of it.
"""

from __future__ import annotations

from typing import Any

from gimbalctl.fan import (
    NIDEC_GATE_PWM_HZ_CHOICES,
    NIDEC_PWM_GPIO,
    PWM_PERIOD_NS,
    FanController,
    hardware_pwm,
)

KINDS = ("motor", "host")
MOTOR_STALL_PERCENT = 12  # bench: the Nidec fans stop at or below ~10-12 % duty
MODES = {"auto": "auto", "full": "on", "stop": "off"}
MODE_NAMES = {"on": "full", "off": "stop"}
COMMANDS = ("mode", "duty", "settings", "frequency")


def _fan_view(label: str, tach: dict[str, Any]) -> dict[str, Any]:
    rpm = tach.get("rpm") if tach.get("available") else None
    ppr = tach.get("pulses_per_revolution")
    fg_hz = round(rpm * ppr / 60, 2) if isinstance(rpm, (int, float)) and isinstance(ppr, int) else None
    return {
        "id": label,
        "gpio": tach.get("gpio"),
        "available": bool(tach.get("available")),
        "rpm": rpm,
        "fg_hz": fg_hz,
        "signal_state": tach.get("signal_state"),
    }


def cooling_view(kind: str, fan: dict[str, Any]) -> dict[str, Any]:
    keys = (
        "duty_percent", "requested_duty_percent", "temperature_c", "temperature_available",
        "temperature_source", "temperature_error", "over_target", "failsafe", "failsafe_reason",
        "output_error", "settings", "automatic_profile_configured",
    )
    view: dict[str, Any] = {"id": kind, "mode": MODE_NAMES.get(fan.get("mode"), fan.get("mode"))}
    view.update({key: fan.get(key) for key in keys})
    sensors = fan.get("temperature_sensors")
    readings = sensors.get("readings") if isinstance(sensors, dict) else None
    probes = [
        {
            "id": item["id"],
            "available": item.get("available") is True,
            "temperature_c": item.get("temperature_c") if item.get("available") is True else None,
            "error": None if item.get("available") is True else item.get("error"),
        }
        for item in readings or []
        if isinstance(item, dict) and "id" in item
    ]
    live = [probe for probe in probes if probe["available"]]
    view["probes"] = probes
    view["controlling_probe"] = max(live, key=lambda probe: probe["temperature_c"])["id"] if live else None
    if kind == "motor":
        view.update(
            actuator="pwm_wire", gpio=NIDEC_PWM_GPIO, frequency_hz=round(1e9 / PWM_PERIOD_NS, 3),
            frequency_choices_hz=[], stall_percent=MOTOR_STALL_PERCENT,
            fans=[_fan_view("A", fan.get("tachometer") or {}), _fan_view("B", fan.get("tachometer_b") or {})],
        )
        return view
    hardware = fan.get("driver") == "linux_pwm_sysfs"
    view.update(
        actuator="mosfet_pwm" if hardware else "mosfet_onoff", gpio=fan.get("pin"),
        frequency_hz=hardware_pwm().frequency_hz if hardware else None,
        frequency_choices_hz=list(NIDEC_GATE_PWM_HZ_CHOICES) if hardware else [],
        stall_percent=None, fans=[],
    )
    return view


def apply_command(kind: str, action: str, controller: FanController, payload: dict[str, Any]) -> dict[str, Any]:
    """Run one command and return the controller's fresh status; raises ValueError/TypeError on bad input."""

    if action == "mode":
        mode = MODES.get(payload.get("mode"))
        if mode is None:
            raise ValueError("mode must be one of: auto, full, stop")
        return controller.set_mode(mode)
    if action == "duty":
        duty = payload.get("duty_percent")
        if isinstance(duty, bool) or not isinstance(duty, (int, float)) or not 0 <= duty <= 100:
            raise ValueError("duty_percent must be a number from 0 to 100")
        if kind == "motor":
            return controller.set_manual_pwm_duty_ns(round(PWM_PERIOD_NS * duty / 100))
        return controller.set_manual_duty(round(duty))
    if action == "settings":
        return controller.update_settings(payload)
    if action == "frequency" and kind == "host":
        hz = payload.get("hz")
        if isinstance(hz, bool) or not isinstance(hz, int):
            raise TypeError("hz must be an integer number of hertz")
        hardware_pwm().set_frequency(hz)
        return controller.status()
    raise LookupError("not found")
