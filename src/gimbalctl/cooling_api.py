"""One cooling vocabulary for the motor and host pages.

Motor cooling is commanded over the fans' own PWM wire; host cooling over the Q2 MOSFET gate.
Both controllers expose the same status/mode/duty/settings contract here; Q3 is not part of it.
"""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import Any, Callable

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
HISTORY_SECONDS = 3600.0
HISTORY_INTERVAL_SECONDS = 0.5
HISTORY_MAX_POINTS = 900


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


def _compact(view: dict[str, Any], at: float) -> dict[str, Any]:
    return {
        "t": at,
        "duty": view.get("duty_percent"),
        "requested": view.get("requested_duty_percent"),
        "temp": view.get("temperature_c"),
        "probes": {probe["id"]: probe["temperature_c"] for probe in view.get("probes") or []},
        "fg": {fan["id"]: fan["fg_hz"] for fan in view.get("fans") or []},
    }


def _mean(values: list[Any]) -> float | None:
    numbers = [value for value in values if isinstance(value, (int, float)) and not isinstance(value, bool)]
    return round(sum(numbers) / len(numbers), 3) if numbers else None


class CoolingHistory:
    """Server-side sample ring for one cooling kind, so a page reload keeps its charts.

    Samples are recorded from the controller on a fixed cadence, independent of any viewer, and
    served bucket-averaged with ``age`` (seconds before ``server_time``), so clocks never need to agree.
    """

    def __init__(
        self,
        kind: str,
        controller: Any,
        *,
        interval: float = HISTORY_INTERVAL_SECONDS,
        seconds: float = HISTORY_SECONDS,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self._kind = kind
        self._controller = controller
        self._interval = interval
        self._seconds = seconds
        self._clock = clock
        self._samples: deque[dict[str, Any]] = deque(maxlen=max(1, int(seconds / interval)))
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=f"cooling-history-{kind}", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def close(self) -> None:
        self._stop.set()

    def _run(self) -> None:
        while not self._stop.wait(self._interval):
            self.record()

    def record(self) -> None:
        try:
            view = cooling_view(self._kind, self._controller.status())
        except Exception:  # noqa: BLE001 - a failed sample is a gap in the history, never a crash of the sampler
            return
        sample = _compact(view, self._clock())
        with self._lock:
            self._samples.append(sample)

    def snapshot(self, window: float = HISTORY_SECONDS, max_points: int = HISTORY_MAX_POINTS) -> dict[str, Any]:
        now = self._clock()
        window = min(max(window, 1.0), self._seconds)
        max_points = max(2, min(max_points, HISTORY_MAX_POINTS))
        with self._lock:
            recent = [sample for sample in self._samples if now - sample["t"] <= window]
        width = window / max_points
        buckets: dict[int, list[dict[str, Any]]] = {}
        for sample in recent:
            buckets.setdefault(min(int((now - sample["t"]) // width), max_points - 1), []).append(sample)
        points = []
        for index in sorted(buckets, reverse=True):  # oldest first
            group = buckets[index]
            probe_ids = {key for sample in group for key in sample["probes"]}
            fan_ids = {key for sample in group for key in sample["fg"]}
            points.append({
                "age": round(now - group[-1]["t"], 3),
                "duty": _mean([sample["duty"] for sample in group]),
                "requested": _mean([sample["requested"] for sample in group]),
                "temp": _mean([sample["temp"] for sample in group]),
                "probes": {key: _mean([sample["probes"].get(key) for sample in group]) for key in sorted(probe_ids)},
                "fg": {key: _mean([sample["fg"].get(key) for sample in group]) for key in sorted(fan_ids)},
            })
        return {"server_time": now, "window": window, "samples": points}
