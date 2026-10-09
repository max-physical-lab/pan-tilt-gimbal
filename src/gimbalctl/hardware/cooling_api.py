"""One cooling vocabulary for the motor and host pages.

Motor cooling is commanded over the fans' own PWM wire; host cooling over the Q2 MOSFET gate.
Both controllers expose the same status/mode/duty/settings contract here; Q3 is not part of it.
"""

from __future__ import annotations

import json
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any, Callable

from gimbalctl.hardware.fan import FanController
from gimbalctl.hardware.fan_constants import NIDEC_GATE_PWM_HZ_CHOICES, NIDEC_PWM_GPIO, PWM_PERIOD_NS
from gimbalctl.hardware.fan_outputs import hardware_pwm

KINDS = ("motor", "host")
MOTOR_STALL_PERCENT = 12  # bench: the Nidec fans stop at or below ~10-12 % duty
MODES = {"auto": "auto", "full": "on", "stop": "off"}
MODE_NAMES = {"on": "full", "off": "stop"}
COMMANDS = ("mode", "duty", "settings", "frequency")
HISTORY_SECONDS = 3600.0
HISTORY_INTERVAL_SECONDS = 0.5
HISTORY_MAX_POINTS = 900
HISTORY_DISK_RESOLUTION_SECONDS = 5.0  # what reaches the SD card: coarse enough to keep writes small
HISTORY_FLUSH_SECONDS = 30.0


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


def _average(group: list[dict[str, Any]]) -> dict[str, Any]:
    """Collapse samples into one point stamped with the newest member's time; a never-readable channel stays None."""
    probe_ids = {key for sample in group for key in sample["probes"]}
    fan_ids = {key for sample in group for key in sample["fg"]}
    return {
        "t": group[-1]["t"],
        "duty": _mean([sample["duty"] for sample in group]),
        "requested": _mean([sample["requested"] for sample in group]),
        "temp": _mean([sample["temp"] for sample in group]),
        "probes": {key: _mean([sample["probes"].get(key) for sample in group]) for key in sorted(probe_ids)},
        "fg": {key: _mean([sample["fg"].get(key) for sample in group]) for key in sorted(fan_ids)},
    }


def _bucketed(samples: list[dict[str, Any]], origin: float, width: float, limit: int | None = None) -> list[dict[str, Any]]:
    """Time buckets counted back from ``origin`` (newest bucket 0), returned oldest first."""
    buckets: dict[int, list[dict[str, Any]]] = {}
    for sample in samples:
        index = int((origin - sample["t"]) // width)
        buckets.setdefault(index if limit is None else min(index, limit - 1), []).append(sample)
    return [_average(buckets[index]) for index in sorted(buckets, reverse=True)]


class CoolingHistory:
    """Sample ring for one cooling kind, kept on disk too, so neither a page reload nor a restart empties the charts.

    Samples are recorded from the controller on a fixed cadence, independent of any viewer, and
    served bucket-averaged with ``age`` (seconds before ``server_time``), so clocks never need to agree.
    The file holds the same history at a coarse resolution as JSON lines; a missing, partial, or
    unwritable file only costs history, never control.
    """

    def __init__(
        self,
        kind: str,
        controller: Any,
        *,
        interval: float = HISTORY_INTERVAL_SECONDS,
        seconds: float = HISTORY_SECONDS,
        clock: Callable[[], float] = time.time,
        path: Path | None = None,
        flush_seconds: float = HISTORY_FLUSH_SECONDS,
    ) -> None:
        self._kind = kind
        self._controller = controller
        self._interval = interval
        self._seconds = seconds
        self._clock = clock
        self._path = path
        self._flush_seconds = flush_seconds
        self._samples: deque[dict[str, Any]] = deque(maxlen=max(1, int(seconds / interval)))
        self._unsaved: list[dict[str, Any]] = []
        self._last_flush = clock()
        self._lines_on_disk = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=f"cooling-history-{kind}", daemon=True)
        self._load()

    def start(self) -> None:
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2)
        self.flush()

    def _run(self) -> None:
        while not self._stop.wait(self._interval):
            self.record()
            if self._clock() - self._last_flush >= self._flush_seconds:
                self.flush()

    def record(self) -> None:
        try:
            view = cooling_view(self._kind, self._controller.status())
        except Exception:  # noqa: BLE001 - a failed sample is a gap in the history, never a crash of the sampler
            return
        sample = _compact(view, self._clock())
        with self._lock:
            self._samples.append(sample)
            self._unsaved.append(sample)

    def _warn(self, action: str, exc: Exception) -> None:
        print(f"[cooling-history:{self._kind}] cannot {action} {self._path}: {exc}", file=sys.stderr, flush=True)

    def _load(self) -> None:
        if self._path is None:
            return
        now = self._clock()
        try:
            lines = self._path.read_text(encoding="utf-8").splitlines()
        except FileNotFoundError:
            return
        except (OSError, UnicodeDecodeError) as exc:
            self._warn("read", exc)
            return
        for line in lines:
            try:
                point = json.loads(line)
                if 0 <= now - float(point["t"]) <= self._seconds:
                    self._samples.append({
                        "t": float(point["t"]), "duty": point.get("duty"), "requested": point.get("requested"),
                        "temp": point.get("temp"), "probes": dict(point.get("probes") or {}), "fg": dict(point.get("fg") or {}),
                    })
            except (ValueError, KeyError, TypeError):
                continue  # a torn last line after a hard power cut is expected
        self._lines_on_disk = len(lines)

    def flush(self) -> None:
        """Append the not-yet-saved samples, thinned to disk resolution; rewrite the file when it outgrows the window."""
        if self._path is None:
            return
        with self._lock:
            pending, self._unsaved = self._unsaved, []
            self._last_flush = self._clock()
        if not pending:
            return
        points = _bucketed(pending, pending[-1]["t"], HISTORY_DISK_RESOLUTION_SECONDS)
        try:
            self._path.parent.mkdir(parents=True, exist_ok=True)
            with self._path.open("a", encoding="utf-8") as handle:
                handle.write("".join(json.dumps(point, separators=(",", ":")) + "\n" for point in points))
            self._lines_on_disk += len(points)
            if self._lines_on_disk > 2 * self._seconds / HISTORY_DISK_RESOLUTION_SECONDS:
                self._rewrite()
        except OSError as exc:
            self._warn("write", exc)

    def _rewrite(self) -> None:
        assert self._path is not None
        with self._lock:
            recent = list(self._samples)
        points = _bucketed(recent, self._clock(), HISTORY_DISK_RESOLUTION_SECONDS)
        temporary = self._path.with_name(self._path.name + ".tmp")
        temporary.write_text("".join(json.dumps(point, separators=(",", ":")) + "\n" for point in points), encoding="utf-8")
        temporary.replace(self._path)
        self._lines_on_disk = len(points)

    def snapshot(self, window: float = HISTORY_SECONDS, max_points: int = HISTORY_MAX_POINTS) -> dict[str, Any]:
        now = self._clock()
        window = min(max(window, 1.0), self._seconds)
        max_points = max(2, min(max_points, HISTORY_MAX_POINTS))
        with self._lock:
            recent = [sample for sample in self._samples if 0 <= now - sample["t"] <= window]
        points = []
        for point in _bucketed(recent, now, window / max_points, max_points):
            age = round(now - point.pop("t"), 3)
            points.append({"age": age, **point})
        return {"server_time": now, "window": window, "samples": points}
