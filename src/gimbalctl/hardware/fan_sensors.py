"""Fan sensors: W1 temperature source and tachometer monitors."""

from __future__ import annotations

import importlib
import math
import threading
import time
from collections import deque
from datetime import timedelta
from pathlib import Path

from gimbalctl.hardware.fan_constants import (
    DS18B20_GPIO,
    NIDEC_TACH_GPIO,
    NIDEC_TACH_PULSES_PER_REVOLUTION,
    TACH_EVENT_BUFFER,
    TACH_WINDOW_SECONDS,
    W1_DEVICES_ROOT,
)


class W1TemperatureSource:
    """Hottest reading among the DS18B20 probes currently answering; a missing or failing probe is skipped.

    A DS18B20 read blocks for ~1-2 s (a dead probe longer), so the live controller polls from a
    background thread (``poll=True``) and ``__call__`` only returns the latest cached maximum.
    """

    source = f"ds18b20_gpio{DS18B20_GPIO}"

    def __init__(
        self, root: Path = W1_DEVICES_ROOT, *, poll: bool = False, max_age: float = 4.0, period: float = 1.0
    ) -> None:
        self._root = root
        self._period = period
        self._lock = threading.Lock()
        self._readings: list[dict[str, object]] = []
        self._max_age = max_age
        self._sampled_at: float | None = None
        self._stop = threading.Event()
        self._first_sample = threading.Event()
        self._thread = threading.Thread(target=self._poll, name="ds18b20-poll", daemon=True) if poll else None
        if self._thread is not None:
            self._thread.start()

    def close(self) -> None:
        self._stop.set()

    def wait_first_sample(self, timeout: float) -> None:
        self._first_sample.wait(timeout)

    def _poll(self) -> None:
        # One conversion per probe per cycle; reading back-to-back would keep the bus and the sensors
        # permanently busy (self-heating, and it starves kernel teardown of the 1-Wire master).
        while not self._stop.is_set():
            started = time.monotonic()
            self._sample()
            self._stop.wait(max(0.0, self._period - (time.monotonic() - started)))

    def __call__(self) -> float:
        if self._thread is None:
            self._sample()
        with self._lock:
            readings = [dict(item) for item in self._readings]
            age = None if self._sampled_at is None else time.monotonic() - self._sampled_at
        if age is None or age > self._max_age:
            raise ValueError(f"no recent DS18B20 sample on GPIO{DS18B20_GPIO}")
        values = [item["temperature_c"] for item in readings if item["available"]]
        if not values:
            raise ValueError(f"no DS18B20 probe readable on GPIO{DS18B20_GPIO}")
        return max(values)  # type: ignore[type-var]

    def _sample(self) -> None:
        try:
            devices = sorted(self._root.glob("28-*"))
        except OSError:
            devices = []
        results: dict[str, dict[str, object]] = {}

        def read(device: Path) -> None:
            try:
                lines = self._read_crc_valid(device)
                marker = "t="
                if marker not in lines[1]:
                    raise ValueError("1-Wire temperature field is missing")
                temperature = int(lines[1].rsplit(marker, 1)[1].strip()) / 1000.0
                if not math.isfinite(temperature) or not -55.0 <= temperature <= 125.0:
                    raise ValueError("DS18B20 temperature is outside −55..125°C")
                results[device.name] = {"temperature_c": round(temperature, 2), "available": True, "error": None}
            except (OSError, UnicodeDecodeError, ValueError) as exc:
                results[device.name] = {"temperature_c": None, "available": False, "error": str(exc)}

        # Probes are read in parallel so one dead probe cannot stretch the whole cycle.
        workers = [threading.Thread(target=read, args=(device,), daemon=True) for device in devices]
        for worker in workers:
            worker.start()
        for worker in workers:
            worker.join()
        readings = [{"id": device.name, **results[device.name]} for device in devices]
        with self._lock:
            self._readings = readings
            self._sampled_at = time.monotonic()
        self._first_sample.set()

    def status(self) -> dict[str, object]:
        with self._lock:
            readings = [dict(item) for item in self._readings]
        return {
            "gpio": DS18B20_GPIO,
            "count": len(readings),
            "available_count": sum(item["available"] is True for item in readings),
            "readings": readings,
            "aggregation": "maximum of the probes that currently read validly",
        }

    @staticmethod
    def _read_crc_valid(device: Path, attempts: int = 3) -> list[str]:
        """Re-read a probe a few times: a bus glitch must not drop the fan to full cooling."""

        for attempt in range(attempts):
            lines = (device / "w1_slave").read_text(encoding="ascii").splitlines()
            if len(lines) == 2 and lines[0].rstrip().endswith("YES"):
                return lines
            if len(lines) < 2:  # a dead probe answers nothing and each read costs ~2 s: do not repeat it
                break
            if attempt + 1 < attempts:
                time.sleep(0.05)
        raise ValueError("1-Wire CRC check failed")


class TachometerMonitor:
    f"""Count GPIO{NIDEC_TACH_GPIO} falling edges through the installed libgpiod v2 bindings."""

    def __init__(
        self,
        *,
        chip: str = "/dev/gpiochip0",
        line: int = NIDEC_TACH_GPIO,
        pulses_per_revolution: int = NIDEC_TACH_PULSES_PER_REVOLUTION,
    ) -> None:
        if isinstance(pulses_per_revolution, bool) or pulses_per_revolution <= 0:
            raise ValueError("tach pulses per revolution must be positive")
        self._chip = chip
        self._line = line
        self._pulses_per_revolution = pulses_per_revolution
        self._events: deque[float] = deque(maxlen=5000)
        self._error: str | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._request: object | None = None
        self._worker: threading.Thread | None = None

    def start(self) -> None:
        if self._worker and self._worker.is_alive():
            return
        self._stop.clear()
        self._worker = threading.Thread(target=self._run, name="nidec-tachometer", daemon=True)
        self._worker.start()

    def close(self) -> None:
        self._stop.set()
        if self._worker and self._worker is not threading.current_thread():
            self._worker.join(timeout=2.0)

    def status(self, *, now: float | None = None) -> dict[str, object]:
        current = time.monotonic() if now is None else now
        with self._lock:
            events = [event for event in self._events if current - event <= TACH_WINDOW_SECONDS]
            error = self._error
            request = self._request
            worker = self._worker
        age = round(max(0.0, current - events[-1]), 3) if events else None
        fresh = len(events) >= 2 and age is not None and age <= 1.5
        rpm = None
        if fresh:
            frequency = (len(events) - 1) / (events[-1] - events[0])
            rpm = round(frequency * 60 / self._pulses_per_revolution)
        signal_level = None
        signal_level_name = None
        signal_level_error = None
        if request is not None:
            try:
                value = request.get_value(self._line)
                value_name = getattr(value, "name", str(value).rsplit(".", 1)[-1])
                if value_name == "ACTIVE":
                    signal_level = 1
                    signal_level_name = "HIGH"
                elif value_name == "INACTIVE":
                    signal_level = 0
                    signal_level_name = "LOW"
                else:
                    signal_level_error = f"unexpected GPIO value {value!r}"
            except Exception as exc:
                signal_level_error = f"{type(exc).__name__}: {exc}"
        if error is not None:
            signal_state = "monitor_error"
        elif not worker or not worker.is_alive():
            signal_state = "worker_stopped"
        elif request is None:
            signal_state = "line_not_acquired"
        elif fresh:
            signal_state = "pulses_detected"
        elif events:
            signal_state = "pulses_stale"
        elif signal_level == 1:
            signal_state = "high_without_falling_edges"
        elif signal_level == 0:
            signal_state = "low_without_falling_edges"
        else:
            signal_state = "signal_level_unavailable"
        return {
            "gpio": self._line,
            "available": fresh,
            "rpm": rpm,
            "pulse_count_2s": len(events),
            "measurement_window_seconds": TACH_WINDOW_SECONDS,
            "pulses_per_revolution": self._pulses_per_revolution,
            "age_seconds": age,
            "error": error,
            "worker_alive": bool(worker and worker.is_alive()),
            "line_request_active": request is not None,
            "signal_level": signal_level,
            "signal_level_name": signal_level_name,
            "signal_level_error": signal_level_error,
            "signal_state": signal_state,
        }

    def _run(self) -> None:
        while not self._stop.is_set():
            request: object | None = None
            try:
                gpiod = importlib.import_module("gpiod")
                line_api = importlib.import_module("gpiod.line")
                # libgpiod 2.x exports LineSettings at the package root;
                # direction, edge, bias, and clock enums live in gpiod.line.
                settings = gpiod.LineSettings(
                    direction=line_api.Direction.INPUT,
                    edge_detection=line_api.Edge.FALLING,
                    bias=line_api.Bias.PULL_UP,
                    event_clock=line_api.Clock.MONOTONIC,
                )
                request = gpiod.request_lines(
                    self._chip,
                    consumer=f"pan-tilt-gimbal-nidec-tach-gpio{self._line}",
                    config={self._line: settings},
                    event_buffer_size=TACH_EVENT_BUFFER,
                )
                with self._lock:
                    self._request = request
                    self._error = None
                while not self._stop.is_set():
                    if request.wait_edge_events(timeout=timedelta(seconds=0.025)):
                        for event in request.read_edge_events():
                            with self._lock:
                                self._events.append(event.timestamp_ns / 1_000_000_000)
            except Exception as exc:
                with self._lock:
                    self._error = f"{type(exc).__name__}: {exc}"
            finally:
                if request is not None:
                    try:
                        request.release()
                    except Exception as exc:
                        with self._lock:
                            self._error = f"{type(exc).__name__}: {exc}"
                    with self._lock:
                        if self._request is request:
                            self._request = None
            self._stop.wait(1.0)


class DisabledTachometer:
    """Placeholder that reports no RPM while the FG wire has no verified signal."""

    def __init__(self, line: int = NIDEC_TACH_GPIO) -> None:
        self._line = line

    def start(self) -> None:
        return None

    def close(self) -> None:
        return None

    def status(self, *, now: float | None = None) -> dict[str, object]:
        del now
        return {
            "gpio": self._line,
            "available": False,
            "rpm": None,
            "pulse_count_2s": 0,
            "measurement_window_seconds": TACH_WINDOW_SECONDS,
            "pulses_per_revolution": NIDEC_TACH_PULSES_PER_REVOLUTION,
            "age_seconds": None,
            "error": "tachometer disabled: no verified FG signal on this harness",
            "worker_alive": False,
            "line_request_active": False,
            "signal_level": None,
            "signal_state": "disabled",
        }
