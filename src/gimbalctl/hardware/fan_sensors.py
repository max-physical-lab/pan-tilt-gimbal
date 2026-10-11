"""Fan tachometer monitors (FG line edge counting)."""

from __future__ import annotations

import importlib
import threading
import time
from collections import deque
from datetime import timedelta

from gimbalctl.hardware.fan_constants import (
    NIDEC_TACH_GPIO,
    NIDEC_TACH_PULSES_PER_REVOLUTION,
    TACH_EVENT_BUFFER,
    TACH_WINDOW_SECONDS,
)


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
