#!/usr/bin/env python3
"""Shared Pi and Nidec thermal fan API, isolated from motor control and CAN."""

from __future__ import annotations

import argparse
import json
import sys
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.hardware.cooling_api import COMMANDS, KINDS, CoolingHistory, apply_command, cooling_view  # noqa: E402
from gimbalctl.hardware.fan import FanController, NidecFanController  # noqa: E402
from gimbalctl.hardware.fan_constants import PWM_PERIOD_NS  # noqa: E402
from gimbalctl.hardware.gpio import GpioError  # noqa: E402
from gimbalctl.hardware.i2c_budget import read_bus_clock_hz  # noqa: E402
from gimbalctl.hardware.power_monitor import (  # noqa: E402
    PowerMonitor,
    PowerRateSettings,
    load_power_config,
    load_power_rate,
)
from gimbalctl.service.release_identity import runtime_release_identity  # noqa: E402

LISTENER_RETRY_SECONDS = 2.0
MOTOR_POWER_CHANNELS = ("motor_1", "motor_2")
RETIRED_STATE_FILES = ("nidec-settings.json", "cooling-history-motor.jsonl")
POWER_RATE_FILE = "power-monitor-rate.json"
STREAM_INTERVAL_SECONDS = 0.1
RUNTIME_IDENTITY = runtime_release_identity(
    Path(__file__),
    component="fan-control",
    artifact_paths=(
        ROOT / "src/gimbalctl/hardware/fan.py",
        ROOT / "src/gimbalctl/hardware/gpio.py",
        ROOT / "src/gimbalctl/hardware/i2c_budget.py",
        ROOT / "src/gimbalctl/hardware/power_monitor.py",
        ROOT / "src/gimbalctl/hardware/sensor_history.py",
        ROOT / "src/gimbalctl/service/release_identity.py",
        ROOT / "tools/gimbal_fan_failsafe.py",
        ROOT / "deploy/units/pan-tilt-gimbal-fan-api.service",
        ROOT / "deploy/config/gimbal-nidec-pwm-overlay.dts",
        ROOT / "deploy/config/power-monitor.json",
    ),
)


class Handler(BaseHTTPRequestHandler):
    server_version = "Pan-Tilt GimbalFanAPI/2.0"

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        if path == "/api/fan/release":
            self._json(HTTPStatus.OK, {"status": "ok", "release": RUNTIME_IDENTITY})
            return
        if path.startswith("/api/cooling/"):
            self._get_cooling(path)
            return
        if path.startswith("/api/power-monitor/"):
            self._get_power_monitor(path)
            return
        if path == "/api/nidec-fan/status":
            controller = getattr(self.server, "nidec_controller", None)
            if controller is None:
                self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": "Nidec controller unavailable"})
                return
            try:
                self._json(HTTPStatus.OK, {"status": "ok", "fan": controller.status()})
            except GpioError as exc:
                self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": str(exc)})
            return
        if path == "/api/fan/status":
            try:
                self._json(
                    HTTPStatus.OK,
                    {"status": "ok", "fan": self.server.controller.status()},  # type: ignore[attr-defined]
                )
            except GpioError as exc:
                self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": str(exc)})
            return
        self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})
        return

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        if path.startswith("/api/cooling/"):
            self._post_cooling(path)
            return
        if path.startswith("/api/nidec-fan/"):
            self._post_nidec(path)
            return
        if path == "/api/power-monitor/settings":
            self._post_power_monitor_settings()
            return
        if path not in {"/api/fan/mode", "/api/fan/settings", "/api/fan/power"}:
            self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})
            return
        try:
            payload = self._read_object()
            if path == "/api/fan/mode":
                mode = payload.get("mode")
                if not isinstance(mode, str):
                    raise TypeError("mode must be a string: auto, on, or off")
                fan = self.server.controller.set_mode(mode)  # type: ignore[attr-defined]
            elif path == "/api/fan/settings":
                fan = self.server.controller.update_settings(payload)  # type: ignore[attr-defined]
            else:
                enabled = payload.get("enabled")
                if not isinstance(enabled, bool):
                    raise TypeError("enabled must be a JSON boolean")
                fan = self.server.controller.set_enabled(enabled)  # type: ignore[attr-defined]
            self._json(HTTPStatus.OK, {"status": "ok", "fan": fan})
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as exc:
            self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(exc)})
        except GpioError as exc:
            self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": str(exc)})

    def _power_monitor(self) -> object | None:
        monitor = getattr(self.server, "power_monitor", None)
        if monitor is None:
            self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": "power monitor unavailable"})
        return monitor

    def _get_power_monitor(self, path: str) -> None:
        monitor = self._power_monitor()
        if monitor is None:
            return
        if path == "/api/power-monitor/status":
            self._json(HTTPStatus.OK, {"status": "ok", "power": monitor.status()})  # type: ignore[attr-defined]
        elif path == "/api/power-monitor/settings":
            self._json(HTTPStatus.OK, {"status": "ok", "settings": monitor.settings_view()})  # type: ignore[attr-defined]
        elif path == "/api/power-monitor/history":
            query = parse_qs(urlparse(self.path).query)
            try:
                since = query.get("since", [None])[0]
                document = monitor.history(  # type: ignore[attr-defined]
                    window=float(query.get("window", ["60"])[0]),
                    max_points=int(query.get("max_points", ["600"])[0]),
                    since=None if since is None else float(since),
                    signal=query.get("signal", ["watts"])[0],
                )
                self._json(HTTPStatus.OK, {"status": "ok", **document})
            except ValueError as exc:
                self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(exc)})
        elif path == "/api/power-monitor/samples":
            query = parse_qs(urlparse(self.path).query)
            try:
                count = int(query.get("count", ["512"])[0])
                self._json(HTTPStatus.OK, {"status": "ok", **monitor.recent_samples(count)})  # type: ignore[attr-defined]
            except ValueError as exc:
                self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(exc)})
        else:
            self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})

    def _post_power_monitor_settings(self) -> None:
        monitor = self._power_monitor()
        if monitor is None:
            return
        try:
            settings = monitor.update_settings(self._read_object())  # type: ignore[attr-defined]
            self._json(HTTPStatus.OK, {"status": "ok", "settings": settings})
        except PermissionError as exc:
            self._json(HTTPStatus.CONFLICT, {"status": "error", "message": str(exc)})
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as exc:
            self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(exc)})
        except OSError as exc:
            self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": f"settings not saved: {exc}"})

    def _cooling(self, path: str) -> tuple[str, str, FanController] | None:
        parts = path.split("/")  # ["", "api", "cooling", kind, action]
        kind, action = (parts[3], parts[4]) if len(parts) == 5 else ("", "")
        controller = getattr(self.server, "nidec_controller" if kind == "motor" else "controller", None)
        if kind not in KINDS or controller is None or action not in {"status", "stream", "history", *COMMANDS}:
            self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})
            return None
        return kind, action, controller

    def _get_cooling(self, path: str) -> None:
        found = self._cooling(path)
        if found is None:
            return
        kind, action, controller = found
        if action == "stream":
            self._stream_cooling(kind, controller)
            return
        if action == "history":
            self._cooling_history(kind)
            return
        try:
            self._json(HTTPStatus.OK, {"status": "ok", "cooling": cooling_view(kind, controller.status())})
        except GpioError as exc:
            self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": str(exc)})

    def _cooling_history(self, kind: str) -> None:
        history = (getattr(self.server, "cooling_histories", None) or {}).get(kind)
        if history is None:
            self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": "cooling history unavailable"})
            return
        query = parse_qs(urlparse(self.path).query)
        try:
            window = float(query.get("window", ["3600"])[0])
            max_points = int(query.get("max_points", ["900"])[0])
        except ValueError:
            self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": "window and max_points must be numbers"})
            return
        self._json(HTTPStatus.OK, {"status": "ok", **history.snapshot(window, max_points)})

    def _stream_cooling(self, kind: str, controller: FanController) -> None:
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        try:
            while True:
                try:
                    payload = {"status": "ok", "cooling": cooling_view(kind, controller.status())}
                except GpioError as exc:
                    payload = {"status": "error", "message": str(exc)}
                payload["server_time"] = time.time()
                self.wfile.write(f"data: {json.dumps(payload, ensure_ascii=False)}\n\n".encode())
                self.wfile.flush()
                time.sleep(STREAM_INTERVAL_SECONDS)
        except (BrokenPipeError, ConnectionResetError):
            return

    def _post_cooling(self, path: str) -> None:
        found = self._cooling(path)
        if found is None:
            return
        kind, action, controller = found
        try:
            fan = apply_command(kind, action, controller, self._read_object())
            self._json(HTTPStatus.OK, {"status": "ok", "cooling": cooling_view(kind, fan)})
        except LookupError:
            self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as exc:
            self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(exc)})
        except GpioError as exc:
            self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": str(exc)})

    def _post_nidec(self, path: str) -> None:
        controller = getattr(self.server, "nidec_controller", None)
        if controller is None:
            self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": "Nidec controller unavailable"})
            return
        if path not in {
            "/api/nidec-fan/mode",
            "/api/nidec-fan/duty",
            "/api/nidec-fan/pwm",
            "/api/nidec-fan/power",
            "/api/nidec-fan/settings",
        }:
            self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})
            return
        try:
            payload = self._read_object()
            if path == "/api/nidec-fan/mode":
                mode = payload.get("mode")
                if mode == "auto":
                    fan = controller.set_mode("auto")
                elif mode == "full":
                    fan = controller.set_mode("on")
                elif mode == "stop":
                    fan = controller.set_mode("off")
                else:
                    raise ValueError("mode must be one of: auto, full, stop")
            elif path == "/api/nidec-fan/duty":
                duty = payload.get("duty_percent")
                if isinstance(duty, bool) or not isinstance(duty, int):
                    raise TypeError("duty_percent must be an integer from 0 to 100")
                if not 0 <= duty <= 100:
                    raise ValueError("duty_percent must be an integer from 0 to 100")
                fan = controller.set_manual_duty(duty)
            elif path == "/api/nidec-fan/pwm":
                duty_ns = payload.get("duty_ns")
                if isinstance(duty_ns, bool) or not isinstance(duty_ns, int):
                    raise TypeError("duty_ns must be an integer number of nanoseconds")
                if not 0 <= duty_ns <= PWM_PERIOD_NS:
                    raise ValueError(f"duty_ns must be between 0 and {PWM_PERIOD_NS}")
                fan = controller.set_manual_pwm_duty_ns(duty_ns)
            elif path == "/api/nidec-fan/power":
                enabled = payload.get("enabled")
                if not isinstance(enabled, bool):
                    raise TypeError("enabled must be a JSON boolean")
                fan = controller.set_power_enabled(enabled)
            else:
                fan = controller.update_settings(payload)
            self._json(HTTPStatus.OK, {"status": "ok", "fan": fan})
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as exc:
            self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(exc)})
        except GpioError as exc:
            self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": str(exc)})

    def _read_object(self) -> dict[str, object]:
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0 or length > 1024:
            raise ValueError("request body must be 1..1024 bytes")
        payload = json.loads(self.rfile.read(length).decode("utf-8"))
        if not isinstance(payload, dict):
            raise TypeError("request body must be a JSON object")
        return payload

    def _json(self, status: HTTPStatus, payload: object) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format: str, *args: object) -> None:
        # Successful GETs are polled several times a second and were over 85 % of the journal; keep every other request and notice.
        if format == '"%s" %s %s' and str(args[0]).startswith(("GET ", "HEAD ")) and str(args[1]).startswith(("1", "2", "3")):
            return
        sys.stderr.write(f"[pan-tilt-gimbal-fan-api] {format % args}\n")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="100.99.30.38")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--state-dir", type=Path, default=Path("/var/lib/pan-tilt-gimbal-fan-api"))
    args = parser.parse_args()

    for retired in RETIRED_STATE_FILES:  # temperature-era motor settings and history: not valid power data
        (args.state_dir / retired).unlink(missing_ok=True)
    controller = FanController(state_path=args.state_dir / "settings.json")
    power_monitor = start_power_monitor(args.state_dir)
    nidec_controller = NidecFanController(
        power_source=MotorPowerSource(power_monitor), state_path=args.state_dir / "nidec-power.json"
    )
    controller.nidec_controller = nidec_controller  # type: ignore[attr-defined]
    controller.power_monitor = power_monitor  # type: ignore[attr-defined]
    try:
        # Start local CPU-temperature control before waiting for the network-only
        # HTTP listener. The Tailscale address may not exist yet during boot.
        controller.start()
        nidec_controller.start()
        histories = {
            "host": CoolingHistory("host", controller, path=args.state_dir / "cooling-history-host.jsonl"),
            "motor": CoolingHistory("motor", nidec_controller, path=args.state_dir / "cooling-history-motor-power.jsonl"),
        }
        controller.cooling_histories = histories  # type: ignore[attr-defined]
        for history in histories.values():
            history.start()
        return serve_with_retry(controller, args.host, args.port)
    finally:
        for history in getattr(controller, "cooling_histories", {}).values():
            history.close()
        nidec_controller.close()
        controller.close()
        if power_monitor is not None:
            power_monitor.close()


class MotorPowerSource:
    """The summed motor_1 + motor_2 power, or a ValueError that tells the fan loop it is blind."""

    def __init__(self, monitor: PowerMonitor | None) -> None:
        self._monitor = monitor

    def __call__(self) -> float:
        if self._monitor is None:
            raise ValueError("motor power monitor is not running")
        return self._monitor.channel_watts(MOTOR_POWER_CHANNELS)

    def wait_first_sample(self, timeout: float) -> None:
        if self._monitor is not None:
            self._monitor.wait_first_sample(timeout)


def start_power_monitor(state_dir: Path) -> PowerMonitor | None:
    """Power read-back is optional: a bad config or missing chip must never stop thermal control."""

    rate_path = state_dir / POWER_RATE_FILE
    bus_hz = read_bus_clock_hz()
    try:
        config = load_power_config()
        settings = load_power_rate(rate_path)
        # Same channel count the live update path validates with; the three-channel default would
        # reject a saved 800 Hz that the running monitor accepts, resetting it on every restart.
        settings.validate_for_bus(bus_hz, config.fast_count)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        # A corrupt file or a rate the current bus clock cannot carry (e.g. after a config.txt
        # rollback) falls back to the proven default instead of disabling the monitor.
        print(f"[pan-tilt-gimbal-fan-api] saved power rate unusable, using default: {exc}", file=sys.stderr, flush=True)
        settings = PowerRateSettings()
    try:
        monitor = PowerMonitor(load_power_config(), settings=settings, settings_path=rate_path, bus_hz=bus_hz)
        monitor.start()
        return monitor
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"[pan-tilt-gimbal-fan-api] power monitor disabled: {exc}", file=sys.stderr, flush=True)
        return None


def serve_with_retry(
    controller: FanController,
    host: str,
    port: int,
    *,
    server_factory=ThreadingHTTPServer,
    sleep=time.sleep,
) -> int:
    """Keep thermal control alive while a network-bound API address appears."""

    while True:
        server: ThreadingHTTPServer | None = None
        try:
            server = server_factory((host, port), Handler)
            server.controller = controller  # type: ignore[attr-defined]
            server.nidec_controller = getattr(controller, "nidec_controller", None)  # type: ignore[attr-defined]
            server.cooling_histories = getattr(controller, "cooling_histories", {})  # type: ignore[attr-defined]
            server.power_monitor = getattr(controller, "power_monitor", None)  # type: ignore[attr-defined]
            print(
                f"Shared cooling API listening on http://{host}:{port}; "
                "GPIO17/CAN are not used",
                flush=True,
            )
            server.serve_forever()
            return 0
        except KeyboardInterrupt:
            return 0
        except OSError as exc:
            print(
                f"[pan-tilt-gimbal-fan-api] HTTP listener unavailable at {host}:{port}: {exc}; "
                f"CPU fan control remains active, retrying in {LISTENER_RETRY_SECONDS:g}s",
                file=sys.stderr,
                flush=True,
            )
            sleep(LISTENER_RETRY_SECONDS)
        finally:
            if server is not None:
                server.server_close()


if __name__ == "__main__":
    raise SystemExit(main())
