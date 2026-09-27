#!/usr/bin/env python3
"""Pi mainboard cooling fan API, isolated from the gimbal motor/CAN controller."""

from __future__ import annotations

import argparse
import json
import sys
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.fan import FanController  # noqa: E402
from gimbalctl.gpio import GpioError  # noqa: E402

LISTENER_RETRY_SECONDS = 2.0


class Handler(BaseHTTPRequestHandler):
    server_version = "Pan-Tilt GimbalFanAPI/2.0"

    def do_GET(self) -> None:
        if urlparse(self.path).path != "/api/fan/status":
            self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})
            return
        try:
            self._json(
                HTTPStatus.OK,
                {"status": "ok", "fan": self.server.controller.status()},  # type: ignore[attr-defined]
            )
        except GpioError as exc:
            self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "error", "message": str(exc)})

    def do_POST(self) -> None:
        path = urlparse(self.path).path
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
        sys.stderr.write(f"[pan-tilt-gimbal-fan-api] {format % args}\n")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="100.99.30.38")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--state-dir", type=Path, default=Path("/var/lib/pan-tilt-gimbal-fan-api"))
    args = parser.parse_args()

    controller = FanController(state_path=args.state_dir / "settings.json")
    try:
        # Start local CPU-temperature control before waiting for the network-only
        # HTTP listener. The Tailscale address may not exist yet during boot.
        controller.start()
        return serve_with_retry(controller, args.host, args.port)
    finally:
        controller.close()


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
            print(
                f"Pi board-cooling fan API listening on http://{host}:{port}; "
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
