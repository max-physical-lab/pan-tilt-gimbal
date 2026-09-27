from __future__ import annotations

import json
import sys
import threading
from collections.abc import Iterator
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))

from gimbal_panel import Handler as PanelHandler


class UpstreamHandler(BaseHTTPRequestHandler):
    def do_GET(self) -> None:
        self._reply()

    def do_POST(self) -> None:
        self._reply()

    def _reply(self) -> None:
        length = int(self.headers.get("Content-Length", "0"))
        body = self.rfile.read(length) if length else b""
        payload = {
            "upstream": self.server.name,  # type: ignore[attr-defined]
            "method": self.command,
            "path": self.path,
            "body": body.decode("utf-8"),
        }
        encoded = json.dumps(payload).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(encoded)))
        self.end_headers()
        self.wfile.write(encoded)

    def log_message(self, format: str, *args: object) -> None:
        return


@contextmanager
def running_server(handler: type[BaseHTTPRequestHandler], name: str | None = None) -> Iterator[ThreadingHTTPServer]:
    server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
    if name is not None:
        server.name = name  # type: ignore[attr-defined]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield server
    finally:
        server.shutdown()
        thread.join(timeout=1)
        server.server_close()


def test_panel_routes_fan_api_separately_from_motor_api() -> None:
    with running_server(UpstreamHandler, "motor") as motor, running_server(
        UpstreamHandler, "fan"
    ) as fan, running_server(PanelHandler) as panel:
        panel.pi_url = f"http://127.0.0.1:{motor.server_port}"  # type: ignore[attr-defined]
        panel.fan_url = f"http://127.0.0.1:{fan.server_port}"  # type: ignore[attr-defined]
        base_url = f"http://127.0.0.1:{panel.server_port}"

        with urlopen(f"{base_url}/api/status", timeout=2) as response:
            motor_payload = json.load(response)
        with urlopen(f"{base_url}/api/fan/status", timeout=2) as response:
            fan_payload = json.load(response)
        fan_commands = []
        for path, body in (
            ("/api/fan/mode", b'{"mode":"auto"}'),
            ("/api/fan/settings", b'{"target_temperature_c":50}'),
        ):
            request = Request(
                f"{base_url}{path}",
                data=body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urlopen(request, timeout=2) as response:
                fan_commands.append(json.load(response))

    assert motor_payload["upstream"] == "motor"
    assert fan_payload["upstream"] == "fan"
    assert fan_commands == [
        {
            "upstream": "fan",
            "method": "POST",
            "path": "/api/fan/mode",
            "body": '{"mode":"auto"}',
        },
        {
            "upstream": "fan",
            "method": "POST",
            "path": "/api/fan/settings",
            "body": '{"target_temperature_c":50}',
        },
    ]
