from __future__ import annotations

import json
import os
import subprocess
import sys
import threading
from collections.abc import Iterator
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))

from gimbal_panel import Handler as PanelHandler, _runtime_identity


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
            "idempotency_key": self.headers.get("Idempotency-Key"),
        }
        encoded = json.dumps(payload).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(encoded)))
        self.send_header("X-Request-ID", self.headers.get("Idempotency-Key", "upstream-read-id"))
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
        for path, body, key in (
            ("/api/fan/mode", b'{"mode":"auto"}', "fan-mode-key-0001"),
            ("/api/fan/settings", b'{"target_temperature_c":50}', "fan-settings-key-01"),
        ):
            request = Request(
                f"{base_url}{path}",
                data=body,
                headers={"Content-Type": "application/json", "Idempotency-Key": key},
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
            "idempotency_key": "fan-mode-key-0001",
        },
        {
            "upstream": "fan",
            "method": "POST",
            "path": "/api/fan/settings",
            "body": '{"target_temperature_c":50}',
            "idempotency_key": "fan-settings-key-01",
        },
    ]


def test_panel_preserves_motor_idempotency_key_through_proxy() -> None:
    with running_server(UpstreamHandler, "motor") as motor, running_server(PanelHandler) as panel:
        panel.pi_url = f"http://127.0.0.1:{motor.server_port}"  # type: ignore[attr-defined]
        request = Request(
            f"http://127.0.0.1:{panel.server_port}/api/motor/stop",
            data=b'{"node_id":1}',
            headers={"Content-Type": "application/json", "Idempotency-Key": "stop-action-key-1"},
            method="POST",
        )
        with urlopen(request, timeout=2) as response:
            payload = json.load(response)
            request_id = response.headers.get("X-Request-ID")

    assert payload["upstream"] == "motor"
    assert payload["idempotency_key"] == "stop-action-key-1"
    assert request_id == "stop-action-key-1"


def test_panel_exposes_the_identity_loaded_by_its_current_process() -> None:
    with running_server(PanelHandler) as panel:
        with urlopen(f"http://127.0.0.1:{panel.server_port}/api/diagnostics/local-release", timeout=2) as response:
            payload = json.load(response)

    assert payload["status"] == "ok"
    identity = payload["release"]
    assert identity["component"] == "local-panel"
    assert identity["process_id"] > 0
    assert identity["artifacts"][str((Path(__file__).parents[1] / "web" / "gimbal_panel.html").resolve())]


def test_tailnet_runtime_identity_covers_the_exact_deployed_source_set() -> None:
    identity = _runtime_identity("tailnet-panel")

    assert identity["component"] == "tailnet-panel"
    expected_paths = {
        Path(__file__).parents[1] / "tools" / "gimbal_panel.py",
        Path(__file__).parents[1] / "tools" / "gimbal_tailnet_panel_deploy.py",
        Path(__file__).parents[1] / "src" / "gimbalctl" / "release_identity.py",
        Path(__file__).parents[1] / "src" / "gimbalctl" / "__init__.py",
        Path(__file__).parents[1] / "web" / "gimbal_panel.html",
    }
    assert set(identity["artifacts"]) == {str(path.resolve()) for path in expected_paths}


def test_tailnet_release_environment_can_import_panel_without_local_identity_check(tmp_path: Path) -> None:
    artifact_manifest = tmp_path / "runtime-artifacts.json"
    artifact_manifest.write_text(
        json.dumps(
            {
                "schema": "pan-tilt-gimbal.runtime-artifacts.v1",
                "component": "tailnet-panel",
                "release_id": "a" * 64,
                "artifacts": {},
            }
        ),
        encoding="utf-8",
    )
    environment = os.environ.copy()
    environment["GIMBAL_RELEASE_ID"] = "a" * 64
    environment["GIMBAL_RELEASE_ARTIFACTS_FILE"] = str(artifact_manifest)
    result = subprocess.run(
        [sys.executable, "-c", "import gimbal_panel"],
        cwd=Path(__file__).parents[1] / "tools",
        env=environment,
        check=False,
        capture_output=True,
        text=True,
    )

    assert result.returncode == 0, result.stderr


def test_panel_marks_mutation_proxy_disconnect_as_unknown_and_returns_the_key() -> None:
    with running_server(PanelHandler) as panel:
        panel.pi_url = "http://127.0.0.1:1"  # closed port: no upstream can acknowledge the result
        request = Request(
            f"http://127.0.0.1:{panel.server_port}/api/motor/stop",
            data=b'{"node_id":1}',
            headers={"Content-Type": "application/json", "Idempotency-Key": "stop-unknown-key-01"},
            method="POST",
        )
        try:
            urlopen(request, timeout=2)
        except Exception as error:
            from urllib.error import HTTPError

            assert isinstance(error, HTTPError)
            payload = json.load(error)
        else:
            raise AssertionError("closed upstream unexpectedly acknowledged the command")

    assert payload["outcome_unknown"] is True
    assert payload["request_id"] == "stop-unknown-key-01"


def test_tailnet_panel_accepts_its_https_origin_and_rejects_cross_origin_mutations() -> None:
    with running_server(UpstreamHandler, "motor") as motor, running_server(PanelHandler) as panel:
        panel.pi_url = f"http://127.0.0.1:{motor.server_port}"  # type: ignore[attr-defined]
        panel.expected_origin = "https://lyra-monitor.tail8c391d.ts.net"  # type: ignore[attr-defined]
        panel.allowed_hosts = {  # type: ignore[attr-defined]
            "lyra-monitor.tail8c391d.ts.net",
            "lyra-monitor.tail8c391d.ts.net:443",
            f"127.0.0.1:{panel.server_port}",
        }
        base_url = f"http://127.0.0.1:{panel.server_port}/api/motor/stop"
        accepted = Request(
            base_url,
            data=b'{"node_id":1}',
            headers={
                "Host": "lyra-monitor.tail8c391d.ts.net",
                "Origin": "https://lyra-monitor.tail8c391d.ts.net",
                "Content-Type": "application/json",
                "Idempotency-Key": "tailnet-stop-key-0001",
            },
            method="POST",
        )
        with urlopen(accepted, timeout=2) as response:
            payload = json.load(response)
        rejected = Request(
            base_url,
            data=b'{"node_id":1}',
            headers={
                "Host": "lyra-monitor.tail8c391d.ts.net",
                "Origin": "https://attacker.example",
                "Content-Type": "application/json",
                "Idempotency-Key": "tailnet-stop-key-0002",
            },
            method="POST",
        )
        try:
            urlopen(rejected, timeout=2)
        except Exception as error:
            from urllib.error import HTTPError

            assert isinstance(error, HTTPError)
            assert error.code == 403
            rejection = json.load(error)
        else:
            raise AssertionError("cross-origin mutation was not rejected")

    assert payload["upstream"] == "motor"
    assert payload["idempotency_key"] == "tailnet-stop-key-0001"
    assert rejection["message"] == "invalid origin"


def test_tailnet_panel_rejects_unexpected_host_headers() -> None:
    with running_server(PanelHandler) as panel:
        panel.expected_origin = "https://lyra-monitor.tail8c391d.ts.net"  # type: ignore[attr-defined]
        panel.allowed_hosts = {"lyra-monitor.tail8c391d.ts.net"}  # type: ignore[attr-defined]
        request = Request(f"http://127.0.0.1:{panel.server_port}/", headers={"Host": "untrusted.example"})
        try:
            urlopen(request, timeout=2)
        except Exception as error:
            from urllib.error import HTTPError

            assert isinstance(error, HTTPError)
            assert error.code == 421
            payload = json.load(error)
        else:
            raise AssertionError("unexpected Host header was not rejected")

    assert payload["message"] == "invalid host"
