from __future__ import annotations

import json
import hashlib
import os
import socket
import subprocess
import sys
import threading
import time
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
        Path(__file__).parents[1] / "web" / "assets" / "panel.css",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "app.js",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "api-client.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "camera-panel.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "display-mirror.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "fan-panel.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "motor" / "model.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "motor" / "panel.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "motor" / "speed-control.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "readiness.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "system-panel.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "telemetry" / "imu-panel.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "telemetry" / "scale.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "telemetry" / "timeline.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "telemetry" / "timeline-renderer.mjs",
        Path(__file__).parents[1] / "web" / "assets" / "js" / "telemetry" / "imu-readout.mjs",
        Path(__file__).parents[1] / "src" / "gimbalctl" / "telemetry" / "__init__.py",
        Path(__file__).parents[1] / "src" / "gimbalctl" / "telemetry" / "history.py",
        Path(__file__).parents[1] / "src" / "gimbalctl" / "telemetry" / "collector.py",
        Path(__file__).parents[1] / "src" / "gimbalctl" / "telemetry" / "imu_sse.py",
    }
    assert set(identity["artifacts"]) == {str(path.resolve()) for path in expected_paths}


def test_tailnet_service_starts_from_current_symlink_and_reports_verified_release(tmp_path: Path) -> None:
    repository = Path(__file__).parents[1]
    release_id = "e" * 64
    release_root = tmp_path / "opt" / "pan-tilt-gimbal-panel"
    release = release_root / "releases" / release_id
    source_paths = (
        "tools/gimbal_panel.py",
        "web/gimbal_panel.html",
        "src/gimbalctl/release_identity.py",
        "src/gimbalctl/__init__.py",
        "tools/gimbal_tailnet_panel_deploy.py",
        "web/assets/panel.css",
        "web/assets/js/app.js",
        "web/assets/js/api-client.mjs",
        "web/assets/js/camera-panel.mjs",
        "web/assets/js/display-mirror.mjs",
        "web/assets/js/fan-panel.mjs",
        "web/assets/js/motor/model.mjs",
        "web/assets/js/motor/panel.mjs",
        "web/assets/js/motor/speed-control.mjs",
        "web/assets/js/readiness.mjs",
        "web/assets/js/system-panel.mjs",
        "web/assets/js/telemetry/imu-panel.mjs",
        "web/assets/js/telemetry/scale.mjs",
        "web/assets/js/telemetry/timeline.mjs",
        "web/assets/js/telemetry/timeline-renderer.mjs",
        "web/assets/js/telemetry/imu-readout.mjs",
        "src/gimbalctl/telemetry/__init__.py",
        "src/gimbalctl/telemetry/history.py",
        "src/gimbalctl/telemetry/collector.py",
        "src/gimbalctl/telemetry/imu_sse.py",
    )
    artifact_hashes = {}
    for relative in source_paths:
        content = (repository / relative).read_bytes()
        target = release / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(content)
        artifact_hashes[str(target.resolve())] = hashlib.sha256(content).hexdigest()

    manifest_path = release / "runtime-artifacts.json"
    manifest_path.write_text(
        json.dumps(
            {
                "schema": "pan-tilt-gimbal.runtime-artifacts.v1",
                "component": "tailnet-panel",
                "release_id": release_id,
                "artifacts": artifact_hashes,
            }
        ),
        encoding="utf-8",
    )
    current = release_root / "current"
    current.symlink_to(release)
    with socket.socket() as port_reservation:
        port_reservation.bind(("127.0.0.1", 0))
        port = port_reservation.getsockname()[1]

    environment = os.environ.copy()
    environment.update(
        {
            "GIMBAL_RELEASE_ID": release_id,
            "GIMBAL_RELEASE_ARTIFACTS_FILE": str(manifest_path),
            "PYTHONPATH": str(current / "src"),
            "PYTHONUNBUFFERED": "1",
        }
    )
    process = subprocess.Popen(
        [
            sys.executable,
            str(current / "tools" / "gimbal_panel.py"),
            "--host",
            "127.0.0.1",
            "--port",
            str(port),
            "--component",
            "tailnet-panel",
            "--expected-origin",
            "https://lyra-monitor.tail8c391d.ts.net",
            "--expected-host",
            f"127.0.0.1:{port}",
        ],
        cwd=tmp_path,
        env=environment,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    try:
        deadline = time.monotonic() + 5
        payload = None
        while time.monotonic() < deadline:
            if process.poll() is not None:
                stdout, stderr = process.communicate(timeout=1)
                raise AssertionError(f"panel exited during startup: {stdout!r} {stderr!r}")
            try:
                request = Request(f"http://127.0.0.1:{port}/api/diagnostics/local-release")
                with urlopen(request, timeout=0.5) as response:
                    payload = json.load(response)
                break
            except OSError:
                time.sleep(0.05)
        assert payload is not None, "panel failed to serve its release diagnostics"
        assert payload["status"] == "ok"
        identity = payload["release"]
        assert identity["component"] == "tailnet-panel"
        assert identity["release_id"] == release_id
        assert identity["process_id"] == process.pid
        assert identity["artifacts"] == artifact_hashes
        with urlopen(f"http://127.0.0.1:{port}/", timeout=2) as response:
            assert response.status == 200
            assert "雲台控制".encode() in response.read()
    finally:
        process.terminate()
        process.communicate(timeout=3)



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
