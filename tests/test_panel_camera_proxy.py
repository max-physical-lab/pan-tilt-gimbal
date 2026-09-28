from __future__ import annotations

from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from tools import gimbal_panel


@contextmanager
def running_panel(upstream_handler: type[BaseHTTPRequestHandler]):
    upstream = ThreadingHTTPServer(("127.0.0.1", 0), upstream_handler)
    panel = ThreadingHTTPServer(("127.0.0.1", 0), gimbal_panel.Handler)
    upstream_thread = threading.Thread(target=upstream.serve_forever, daemon=True)
    panel_thread = threading.Thread(target=panel.serve_forever, daemon=True)
    upstream_thread.start()
    panel_thread.start()
    panel.pi_url = f"http://127.0.0.1:{upstream.server_port}"
    panel.fan_url = panel.pi_url
    panel.camera_url = panel.pi_url
    panel.imu_url = panel.pi_url
    panel.expected_origin = None
    panel.allowed_hosts = set()
    panel.camera_contract_enabled = True
    try:
        yield panel, upstream
    finally:
        panel.shutdown()
        upstream.shutdown()
        panel.server_close()
        upstream.server_close()
        panel_thread.join(timeout=2)
        upstream_thread.join(timeout=2)


def get_json(url: str) -> tuple[int, dict]:
    try:
        with urlopen(url, timeout=2) as response:
            return response.status, json.load(response)
    except HTTPError as error:
        return error.code, json.load(error)


def test_camera_status_proxy_adds_availability_and_reason(monkeypatch: pytest.MonkeyPatch) -> None:
    class Upstream(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            body = json.dumps(
                {"status": "ok", "gimbal": {"camera": {"enabled": False, "state": "inactive"}}}
            ).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_args) -> None:
            pass

    monkeypatch.setattr(
        gimbal_panel,
        "_camera_runtime_status",
        lambda: {"available": False, "enabled": False, "state": "unavailable", "reason": "service_not_installed"},
    )
    with running_panel(Upstream) as (panel, _upstream):
        status, payload = get_json(f"http://127.0.0.1:{panel.server_port}/api/status")

    assert status == 200
    assert payload["gimbal"]["camera"]["available"] is False
    assert payload["gimbal"]["camera"]["reason"] == "service_not_installed"
    assert payload["gimbal"]["camera"]["state"] == "unavailable"


def test_camera_status_proxy_creates_unavailable_camera_when_api_field_is_missing(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    class Upstream(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            body = b'{"status":"ok"}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_args) -> None:
            pass

    monkeypatch.setattr(
        gimbal_panel,
        "_camera_runtime_status",
        lambda: {"available": False, "enabled": False, "state": "unavailable", "reason": "service_not_installed"},
    )
    with running_panel(Upstream) as (panel, _upstream):
        status, payload = get_json(f"http://127.0.0.1:{panel.server_port}/api/status")

    assert status == 200
    assert payload["gimbal"]["camera"]["available"] is False
    assert payload["gimbal"]["camera"]["reason"] == "service_not_installed"


def test_camera_start_is_rejected_when_unavailable_but_malformed_requests_are_400(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    class Upstream(BaseHTTPRequestHandler):
        requests = 0

        def do_POST(self) -> None:
            type(self).requests += 1
            self.send_response(200)
            self.end_headers()

        def log_message(self, *_args) -> None:
            pass

    monkeypatch.setattr(
        gimbal_panel,
        "_camera_runtime_status",
        lambda: {"available": False, "enabled": False, "state": "unavailable", "reason": "service_not_installed"},
    )
    with running_panel(Upstream) as (panel, _upstream):
        url = f"http://127.0.0.1:{panel.server_port}/api/camera/power"
        malformed = Request(url, data=b'{"enabled":"yes"}', method="POST", headers={"Content-Type": "application/json"})
        with pytest.raises(HTTPError) as malformed_error:
            urlopen(malformed, timeout=2)
        try:
            assert malformed_error.value.code == 400
            assert json.load(malformed_error.value)["error"] == "invalid_camera_request"
        finally:
            malformed_error.value.close()

        request = Request(url, data=b'{"enabled":true}', method="POST", headers={"Content-Type": "application/json"})
        with pytest.raises(HTTPError) as unavailable_error:
            urlopen(request, timeout=2)
        try:
            assert unavailable_error.value.code == 503
            assert json.load(unavailable_error.value)["reason"] == "service_not_installed"
        finally:
            unavailable_error.value.close()
        assert Upstream.requests == 0


def test_camera_stop_is_forwarded_even_when_camera_readiness_is_unavailable(monkeypatch: pytest.MonkeyPatch) -> None:
    class Upstream(BaseHTTPRequestHandler):
        requests = 0
        body = b""

        def do_POST(self) -> None:
            type(self).requests += 1
            length = int(self.headers.get("Content-Length", "0"))
            type(self).body = self.rfile.read(length)
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(b'{"status":"ok","camera":{"enabled":false}}')

        def log_message(self, *_args) -> None:
            pass

    monkeypatch.setattr(
        gimbal_panel,
        "_camera_runtime_status",
        lambda: {"available": False, "enabled": False, "state": "unavailable", "reason": "configuration_invalid"},
    )
    with running_panel(Upstream) as (panel, _upstream):
        request = Request(
            f"http://127.0.0.1:{panel.server_port}/api/camera/power",
            data=b'{"enabled":false}',
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        with urlopen(request, timeout=2) as response:
            payload = json.load(response)

    assert response.status == 200
    assert payload["status"] == "ok"
    assert Upstream.requests == 1
    assert Upstream.body == b'{"enabled":false}'


def test_camera_start_failure_is_translated_to_safe_503_message(monkeypatch: pytest.MonkeyPatch) -> None:
    class Upstream(BaseHTTPRequestHandler):
        def do_POST(self) -> None:
            self.send_response(400)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b'{"message":"camera service start failed: private path"}')))
            self.end_headers()
            self.wfile.write(b'{"message":"camera service start failed: private path"}')

        def log_message(self, *_args) -> None:
            pass

    monkeypatch.setattr(
        gimbal_panel,
        "_camera_runtime_status",
        lambda: {"available": True, "enabled": False, "state": "inactive", "reason": "camera_stopped"},
    )
    with running_panel(Upstream) as (panel, _upstream):
        request = Request(
            f"http://127.0.0.1:{panel.server_port}/api/camera/power",
            data=b'{"enabled":true}',
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        with pytest.raises(HTTPError) as failure:
            urlopen(request, timeout=2)

    payload = json.load(failure.value)
    failure.value.close()
    assert failure.value.code == 503
    assert payload["error"] == "camera_start_failed"
    assert "private path" not in payload["message"]


def test_panel_keeps_safe_stop_available_until_camera_can_start() -> None:
    page = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text(encoding="utf-8")
    render = page.split("function renderCamera(camera) {", 1)[1].split("function renderAxis(", 1)[0]
    assert "cameraAvailable = camera?.available !== false" in render
    assert "cameraEnabled = Boolean(camera && camera.enabled)" in render
    assert "toggle.disabled = cameraBusy" in render
    assert "cameraAvailable ? '開啟鏡頭' : '嘗試關閉鏡頭'" in render
    assert "const desiredEnabled = cameraAvailable && !cameraEnabled" in page
    assert "service_not_installed: '尚未部署'" in render
    assert "supervisor_missing: '就緒探針不存在'" in render


def test_camera_runtime_status_reports_missing_service_and_configuration(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    unit = tmp_path / "pan-tilt-gimbal-camera.service"
    config = tmp_path / "mediamtx-camera.yml"
    supervisor = tmp_path / "pan-tilt-gimbal-camera-stream-supervisor.py"
    monkeypatch.setattr(gimbal_panel, "CAMERA_UNIT_PATH", unit)
    monkeypatch.setattr(gimbal_panel, "CAMERA_CONFIG_PATH", config)
    monkeypatch.setattr(gimbal_panel, "CAMERA_SUPERVISOR_PATH", supervisor)

    status = gimbal_panel._camera_runtime_status()
    assert status["available"] is False
    assert status["reason"] == "service_not_installed"

    unit.write_text("[Service]\n", encoding="utf-8")
    status = gimbal_panel._camera_runtime_status()
    assert status["available"] is False
    assert status["reason"] == "config_missing"

    config.write_text("present", encoding="utf-8")
    status = gimbal_panel._camera_runtime_status()
    assert status["available"] is False
    assert status["reason"] == "supervisor_missing"


def test_camera_runtime_status_requires_supported_mediamtx_version(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    unit = tmp_path / "pan-tilt-gimbal-camera.service"
    config = tmp_path / "mediamtx-camera.yml"
    supervisor = tmp_path / "pan-tilt-gimbal-camera-stream-supervisor.py"
    mediamtx = tmp_path / "mediamtx"
    unit.write_text("[Service]\n", encoding="utf-8")
    config.write_bytes(b"present")
    supervisor.write_bytes((Path(__file__).parents[1] / "tools/gimbal_camera_stream_supervisor.py").read_bytes())
    mediamtx.touch()
    monkeypatch.setattr(gimbal_panel, "CAMERA_UNIT_PATH", unit)
    monkeypatch.setattr(gimbal_panel, "CAMERA_CONFIG_PATH", config)
    monkeypatch.setattr(gimbal_panel, "CAMERA_SUPERVISOR_PATH", supervisor)
    monkeypatch.setattr(gimbal_panel, "CAMERA_MEDIAMTX_PATH", mediamtx)
    monkeypatch.setattr(gimbal_panel, "shutil", SimpleNamespace(which=lambda _name: "/usr/bin/tailscale"))
    monkeypatch.setattr(gimbal_panel, "_camera_deployment_files_valid", lambda: True)

    def fake_run(args, **_kwargs):
        if args[0] == str(mediamtx):
            return SimpleNamespace(returncode=0, stdout="v9.99.0", stderr="")
        raise AssertionError(f"unexpected status probe after incompatible version: {args}")

    monkeypatch.setattr(gimbal_panel.subprocess, "run", fake_run)
    status = gimbal_panel._camera_runtime_status()
    assert status["available"] is False
    assert status["reason"] == "mediamtx_version_unsupported"


@pytest.mark.parametrize(
    ("active", "expected_enabled", "expected_state", "expected_reason"),
    [
        ("inactive", False, "inactive", "camera_stopped"),
        ("active", True, "active", "camera_running"),
        ("failed", False, "failed", "service_failed"),
    ],
)
def test_camera_runtime_status_distinguishes_installed_camera_service_states(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    active: str,
    expected_enabled: bool,
    expected_state: str,
    expected_reason: str,
) -> None:
    root = Path(__file__).parents[1]
    unit = tmp_path / "pan-tilt-gimbal-camera.service"
    config = tmp_path / "mediamtx-camera.yml"
    supervisor = tmp_path / "pan-tilt-gimbal-camera-stream-supervisor.py"
    mediamtx = tmp_path / "mediamtx"
    unit.write_bytes((root / "deploy/pan-tilt-gimbal-camera.service").read_bytes())
    config.write_bytes((root / "deploy/pan-tilt-gimbal-camera-mediamtx.yml").read_bytes())
    supervisor.write_bytes((root / "tools/gimbal_camera_stream_supervisor.py").read_bytes())
    mediamtx.touch()
    monkeypatch.setattr(gimbal_panel, "CAMERA_UNIT_PATH", unit)
    monkeypatch.setattr(gimbal_panel, "CAMERA_CONFIG_PATH", config)
    monkeypatch.setattr(gimbal_panel, "CAMERA_SUPERVISOR_PATH", supervisor)
    monkeypatch.setattr(gimbal_panel, "CAMERA_MEDIAMTX_PATH", mediamtx)
    monkeypatch.setattr(gimbal_panel, "shutil", SimpleNamespace(which=lambda _name: "/usr/bin/tailscale"))
    monkeypatch.setattr(gimbal_panel, "_camera_deployment_files_valid", lambda: True)

    def fake_run(args, **_kwargs):
        if args[0] == str(mediamtx):
            return SimpleNamespace(returncode=0, stdout="v1.21.0", stderr="")
        if args[1:] == ["ip", "-4"]:
            return SimpleNamespace(returncode=0, stdout="100.99.30.38\n", stderr="")
        if args[0] == "/usr/bin/systemctl":
            return SimpleNamespace(
                returncode=0,
                stdout=f"LoadState=loaded\nActiveState={active}\nFragmentPath={unit}\nDropInPaths=\n",
                stderr="",
            )
        raise AssertionError(f"unexpected runtime probe: {args}")

    monkeypatch.setattr(gimbal_panel.subprocess, "run", fake_run)
    status = gimbal_panel._camera_runtime_status()
    assert status == {
        "available": True,
        "enabled": expected_enabled,
        "state": expected_state,
        "reason": expected_reason,
    }


def test_camera_stream_readiness_failure_gets_specific_safe_error(monkeypatch: pytest.MonkeyPatch) -> None:
    class Upstream(BaseHTTPRequestHandler):
        def do_POST(self) -> None:
            self.send_response(400)
            self.send_header("Content-Type", "application/json")
            body = b'{"message":"camera service is active but MediaMTX /cam/ did not become ready within 12s: /private"}'
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_args) -> None:
            pass

    monkeypatch.setattr(
        gimbal_panel,
        "_camera_runtime_status",
        lambda: {"available": True, "enabled": False, "state": "inactive", "reason": "camera_stopped"},
    )
    with running_panel(Upstream) as (panel, _upstream):
        request = Request(
            f"http://127.0.0.1:{panel.server_port}/api/camera/power",
            data=b'{"enabled":true}',
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        with pytest.raises(HTTPError) as failure:
            urlopen(request, timeout=2)

    payload = json.load(failure.value)
    failure.value.close()
    assert failure.value.code == 503
    assert payload["reason"] == "camera_stream_not_ready"
    assert "沒有就緒" in payload["message"]
    assert "/private" not in payload["message"]


def test_available_camera_power_request_preserves_success_response(monkeypatch: pytest.MonkeyPatch) -> None:
    class Upstream(BaseHTTPRequestHandler):
        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length", "0"))
            self.server.received = self.rfile.read(length)
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(b'{"status":"ok","camera":{"enabled":true}}')

        def log_message(self, *_args) -> None:
            pass

    monkeypatch.setattr(
        gimbal_panel,
        "_camera_runtime_status",
        lambda: {"available": True, "enabled": False, "state": "inactive", "reason": "camera_stopped"},
    )
    with running_panel(Upstream) as (panel, upstream):
        request = Request(
            f"http://127.0.0.1:{panel.server_port}/api/camera/power",
            data=b'{"enabled":true}',
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        with urlopen(request, timeout=2) as response:
            payload = json.load(response)

    assert response.status == 200
    assert payload["status"] == "ok"
    assert upstream.received == b'{"enabled":true}'
