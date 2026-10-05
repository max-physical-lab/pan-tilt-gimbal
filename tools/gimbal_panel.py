#!/usr/bin/env python3
"""Shared gimbal panel server for Oscar preview and Lyra tailnet hosting."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import stat
import sys
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit, urlunsplit
from urllib.request import Request, urlopen


ROOT = Path(__file__).absolute().parents[1]
SOURCE_ROOT = ROOT / "src"
sys.path.insert(0, str(SOURCE_ROOT))
from gimbalctl.release_identity import runtime_release_identity  # noqa: E402

HTML_PATH = ROOT / "web" / "gimbal_panel.html"
HTML = HTML_PATH.read_bytes()
STYLESHEET_PATH = ROOT / "web" / "gimbal_panel.css"
STYLESHEET = STYLESHEET_PATH.read_bytes()
POSE_CONTROLS_PATH = ROOT / "web" / "gimbal_pose_controls.mjs"
POSE_CONTROLS = POSE_CONTROLS_PATH.read_bytes()
CONTROL_INTERLOCKS_PATH = ROOT / "web" / "gimbal_control_interlocks.mjs"
CONTROL_INTERLOCKS = CONTROL_INTERLOCKS_PATH.read_bytes()
STOP_REQUESTS_PATH = ROOT / "web" / "gimbal_stop_requests.mjs"
STOP_REQUESTS = STOP_REQUESTS_PATH.read_bytes()
API_CLIENT_PATH = ROOT / "web" / "gimbal_control_api_client.mjs"
API_CLIENT = API_CLIENT_PATH.read_bytes()
TELEMETRY_HISTORY_PATH = ROOT / "web" / "gimbal_telemetry_history.mjs"
TELEMETRY_HISTORY = TELEMETRY_HISTORY_PATH.read_bytes()
RELEASE_IDENTITY_PATH = SOURCE_ROOT / "gimbalctl" / "release_identity.py"
PACKAGE_INIT_PATH = SOURCE_ROOT / "gimbalctl" / "__init__.py"
TAILNET_DEPLOYMENT_HELPER_PATH = ROOT / "tools" / "gimbal_tailnet_panel_deploy.py"
CAMERA_UNIT = "pan-tilt-gimbal-camera.service"
CAMERA_UNIT_PATH = Path("/etc/systemd/system") / CAMERA_UNIT
CAMERA_CONFIG_PATH = Path("/etc/pan-tilt-gimbal/mediamtx-camera.yml")
CAMERA_SUPERVISOR_PATH = Path("/usr/local/libexec/pan-tilt-gimbal-camera-stream-supervisor.py")
CAMERA_MEDIAMTX_PATH = Path("/usr/local/bin/mediamtx")
CAMERA_MEDIAMTX_VERSION = "v1.21.0"
CAMERA_TAILSCALE_IPV4 = "100.99.30.38"
CAMERA_ARTIFACT_HASHES = {
    CAMERA_UNIT_PATH: "75067761645fdbb8d8bb98a9e1f7585d07673329cf8513554bfd6a9fed33cf9d",
    CAMERA_CONFIG_PATH: "11883365060f6c073555a60f3e0cc531a37dd3701d2d4946353ec9743c7de1af",
    CAMERA_SUPERVISOR_PATH: "40a33ea992e738e29f4095035e338cafc141efee500f567e8147fadd589f5e9d",
}
CAMERA_BINDINGS = {
    "webrtcAddress": f"{CAMERA_TAILSCALE_IPV4}:8889",
    "webrtcLocalUDPAddress": f"{CAMERA_TAILSCALE_IPV4}:8189",
    "webrtcLocalTCPAddress": f"{CAMERA_TAILSCALE_IPV4}:8189",
    "webrtcIPsFromInterfaces": "false",
}
CAMERA_REASON_MESSAGES = {
    "service_not_installed": "相機服務尚未部署",
    "config_missing": "相機設定尚未安裝",
    "supervisor_missing": "相機就緒探針尚未安裝",
    "mediamtx_missing": "串流服務程式不存在",
    "mediamtx_version_unsupported": "串流服務版本不相容",
    "tailnet_address_mismatch": "相機網路位址與 Tailnet 不一致",
    "configuration_invalid": "相機設定不完整或未限制在 Tailnet",
    "service_not_loaded": "相機服務尚未載入",
    "service_state_unknown": "目前無法確認相機服務狀態",
}


def _camera_service_state() -> dict[str, str]:
    try:
        result = subprocess.run(
            [
                "/usr/bin/systemctl", "show", CAMERA_UNIT,
                "-p", "LoadState", "-p", "ActiveState", "-p", "FragmentPath", "-p", "DropInPaths", "--no-pager",
            ],
            capture_output=True,
            text=True,
            timeout=2,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return {"load": "unknown", "active": "unknown", "fragment": "", "dropins": ""}
    values = {}
    for line in result.stdout.splitlines():
        key, separator, value = line.partition("=")
        if separator:
            values[key] = value
    if result.returncode:
        return {"load": "unknown", "active": "unknown", "fragment": "", "dropins": ""}
    return {
        "load": values.get("LoadState", "unknown"),
        "active": values.get("ActiveState", "unknown"),
        "fragment": values.get("FragmentPath", ""),
        "dropins": values.get("DropInPaths", ""),
    }


def _camera_deployment_files_valid() -> bool:
    expected_modes = {
        CAMERA_UNIT_PATH: 0o644,
        CAMERA_CONFIG_PATH: 0o644,
        CAMERA_SUPERVISOR_PATH: 0o755,
    }
    for path, mode in expected_modes.items():
        try:
            parent_info = path.parent.lstat()
            info = path.lstat()
            content_hash = hashlib.sha256(path.read_bytes()).hexdigest()
        except OSError:
            return False
        if (
            not stat.S_ISDIR(parent_info.st_mode)
            or stat.S_ISLNK(parent_info.st_mode)
            or parent_info.st_uid != 0
            or stat.S_IMODE(parent_info.st_mode) != 0o755
            or not stat.S_ISREG(info.st_mode)
            or stat.S_ISLNK(info.st_mode)
            or info.st_uid != 0
            or info.st_nlink != 1
            or stat.S_IMODE(info.st_mode) != mode
            or content_hash != CAMERA_ARTIFACT_HASHES[path]
        ):
            return False
    return True


def _camera_config_valid(config: bytes) -> bool:
    text = config.decode("utf-8", "replace")
    for key, expected in CAMERA_BINDINGS.items():
        match = re.search(rf"(?m)^\s*{re.escape(key)}:\s*([^#\n]+?)\s*$", text)
        if not match or match.group(1).strip().strip("\"'") != expected:
            return False
    if not re.search(r"(?m)^\s*webrtc:\s*true\s*$", text) or "0.0.0.0" in text or "::" in text:
        return False
    return not re.search(r"(?mi)^\s*(?:record|recordPath|recordFormat|recordDeleteAfter)\s*:", text)


def _camera_runtime_status() -> dict[str, object]:
    """Expose stable camera readiness reasons without coupling to the CAN owner."""
    if not CAMERA_UNIT_PATH.is_file():
        return {"available": False, "enabled": False, "state": "unavailable", "reason": "service_not_installed"}
    if not CAMERA_CONFIG_PATH.is_file():
        return {"available": False, "enabled": False, "state": "unavailable", "reason": "config_missing"}
    if not CAMERA_SUPERVISOR_PATH.is_file():
        return {"available": False, "enabled": False, "state": "unavailable", "reason": "supervisor_missing"}
    if not CAMERA_MEDIAMTX_PATH.is_file():
        return {"available": False, "enabled": False, "state": "unavailable", "reason": "mediamtx_missing"}
    try:
        version = subprocess.run(
            [str(CAMERA_MEDIAMTX_PATH), "--version"],
            capture_output=True,
            text=True,
            timeout=2,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        version = None
    if version is None or version.returncode or (version.stdout or version.stderr).strip() != CAMERA_MEDIAMTX_VERSION:
        return {"available": False, "enabled": False, "state": "unavailable", "reason": "mediamtx_version_unsupported"}
    tailscale = shutil.which("tailscale")
    if not tailscale:
        return {"available": False, "enabled": False, "state": "unavailable", "reason": "tailnet_address_mismatch"}
    try:
        address = subprocess.run([tailscale, "ip", "-4"], capture_output=True, text=True, timeout=2, check=False)
    except (OSError, subprocess.TimeoutExpired):
        address = None
    if address is None or address.returncode or address.stdout.strip() != CAMERA_TAILSCALE_IPV4:
        return {"available": False, "enabled": False, "state": "unavailable", "reason": "tailnet_address_mismatch"}
    try:
        unit = CAMERA_UNIT_PATH.read_text(encoding="utf-8")
        config = CAMERA_CONFIG_PATH.read_bytes()
    except OSError:
        return {"available": False, "enabled": False, "state": "unavailable", "reason": "configuration_invalid"}
    if (
        not _camera_deployment_files_valid()
        or
        "User=mediamtx" not in unit
        or "Group=video" not in unit
        or "ExecStart=/usr/bin/python3 /usr/local/libexec/pan-tilt-gimbal-camera-stream-supervisor.py" not in unit
        or not _camera_config_valid(config)
    ):
        return {"available": False, "enabled": False, "state": "unavailable", "reason": "configuration_invalid"}
    service = _camera_service_state()
    if service["fragment"] != str(CAMERA_UNIT_PATH) or service["dropins"].strip():
        return {"available": False, "enabled": False, "state": "unavailable", "reason": "configuration_invalid"}
    if service["load"] != "loaded":
        return {"available": False, "enabled": False, "state": "unavailable", "reason": "service_not_loaded"}
    active = service["active"]
    if active == "active":
        return {"available": True, "enabled": True, "state": "active", "reason": "camera_running"}
    if active == "failed":
        return {"available": True, "enabled": False, "state": "failed", "reason": "service_failed"}
    if active == "inactive":
        return {"available": True, "enabled": False, "state": "inactive", "reason": "camera_stopped"}
    return {"available": False, "enabled": False, "state": "unavailable", "reason": "service_state_unknown"}


def _runtime_identity(component: str) -> dict[str, object]:
    artifacts = [RELEASE_IDENTITY_PATH, PACKAGE_INIT_PATH]
    if component == "tailnet-panel":
        artifacts.append(TAILNET_DEPLOYMENT_HELPER_PATH)
    return runtime_release_identity(
        Path(__file__),
        component=component,
        artifact_paths=artifacts,
        loaded_artifacts={
            HTML_PATH: HTML,
            STYLESHEET_PATH: STYLESHEET,
            POSE_CONTROLS_PATH: POSE_CONTROLS,
            CONTROL_INTERLOCKS_PATH: CONTROL_INTERLOCKS,
            STOP_REQUESTS_PATH: STOP_REQUESTS,
        API_CLIENT_PATH: API_CLIENT,
        TELEMETRY_HISTORY_PATH: TELEMETRY_HISTORY,
        },
    )


class Handler(BaseHTTPRequestHandler):
    server_version = "Pan-Tilt GimbalPanel/0.1"
    protocol_version = "HTTP/1.1"

    @property
    def pi_url(self) -> str:
        return self.server.pi_url  # type: ignore[attr-defined]

    def _camera_contract_enabled(self) -> bool:
        return bool(getattr(self.server, "camera_contract_enabled", False))

    def _camera_status_response(self, body: bytes) -> bytes:
        try:
            payload = json.loads(body.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return body
        if not isinstance(payload, dict):
            return body
        if not isinstance(payload.get("gimbal"), dict):
            payload["gimbal"] = {}
        camera = payload["gimbal"].get("camera")
        if not isinstance(camera, dict):
            camera = {}
            payload["gimbal"]["camera"] = camera
        camera.update(_camera_runtime_status())
        return json.dumps(payload, ensure_ascii=False).encode("utf-8")

    def _camera_power_error(self, enabled: bool, upstream_body: bytes, request_id: str | None) -> None:
        detail = upstream_body.decode("utf-8", "replace").lower()
        if "did not become ready" in detail or ("stream" in detail and "ready" in detail):
            reason = "camera_stream_not_ready"
            message = "相機服務已啟動，但即時畫面沒有就緒；服務已停止，請查看診斷與歷史。"
        elif enabled:
            reason = "camera_start_failed"
            message = "相機啟動失敗，請確認鏡頭連接並查看診斷與歷史中的服務記錄。"
        else:
            reason = "camera_stop_failed"
            message = "相機未能正常關閉，請重新讀取狀態並查看服務記錄。"
        self._bytes(
            HTTPStatus.SERVICE_UNAVAILABLE,
            "application/json; charset=utf-8",
            json.dumps(
                {"status": "error", "error": reason, "reason": reason, "message": message},
                ensure_ascii=False,
            ).encode("utf-8"),
            request_id=request_id,
        )

    def do_GET(self) -> None:  # noqa: N802
        if not self._request_allowed(mutation=False):
            return
        path = urlsplit(self.path).path
        if path == "/" or path == "/index.html":
            self._bytes(HTTPStatus.OK, "text/html; charset=utf-8", HTML)
            return
        if path == "/gimbal_panel.css":
            self._bytes(HTTPStatus.OK, "text/css; charset=utf-8", STYLESHEET)
            return
        if path == "/gimbal_pose_controls.mjs":
            self._bytes(HTTPStatus.OK, "text/javascript; charset=utf-8", POSE_CONTROLS)
            return
        if path == "/gimbal_control_interlocks.mjs":
            self._bytes(HTTPStatus.OK, "text/javascript; charset=utf-8", CONTROL_INTERLOCKS)
            return
        if path == "/gimbal_stop_requests.mjs":
            self._bytes(HTTPStatus.OK, "text/javascript; charset=utf-8", STOP_REQUESTS)
            return
        if path == "/gimbal_control_api_client.mjs":
            self._bytes(HTTPStatus.OK, "text/javascript; charset=utf-8", API_CLIENT)
            return
        if path == "/gimbal_telemetry_history.mjs":
            self._bytes(HTTPStatus.OK, "text/javascript; charset=utf-8", TELEMETRY_HISTORY)
            return
        if path == "/api/diagnostics/local-release":
            identity = getattr(self.server, "runtime_identity", None)
            if identity is None:
                identity = _runtime_identity("local-panel")
            self._json(HTTPStatus.OK, {"status": "ok", "release": identity})
            return
        if path == "/api/imu/stream":
            self._proxy_event_stream(self.server.imu_url)  # type: ignore[attr-defined]
            return
        if path.startswith(("/api/fan/", "/api/nidec-fan/")):
            self._proxy("GET", self.server.fan_url)  # type: ignore[attr-defined]
            return
        if path.startswith("/api/"):
            self._proxy("GET", self.server.pi_url)  # type: ignore[attr-defined]
            return
        if path.startswith("/cam"):
            self._proxy("GET", self.server.camera_url)  # type: ignore[attr-defined]
            return
        self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})

    def do_POST(self) -> None:  # noqa: N802
        if not self._request_allowed(mutation=True):
            return
        path = urlsplit(self.path).path
        if path.startswith(("/api/fan/", "/api/nidec-fan/")):
            self._proxy("POST", self.server.fan_url)  # type: ignore[attr-defined]
            return
        if path.startswith("/api/"):
            self._proxy("POST", self.server.pi_url)  # type: ignore[attr-defined]
            return
        if path.startswith("/cam"):
            self._proxy("POST", self.server.camera_url)  # type: ignore[attr-defined]
            return
        self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})

    def do_DELETE(self) -> None:  # noqa: N802
        if not self._request_allowed(mutation=True):
            return
        if urlsplit(self.path).path.startswith("/cam"):
            self._proxy("DELETE", self.server.camera_url)  # type: ignore[attr-defined]
            return
        self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})

    def do_PATCH(self) -> None:  # noqa: N802
        if not self._request_allowed(mutation=True):
            return
        if urlsplit(self.path).path.startswith("/cam"):
            self._proxy("PATCH", self.server.camera_url)  # type: ignore[attr-defined]
            return
        self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})

    def do_OPTIONS(self) -> None:  # noqa: N802
        if not self._request_allowed(mutation=True):
            return
        if urlsplit(self.path).path.startswith("/cam"):
            self.send_response(HTTPStatus.NO_CONTENT)
            origin = self.headers.get("Origin")
            allowed_origin = getattr(self.server, "expected_origin", None) or "*"
            self.send_header("Access-Control-Allow-Origin", origin if allowed_origin == "*" and origin else allowed_origin)
            self.send_header("Access-Control-Allow-Methods", "GET,POST,PATCH,DELETE,OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type,Accept,Idempotency-Key")
            self.end_headers()
            return
        self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})

    def _request_allowed(self, *, mutation: bool) -> bool:
        allowed_hosts = getattr(self.server, "allowed_hosts", None)
        if allowed_hosts:
            host = self.headers.get("Host", "").lower()
            if host not in allowed_hosts:
                self._json(HTTPStatus.MISDIRECTED_REQUEST, {"status": "error", "message": "invalid host"})
                return False

        origin = self.headers.get("Origin")
        expected_origin = getattr(self.server, "expected_origin", None)
        if origin and expected_origin and origin.rstrip("/") != expected_origin.rstrip("/"):
            self._json(HTTPStatus.FORBIDDEN, {"status": "error", "message": "invalid origin"})
            return False
        if mutation and origin and not expected_origin:
            # The local Oscar panel has no fixed public origin. Its browser
            # requests remain same-origin; reject accidental cross-origin writes.
            host = self.headers.get("Host", "")
            if origin not in {f"http://{host}", f"https://{host}"}:
                self._json(HTTPStatus.FORBIDDEN, {"status": "error", "message": "cross-origin request denied"})
                return False
        return True

    def _proxy(self, method: str, base_url: str) -> None:
        parts = urlsplit(self.path)
        camera_power = self._camera_contract_enabled() and method == "POST" and parts.path == "/api/camera/power"
        target = urlunsplit((urlsplit(base_url).scheme, urlsplit(base_url).netloc, parts.path, parts.query, ""))
        length = int(self.headers.get("Content-Length", "0"))
        if length > 1_048_576:
            self._json(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, {"status": "error", "message": "request too large"})
            return
        body = self.rfile.read(length) if length else None
        camera_enabled: bool | None = None
        if camera_power:
            try:
                payload = json.loads(body.decode("utf-8") if body else "{}")
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._json(
                    HTTPStatus.BAD_REQUEST,
                    {"status": "error", "error": "invalid_camera_request", "reason": "invalid_request", "message": "請求內容必須是有效 JSON"},
                )
                return
            if not isinstance(payload, dict) or not isinstance(payload.get("enabled"), bool):
                self._json(
                    HTTPStatus.BAD_REQUEST,
                    {"status": "error", "error": "invalid_camera_request", "reason": "invalid_request", "message": "enabled 必須是 JSON 布林值"},
                )
                return
            camera_enabled = payload["enabled"]
            camera_state = _camera_runtime_status()
            if camera_state.get("available") is not True:
                reason = str(camera_state.get("reason", "camera_unavailable"))
                self._json(
                    HTTPStatus.SERVICE_UNAVAILABLE,
                    {
                        "status": "error",
                        "error": reason,
                        "reason": reason,
                        "message": CAMERA_REASON_MESSAGES.get(reason, "相機服務目前無法使用"),
                    },
                )
                return
        request_headers = {}
        for header in ("Content-Type", "Accept", "User-Agent", "If-None-Match", "Idempotency-Key"):
            value = self.headers.get(header)
            if value:
                request_headers[header] = value
        request = Request(target, data=body, method=method, headers=request_headers)
        try:
            proxy_timeout = 25 if camera_power else 8
            with urlopen(request, timeout=proxy_timeout) as response:
                response_body = response.read()
                if self._camera_contract_enabled() and method == "GET" and parts.path == "/api/status":
                    response_body = self._camera_status_response(response_body)
                self._bytes(
                    HTTPStatus(response.status),
                    response.headers.get("Content-Type", "application/octet-stream"),
                    response_body,
                    location=response.headers.get("Location"),
                    request_id=response.headers.get("X-Request-ID"),
                )
        except HTTPError as exc:
            error_body = exc.read()
            request_id = exc.headers.get("X-Request-ID")
            if camera_power and camera_enabled is not None:
                self._camera_power_error(camera_enabled, error_body, request_id)
                return
            self._bytes(
                HTTPStatus(exc.code),
                exc.headers.get("Content-Type", "application/json; charset=utf-8"),
                error_body,
                location=exc.headers.get("Location"),
                request_id=request_id,
            )
        except (OSError, URLError, TimeoutError) as exc:
            if camera_power:
                payload = {
                    "status": "error",
                    "error": "camera_request_outcome_unknown",
                    "reason": "camera_request_outcome_unknown",
                    "message": "相機操作連線中斷，結果尚未確認；請先重新讀取相機狀態。",
                    "request_id": self.headers.get("Idempotency-Key"),
                    "outcome_unknown": True,
                }
                self._json(HTTPStatus.BAD_GATEWAY, payload)
                return
            if method == "GET" and urlsplit(self.path).path.startswith("/cam"):
                self._camera_unavailable()
                return
            payload = {
                "status": "error",
                "error": type(exc).__name__,
                "message": f"無法透過 Tailscale 連到 Lyra: {exc}",
            }
            if method in {"POST", "PATCH", "DELETE"}:
                payload.update(
                    {
                        "request_id": self.headers.get("Idempotency-Key"),
                        "outcome_unknown": True,
                        "recovery": "read current state before retrying; reuse the same Idempotency-Key",
                    }
                )
            self._json(HTTPStatus.BAD_GATEWAY, payload)

    def _proxy_event_stream(self, base_url: str) -> None:
        """Pipe SSE bytes immediately; buffering until EOF would freeze the UI."""
        parts = urlsplit(self.path)
        target = urlunsplit((urlsplit(base_url).scheme, urlsplit(base_url).netloc, "/stream", parts.query, ""))
        request = Request(target, method="GET", headers={"Accept": "text/event-stream"})
        headers_sent = False
        try:
            with urlopen(request, timeout=15) as response:
                content_type = response.headers.get("Content-Type", "application/octet-stream")
                if "text/event-stream" not in content_type.lower():
                    self._bytes(HTTPStatus(response.status), content_type, response.read())
                    return
                self.send_response(HTTPStatus(response.status))
                self.send_header("Content-Type", content_type)
                self.send_header("Cache-Control", "no-cache, no-transform")
                self.send_header("Connection", "close")
                self.send_header("X-Accel-Buffering", "no")
                self.end_headers()
                headers_sent = True
                while True:
                    chunk = response.read1(4096)
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError, URLError):
            if headers_sent:
                return
            self._json(
                HTTPStatus.BAD_GATEWAY,
                {"status": "error", "message": "IMU 即時串流暫時無法連線"},
            )

    def _camera_unavailable(self) -> None:
        body = """<!doctype html>
<html lang="zh-Hant">
  <head><meta charset="utf-8"><title>Camera unavailable</title></head>
  <body data-camera-proxy-error="true">
    即時串流暫時無法連線，控制頁面會自動重試。
  </body>
</html>
""".encode("utf-8")
        self._bytes(HTTPStatus.BAD_GATEWAY, "text/html; charset=utf-8", body)

    def _bytes(
        self,
        status: HTTPStatus,
        content_type: str,
        body: bytes,
        *,
        location: str | None = None,
        request_id: str | None = None,
    ) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if location:
            self.send_header("Location", location)
        if request_id:
            self.send_header("X-Request-ID", request_id)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, status: HTTPStatus, payload: object) -> None:
        self._bytes(status, "application/json; charset=utf-8", json.dumps(payload, ensure_ascii=False).encode("utf-8"))

    def log_message(self, format: str, *args: object) -> None:
        sys.stderr.write(f"[pan-tilt-gimbal-panel] {format % args}\n")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8787)
    parser.add_argument("--pi-url", default="http://100.99.30.38:8765")
    parser.add_argument("--fan-url", default="http://100.99.30.38:8766")
    parser.add_argument("--camera-url", default="http://100.99.30.38:8889")
    parser.add_argument("--imu-url", default="http://127.0.0.1:8767")
    parser.add_argument("--component", choices=("local-panel", "tailnet-panel"), default=os.environ.get("GIMBAL_PANEL_COMPONENT", "local-panel"))
    parser.add_argument("--expected-origin", default=None)
    parser.add_argument("--expected-host", action="append", default=[])
    args = parser.parse_args()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.pi_url = args.pi_url.rstrip("/")  # type: ignore[attr-defined]
    server.fan_url = args.fan_url.rstrip("/")  # type: ignore[attr-defined]
    server.camera_url = args.camera_url.rstrip("/")  # type: ignore[attr-defined]
    server.imu_url = args.imu_url.rstrip("/")  # type: ignore[attr-defined]
    server.camera_contract_enabled = args.component == "tailnet-panel"  # type: ignore[attr-defined]
    server.expected_origin = args.expected_origin  # type: ignore[attr-defined]
    server.allowed_hosts = {value.lower() for value in args.expected_host}  # type: ignore[attr-defined]
    server.runtime_identity = _runtime_identity(args.component)  # type: ignore[attr-defined]
    print(
        f"gimbal panel: http://{args.host}:{args.port} -> {server.pi_url}; fan {server.fan_url}; camera {server.camera_url}; imu {server.imu_url} "
        f"runtime={json.dumps(server.runtime_identity, sort_keys=True, separators=(',', ':'))}",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        return 0
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
