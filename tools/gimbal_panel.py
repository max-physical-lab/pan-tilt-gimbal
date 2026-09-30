#!/usr/bin/env python3
"""Shared gimbal panel server for Oscar preview and Lyra tailnet hosting."""

from __future__ import annotations

import argparse
from datetime import datetime
import hashlib
import json
import os
import queue
import stat
import struct
import re
import shutil
import subprocess
import sys
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, parse_qsl, urlencode, urlsplit, urlunsplit
from urllib.request import Request, urlopen


ROOT = Path(__file__).absolute().parents[1]
SOURCE_ROOT = ROOT / "src"
sys.path.insert(0, str(SOURCE_ROOT))
from gimbalctl.release_identity import runtime_release_identity  # noqa: E402
from gimbalctl.telemetry import TelemetryHistory  # noqa: E402
from gimbalctl.telemetry.collector import TelemetryCollector  # noqa: E402
from gimbalctl.telemetry.imu_sse import resolve_imu_stream_url  # noqa: E402

HTML_PATH = ROOT / "web" / "gimbal_panel.html"
HTML = HTML_PATH.read_bytes()
STATIC_ASSET_SPECS = {
    "/assets/panel.css": (ROOT / "web" / "assets" / "panel.css", "text/css; charset=utf-8"),
    "/assets/js/app.js": (ROOT / "web" / "assets" / "js" / "app.js", "text/javascript; charset=utf-8"),
    "/assets/js/api-client.mjs": (ROOT / "web" / "assets" / "js" / "api-client.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/camera-panel.mjs": (ROOT / "web" / "assets" / "js" / "camera-panel.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/display-mirror.mjs": (ROOT / "web" / "assets" / "js" / "display-mirror.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/fan-panel.mjs": (ROOT / "web" / "assets" / "js" / "fan-panel.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/motor/model.mjs": (ROOT / "web" / "assets" / "js" / "motor" / "model.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/motor/panel.mjs": (ROOT / "web" / "assets" / "js" / "motor" / "panel.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/motor/speed-control.mjs": (ROOT / "web" / "assets" / "js" / "motor" / "speed-control.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/readiness.mjs": (ROOT / "web" / "assets" / "js" / "readiness.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/system-panel.mjs": (ROOT / "web" / "assets" / "js" / "system-panel.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/telemetry/imu-panel.mjs": (ROOT / "web" / "assets" / "js" / "telemetry" / "imu-panel.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/telemetry/scale.mjs": (ROOT / "web" / "assets" / "js" / "telemetry" / "scale.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/telemetry/timeline.mjs": (ROOT / "web" / "assets" / "js" / "telemetry" / "timeline.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/telemetry/timeline-renderer.mjs": (ROOT / "web" / "assets" / "js" / "telemetry" / "timeline-renderer.mjs", "text/javascript; charset=utf-8"),
    "/assets/js/telemetry/imu-readout.mjs": (ROOT / "web" / "assets" / "js" / "telemetry" / "imu-readout.mjs", "text/javascript; charset=utf-8"),
}
STATIC_ASSETS = {
    url_path: (file_path, content_type, file_path.read_bytes())
    for url_path, (file_path, content_type) in STATIC_ASSET_SPECS.items()
}
RELEASE_IDENTITY_PATH = SOURCE_ROOT / "gimbalctl" / "release_identity.py"
PACKAGE_INIT_PATH = SOURCE_ROOT / "gimbalctl" / "__init__.py"
TAILNET_DEPLOYMENT_HELPER_PATH = ROOT / "tools" / "gimbal_tailnet_panel_deploy.py"
DISPLAY_STATUS_PATH = Path("/run/pan-tilt-gimbal-tft-display/status.json")
DISPLAY_FRAME_PATH = Path("/run/pan-tilt-gimbal-tft-display/frame.png")
DISPLAY_FRAME_MAX_AGE_SECONDS = 5.0
DISPLAY_FRAME_MAX_BYTES = 512 * 1024
DISPLAY_MIRROR_READ_ATTEMPTS = 3
DISPLAY_MIRROR_RETRY_DELAY_SECONDS = 0.002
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
    artifacts.extend(file_path for file_path, _content_type, _content in STATIC_ASSETS.values())
    artifacts.extend(TELEMETRY_RUNTIME_PATHS)
    if component == "tailnet-panel":
        artifacts.append(TAILNET_DEPLOYMENT_HELPER_PATH)
    loaded_artifacts = {HTML_PATH: HTML}
    loaded_artifacts.update({path: content for path, _content_type, content in STATIC_ASSETS.values()})
    loaded_artifacts.update({path: path.read_bytes() for path in TELEMETRY_RUNTIME_PATHS})
    return runtime_release_identity(
        Path(__file__),
        component=component,
        artifact_paths=artifacts,
        loaded_artifacts=loaded_artifacts,
    )


def _merge_stream_query(configured_query: str, request_query: str) -> str:
    """Keep configured endpoint parameters authoritative and add non-conflicting request options."""
    configured_pairs = parse_qsl(configured_query, keep_blank_values=True)
    configured_keys = {key for key, _value in configured_pairs}
    request_pairs = [
        (key, value) for key, value in parse_qsl(request_query, keep_blank_values=True)
        if key not in configured_keys
    ]
    return urlencode([*configured_pairs, *request_pairs])


def _safe_endpoint_label(value: str) -> str:
    """Return an endpoint label without userinfo or query credentials."""
    parts = urlsplit(value)
    hostname = parts.hostname or ""
    if ":" in hostname:
        hostname = f"[{hostname}]"
    try:
        port = f":{parts.port}" if parts.port is not None else ""
    except ValueError:
        port = ""
    return urlunsplit((parts.scheme, f"{hostname}{port}", parts.path, "", ""))


TELEMETRY_RUNTIME_PATHS = (
    SOURCE_ROOT / "gimbalctl" / "telemetry" / "__init__.py",
    SOURCE_ROOT / "gimbalctl" / "telemetry" / "history.py",
    SOURCE_ROOT / "gimbalctl" / "telemetry" / "collector.py",
    SOURCE_ROOT / "gimbalctl" / "telemetry" / "imu_sse.py",
)


def _read_regular_file(path: Path, maximum_bytes: int) -> bytes:
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    descriptor = os.open(path, flags)
    try:
        info = os.fstat(descriptor)
        if not stat.S_ISREG(info.st_mode) or info.st_size < 1 or info.st_size > maximum_bytes:
            raise ValueError("file is not a bounded regular file")
        chunks = bytearray()
        while len(chunks) <= maximum_bytes:
            chunk = os.read(descriptor, min(65536, maximum_bytes + 1 - len(chunks)))
            if not chunk:
                break
            chunks.extend(chunk)
        if len(chunks) != info.st_size or len(chunks) > maximum_bytes:
            raise ValueError("file changed while being read")
        return bytes(chunks)
    finally:
        os.close(descriptor)


def load_display_mirror(
    status_path: Path,
    frame_path: Path,
    *,
    now_monotonic_ns: int | None = None,
) -> tuple[bytes, dict[str, str]]:
    """Read a matching, recent renderer-output preview without TFT device access."""
    for attempt in range(DISPLAY_MIRROR_READ_ATTEMPTS):
        try:
            status = json.loads(_read_regular_file(status_path, 256 * 1024))
            display = status.get("display") if isinstance(status, dict) else None
            mirror = display.get("mirror") if isinstance(display, dict) else None
            sequence = mirror.get("sequence") if isinstance(mirror, dict) else None
            expected_hash = mirror.get("sha256") if isinstance(mirror, dict) else None
            rendered_at = mirror.get("rendered_at") if isinstance(mirror, dict) else None
            heartbeat_at = mirror.get("heartbeat_at") if isinstance(mirror, dict) else None
            source = mirror.get("source") if isinstance(mirror, dict) else None
            if (
                not isinstance(display, dict)
                or display.get("state") != "rendered"
                or (display.get("width"), display.get("height")) != (240, 320)
                or not isinstance(sequence, int)
                or sequence < 1
                or not isinstance(expected_hash, str)
                or len(expected_hash) != 64
                or not isinstance(rendered_at, str)
                or not isinstance(heartbeat_at, str)
                or source != "renderer-output"
            ):
                raise ValueError("TFT mirror metadata is unavailable")
            frame_timestamp = datetime.fromisoformat(rendered_at)
            heartbeat_timestamp = datetime.fromisoformat(heartbeat_at)
            if frame_timestamp.tzinfo is None or heartbeat_timestamp.tzinfo is None:
                raise ValueError("TFT mirror timestamp has no timezone")
            image = _read_regular_file(frame_path, DISPLAY_FRAME_MAX_BYTES)
            if (
                len(image) < 24
                or not image.startswith(b"\x89PNG\r\n\x1a\n")
                or image[12:16] != b"IHDR"
                or struct.unpack(">II", image[16:24]) != (240, 320)
                or hashlib.sha256(image).hexdigest() != expected_hash
            ):
                if attempt + 1 < DISPLAY_MIRROR_READ_ATTEMPTS:
                    time.sleep(DISPLAY_MIRROR_RETRY_DELAY_SECONDS)
                continue
            confirmed = json.loads(_read_regular_file(status_path, 256 * 1024))
            confirmed_display = confirmed.get("display") if isinstance(confirmed, dict) else None
            confirmed_mirror = confirmed_display.get("mirror") if isinstance(confirmed_display, dict) else None
            confirmed_rendered_at = confirmed_mirror.get("rendered_at") if isinstance(confirmed_mirror, dict) else None
            confirmed_heartbeat_at = confirmed_mirror.get("heartbeat_at") if isinstance(confirmed_mirror, dict) else None
            confirmed_runtime = confirmed.get("runtime_release") if isinstance(confirmed, dict) else None
            confirmed_release_id = confirmed_runtime.get("release_id") if isinstance(confirmed_runtime, dict) else None
            initial_runtime = status.get("runtime_release") if isinstance(status, dict) else None
            initial_release_id = initial_runtime.get("release_id") if isinstance(initial_runtime, dict) else None
            if isinstance(confirmed_rendered_at, str) and isinstance(confirmed_heartbeat_at, str):
                confirmed_frame_time = datetime.fromisoformat(confirmed_rendered_at)
                confirmed_heartbeat_time = datetime.fromisoformat(confirmed_heartbeat_at)
                if confirmed_frame_time.tzinfo is None or confirmed_heartbeat_time.tzinfo is None:
                    raise ValueError("TFT mirror timestamp has no timezone")
            else:
                if attempt + 1 < DISPLAY_MIRROR_READ_ATTEMPTS:
                    time.sleep(DISPLAY_MIRROR_RETRY_DELAY_SECONDS)
                continue
            if (
                isinstance(confirmed_mirror, dict)
                and confirmed_mirror.get("sequence") == sequence
                and confirmed_mirror.get("sha256") == expected_hash
                and confirmed_mirror.get("source") == source
                and confirmed_release_id == initial_release_id
                and _display_mirror_is_fresh(confirmed_mirror, now_monotonic_ns=now_monotonic_ns)
            ):
                return image, {
                    "sequence": str(sequence),
                    "rendered_at": confirmed_rendered_at,
                    "heartbeat_at": confirmed_heartbeat_at,
                    "sha256": expected_hash,
                    "source": source,
                    "release_id": confirmed_release_id if isinstance(confirmed_release_id, str) else "unknown",
                }
            if attempt + 1 < DISPLAY_MIRROR_READ_ATTEMPTS:
                time.sleep(DISPLAY_MIRROR_RETRY_DELAY_SECONDS)
        except (OSError, ValueError, TypeError, json.JSONDecodeError):
            break
    raise RuntimeError("螢幕影像尚未就緒或同步中")


def _display_mirror_is_fresh(
    mirror: dict[str, object], *, now_monotonic_ns: int | None = None
) -> bool:
    heartbeat_monotonic_ns = mirror.get("heartbeat_monotonic_ns")
    if type(heartbeat_monotonic_ns) is not int or heartbeat_monotonic_ns < 0:
        return False
    current = time.monotonic_ns() if now_monotonic_ns is None else now_monotonic_ns
    age_ns = current - heartbeat_monotonic_ns
    return 0 <= age_ns <= int(DISPLAY_FRAME_MAX_AGE_SECONDS * 1_000_000_000)


def _if_none_match_matches(header: str, etag: str) -> bool:
    """Apply RFC weak comparison semantics for GET's If-None-Match header."""
    for value in header.split(","):
        candidate = value.strip()
        if candidate == "*":
            return True
        if candidate.startswith("W/"):
            candidate = candidate[2:].strip()
        if candidate == etag:
            return True
    return False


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
        if path in STATIC_ASSETS:
            _asset_path, content_type, content = STATIC_ASSETS[path]
            self._bytes(HTTPStatus.OK, content_type, content)
            return
        if path == "/api/diagnostics/local-release":
            identity = getattr(self.server, "runtime_identity", None)
            if identity is None:
                identity = _runtime_identity("local-panel")
            self._json(HTTPStatus.OK, {"status": "ok", "release": identity})
            return
        if path == "/api/telemetry/history":
            history = getattr(self.server, "telemetry_history", None)
            if not isinstance(history, TelemetryHistory):
                self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "unavailable", "message": "共享歷史服務尚未就緒"})
                return
            query = parse_qs(urlsplit(self.path).query)
            try:
                window = int(query.get("window", ["60"])[0])
                limit = int(query.get("limit", ["900"])[0])
                self._json(HTTPStatus.OK, history.query(window_seconds=window, limit=limit))
            except (TypeError, ValueError) as error:
                self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(error)})
            return
        if path == "/api/telemetry/stream":
            self._telemetry_event_stream()
            return
        if path == "/api/display/frame":
            try:
                image, metadata = load_display_mirror(
                    getattr(self.server, "display_status_path", DISPLAY_STATUS_PATH),
                    getattr(self.server, "display_frame_path", DISPLAY_FRAME_PATH),
                )
            except (OSError, RuntimeError, TimeoutError, ValueError, json.JSONDecodeError) as error:
                message = str(error) if isinstance(error, RuntimeError) else "螢幕影像暫時無法讀取"
                self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "unavailable", "message": message})
                return
            etag = f'"{metadata["sha256"]}"'
            if _if_none_match_matches(self.headers.get("If-None-Match", ""), etag):
                self.send_response(HTTPStatus.NOT_MODIFIED)
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("ETag", etag)
                self.send_header("X-Display-Sequence", metadata["sequence"])
                self.send_header("X-Display-Rendered-At", metadata["rendered_at"])
                self.send_header("X-Display-Heartbeat-At", metadata["heartbeat_at"])
                self.send_header("X-Display-Source", metadata["source"])
                self.send_header("X-Display-Release-ID", metadata["release_id"])
                self.end_headers()
                return
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "image/png")
            self.send_header("Content-Length", str(len(image)))
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            self.send_header("ETag", etag)
            self.send_header("X-Display-Sequence", metadata["sequence"])
            self.send_header("X-Display-Rendered-At", metadata["rendered_at"])
            self.send_header("X-Display-Heartbeat-At", metadata["heartbeat_at"])
            self.send_header("X-Display-Source", metadata["source"])
            self.send_header("X-Display-Release-ID", metadata["release_id"])
            self.end_headers()
            self.wfile.write(image)
            return
        if path == "/api/imu/stream":
            self._proxy_event_stream(self.server.imu_stream_url)  # type: ignore[attr-defined]
            return
        if path.startswith("/api/fan/"):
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
        if path.startswith("/api/display/"):
            self.send_response(HTTPStatus.METHOD_NOT_ALLOWED)
            self.send_header("Allow", "GET")
            self.send_header("Connection", "close")
            self.send_header("Content-Length", "0")
            self.end_headers()
            self.close_connection = True
            return
        if path.startswith("/api/fan/"):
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
            if camera_enabled and camera_state.get("available") is not True:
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

    def _proxy_event_stream(self, stream_url: str) -> None:
        """Pipe SSE bytes immediately; buffering until EOF would freeze the UI."""
        endpoint = urlsplit(stream_url)
        request_parts = urlsplit(self.path)
        query = _merge_stream_query(endpoint.query, request_parts.query)
        target = urlunsplit((endpoint.scheme, endpoint.netloc, endpoint.path or "/stream", query, ""))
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

    def _telemetry_event_stream(self) -> None:
        history = getattr(self.server, "telemetry_history", None)
        if not isinstance(history, TelemetryHistory):
            self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "unavailable", "message": "共享歷史服務尚未就緒"})
            return
        query = parse_qs(urlsplit(self.path).query)
        try:
            cursor = max(0, int(query.get("after", ["0"])[0]))
            expected_session = query.get("session", [""])[0]
            last_event_id = self.headers.get("Last-Event-ID", "").strip()
            session_changed = bool(expected_session and expected_session != history.session_id)
            if last_event_id:
                if ":" in last_event_id:
                    last_session, last_cursor = last_event_id.rsplit(":", 1)
                    session_changed = session_changed or last_session != history.session_id
                    if last_session == history.session_id:
                        cursor = max(cursor, int(last_cursor))
                else:
                    # Accept numeric IDs from clients predating session-bound cursors.
                    cursor = max(cursor, int(last_event_id))
                    session_changed = True
            elif not expected_session and cursor > 0:
                session_changed = True
            subscriber, replay_lost = history.subscribe(cursor)
            replay_lost = replay_lost or session_changed
        except (RuntimeError, ValueError):
            self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "unavailable", "message": "即時資料訂閱已滿，請稍後重試"})
            return
        try:
            self.close_connection = True
            self.connection.settimeout(20)
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache, no-transform")
            self.send_header("Connection", "close")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()
            if replay_lost:
                reason = "service_session_changed" if session_changed else "replay_window_expired"
                payload = json.dumps({"reason": reason}, separators=(",", ":")).encode("ascii")
                self.wfile.write(b"event: reset\ndata: " + payload + b"\n\n")
                self.wfile.flush()
                return
            self.wfile.write(b": connected\n\n")
            self.wfile.flush()
            while True:
                try:
                    event = subscriber.get(timeout=15)
                except queue.Empty:
                    self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
                    continue
                dropped = getattr(subscriber, "dropped_events", 0)
                if dropped:
                    subscriber.dropped_events = 0  # type: ignore[attr-defined]
                    self.wfile.write(b"event: reset\ndata: {\"reason\":\"subscriber_queue_overflow\"}\n\n")
                payload = json.dumps(event, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
                self.wfile.write(f"id: {event['session_id']}:{event['cursor']}\n".encode("ascii"))
                self.wfile.write(b"data: " + payload + b"\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
            return
        finally:
            history.unsubscribe(subscriber)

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
    parser.add_argument(
        "--imu-url",
        default="http://127.0.0.1:8767",
        help="IMU observer origin or explicit SSE endpoint (defaults to the loopback observer on port 8767)",
    )
    parser.add_argument("--component", choices=("local-panel", "tailnet-panel"), default=os.environ.get("GIMBAL_PANEL_COMPONENT", "local-panel"))
    parser.add_argument("--expected-origin", default=None)
    parser.add_argument("--expected-host", action="append", default=[])
    args = parser.parse_args()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.pi_url = args.pi_url.rstrip("/")  # type: ignore[attr-defined]
    server.fan_url = args.fan_url.rstrip("/")  # type: ignore[attr-defined]
    server.camera_url = args.camera_url.rstrip("/")  # type: ignore[attr-defined]
    server.imu_stream_url = resolve_imu_stream_url(args.imu_url)  # type: ignore[attr-defined]
    server.display_status_path = DISPLAY_STATUS_PATH  # type: ignore[attr-defined]
    server.display_frame_path = DISPLAY_FRAME_PATH  # type: ignore[attr-defined]
    server.camera_contract_enabled = args.component == "tailnet-panel"  # type: ignore[attr-defined]
    server.expected_origin = args.expected_origin  # type: ignore[attr-defined]
    server.allowed_hosts = {value.lower() for value in args.expected_host}  # type: ignore[attr-defined]
    server.runtime_identity = _runtime_identity(args.component)  # type: ignore[attr-defined]
    telemetry_history = TelemetryHistory()
    telemetry_collector = TelemetryCollector(
        telemetry_history,
        imu_url=server.imu_stream_url,
        api_url=server.pi_url,
    )
    server.telemetry_history = telemetry_history  # type: ignore[attr-defined]
    telemetry_collector.start()
    print(
        f"gimbal panel: http://{args.host}:{args.port} -> {server.pi_url}; fan {server.fan_url}; camera {server.camera_url}; "
        f"imu {_safe_endpoint_label(server.imu_stream_url)} "
        f"runtime={json.dumps(server.runtime_identity, sort_keys=True, separators=(',', ':'))}",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        return 0
    finally:
        if not telemetry_collector.close():
            print("gimbal panel: telemetry collector did not stop cleanly", file=sys.stderr, flush=True)
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
