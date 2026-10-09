#!/usr/bin/env python3
"""Shared gimbal panel server for Oscar preview and Lyra tailnet hosting."""

from __future__ import annotations

import argparse
from datetime import datetime
import functools
import gzip
import hashlib
import http.client
import io
import json
import os
import re
import shutil
import subprocess
import stat
import struct
import sys
import threading
import time
import ipaddress
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit, urlunsplit
from urllib.request import Request, urlopen


ROOT = Path(__file__).absolute().parents[1]
SOURCE_ROOT = ROOT / "src"
sys.path.insert(0, str(SOURCE_ROOT))
from gimbalctl.panel.imu_stream import resolve_imu_stream_url  # noqa: E402
from gimbalctl.panel.v2_assets import load_v2_assets  # noqa: E402
from gimbalctl.service.release_identity import runtime_release_identity  # noqa: E402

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
DISPLAY_MIRROR_PATH = ROOT / "web" / "gimbal_display_mirror.mjs"
DISPLAY_MIRROR = DISPLAY_MIRROR_PATH.read_bytes()
V2_ASSETS = load_v2_assets()
RELEASE_IDENTITY_PATH = SOURCE_ROOT / "gimbalctl" / "service" / "release_identity.py"
IMU_STREAM_PATH = SOURCE_ROOT / "gimbalctl" / "panel" / "imu_stream.py"
PANEL_V2_PATH = SOURCE_ROOT / "gimbalctl" / "panel" / "v2_assets.py"
PACKAGE_INIT_PATH = SOURCE_ROOT / "gimbalctl" / "__init__.py"
DISPLAY_STATUS_PATH = Path("/run/pan-tilt-gimbal-tft-display/status.json")
DISPLAY_FRAME_PATH = Path("/run/pan-tilt-gimbal-tft-display/frame.png")
DISPLAY_FRAME_MAX_AGE_SECONDS = 5.0
DISPLAY_FRAME_MAX_BYTES = 512 * 1024
DISPLAY_STATUS_MAX_BYTES = 256 * 1024
DISPLAY_MIRROR_READ_ATTEMPTS = 3
DISPLAY_MIRROR_RETRY_DELAY_SECONDS = 0.002
TAILNET_DEPLOYMENT_HELPER_PATH = ROOT / "tools" / "release" / "deploy_tailnet_panel.py"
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


# /api/status is polled every 0.7 s, and the full camera readiness check forks
# mediamtx, tailscale and systemctl (about 95 ms, with 1 s stalls on a loaded Pi).
# Camera readiness changes on human timescales, so share one result between polls.
CAMERA_STATUS_CACHE_SECONDS = 3.0
_camera_status_cache: tuple[float, dict[str, object]] | None = None
_camera_status_lock = threading.Lock()


def _camera_runtime_status_cached() -> dict[str, object]:
    global _camera_status_cache
    with _camera_status_lock:
        now = time.monotonic()
        if _camera_status_cache is not None and now - _camera_status_cache[0] < CAMERA_STATUS_CACHE_SECONDS:
            return dict(_camera_status_cache[1])
        status = _camera_runtime_status()
        _camera_status_cache = (time.monotonic(), status)
        return dict(status)


def _invalidate_camera_status_cache() -> None:
    global _camera_status_cache
    with _camera_status_lock:
        _camera_status_cache = None


def _runtime_identity(component: str) -> dict[str, object]:
    artifacts = [RELEASE_IDENTITY_PATH, PACKAGE_INIT_PATH, IMU_STREAM_PATH, PANEL_V2_PATH]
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
            DISPLAY_MIRROR_PATH: DISPLAY_MIRROR,
            **{asset.path: asset.body for asset in V2_ASSETS.values()},
        },
    )



# Point-to-point Ethernet between the operator Mac (192.168.77.1) and Lyra (192.168.77.2).
DIRECT_CABLE_NETWORK = ipaddress.ip_network("192.168.77.0/29")
# Plain-HTTP listener bound to Lyra's cable address only (see gimbal-direct-panel.socket).
DIRECT_CABLE_HOST = "192.168.77.2:8788"


def classify_link(forwarded_for: str, peer: str, self_hosts: set[str], host: str = "") -> dict[str, str]:
    """Say how this browser reached the panel.

    Tailscale Serve reports the originating tailnet address in X-Forwarded-For.
    The direct-cable proxy runs on Lyra itself, so its clients arrive as Lyra's
    own tailnet address instead of the operator Mac's; a Mac that routes Lyra's
    tailnet address over the cable arrives as its cable address.
    """

    client = forwarded_for.split(",")[0].strip()
    if host.lower() == DIRECT_CABLE_HOST:
        return {"path": "cable", "client": client or peer}
    if client and client in self_hosts:
        return {"path": "cable", "client": client}
    try:
        address = ipaddress.ip_address(client) if client else None
    except ValueError:
        address = None
    if address is not None and address in DIRECT_CABLE_NETWORK:
        return {"path": "cable", "client": client}
    if address is not None and address in ipaddress.ip_network("100.64.0.0/10"):
        return {"path": "tailnet", "client": client}
    if not client and peer in ("127.0.0.1", "::1"):
        return {"path": "local", "client": peer}
    return {"path": "unknown", "client": client or peer}


class DisplayMirrorUnavailable(RuntimeError):
    """The renderer preview cannot be served; ``reason`` tells the UI why."""

    def __init__(self, reason: str, message: str = "螢幕影像尚未就緒或同步中") -> None:
        super().__init__(message)
        self.reason = reason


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


def _display_mirror_fields(status: object) -> dict[str, object]:
    display = status.get("display") if isinstance(status, dict) else None
    mirror = display.get("mirror") if isinstance(display, dict) else None
    runtime = status.get("runtime_release") if isinstance(status, dict) else None
    if not isinstance(display, dict) or not isinstance(mirror, dict):
        raise ValueError("TFT mirror metadata is unavailable")
    sequence = mirror.get("sequence")
    digest = mirror.get("sha256")
    rendered_at = mirror.get("rendered_at")
    heartbeat_at = mirror.get("heartbeat_at")
    if (
        display.get("state") != "rendered"
        or (display.get("width"), display.get("height")) != (240, 320)
        or type(sequence) is not int
        or sequence < 1
        or not isinstance(digest, str)
        or re.fullmatch(r"[0-9a-f]{64}", digest) is None
        or not isinstance(rendered_at, str)
        or not isinstance(heartbeat_at, str)
        or mirror.get("source") != "renderer-output"
    ):
        raise ValueError("TFT mirror metadata is unavailable")
    for stamp in (rendered_at, heartbeat_at):
        if datetime.fromisoformat(stamp).tzinfo is None:
            raise ValueError("TFT mirror timestamp has no timezone")
    release_id = runtime.get("release_id") if isinstance(runtime, dict) else None
    return {
        "sequence": sequence,
        "sha256": digest,
        "rendered_at": rendered_at,
        "heartbeat_at": heartbeat_at,
        "source": "renderer-output",
        "release_id": release_id if isinstance(release_id, str) else "unknown",
        "heartbeat_monotonic_ns": mirror.get("heartbeat_monotonic_ns"),
    }


def _display_mirror_is_fresh(heartbeat_monotonic_ns: object, *, now_monotonic_ns: int | None = None) -> bool:
    if type(heartbeat_monotonic_ns) is not int or heartbeat_monotonic_ns < 0:
        return False
    current = time.monotonic_ns() if now_monotonic_ns is None else now_monotonic_ns
    return 0 <= current - heartbeat_monotonic_ns <= int(DISPLAY_FRAME_MAX_AGE_SECONDS * 1_000_000_000)


def load_display_mirror(
    status_path: Path,
    frame_path: Path,
    *,
    now_monotonic_ns: int | None = None,
) -> tuple[bytes, dict[str, str]]:
    """Read a matching, recent renderer-output preview without TFT device access.

    The renderer replaces frame and status separately, so a frame is accepted
    only when the digest, sequence and release identity agree before and after
    the image read. Brief skew is retried; anything else maps to a stable reason.
    """
    reason = "not_ready"
    for attempt in range(DISPLAY_MIRROR_READ_ATTEMPTS):
        try:
            initial = _display_mirror_fields(json.loads(_read_regular_file(status_path, DISPLAY_STATUS_MAX_BYTES)))
            image = _read_regular_file(frame_path, DISPLAY_FRAME_MAX_BYTES)
            if (
                len(image) < 24
                or not image.startswith(b"\x89PNG\r\n\x1a\n")
                or image[12:16] != b"IHDR"
                or struct.unpack(">II", image[16:24]) != (240, 320)
                or hashlib.sha256(image).hexdigest() != initial["sha256"]
            ):
                reason = "syncing"
            else:
                confirmed = _display_mirror_fields(json.loads(_read_regular_file(status_path, DISPLAY_STATUS_MAX_BYTES)))
                if any(confirmed[key] != initial[key] for key in ("sequence", "sha256", "source", "release_id")):
                    reason = "syncing"
                elif not _display_mirror_is_fresh(
                    confirmed["heartbeat_monotonic_ns"], now_monotonic_ns=now_monotonic_ns
                ):
                    raise DisplayMirrorUnavailable("stale", "螢幕影像已過期，渲染程式可能已停止")
                else:
                    return image, {
                        "sequence": str(confirmed["sequence"]),
                        "rendered_at": str(confirmed["rendered_at"]),
                        "heartbeat_at": str(confirmed["heartbeat_at"]),
                        "sha256": str(confirmed["sha256"]),
                        "source": str(confirmed["source"]),
                        "release_id": str(confirmed["release_id"]),
                    }
        except (ValueError, TypeError, json.JSONDecodeError):
            raise DisplayMirrorUnavailable("invalid") from None
        except OSError:
            raise DisplayMirrorUnavailable("not_ready") from None
        if attempt + 1 < DISPLAY_MIRROR_READ_ATTEMPTS:
            time.sleep(DISPLAY_MIRROR_RETRY_DELAY_SECONDS)
    raise DisplayMirrorUnavailable(reason)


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


def _merge_stream_query(configured_query: str, request_query: str) -> str:
    """Preserve configured query bytes exactly; otherwise forward browser options unchanged."""
    return configured_query or request_query


def _safe_endpoint_label(value: str) -> str:
    """Return an endpoint authority without userinfo, path, or query credentials."""
    parts = urlsplit(value)
    hostname = parts.hostname or ""
    if ":" in hostname:
        hostname = f"[{hostname}]"
    try:
        port = f":{parts.port}" if parts.port is not None else ""
    except ValueError:
        port = ""
    return urlunsplit((parts.scheme, f"{hostname}{port}", "", "", ""))


COMPRESSIBLE_TYPES = ("text/", "application/json", "application/javascript", "image/svg+xml")
UPSTREAM_IDLE_SECONDS = 20.0


@functools.lru_cache(maxsize=64)
def _gzip_bytes(body: bytes) -> bytes:
    """Compressed static assets are computed once; level 1 keeps live JSON cheap."""

    return gzip.compress(body, compresslevel=1, mtime=0)


class UpstreamPool:
    """Keep-alive connections to the Pi services, one set per proxy thread.

    ``urlopen`` opened a new TCP connection for every proxied request. A kept
    connection is dropped after ``UPSTREAM_IDLE_SECONDS`` (the API closes idle
    ones after 60 s). Only a GET may be retried on a stale connection; a POST
    whose outcome is unknown must reach the caller as an error.
    """

    def __init__(self, clock=time.monotonic) -> None:
        self._local = threading.local()
        self._clock = clock

    def request(self, method: str, target: str, body: bytes | None, headers: dict[str, str], timeout: float):
        parts = urlsplit(target)
        key = (parts.scheme, parts.netloc)
        connections = self._local.__dict__.setdefault("connections", {})
        path = parts.path + (f"?{parts.query}" if parts.query else "")
        for attempt in (0, 1):
            entry = connections.pop(key, None)
            reused = False
            if entry is not None and self._clock() - entry[1] < UPSTREAM_IDLE_SECONDS:
                connection, reused = entry[0], True
            else:
                if entry is not None:
                    entry[0].close()
                factory = http.client.HTTPSConnection if parts.scheme == "https" else http.client.HTTPConnection
                connection = factory(parts.hostname, parts.port, timeout=timeout)
            try:
                connection.timeout = timeout
                if connection.sock is not None:
                    connection.sock.settimeout(timeout)
                connection.request(method, path, body=body, headers=headers)
                response = connection.getresponse()
                data = response.read()
            except (OSError, http.client.HTTPException) as exc:
                connection.close()
                if reused and method == "GET" and attempt == 0:
                    continue
                if isinstance(exc, http.client.HTTPException):
                    raise OSError(f"upstream protocol error: {exc}") from exc
                raise
            if response.will_close:
                connection.close()
            else:
                connections[key] = (connection, self._clock())
            return response.status, response.headers, data
        raise OSError("upstream request failed")  # pragma: no cover - loop always returns or raises


UPSTREAM = UpstreamPool()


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
        camera.update(_camera_runtime_status_cached())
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
            self._bytes(HTTPStatus.OK, "text/html; charset=utf-8", HTML, revalidate=True)
            return
        if path == "/gimbal_panel.css":
            self._bytes(HTTPStatus.OK, "text/css; charset=utf-8", STYLESHEET, revalidate=True)
            return
        if path == "/gimbal_pose_controls.mjs":
            self._bytes(HTTPStatus.OK, "text/javascript; charset=utf-8", POSE_CONTROLS, revalidate=True)
            return
        if path == "/gimbal_control_interlocks.mjs":
            self._bytes(HTTPStatus.OK, "text/javascript; charset=utf-8", CONTROL_INTERLOCKS, revalidate=True)
            return
        if path == "/gimbal_stop_requests.mjs":
            self._bytes(HTTPStatus.OK, "text/javascript; charset=utf-8", STOP_REQUESTS, revalidate=True)
            return
        if path == "/gimbal_control_api_client.mjs":
            self._bytes(HTTPStatus.OK, "text/javascript; charset=utf-8", API_CLIENT, revalidate=True)
            return
        if path == "/gimbal_telemetry_history.mjs":
            self._bytes(HTTPStatus.OK, "text/javascript; charset=utf-8", TELEMETRY_HISTORY, revalidate=True)
            return
        if path == "/gimbal_display_mirror.mjs":
            self._bytes(HTTPStatus.OK, "text/javascript; charset=utf-8", DISPLAY_MIRROR, revalidate=True)
            return
        if path in V2_ASSETS:
            self._bytes(HTTPStatus.OK, V2_ASSETS[path].content_type, V2_ASSETS[path].body, revalidate=True)
            return
        if path == "/api/display/frame":
            self._display_frame()
            return
        if path == "/api/link":
            pi_host = urlsplit(self.server.pi_url).hostname or ""  # type: ignore[attr-defined]
            link = classify_link(
                self.headers.get("X-Forwarded-For", ""),
                self.client_address[0],
                {pi_host},
                self.headers.get("Host", ""),
            )
            self._json(HTTPStatus.OK, {"status": "ok", **link, "server_time": time.time()})
            return
        if path == "/api/diagnostics/local-release":
            identity = getattr(self.server, "runtime_identity", None)
            if identity is None:
                identity = _runtime_identity("local-panel")
            self._json(HTTPStatus.OK, {"status": "ok", "release": identity})
            return
        if path == "/api/imu/stream":
            self._proxy_event_stream(self.server.imu_stream_url)  # type: ignore[attr-defined]
            return
        if path.startswith("/api/cooling/") and path.endswith("/stream"):
            self._proxy_event_stream(self.server.fan_url + path, "冷卻即時串流暫時無法連線")  # type: ignore[attr-defined]
            return
        if path.startswith(("/api/fan/", "/api/nidec-fan/", "/api/cooling/")):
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
        if path.startswith(("/api/fan/", "/api/nidec-fan/", "/api/cooling/")):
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
        if self.headers.get("Host", "").lower() == DIRECT_CABLE_HOST:
            origin = self.headers.get("Origin")
            if origin and origin.rstrip("/") != f"http://{DIRECT_CABLE_HOST}":
                self._json(HTTPStatus.FORBIDDEN, {"status": "error", "message": "invalid origin"})
                return False
            return True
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
            _invalidate_camera_status_cache()  # a camera power change must be visible in the next status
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
        try:
            proxy_timeout = 25 if camera_power else 8
            upstream_status, upstream_headers, response_body = UPSTREAM.request(
                method, target, body, request_headers, proxy_timeout
            )
            if upstream_status >= 400:
                raise HTTPError(target, upstream_status, "", upstream_headers, io.BytesIO(response_body))
            if self._camera_contract_enabled() and method == "GET" and parts.path == "/api/status":
                response_body = self._camera_status_response(response_body)
            self._bytes(
                HTTPStatus(upstream_status),
                upstream_headers.get("Content-Type", "application/octet-stream"),
                response_body,
                location=upstream_headers.get("Location"),
                request_id=upstream_headers.get("X-Request-ID"),
                revalidate=method == "GET" and parts.path.startswith("/api/"),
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

    def _proxy_event_stream(self, stream_url: str, unavailable: str = "IMU 即時串流暫時無法連線") -> None:
        """Pipe SSE bytes immediately; buffering until EOF would freeze the UI."""
        endpoint = urlsplit(stream_url)
        query = _merge_stream_query(endpoint.query, urlsplit(self.path).query)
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
                {"status": "error", "message": unavailable},
            )

    def _display_frame(self) -> None:
        try:
            image, metadata = load_display_mirror(
                getattr(self.server, "display_status_path", DISPLAY_STATUS_PATH),
                getattr(self.server, "display_frame_path", DISPLAY_FRAME_PATH),
            )
        except DisplayMirrorUnavailable as error:
            self._json(
                HTTPStatus.SERVICE_UNAVAILABLE,
                {"status": "unavailable", "reason": error.reason, "message": str(error)},
            )
            return
        etag = f'"{metadata["sha256"]}"'
        not_modified = _if_none_match_matches(self.headers.get("If-None-Match", ""), etag)
        self.send_response(HTTPStatus.NOT_MODIFIED if not_modified else HTTPStatus.OK)
        if not not_modified:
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
        if not not_modified:
            self.wfile.write(image)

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
        revalidate: bool = False,
    ) -> None:
        """Send a response; ``revalidate`` adds an ETag so a repeat GET is a 304."""

        etag = None
        if revalidate and status == HTTPStatus.OK:
            etag = '"' + hashlib.blake2b(body, digest_size=8).hexdigest() + '"'
            if etag in (self.headers.get("If-None-Match") or ""):
                self.send_response(HTTPStatus.NOT_MODIFIED)
                self.send_header("ETag", etag)
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Content-Length", "0")
                self.end_headers()
                return
        encoded = False
        if (
            len(body) >= 1024
            and content_type.lower().startswith(COMPRESSIBLE_TYPES)
            and "gzip" in (self.headers.get("Accept-Encoding") or "").lower()
        ):
            body = _gzip_bytes(body)
            encoded = True
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache" if etag else "no-store")
        self.send_header("Vary", "Accept-Encoding")
        if etag:
            self.send_header("ETag", etag)
        if encoded:
            self.send_header("Content-Encoding", "gzip")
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
    print(
        f"gimbal panel: http://{args.host}:{args.port} -> {server.pi_url}; fan {server.fan_url}; camera {server.camera_url}; imu {_safe_endpoint_label(server.imu_stream_url)} "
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
