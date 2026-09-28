#!/usr/bin/env python3
"""Shared gimbal panel server for Oscar preview and Lyra tailnet hosting."""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
import stat
import struct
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
RELEASE_IDENTITY_PATH = SOURCE_ROOT / "gimbalctl" / "release_identity.py"
PACKAGE_INIT_PATH = SOURCE_ROOT / "gimbalctl" / "__init__.py"
TAILNET_DEPLOYMENT_HELPER_PATH = ROOT / "tools" / "gimbal_tailnet_panel_deploy.py"
DISPLAY_STATUS_PATH = Path("/run/pan-tilt-gimbal-tft-display/status.json")
DISPLAY_FRAME_PATH = Path("/run/pan-tilt-gimbal-tft-display/frame.png")
DISPLAY_FRAME_MAX_AGE_SECONDS = 5.0
DISPLAY_FRAME_MAX_BYTES = 512 * 1024


def _runtime_identity(component: str) -> dict[str, object]:
    artifacts = [RELEASE_IDENTITY_PATH, PACKAGE_INIT_PATH]
    if component == "tailnet-panel":
        artifacts.append(TAILNET_DEPLOYMENT_HELPER_PATH)
    return runtime_release_identity(
        Path(__file__),
        component=component,
        artifact_paths=artifacts,
        loaded_artifacts={HTML_PATH: HTML},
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
    now: datetime | None = None,
) -> tuple[bytes, dict[str, str]]:
    """Read a matching, recent TFT snapshot without opening or exposing its framebuffer."""
    for _attempt in range(3):
        try:
            status = json.loads(_read_regular_file(status_path, 256 * 1024))
            display = status.get("display") if isinstance(status, dict) else None
            mirror = display.get("mirror") if isinstance(display, dict) else None
            sequence = mirror.get("sequence") if isinstance(mirror, dict) else None
            expected_hash = mirror.get("sha256") if isinstance(mirror, dict) else None
            rendered_at = mirror.get("rendered_at") if isinstance(mirror, dict) else None
            if (
                not isinstance(display, dict)
                or display.get("state") != "rendered"
                or (display.get("width"), display.get("height")) != (240, 320)
                or not isinstance(sequence, int)
                or sequence < 1
                or not isinstance(expected_hash, str)
                or len(expected_hash) != 64
                or not isinstance(rendered_at, str)
            ):
                raise ValueError("TFT mirror metadata is unavailable")
            timestamp = datetime.fromisoformat(rendered_at)
            if timestamp.tzinfo is None:
                raise ValueError("TFT mirror timestamp has no timezone")
            age = ((now or datetime.now(timezone.utc)) - timestamp.astimezone(timezone.utc)).total_seconds()
            if age < -2.0 or age > DISPLAY_FRAME_MAX_AGE_SECONDS:
                raise TimeoutError("TFT screen image is stale")
            image = _read_regular_file(frame_path, DISPLAY_FRAME_MAX_BYTES)
            if (
                len(image) < 24
                or not image.startswith(b"\x89PNG\r\n\x1a\n")
                or image[12:16] != b"IHDR"
                or struct.unpack(">II", image[16:24]) != (240, 320)
                or hashlib.sha256(image).hexdigest() != expected_hash
            ):
                continue
            confirmed = json.loads(_read_regular_file(status_path, 256 * 1024))
            confirmed_display = confirmed.get("display") if isinstance(confirmed, dict) else None
            confirmed_mirror = confirmed_display.get("mirror") if isinstance(confirmed_display, dict) else None
            if (
                isinstance(confirmed_mirror, dict)
                and confirmed_mirror.get("sequence") == sequence
                and confirmed_mirror.get("sha256") == expected_hash
            ):
                runtime_release = status.get("runtime_release")
                release_id = runtime_release.get("release_id") if isinstance(runtime_release, dict) else None
                return image, {
                    "sequence": str(sequence),
                    "rendered_at": rendered_at,
                    "sha256": expected_hash,
                    "release_id": release_id if isinstance(release_id, str) else "unknown",
                }
        except (OSError, ValueError, TypeError, json.JSONDecodeError):
            break
    raise RuntimeError("螢幕影像尚未就緒或同步中")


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

    def do_GET(self) -> None:  # noqa: N802
        if not self._request_allowed(mutation=False):
            return
        path = urlsplit(self.path).path
        if path == "/" or path == "/index.html":
            self._bytes(HTTPStatus.OK, "text/html; charset=utf-8", HTML)
            return
        if path == "/api/diagnostics/local-release":
            identity = getattr(self.server, "runtime_identity", None)
            if identity is None:
                identity = _runtime_identity("local-panel")
            self._json(HTTPStatus.OK, {"status": "ok", "release": identity})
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
            self.send_header("X-Display-Release-ID", metadata["release_id"])
            self.end_headers()
            self.wfile.write(image)
            return
        if path == "/api/imu/stream":
            self._proxy_event_stream(self.server.imu_url)  # type: ignore[attr-defined]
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
        target = urlunsplit((urlsplit(base_url).scheme, urlsplit(base_url).netloc, parts.path, parts.query, ""))
        length = int(self.headers.get("Content-Length", "0"))
        if length > 1_048_576:
            self._json(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, {"status": "error", "message": "request too large"})
            return
        body = self.rfile.read(length) if length else None
        request_headers = {}
        for header in ("Content-Type", "Accept", "User-Agent", "If-None-Match", "Idempotency-Key"):
            value = self.headers.get(header)
            if value:
                request_headers[header] = value
        request = Request(target, data=body, method=method, headers=request_headers)
        try:
            with urlopen(request, timeout=8) as response:
                self._bytes(
                    HTTPStatus(response.status),
                    response.headers.get("Content-Type", "application/octet-stream"),
                    response.read(),
                    location=response.headers.get("Location"),
                    request_id=response.headers.get("X-Request-ID"),
                )
        except HTTPError as exc:
            self._bytes(
                HTTPStatus(exc.code),
                exc.headers.get("Content-Type", "application/json; charset=utf-8"),
                exc.read(),
                location=exc.headers.get("Location"),
                request_id=exc.headers.get("X-Request-ID"),
            )
        except (OSError, URLError, TimeoutError) as exc:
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
    server.display_status_path = DISPLAY_STATUS_PATH  # type: ignore[attr-defined]
    server.display_frame_path = DISPLAY_FRAME_PATH  # type: ignore[attr-defined]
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
