#!/usr/bin/env python3
"""Oscar-side web panel that proxies its API calls to Lyra over Tailscale."""

from __future__ import annotations

import argparse
import json
import sys
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit, urlunsplit
from urllib.request import Request, urlopen


ROOT = Path(__file__).resolve().parents[1]
SOURCE_ROOT = ROOT / "src"
sys.path.insert(0, str(SOURCE_ROOT))
from gimbalctl.release_identity import runtime_release_identity  # noqa: E402

HTML_PATH = ROOT / "web" / "gimbal_panel.html"
HTML = HTML_PATH.read_bytes()
RUNTIME_IDENTITY = runtime_release_identity(
    Path(__file__),
    component="local-panel",
    loaded_artifacts={HTML_PATH: HTML},
)


class Handler(BaseHTTPRequestHandler):
    server_version = "Pan-Tilt GimbalPanel/0.1"

    @property
    def pi_url(self) -> str:
        return self.server.pi_url  # type: ignore[attr-defined]

    def do_GET(self) -> None:  # noqa: N802
        path = urlsplit(self.path).path
        if path == "/" or path == "/index.html":
            self._bytes(HTTPStatus.OK, "text/html; charset=utf-8", HTML)
            return
        if path == "/api/diagnostics/local-release":
            self._json(HTTPStatus.OK, {"status": "ok", "release": RUNTIME_IDENTITY})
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
        path = urlsplit(self.path).path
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
        if urlsplit(self.path).path.startswith("/cam"):
            self._proxy("DELETE", self.server.camera_url)  # type: ignore[attr-defined]
            return
        self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})

    def do_PATCH(self) -> None:  # noqa: N802
        if urlsplit(self.path).path.startswith("/cam"):
            self._proxy("PATCH", self.server.camera_url)  # type: ignore[attr-defined]
            return
        self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})

    def do_OPTIONS(self) -> None:  # noqa: N802
        if urlsplit(self.path).path.startswith("/cam"):
            self.send_response(HTTPStatus.NO_CONTENT)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET,POST,PATCH,DELETE,OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type,Accept,Idempotency-Key")
            self.end_headers()
            return
        self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})

    def _proxy(self, method: str, base_url: str) -> None:
        parts = urlsplit(self.path)
        target = urlunsplit((urlsplit(base_url).scheme, urlsplit(base_url).netloc, parts.path, parts.query, ""))
        length = int(self.headers.get("Content-Length", "0"))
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
    args = parser.parse_args()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.pi_url = args.pi_url.rstrip("/")  # type: ignore[attr-defined]
    server.fan_url = args.fan_url.rstrip("/")  # type: ignore[attr-defined]
    server.camera_url = args.camera_url.rstrip("/")  # type: ignore[attr-defined]
    print(
        f"gimbal panel: http://{args.host}:{args.port} -> {server.pi_url}; fan {server.fan_url}; camera {server.camera_url} "
        f"runtime={json.dumps(RUNTIME_IDENTITY, sort_keys=True, separators=(',', ':'))}",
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
