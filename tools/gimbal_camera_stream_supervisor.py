#!/usr/bin/env python3
"""Run MediaMTX and provide its legacy API readiness probe on loopback only."""

from __future__ import annotations

from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import signal
import subprocess
import threading


TAILSCALE_IPV4 = "100.99.30.38"
MEDIAMTX = "/usr/local/bin/mediamtx"
CONFIG = Path(__file__).resolve().parents[1] / "deploy" / "config" / "pan-tilt-gimbal-camera-mediamtx.yml"
READINESS_PORT = 8889
READY_PATH = "/cam/"


def _media_stream_ready() -> bool:
    connection = HTTPConnection(TAILSCALE_IPV4, READINESS_PORT, timeout=0.8)
    try:
        connection.request("GET", READY_PATH, headers={"Connection": "close"})
        response = connection.getresponse()
        response.read(1)
        return 200 <= response.status < 400
    except OSError:
        return False
    finally:
        connection.close()


class ReadinessHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def do_GET(self) -> None:  # noqa: N802
        ready = self.path == READY_PATH and _media_stream_ready()
        status = 204 if ready else 503 if self.path == READY_PATH else 404
        self.send_response(status)
        self.send_header("Content-Length", "0")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True

    def log_message(self, _format: str, *_args: object) -> None:
        return


class LoopbackReadinessServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def run() -> int:
    stopping = threading.Event()
    signal.signal(signal.SIGTERM, lambda _signum, _frame: stopping.set())
    signal.signal(signal.SIGINT, lambda _signum, _frame: stopping.set())
    server = LoopbackReadinessServer(("127.0.0.1", READINESS_PORT), ReadinessHandler)
    server_thread = threading.Thread(target=server.serve_forever, name="camera-readiness", daemon=True)
    media: subprocess.Popen[bytes] | None = None
    serving = False
    try:
        media = subprocess.Popen([MEDIAMTX, CONFIG], close_fds=True)
        server_thread.start()
        serving = True
        while not stopping.wait(0.2):
            return_code = media.poll()
            if return_code is not None:
                return return_code if return_code != 0 else 1
        return 0
    finally:
        if serving:
            server.shutdown()
        server.server_close()
        if media is not None and media.poll() is None:
            media.terminate()
            try:
                media.wait(timeout=3)
            except subprocess.TimeoutExpired:
                media.kill()
                media.wait(timeout=3)
        server_thread.join(timeout=2)


if __name__ == "__main__":
    raise SystemExit(run())
