from __future__ import annotations

import gzip
import json
import threading
from contextlib import contextmanager
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from tools import gimbal_panel
from waiting import LONGER_THAN_A_STOP, join, wait_until


class CountingUpstream(ThreadingHTTPServer):
    def __init__(self) -> None:
        self.connections = self.closed = 0
        self.requests: list[tuple[str, str]] = []
        super().__init__(("127.0.0.1", 0), UpstreamHandler)

    def get_request(self):  # count accepted TCP connections
        request = super().get_request()
        self.connections += 1
        return request

    def shutdown_request(self, request):
        super().shutdown_request(request)
        self.closed += 1


class UpstreamHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def do_GET(self) -> None:  # noqa: N802
        self.server.requests.append(("GET", self.path))  # type: ignore[attr-defined]
        body = json.dumps({"status": "ok", "gimbal": {"pad": "x" * 5000}}).encode()
        self.send_response(200)
        self.send_header("X-Response-Age-Seconds", "0.700")
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self) -> None:  # noqa: N802
        length = int(self.headers.get("Content-Length", "0"))
        self.rfile.read(length)
        self.server.requests.append(("POST", self.path))  # type: ignore[attr-defined]
        body = b'{"status":"ok"}'
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_args: object) -> None:
        return


@contextmanager
def running_panel():
    upstream = CountingUpstream()
    panel = ThreadingHTTPServer(("127.0.0.1", 0), gimbal_panel.Handler)
    threads = [threading.Thread(target=server.serve_forever, daemon=True) for server in (upstream, panel)]
    for thread in threads:
        thread.start()
    panel.pi_url = panel.fan_url = panel.camera_url = panel.imu_url = f"http://127.0.0.1:{upstream.server_port}"
    panel.expected_origin = None
    panel.allowed_hosts = set()
    try:
        yield panel, upstream
    finally:
        panel.shutdown()
        upstream.shutdown()
        panel.server_close()
        upstream.server_close()
        for thread in threads:
            join(thread)


def test_proxied_requests_reuse_one_upstream_connection_and_clients_get_gzip_and_304() -> None:
    with running_panel() as (panel, upstream):
        connection = HTTPConnection("127.0.0.1", panel.server_port, timeout=LONGER_THAN_A_STOP)
        for _ in range(5):
            connection.request("GET", "/api/status", headers={"Accept-Encoding": "gzip"})
            response = connection.getresponse()
            raw = response.read()
            assert response.status == 200 and response.getheader("Content-Encoding") == "gzip"
            assert response.getheader("X-Response-Age-Seconds") == "0.700"
            assert json.loads(gzip.decompress(raw))["status"] == "ok" and len(raw) < 500
        assert len(upstream.requests) == 5 and upstream.connections == 1
        etag = response.getheader("ETag")
        connection.request("GET", "/api/status", headers={"If-None-Match": etag})
        revalidated = connection.getresponse()
        assert revalidated.status == 304 and revalidated.read() == b""
        assert revalidated.getheader("X-Response-Age-Seconds") == "0.700"
        # A POST uses the same kept upstream connection and is never replayed.
        connection.request("POST", "/api/motion/limits", body=b"{}", headers={"Content-Type": "application/json"})
        assert connection.getresponse().read() == b'{"status":"ok"}'
        assert [method for method, _ in upstream.requests].count("POST") == 1
        assert upstream.connections == 1 and upstream.closed == 0
        connection.close()
        wait_until(lambda: upstream.closed == 1)  # the browser left: its upstream connection goes with it


def test_static_assets_are_compressed_and_revalidated() -> None:
    asset_path = "/motor/pose-controls.mjs"
    body = gimbal_panel.WEB_ASSETS[asset_path].body
    assert len(body) >= 1024
    with running_panel() as (panel, _upstream):
        connection = HTTPConnection("127.0.0.1", panel.server_port, timeout=LONGER_THAN_A_STOP)
        connection.request("GET", asset_path, headers={"Accept-Encoding": "gzip"})
        first = connection.getresponse()
        raw = first.read()
        assert first.status == 200 and first.getheader("Content-Encoding") == "gzip"
        assert len(raw) < len(body) / 2 and gzip.decompress(raw) == body
        connection.request("GET", asset_path, headers={"If-None-Match": first.getheader("ETag")})
        second = connection.getresponse()
        assert second.status == 304 and second.read() == b""
        # No gzip offered: plain bytes.
        connection.request("GET", asset_path)
        plain = connection.getresponse()
        assert plain.getheader("Content-Encoding") is None and plain.read() == body
        connection.close()


def test_a_stale_kept_connection_is_retried_for_get_but_not_for_post() -> None:
    clock = [0.0]
    pool = gimbal_panel.UpstreamPool(clock=lambda: clock[0])
    upstream = CountingUpstream()
    thread = threading.Thread(target=upstream.serve_forever, daemon=True)
    thread.start()
    base = f"http://127.0.0.1:{upstream.server_port}"
    try:
        assert pool.request("GET", base + "/a", None, {}, 2)[0] == 200
        # Idle beyond the keep-alive limit: a fresh connection, not the old one.
        clock[0] = gimbal_panel.UPSTREAM_IDLE_SECONDS + 1
        assert pool.request("GET", base + "/b", None, {}, 2)[0] == 200
        assert upstream.connections == 2
        # The server drops the kept connection; GET retries transparently.
        for connection, _ in pool._connections.values():
            connection.sock.close()
        assert pool.request("GET", base + "/c", None, {}, 2)[0] == 200
        for connection, _ in pool._connections.values():
            connection.sock.close()
        with pytest.raises(OSError):
            pool.request("POST", base + "/d", b"{}", {"Content-Type": "application/json"}, 2)
        assert ("POST", "/d") not in upstream.requests
    finally:
        pool.close()
        upstream.shutdown()
        upstream.server_close()
        join(thread)
