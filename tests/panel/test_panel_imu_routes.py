"""The panel forwards only the operator-facing IMU routes to the observer, under the observer's own paths."""

from __future__ import annotations

import json
from http.server import BaseHTTPRequestHandler
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from gimbal_panel import Handler as PanelHandler
from test_panel_fan_proxy import UpstreamHandler, running_server

from gimbalctl.panel.imu_stream import imu_observer_path
from waiting import LONGER_THAN_A_STOP


class RefusingObserver(BaseHTTPRequestHandler):
    def do_POST(self) -> None:
        body = json.dumps({"status": "error", "message": "a raw capture is in progress; rates cannot change now"}).encode()
        self.send_response(409)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format: str, *args: object) -> None:
        return


def _call(url: str, body: bytes | None = None):
    request = Request(url, body, {"Content-Type": "application/json"} if body else {}, method="POST" if body else "GET")
    try:
        with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
            return response.status, json.load(response)
    except HTTPError as exc:
        return exc.code, json.load(exc)


def test_history_and_settings_reach_the_observer_with_the_query_and_its_own_paths() -> None:
    with running_server(UpstreamHandler, "observer") as observer, running_server(UpstreamHandler, "gimbal") as gimbal, running_server(PanelHandler) as panel:
        panel.pi_url = f"http://127.0.0.1:{gimbal.server_port}"  # type: ignore[attr-defined]
        panel.imu_stream_url = f"http://127.0.0.1:{observer.server_port}/stream?token=secret"  # type: ignore[attr-defined]
        base = f"http://127.0.0.1:{panel.server_port}"
        status, document = _call(f"{base}/api/imu/history?signal=gyro&window=60&since=12.5")
        assert (status, document["upstream"], document["path"]) == (200, "observer", "/history?signal=gyro&window=60&since=12.5")
        assert "secret" not in document["path"]  # the configured stream credentials never leak into other routes
        status, document = _call(f"{base}/api/imu/settings")
        assert (document["upstream"], document["path"]) == ("observer", "/settings")
        status, document = _call(f"{base}/api/imu/settings", b'{"stream_hz":208}')
        assert (document["upstream"], document["method"], document["path"], document["body"]) == (
            "observer", "POST", "/settings", '{"stream_hz":208}')


def test_other_imu_paths_are_not_forwarded_to_the_observer() -> None:
    with running_server(UpstreamHandler, "observer") as observer, running_server(UpstreamHandler, "gimbal") as gimbal, running_server(PanelHandler) as panel:
        panel.pi_url = f"http://127.0.0.1:{gimbal.server_port}"  # type: ignore[attr-defined]
        panel.imu_stream_url = f"http://127.0.0.1:{observer.server_port}/stream"  # type: ignore[attr-defined]
        base = f"http://127.0.0.1:{panel.server_port}"
        assert _call(f"{base}/api/imu/raw-capture")[1]["upstream"] == "gimbal"
        assert _call(f"{base}/api/imu/raw-capture", b'{"seconds":10}')[1]["upstream"] == "gimbal"
        assert _call(f"{base}/api/imu/history", b"{}")[1]["upstream"] == "gimbal"  # history is read-only


def test_the_observers_refusal_reaches_the_browser_with_its_status_and_reason() -> None:
    with running_server(RefusingObserver) as observer, running_server(PanelHandler) as panel:
        panel.imu_stream_url = f"http://127.0.0.1:{observer.server_port}/stream"  # type: ignore[attr-defined]
        status, document = _call(f"http://127.0.0.1:{panel.server_port}/api/imu/settings", b'{"odr_hz":104}')
        assert status == 409 and "raw capture" in document["message"]


@pytest.mark.parametrize(
    ("method", "path", "expected"),
    [("GET", "/api/imu/history", "/history"), ("GET", "/api/imu/settings", "/settings"), ("POST", "/api/imu/settings", "/settings"),
     ("POST", "/api/imu/history", None), ("GET", "/api/imu/raw-capture", None), ("GET", "/api/imu/stream", None)],
)
def test_the_route_allowlist_is_exact(method, path, expected) -> None:
    assert imu_observer_path(method, path) == expected
