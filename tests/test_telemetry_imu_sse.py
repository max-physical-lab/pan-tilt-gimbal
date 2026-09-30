from __future__ import annotations

import threading
import time

import pytest

from gimbalctl.imu_stream import ImuSampleBroadcaster, create_imu_stream_server
from gimbalctl.telemetry.imu_sse import DEFAULT_IMU_STREAM_URL, ImuSseClient, resolve_imu_stream_url


@pytest.mark.parametrize(
    ("observer_url", "expected"),
    (
        ("http://127.0.0.1:8767", DEFAULT_IMU_STREAM_URL),
        ("http://127.0.0.1:8767/", DEFAULT_IMU_STREAM_URL),
        ("http://127.0.0.1:8767/stream", DEFAULT_IMU_STREAM_URL),
        ("http://127.0.0.1:8767/stream/", "http://127.0.0.1:8767/stream/"),
        ("https://example.test/observer", "https://example.test/observer"),
        ("https://example.test/events", "https://example.test/events"),
        ("https://example.test/stream?token=local", "https://example.test/stream?token=local"),
    ),
)
def test_resolve_imu_stream_url_handles_observer_origin_and_endpoint(observer_url: str, expected: str) -> None:
    assert resolve_imu_stream_url(observer_url) == expected


@pytest.mark.parametrize(
    "observer_url", ("", "/stream", "ftp://localhost:8767", "http:///stream", "http://localhost:invalid/stream")
)
def test_resolve_imu_stream_url_rejects_invalid_observer_urls(observer_url: str) -> None:
    with pytest.raises(ValueError, match="IMU stream URL"):
        resolve_imu_stream_url(observer_url)


def test_origin_url_resolves_to_live_observer_stream() -> None:
    broadcaster = ImuSampleBroadcaster(source_id="origin-url-regression")
    server = create_imu_stream_server(broadcaster, host="127.0.0.1", port=0)
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    client = ImuSseClient(resolve_imu_stream_url(f"http://127.0.0.1:{server.server_port}"))
    try:
        client.start()
        deadline = time.monotonic() + 2
        while not client.status().connected and time.monotonic() < deadline:
            time.sleep(0.01)
        status = client.status()
        assert status.connected
        assert status.error is None
        assert broadcaster.snapshot()["subscriber_count"] == 1
    finally:
        assert client.close()
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_http_error_reports_endpoint_class_without_echoing_custom_path() -> None:
    broadcaster = ImuSampleBroadcaster(source_id="wrong-path-regression")
    server = create_imu_stream_server(broadcaster, host="127.0.0.1", port=0)
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    custom_path = "/private-token-regression"
    client = ImuSseClient(f"http://127.0.0.1:{server.server_port}{custom_path}")
    try:
        client.start()
        deadline = time.monotonic() + 2
        while client.status().error is None and time.monotonic() < deadline:
            time.sleep(0.01)
        assert client.status().error == "OSError: IMU configured custom path returned HTTP 404"
        assert custom_path not in client.status().error
    finally:
        assert client.close()
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)
