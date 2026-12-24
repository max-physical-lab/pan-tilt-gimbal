from __future__ import annotations

import http.client
import json
from pathlib import Path
import sys
import threading
import time

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

ROOT = Path(__file__).parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

from gimbal_panel import Handler, _safe_endpoint_label  # noqa: E402
from gimbalctl.hardware.imu import ImuSample  # noqa: E402
from gimbalctl.hardware.imu_stream import ImuSampleBroadcaster, create_imu_stream_server  # noqa: E402
from waiting import LONGER_THAN_A_STOP, join, wait_until  # noqa: E402


@pytest.mark.parametrize(
    ("configured_query", "request_query", "expected_query"),
    (
        (
            "access=secret&signature=a%20b&empty=&plus=a+b",
            "access=browser&window=60",
            "access=secret&signature=a%20b&empty=&plus=a+b",
        ),
        ("", "window=60&signal=gyro%2Fx", "window=60&signal=gyro%2Fx"),
    ),
)
def test_imu_stream_proxy_forwards_the_selected_query_bytes(
    configured_query: str,
    request_query: str,
    expected_query: str,
) -> None:
    received_paths: list[str] = []
    release_upstream = threading.Event()

    class UpstreamHandler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:  # noqa: N802
            received_paths.append(self.path)
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.end_headers()
            self.wfile.write(b": connected\n\n")
            self.wfile.flush()
            wait_until(release_upstream.is_set)

        def log_message(self, format: str, *args: object) -> None:
            return

    servers: list[ThreadingHTTPServer] = []
    serving_servers: list[ThreadingHTTPServer] = []
    threads: list[threading.Thread] = []
    connection: http.client.HTTPConnection | None = None
    try:
        upstream_server = ThreadingHTTPServer(("127.0.0.1", 0), UpstreamHandler)
        servers.append(upstream_server)
        panel_server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        servers.append(panel_server)
        stream_url = f"http://127.0.0.1:{upstream_server.server_port}/stream"
        if configured_query:
            stream_url = f"{stream_url}?{configured_query}"
        panel_server.imu_stream_url = stream_url

        upstream_thread = threading.Thread(target=upstream_server.serve_forever, daemon=True)
        upstream_thread.start()
        threads.append(upstream_thread)
        serving_servers.append(upstream_server)
        panel_thread = threading.Thread(target=panel_server.serve_forever, daemon=True)
        panel_thread.start()
        threads.append(panel_thread)
        serving_servers.append(panel_server)

        connection = http.client.HTTPConnection(*panel_server.server_address, timeout=LONGER_THAN_A_STOP)
        connection.request("GET", f"/api/imu/stream?{request_query}", headers={"Accept": "text/event-stream"})
        response = connection.getresponse()
        assert response.status == 200
        assert response.readline() == b": connected\n"
        assert response.readline() == b"\n"
        assert received_paths == [f"/stream?{expected_query}"]
    finally:
        if connection is not None:
            connection.close()
        release_upstream.set()
        for server in reversed(serving_servers):
            server.shutdown()
        for server in reversed(servers):
            server.server_close()
        for thread in reversed(threads):
            join(thread)


def test_stream_endpoint_log_hides_credentials() -> None:
    assert _safe_endpoint_label("https://user:secret@example.test/stream?token=private") == (
        "https://example.test"
    )


def test_panel_proxies_imu_sse_without_buffering_until_stream_end() -> None:
    broadcaster = ImuSampleBroadcaster(source_id="proxy-test")
    imu_server = create_imu_stream_server(broadcaster, host="127.0.0.1", port=0)
    panel_server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    panel_server.imu_stream_url = f"http://127.0.0.1:{imu_server.server_port}/stream"
    imu_thread = threading.Thread(target=imu_server.serve_forever, daemon=True)
    panel_thread = threading.Thread(target=panel_server.serve_forever, daemon=True)
    imu_thread.start()
    panel_thread.start()
    try:
        connection = http.client.HTTPConnection(*panel_server.server_address, timeout=LONGER_THAN_A_STOP)
        connection.request("GET", "/api/imu/stream", headers={"Accept": "text/event-stream"})
        response = connection.getresponse()
        assert response.status == 200
        assert response.getheader("Content-Type").startswith("text/event-stream")
        assert response.readline() == b": connected\n"
        assert response.readline() == b"\n"

        broadcaster.publish(
            ImuSample(
                monotonic=1.0,
                gyro_dps=(0.5, 0.0, -0.5),
                accel_g=(0.0, 0.0, 1.0),
                gyro_monotonic=1.0,
                accel_monotonic=1.0,
            ),
            timestamp_ms=1_700_000_000_000,
        )
        assert response.readline().startswith(b"id: proxy-test:1\n")
        event_line = response.readline()
        assert event_line.startswith(b"data: ")
        event = json.loads(event_line.removeprefix(b"data: "))
        assert event["gyro_dps"] == [0.5, 0.0, -0.5]
        assert event["gyro_rate_hz"] is None
        assert event["gyro_gap_estimate"] == 0
        assert event["accel_gap_estimate"] == 0
        assert response.readline() == b"\n"
        connection.close()
    finally:
        panel_server.shutdown()
        panel_server.server_close()
        imu_server.shutdown()
        imu_server.server_close()
        join(panel_thread)
        join(imu_thread)


def test_panel_delivers_a_52hz_imu_stream_without_five_second_batching() -> None:
    broadcaster = ImuSampleBroadcaster(source_id="proxy-rate-test")
    imu_server = create_imu_stream_server(broadcaster, host="127.0.0.1", port=0)
    panel_server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    panel_server.imu_stream_url = f"http://127.0.0.1:{imu_server.server_port}/stream"
    imu_thread = threading.Thread(target=imu_server.serve_forever, daemon=True)
    panel_thread = threading.Thread(target=panel_server.serve_forever, daemon=True)
    imu_thread.start()
    panel_thread.start()
    try:
        connection = http.client.HTTPConnection(*panel_server.server_address, timeout=LONGER_THAN_A_STOP)
        connection.request("GET", "/api/imu/stream", headers={"Accept": "text/event-stream"})
        response = connection.getresponse()
        assert response.status == 200
        assert response.readline() == b": connected\n"
        assert response.readline() == b"\n"

        sample_count = 20
        arrivals: list[float] = []

        def publish_samples() -> None:
            start_at = time.monotonic()
            for index in range(sample_count):
                sampled_at = start_at + index / 52
                delay = sampled_at - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                broadcaster.publish(
                    ImuSample(
                        monotonic=sampled_at,
                        gyro_dps=(float(index), 0.0, 0.0),
                        accel_g=(0.0, 0.0, 1.0),
                        gyro_monotonic=sampled_at,
                        accel_monotonic=sampled_at,
                    ),
                    timestamp_ms=time.time_ns() / 1_000_000,
                )

        publisher = threading.Thread(target=publish_samples, daemon=True)
        publisher.start()
        events = []
        while len(events) < sample_count:
            line = response.readline()
            if line.startswith(b"data: "):
                events.append(json.loads(line.removeprefix(b"data: ")))
                arrivals.append(time.monotonic())
        join(publisher)

        assert len(events) == sample_count
        assert [event["sequence"] for event in events] == list(range(1, sample_count + 1))
        assert arrivals[-1] - arrivals[0] < 1.0
        assert max(b - a for a, b in zip(arrivals, arrivals[1:])) < 0.25
        assert events[-1]["gyro_rate_hz"] is not None
        assert 45 <= events[-1]["gyro_rate_hz"] <= 58
    finally:
        connection.close()
        panel_server.shutdown()
        panel_server.server_close()
        imu_server.shutdown()
        imu_server.server_close()
        join(panel_thread)
        join(imu_thread)
