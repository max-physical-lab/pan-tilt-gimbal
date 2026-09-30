from __future__ import annotations

from collections import deque
from http.client import HTTPConnection
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock
from urllib.request import urlopen

import pytest


ROOT = __import__("pathlib").Path(__file__).parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

from gimbalctl.telemetry import TelemetryHistory  # noqa: E402
from gimbalctl.telemetry.history import MAX_EVENT_DETAILS_BYTES  # noqa: E402
from gimbalctl.telemetry.collector import TelemetryCollector  # noqa: E402
from gimbal_panel import Handler  # noqa: E402


def imu(sequence: int, timestamp_ms: int, *, x: float = 0.0, source: str = "sensor-a") -> dict[str, object]:
    return {"source_id": source, "sequence": sequence, "timestamp_ms": timestamp_ms,
            "gyro_dps": [x, 0.0, 0.0], "accel_g": [0.0, 0.0, 1.0], "dropped_before": 0}


def test_recent_imu_stays_raw_and_older_samples_are_summarized_by_second() -> None:
    history = TelemetryHistory(raw_imu_seconds=2, retention_seconds=6, imu_rate_hz=2, session_id="boot-a")
    for sequence, second, value in (
        (1, 0, 1), (2, 0, 3), (3, 1, 2), (4, 2, 5), (5, 3, 100),
        (6, 4, 7), (7, 5, 8), (8, 6, 9),
    ):
        assert history.append_imu(imu(sequence, second * 1000 + sequence, x=value))

    result = history.query(window_seconds=6, limit=20, now_ms=6000)
    assert result["session_id"] == "boot-a"
    assert result["retained"]["raw_imu_samples"] <= history.raw_imu_capacity
    assert result["retained"]["summary_seconds"] > 0
    x_values = result["series"]["gyro_x_dps"]
    assert max(point["value"] for point in x_values) == 100
    assert any(point.get("extreme") == "maximum" and point["value"] == 100 for point in x_values)


def test_imu_gaps_and_source_restarts_are_explicit_and_malformed_samples_rejected() -> None:
    history = TelemetryHistory(raw_imu_seconds=60, retention_seconds=60, imu_rate_hz=52)
    assert history.append_imu(imu(1, 10_000))
    assert not history.append_imu({"source_id": "sensor-a", "sequence": 2, "timestamp_ms": 11_000,
                                   "gyro_dps": [None, None, None], "accel_g": [None, None, None]})
    assert not history.append_imu(imu(3, 10**1000))
    assert history.append_imu(imu(4, 20_000))
    assert history.append_imu(imu(1, 21_000, source="sensor-b"))
    gaps = history.query(window_seconds=60, now_ms=21_000)["gaps"]
    assert [gap["reason"] for gap in gaps] == ["sequence_gap", "source_changed"]


def test_system_staleness_events_deduplication_and_timezone_positions() -> None:
    history = TelemetryHistory(raw_imu_seconds=2, retention_seconds=20, imu_rate_hz=2)
    history.append_system(10_000, {"temperature_c": 48.2, "load_1m": 1.1,
                                   "undervoltage_now": False, "throttled_now": False}, age_seconds=1)
    history.append_system(15_000, {"temperature_c": 49.2}, age_seconds=30)
    event = {"sequence": 8, "timestamp": "1970-01-01T00:00:12.000Z", "event": "motor_power_off",
             "source": "operator", "reason": "manual", "details": {"note": "same event"}}
    assert history.append_events([event], event_sequence=8) == 1
    assert history.append_events([event], event_sequence=8) == 0

    result = history.query(window_seconds=20, now_ms=20_000)
    assert result["series"]["temperature_c"][0]["value"] == 48.2
    assert result["series"]["temperature_c"][0]["timestamp_ms"] == 9_000
    assert result["series"]["temperature_c"][-1]["value"] is not None or len(result["series"]["temperature_c"]) == 1
    assert len(result["events"]) == 1
    assert result["events"][0]["timestamp_utc"] == "1970-01-01T00:00:12.000Z"
    assert result["sources"]["system"]["connected"] is False


def test_event_sequence_gaps_are_recorded_with_exact_missing_range() -> None:
    history = TelemetryHistory(raw_imu_seconds=2, retention_seconds=60, imu_rate_hz=2)
    first = {"sequence": 1, "timestamp": "1970-01-01T00:00:10Z", "event": "first"}
    assert history.append_events([first], event_sequence=1, observed_at_ms=10_000) == 1

    retained_tail = [
        {"sequence": sequence, "timestamp": 10_000 + sequence * 10, "event": "event"}
        for sequence in range(258, 514)
    ]
    assert history.append_events(retained_tail, event_sequence=513, observed_at_ms=20_000) == 256

    result = history.query(window_seconds=60, now_ms=20_000)
    event_gaps = [gap for gap in result["gaps"] if gap["reason"] == "event_sequence_gap"]
    assert len(event_gaps) == 1
    assert event_gaps[0]["source"] == "events"
    assert (event_gaps[0]["from_sequence"], event_gaps[0]["to_sequence"]) == (2, 257)
    assert event_gaps[0]["timestamp_kind"] == "next_observed_event"
    assert len(result["events"]) == 257


def test_event_sequence_advance_without_available_records_is_explicitly_gapped() -> None:
    history = TelemetryHistory(raw_imu_seconds=2, retention_seconds=60, imu_rate_hz=2)
    assert history.append_events([], event_sequence=10, observed_at_ms=10_000) == 0
    assert history.append_events([], event_sequence=13, observed_at_ms=15_000) == 0

    gaps = history.query(window_seconds=60, now_ms=15_000)["gaps"]
    assert [(gap["from_sequence"], gap["to_sequence"], gap["timestamp_kind"])
            for gap in gaps] == [(11, 13, "detected_at")]


def test_source_status_updates_preserve_latest_measured_imu_rate() -> None:
    history = TelemetryHistory(raw_imu_seconds=2, retention_seconds=60, imu_rate_hz=2)
    assert history.append_imu({**imu(1, 10_000), "gyro_rate_hz": 52.0})
    history.set_source_status("imu", connected=True, error=None, received_samples=1)
    history.set_source_status("imu", connected=False, error="connection_reset", reconnects=1)

    status = history.query(window_seconds=60, now_ms=10_000)["sources"]["imu"]
    assert status["rate_hz"] == 52
    assert status["connected"] is False
    assert status["error"] == "connection_reset"


def test_event_payloads_are_sanitized_and_have_a_strict_memory_bound() -> None:
    history = TelemetryHistory(raw_imu_seconds=2, retention_seconds=20, imu_rate_hz=2)
    oversized = {"description": "x" * (MAX_EVENT_DETAILS_BYTES * 2)}
    assert history.append_events([
        {"sequence": 1, "timestamp": 10_000, "event": ["unsafe", "key"], "details": oversized},
        {"sequence": 0, "timestamp": 10_001, "event": "invalid_sequence"},
        {"sequence": 2, "timestamp": 10_002, "event": "invalid_details", "details": {"bad": object()}},
    ]) == 2

    events = history.query(window_seconds=20, now_ms=10_002)["events"]
    assert events[0]["event"] == "['unsafe', 'key']"
    assert events[0]["details"]["truncated"] is True
    assert events[0]["details"]["original_bytes"] > MAX_EVENT_DETAILS_BYTES
    assert len(events[0]["details"]["preview"].encode("utf-8")) <= 2 * 1024 + 2
    assert events[1]["details"] == {"unavailable": "event details are not valid JSON"}


def test_query_enforces_visual_point_cap_and_preserves_per_bin_extrema() -> None:
    history = TelemetryHistory(raw_imu_seconds=60, retention_seconds=60, imu_rate_hz=52)
    for sequence in range(1, 101):
        value = 900.0 if sequence == 52 else float(sequence % 4)
        history.append_imu(imu(sequence, 10_000 + sequence * 10, x=value))
    points = history.query(window_seconds=2, limit=4, now_ms=12_000)["series"]["gyro_x_dps"]
    assert len(points) <= 8
    assert max(point["value"] for point in points) == 900


def test_subscribers_share_one_history_and_can_replay_after_a_snapshot_cursor() -> None:
    history = TelemetryHistory(raw_imu_seconds=60, retention_seconds=60, imu_rate_hz=52)
    initial = history.query(window_seconds=10, now_ms=10_000)
    first, lost_first = history.subscribe(initial["cursor"])
    second, lost_second = history.subscribe(initial["cursor"])
    assert not lost_first and not lost_second
    history.append_imu(imu(1, 10_500, x=4.0))
    a = first.get_nowait()
    b = second.get_nowait()
    assert a == b
    assert a["kind"] == "imu"
    assert a["sample"]["gyro_x_dps"] == 4.0
    history.unsubscribe(first)
    history.unsubscribe(second)


class FakeImuStream:
    def __init__(self, _url: str) -> None:
        self.samples: deque[tuple[dict[str, object], float]] = deque()

    def start(self) -> None: pass
    def close(self) -> bool: return True
    def drain(self, limit: int = 512) -> list[tuple[dict[str, object], float]]:
        result = list(self.samples)[:limit]
        self.samples.clear()
        return result
    def status(self):
        return type("Status", (), {"connected": True, "error": None, "reconnects": 0,
                                    "received_samples": 1, "dropped_local_samples": 0,
                                    "source_id": "sensor-a", "last_sequence": 1})()


def test_collector_uses_only_existing_read_only_http_and_imu_sse_sources(monkeypatch) -> None:
    from gimbalctl.telemetry import collector as collector_module

    monkeypatch.setattr(collector_module, "_now_ms", lambda: 100_000)
    calls = []
    responses = {
        "http://lyra:8765/api/status": {"status": "ok", "gimbal": {"system_health": {
            "temperature_c": 49.0, "load_1m": 1.2, "undervoltage_now": False, "throttled_now": False,
            "age_seconds": 0.2,
        }}},
        "http://lyra:8765/api/events?limit=256": {"status": "ok", "event_sequence": 1, "events": []},
    }

    def get_json(url: str):
        calls.append(url)
        return responses[url]

    history = TelemetryHistory(raw_imu_seconds=2, retention_seconds=20, imu_rate_hz=2)
    collector = TelemetryCollector(history, imu_url="http://127.0.0.1:8767/stream", api_url="http://lyra:8765",
                                   get_json=get_json, imu_client_factory=FakeImuStream)
    collector._poll_snapshot()
    assert calls == ["http://lyra:8765/api/status", "http://lyra:8765/api/events?limit=256"]
    result = history.query(window_seconds=20, now_ms=100_000)
    assert result["series"]["temperature_c"]
    assert result["series"]["temperature_c"][0]["timestamp_ms"] == 99_800
    assert result["sources"]["events"]["connected"] is True
    assert collector.close()


def test_imu_client_waits_longer_than_source_keepalive_interval() -> None:
    from gimbalctl.imu_stream import SSE_HEARTBEAT_SECONDS
    from gimbalctl.telemetry.imu_sse import IMU_STREAM_READ_TIMEOUT_SECONDS

    assert IMU_STREAM_READ_TIMEOUT_SECONDS > SSE_HEARTBEAT_SECONDS


def test_imu_client_close_interrupts_an_idle_sse_read() -> None:
    from gimbalctl.telemetry.imu_sse import ImuSseClient

    connected = threading.Event()

    class IdleStreamHandler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:  # noqa: N802
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.end_headers()
            self.wfile.write(b": connected\n\n")
            self.wfile.flush()
            connected.set()
            try:
                self.rfile.readline()
            except OSError:
                pass

        def log_message(self, _format: str, *_args: object) -> None:
            return

    server = ThreadingHTTPServer(("127.0.0.1", 0), IdleStreamHandler)
    server.daemon_threads = True
    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    client = ImuSseClient(f"http://127.0.0.1:{server.server_port}/stream")
    try:
        client.start()
        assert connected.wait(2)
        deadline = time.monotonic() + 2
        while not client.status().connected and time.monotonic() < deadline:
            time.sleep(0.01)
        assert client.status().connected
        started = time.monotonic()
        assert client.close()
        assert time.monotonic() - started < 2
    finally:
        client.stop_event.set()
        server.shutdown()
        server.server_close()
        server_thread.join(timeout=2)


def test_collector_rejects_oversized_json_bodies(monkeypatch) -> None:
    from io import BytesIO
    from gimbalctl.telemetry import collector as collector_module

    class Response(BytesIO):
        status = 200

        def __enter__(self): return self
        def __exit__(self, *_args): self.close()

    monkeypatch.setattr(
        collector_module,
        "urlopen",
        lambda *_args, **_kwargs: Response(b" " * (collector_module.MAX_TELEMETRY_RESPONSE_BYTES + 1)),
    )
    with pytest.raises(ValueError, match="exceeded the size limit"):
        collector_module._get_json("http://example.invalid/read-only")


@pytest.fixture
def panel_server():
    from gimbal_panel import Handler

    history = TelemetryHistory(raw_imu_seconds=2, retention_seconds=20, imu_rate_hz=2, session_id="shared-session")
    history.append_imu(imu(1, 100_000, x=3))
    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.telemetry_history = history
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield server
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_panel_history_endpoint_serves_same_shared_source_to_independent_clients(panel_server) -> None:
    url = f"http://127.0.0.1:{panel_server.server_port}/api/telemetry/history?window=20&limit=16"
    with urlopen(url, timeout=2) as response:
        first = json.loads(response.read())
    with urlopen(url, timeout=2) as response:
        second = json.loads(response.read())
    assert first["session_id"] == second["session_id"] == "shared-session"
    assert first["cursor"] == second["cursor"]
    assert first["series"] == second["series"]


def test_new_panel_telemetry_routes_do_not_proxy_requests_to_the_motor_api(panel_server, monkeypatch) -> None:
    import gimbal_panel

    def unexpected_proxy(*_args, **_kwargs):
        pytest.fail("shared history routes must be served from the read-only in-memory store")

    monkeypatch.setattr(gimbal_panel.Handler, "_proxy", unexpected_proxy)
    with urlopen(f"http://127.0.0.1:{panel_server.server_port}/api/telemetry/history?window=20", timeout=2) as response:
        assert response.status == 200


def test_sse_reconnect_from_an_old_panel_session_requests_a_clean_history_reset(panel_server) -> None:
    connection = HTTPConnection("127.0.0.1", panel_server.server_port, timeout=2)
    connection.request(
        "GET",
        "/api/telemetry/stream?after=15&session=old-session",
        headers={"Accept": "text/event-stream", "Last-Event-ID": "old-session:15"},
    )
    response = connection.getresponse()
    body = response.read()
    connection.close()

    assert response.status == 200
    assert b"event: reset" in body
    assert b'"reason":"service_session_changed"' in body
    assert panel_server.telemetry_history.snapshot()["subscriber_count"] == 0


def test_sse_header_disconnect_releases_the_reserved_subscriber_slot() -> None:
    history = TelemetryHistory(raw_imu_seconds=2, retention_seconds=20, imu_rate_hz=2)
    handler = Handler.__new__(Handler)
    handler.server = SimpleNamespace(telemetry_history=history)
    handler.path = "/api/telemetry/stream?after=0"
    handler.headers = {}
    handler.connection = Mock()
    handler.send_response = Mock(side_effect=BrokenPipeError("client disconnected before headers"))

    handler._telemetry_event_stream()

    assert handler.send_response.call_count == 1
    assert history.snapshot()["subscriber_count"] == 0
