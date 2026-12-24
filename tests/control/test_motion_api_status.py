"""Tests for status snapshots, polling, invalidation, and cache coherency."""

from __future__ import annotations

import json
import threading
import time
from contextlib import nullcontext
from types import SimpleNamespace
from urllib.request import urlopen

import gimbal_control_api as control_api_module
import pytest
from control.control_safety_support import bare_state
from control.motion_api_support import TEST_CONTROL_OWNER_ID, _serve_api, _status_api, bare_api
from control_runtime import state_diagnostics, state_helpers, state_motion_loop, state_status_health
from gimbal_control_api import ApiState
from gimbalctl.hardware.gpio import GpioState
from gimbalctl.motion.runtime import PlannedMotionRuntime
from waiting import LONGER_THAN_A_STOP, join


def test_status_snapshot_exposes_owner_epoch_and_clock(monkeypatch) -> None:
    api = object.__new__(ApiState)
    api._status_lock = threading.Lock()
    api._status_payload = {"status_refreshing": False}
    api._status_updated_at = time.monotonic()
    api.system_health_snapshot = lambda: {}
    api.observability_snapshot = lambda: {}
    api.experiment_runtime = SimpleNamespace(snapshot=lambda: {})
    expected_motion_snapshot = PlannedMotionRuntime().snapshot()
    api.motion_runtime = SimpleNamespace(
        has_active_motion=lambda: False,
        snapshot=lambda: expected_motion_snapshot,
    )
    api._encoder_feedback_payload = lambda: {}
    api._can_transport_payload = lambda: {}
    api.runtime_identity = {"process_instance_id": TEST_CONTROL_OWNER_ID}
    monkeypatch.setattr(state_diagnostics, "_read_imu_observer_status", lambda: {})

    snapshot = api.status_snapshot()

    assert snapshot["control_owner_instance_id"] == TEST_CONTROL_OWNER_ID
    assert isinstance(snapshot["control_owner_time_unix_ms"], int)
    assert snapshot["control_owner_time_unix_ms"] > 0
    assert snapshot["motion_control"] == expected_motion_snapshot

    api.status_snapshot = lambda: dict(snapshot)
    api._status_response_cache = control_api_module.StatusResponseCache(api._build_status_response, ttl_seconds=0.0)
    monkeypatch.setattr(state_helpers, "camera_status", lambda: {})
    server, thread, base_url = _serve_api(api)
    try:
        with urlopen(f"{base_url}/api/status", timeout=LONGER_THAN_A_STOP) as response:
            payload = json.load(response)
        assert payload["gimbal"]["control_owner_instance_id"] == TEST_CONTROL_OWNER_ID
        assert payload["gimbal"]["control_owner_time_unix_ms"] == snapshot["control_owner_time_unix_ms"]
        assert payload["gimbal"]["motion_control"] == expected_motion_snapshot
        assert tuple(payload["gimbal"]["motion_control"]) == tuple(expected_motion_snapshot)
        assert "schema_version" not in payload["gimbal"]["motion_control"]
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_the_status_page_reads_the_pacer_counters_afresh_while_a_path_holds_off_the_sweep(monkeypatch) -> None:
    """The sweep that refreshes the status snapshot pauses while a path runs (#3); the in-memory pacer counters must not."""

    api = bare_state()
    sent = {"frames_sent": 40}
    api._can_session.current_pacer = lambda: SimpleNamespace(status=lambda: {"state": "running", **sent})
    api._f5_stream = SimpleNamespace(poll_counts={"planned": 0, "skipped": 0, "errors": 0})
    api._status_lock = threading.Lock()
    api._status_payload = {"status_refreshing": False, "can_transport": api._can_transport_payload()}  # the sweep before the path
    api._status_updated_at = time.monotonic() - 3.0
    api.motion_runtime = SimpleNamespace(has_active_motion=lambda: True, snapshot=lambda: {})
    api.system_health_snapshot = lambda: {}
    api.observability_snapshot = lambda: {}
    api.experiment_runtime = SimpleNamespace(snapshot=lambda: {})
    api._encoder_feedback_payload = lambda: {}
    api.runtime_identity = None
    monkeypatch.setattr(state_status_health, "_read_imu_observer_status", lambda: {})

    sent["frames_sent"] = 1540  # 1.5 s of a two-axis 500 Hz stream later
    api._refresh_status_once()  # the path holds the bus, so the sweep keeps the last snapshot
    page = api.status_snapshot()

    assert page["status_age_seconds"] >= 3.0
    assert page["can_transport"]["f5_pacer"]["frames_sent"] == 1540
    assert page["can_transport"]["age_seconds"] == 0.0  # read for this page, unlike the snapshot around it


@pytest.mark.parametrize(
    ("capture_reserved", "expected_request_next"),
    [(False, True), (True, False)],
)
def test_background_status_refresh_suppresses_poll_producer_only_during_capture(
    monkeypatch: pytest.MonkeyPatch,
    capture_reserved: bool,
    expected_request_next: bool,
) -> None:
    api = bare_api()
    api.io_lock = threading.Lock()
    api.channel = "fake"
    api.motor_power = SimpleNamespace(
        read=lambda: GpioState(17, 1, True, "GPIO17 high")
    )
    api._control_priority = threading.Event()
    api._axis_retry_after = {1: 0.0, 2: 0.0}
    api._axis_status_cache = {}
    api._axis_status_lock = threading.Lock()
    api._active_speed_nodes = lambda: []
    api._speed_safety_payload = lambda: {"axes": {}}
    api._transport_lock = threading.Lock()
    api._can_transport_state = "ready"
    api._can_failure_streak = 0
    api._can_last_success_at = 0.0
    api._can_last_error = None
    api._can_reopen_count = 0
    api.bus_session = lambda: nullcontext(FakeStatusBus())
    api._stationary_encoder_capture_reserved = capture_reserved
    api._update_encoder_velocity = lambda *_args, **_kwargs: {
        "state": "warming",
        "sample_count": 1,
        "window_seconds": 0.0,
        "delta_counts": None,
        "rpm": 0.0,
        "degrees_per_second": 0.0,
    }
    requests: list[tuple[int, bool]] = []

    class FakeStatusBus:
        def read_enable(self, _node_id: int, *, timeout: float) -> bool:
            return False

        def read_multi_turn_encoder(self, node_id: int, *, timeout: float):
            return SimpleNamespace(value=100, carry=0, cumulative_counts=100, cumulative_degrees=2.2)

        def read_encoder(self, node_id: int, *, timeout: float):
            return SimpleNamespace(axis=100, motor_degrees=2.2)

        def read_speed(self, node_id: int, *, timeout: float):
            return SimpleNamespace(rpm=0)

        def read_angle_error(self, node_id: int, *, timeout: float) -> float:
            return 0.0

    def read_raw_observation(_bus, _owner, node_id, *, timeout, request_next, **_kwargs):
        requests.append((node_id, request_next))
        return {
            "raw_counts_0x35": 100,
            "received_at_monotonic_seconds": time.monotonic(),
            "sequence": 1,
        }

    monkeypatch.setattr(state_motion_loop, "read_raw_encoder_observation", read_raw_observation)

    snapshot = api.motor_status()

    assert [request for _, request in requests] == [expected_request_next, expected_request_next]
    assert [node_id for node_id, _ in requests] == [1, 2]
    assert [axis["raw_encoder_counts"] for axis in snapshot["axes"]] == [100, 100]


def test_reserved_status_read_preserves_prior_inflight_poll_sample(monkeypatch: pytest.MonkeyPatch) -> None:
    """A pre-reservation response remains observable without being paired to a new request."""
    api = bare_api()
    api._stationary_encoder_capture_reserved = True
    calls: list[bool] = []
    prior_sample = {
        "node_id": 1,
        "source": "poll",
        "request_sequence": 17,
        "sequence": 42,
        "raw_encoder_counts": 100,
    }

    def read_raw_observation(_bus, _owner, _node_id, *, request_next, **_kwargs):
        calls.append(request_next)
        return prior_sample

    monkeypatch.setattr(state_motion_loop, "read_raw_encoder_observation", read_raw_observation)

    observed = api._raw_encoder_observation(
        object(), 1, timeout=0.01, request_next=True
    )

    assert calls == [False]
    assert observed["source"] == "poll"
    assert observed["request_sequence"] == 17
    assert observed["sequence"] == 42


def test_status_is_built_once_for_many_pollers_and_served_with_etag_and_gzip(monkeypatch) -> None:
    import gzip
    from http.client import HTTPConnection

    api, builds = _status_api(monkeypatch)
    server, thread, base_url = _serve_api(api)
    try:
        host, port = base_url.removeprefix("http://").split(":")
        connection = HTTPConnection(host, int(port), timeout=LONGER_THAN_A_STOP)
        # Several requests reuse one TCP connection (keep-alive).
        connection.request("GET", "/api/status", headers={"Accept-Encoding": "gzip"})
        first = connection.getresponse()
        raw = first.read()
        socket_before = connection.sock
        assert first.getheader("Content-Encoding") == "gzip" and len(raw) < 1000
        payload = json.loads(gzip.decompress(raw))
        assert payload["gimbal"]["n"] == 1
        etag = first.getheader("ETag")
        connection.request("GET", "/api/status", headers={"If-None-Match": etag})
        second = connection.getresponse()
        assert second.status == 304 and second.read() == b""
        connection.request("GET", "/api/status")
        third = connection.getresponse()
        assert json.loads(third.read())["gimbal"]["n"] == 1 and third.getheader("Content-Encoding") is None
        assert connection.sock is socket_before and len(builds) == 1
        # Health reuses the same build.
        connection.request("GET", "/api/health")
        assert connection.getresponse().read() and len(builds) == 1
        connection.close()
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_events_and_mutations_invalidate_the_shared_status(monkeypatch) -> None:
    api, builds = _status_api(monkeypatch, pad=10)
    api.status_response()
    api.status_response()
    assert len(builds) == 1
    api.invalidate_status_response()
    api.status_response()
    assert len(builds) == 2


def test_a_published_status_sweep_and_the_post_mutation_placeholder_both_invalidate_the_cache(monkeypatch) -> None:
    import threading

    api, builds = _status_api(monkeypatch, pad=10)
    api._status_lock = threading.Lock()
    api._status_wakeup = threading.Event()
    api._initial_status = lambda: {"status_refreshing": True}
    api.status_response()
    assert len(builds) == 1
    # A stop wipes the readback to the placeholder: readers must rebuild, not reuse the old body.
    api.request_status_refresh()
    api.status_response()
    assert len(builds) == 2
    api.status_response()
    assert len(builds) == 2

    # The sweep that replaces the placeholder is visible immediately, not after the cache TTL.
    api.motor_status = lambda: {"axes": [], "status_refreshing": False}
    api._update_can_transport_health = lambda payload: None
    api._recycle_bus_if_needed = lambda payload: None
    api._observe_status_health = lambda payload: None
    api._speed_safety_payload = lambda: {}
    api._can_transport_payload = lambda: {}
    api._encoder_feedback_payload = lambda: {}
    api._refresh_status_once()
    api.status_response()
    assert len(builds) == 3
