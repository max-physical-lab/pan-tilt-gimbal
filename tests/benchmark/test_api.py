from __future__ import annotations

import json
import re
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from types import SimpleNamespace

import pytest

from benchmark.api import ApiError, HttpGimbal
from benchmark.port import BenchmarkError, SetupLost
from control.motion_api_support import _serve_api, bare_api
from control_runtime import state_helpers
from gimbalctl.service.mutation_idempotency import MutationIdempotencyGate
from gimbalctl.service.status_response_cache import StatusResponseCache
from waiting import join

OWNER = "ab" * 16
PLAN = {"duration_seconds": 2.5}
IDENTITY = {"release_id": "r7", "artifact_sha256": "c" * 64, "process_started_at": "2026-10-12T03:00:00Z", "process_instance_id": OWNER,
            "process_id": 9, "artifact": "/x.py", "artifacts": {"/x.py": "c" * 64}}
COUNTERS = {
    "can_transport": {"f5_pacer": {"frames_sent": 1000, "relayed_writes": 40}},
    "encoder_feedback": {"receive": {"received_frames": 5000, "unrelated_frames": 7}},
}
MOTION = {"axes": {"1": {"state": "ready", "reference_captured": True}, "2": {"state": "ready", "reference_captured": True}}}


class Fake:
    def __init__(self) -> None:
        self.requests: list[tuple[str, str, dict | None, str | None]] = []
        self.refuse_start = 0  # answer this many path starts with the "axes not settled" 409
        self.no_motion_snapshot = False
        self.counters: dict = COUNTERS
        self.unconfirmed_starts = 0  # answer this many path starts with "CAN enable must be confirmed"
        self.bad_reference = False
        self.release: dict | None = IDENTITY
        self.can_timeouts = 0  # answer this many reference captures with the 400 "no CAN response" the API gives a silent servo
        self.stall_reads = 0  # hold this many GETs past the client's timeout (a runtime stuck behind a CAN timeout)
        self.stall_posts = 0
        self.echo_poll = True  # a runtime that knows slot polling echoes encoder_poll_hz; an older one ignores the field
        self.power: dict = {"power": {"available": True, "channels": [
            {"id": "motor_1", "watts": 3.0, "shunt_saturated": False}, {"id": "motor_2", "watts": 4.0, "shunt_saturated": False},
            {"id": "fan", "watts": 1.0, "shunt_saturated": False}]}}


@pytest.fixture()
def server():
    fake = Fake()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args) -> None:  # silence
            pass

        def _send(self, code: int, body: dict) -> None:
            data = json.dumps(body).encode()
            try:
                self.send_response(code)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass  # the client gave up on a stalled request

        def do_GET(self) -> None:  # noqa: N802
            fake.requests.append(("GET", self.path, None, None))
            if fake.stall_reads > 0:
                fake.stall_reads -= 1
                time.sleep(0.6)
            if self.path == "/api/status":
                gimbal = {"control_owner_instance_id": OWNER, "control_owner_time_unix_ms": int(time.time() * 1000), "runtime_release": fake.release}
                self._send(200, {"gimbal": gimbal if fake.no_motion_snapshot else gimbal | {"motion_control": MOTION} | fake.counters})
            elif self.path.startswith("/api/motion/position/path/status"):
                self._send(200, {"path": {"state": "running"}})
            elif "/trace" in self.path or "/encoder-trace" in self.path:
                self._send(200, {"samples": [{"sequence": 7, "monotonic": 1.0}], "latest_sequence": 99})
            elif self.path == "/api/power-monitor/status":
                self._send(200, fake.power)
            else:
                self._send(404, {})

        def do_POST(self) -> None:  # noqa: N802
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            fake.requests.append(("POST", self.path, body, self.headers.get("Idempotency-Key")))
            if fake.stall_posts > 0:
                fake.stall_posts -= 1
                time.sleep(0.6)
            if self.path == "/api/motion/position/reference" and fake.bad_reference:
                self._send(400, {"status": "error", "error": "ValueError", "message": "axis has no encoder reading"})
            elif self.path == "/api/motion/position/reference" and fake.can_timeouts > 0:
                fake.can_timeouts -= 1
                self._send(400, {"status": "error", "error": "CanTimeout", "message": "no CAN response 0x3a from ID 0x002"})
            elif self.path == "/api/motion/position/path" and body["action"] == "start" and fake.unconfirmed_starts > 0:
                fake.unconfirmed_starts -= 1
                self._send(409, {"status": "blocked", "reason": "CAN enable must be confirmed for both axes"})
            elif self.path == "/api/motion/position/path" and body["action"] == "start" and fake.refuse_start > 0:
                fake.refuse_start -= 1
                self._send(409, {"error": "active_t_ref_target_not_supported"})
            elif self.path == "/api/motion/position/path" and body["action"] == "start":
                self._send(200, {"path": PLAN} | ({"encoder_poll_hz": body.get("encoder_poll_hz")} if fake.echo_poll else {}))
            else:
                self._send(200, {"status": "ok"})

    httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield fake, f"http://127.0.0.1:{httpd.server_port}"
    httpd.shutdown()
    httpd.server_close()


def test_every_mutation_carries_a_well_formed_idempotency_key(server) -> None:
    fake, url = server
    gimbal = HttpGimbal(url, None)
    gimbal.release(1)
    gimbal.cancel_path()
    keys = [key for method, _, _, key in fake.requests if method == "POST"]
    assert len(keys) == 2 and all(re.fullmatch(rf"{OWNER}\.[0-9a-z]+\.[0-9a-f]{{32}}", key) for key in keys) and keys[0] != keys[1]
    assert fake.requests[1][2] == {"node_id": 1}


def test_start_path_waits_out_the_not_settled_conflict_and_sends_the_documented_body(server) -> None:
    fake, url = server
    fake.refuse_start = 2
    response = HttpGimbal(url, None).start_path([(10.0, -5.0)], 4.0, 200)
    starts = [r for r in fake.requests if r[1] == "/api/motion/position/path"]
    assert len(starts) == 3 and response["path"]["duration_seconds"] == 2.5
    assert starts[-1][2] == {"action": "start", "t_ref_seconds": 4.0, "update_rate_hz": 200, "wait_seconds": 60.0, "waypoints": [{"pan_degrees": 10.0, "tilt_degrees": -5.0}]}


def test_start_path_waits_for_a_missed_enable_ack_to_be_refilled(server, monkeypatch) -> None:
    fake, url = server
    monkeypatch.setattr("benchmark.api.time.sleep", lambda _s: None)
    fake.unconfirmed_starts = 3
    response = HttpGimbal(url, None).start_path([(10.0, -5.0)], 4.0, 200)
    assert len([r for r in fake.requests if r[1] == "/api/motion/position/path"]) == 4 and response["path"]["duration_seconds"] == 2.5
    fake.unconfirmed_starts = 10**6  # an ack that never comes is the caller's problem once the grace period is over
    monkeypatch.setattr("benchmark.api.ACK_RETRY_SECONDS", -1.0)
    with pytest.raises(ApiError, match="CAN enable must be confirmed"):
        HttpGimbal(url, None).start_path([(10.0, -5.0)], 4.0, 200)


def test_http_errors_surface_with_their_status(server) -> None:
    _, url = server
    with pytest.raises(ApiError) as caught:
        HttpGimbal(url, None)._request(url, "/missing")
    assert caught.value.status == 404


def test_trace_pages_respect_each_endpoints_row_cap(server) -> None:
    fake, url = server
    gimbal = HttpGimbal(url, None)
    assert gimbal.command_rows(1, 5) == ([{"sequence": 7, "monotonic": 1.0}], 7)
    gimbal.encoder_rows(2, 0)
    paths = [r[1] for r in fake.requests]
    assert "/api/motion/position/trace?axis=1&after_sequence=5&limit=512" in paths  # the F5 trace rejects limit > 2048
    assert "/api/motion/position/encoder-trace?axis=2&after_sequence=0&limit=512" in paths


def test_power_reading_and_unreachable_server(server) -> None:
    fake, url = server
    reading = HttpGimbal(url, url).power()
    assert reading is not None and reading.motor_watts == {1: 3.0, 2: 4.0} and reading.total_watts == 7.0 and not reading.saturated
    assert HttpGimbal(url, None).power() is None
    with pytest.raises(BenchmarkError, match="failed"):
        HttpGimbal("http://127.0.0.1:1", None, timeout=0.5).status()


def test_motion_snapshot_is_the_runtimes_own_and_its_absence_is_an_error(server) -> None:
    fake, url = server
    assert HttpGimbal(url, None).motion_snapshot() == MOTION
    fake.no_motion_snapshot = True
    with pytest.raises(BenchmarkError, match="no motion_control"):
        HttpGimbal(url, None).motion_snapshot()


def test_the_client_has_no_motion_limit_controls(server) -> None:
    _, url = server
    assert not [name for name in dir(HttpGimbal(url, None)) if "limit" in name.lower()]


def test_a_stalled_read_is_repeated_but_a_stalled_command_never_is(server) -> None:
    fake, url = server
    gimbal = HttpGimbal(url, None, timeout=0.3)
    fake.stall_reads = 2
    assert gimbal.path_state() == "running" and gimbal.read_retries == 2
    fake.stall_reads = 3
    with pytest.raises(ApiError, match="timed out"):
        gimbal.path_state()
    fake.requests.clear()
    fake.stall_posts = 1
    with pytest.raises(ApiError):
        gimbal.enable_axis(1)
    assert [r[0] for r in fake.requests].count("POST") == 1  # one attempt: repeating a command could move the gimbal twice


def test_setup_commands_wait_out_a_silent_servo_but_other_errors_surface(server) -> None:
    fake, url = server
    gimbal = HttpGimbal(url, None)
    fake.can_timeouts = 2
    gimbal.capture_reference(2)
    assert [r[1] for r in fake.requests if r[0] == "POST"].count("/api/motion/position/reference") == 3
    fake.requests.clear()
    fake.bad_reference = True
    with pytest.raises(ApiError) as caught:  # anything other than a transient refusal is the caller's problem, at once
        gimbal.capture_reference(2)
    assert caught.value.status == 400 and [r[1] for r in fake.requests if r[0] == "POST"] == ["/api/motion/position/reference"]


def test_the_enable_probe_waits_out_axes_that_are_not_settled_yet(server) -> None:
    fake, url = server
    fake.refuse_start = 2  # the runtime answers the first two path starts with the 'not settled' 409
    HttpGimbal(url, None).confirm_enabled()
    assert [r[1] for r in fake.requests if r[0] == "POST"].count("/api/motion/position/path") == 3


def test_the_unsafe_period_flag_is_sent_only_when_the_operator_asked_for_it(server) -> None:
    fake, url = server
    gimbal = HttpGimbal(url, None)
    gimbal.set_encoder_auto_return(1, 4)
    gimbal.set_encoder_auto_return(2, 2, allow_unsafe=True)
    bodies = [r[2] for r in fake.requests if r[1] == "/api/motor/encoder-auto-return"]
    assert bodies == [{"node_id": 1, "period_ms": 4}, {"node_id": 2, "period_ms": 2, "allow_unsafe_period": True}]


def test_confirm_enabled_probes_with_a_path_that_plans_nothing_and_names_a_lost_ack(server) -> None:
    fake, url = server
    gimbal = HttpGimbal(url, None)
    gimbal.confirm_enabled()
    probe = [r for r in fake.requests if r[0] == "POST"][-1][2]
    assert probe["action"] == "start" and probe["waypoints"] == [{"pan_degrees": 0.0, "tilt_degrees": 0.0}]
    fake.unconfirmed_starts = 1
    with pytest.raises(SetupLost, match="enable ack"):
        gimbal.confirm_enabled()


def test_can_counters_come_from_the_status_page_and_a_missing_one_is_not_fatal(server) -> None:
    fake, url = server
    gimbal = HttpGimbal(url, None)
    reading = gimbal.can_counters()
    assert (reading.f5_stream_frames, reading.relayed_frames, reading.rx_frames, reading.rx_unrelated) == (1000, 40, 5000, 7)
    assert (reading.rx_errors, reading.rx_invalid, reading.adapter_bell) == (0, 0, 0)  # a runtime that does not publish the error counters reads as none
    assert reading.pacer_age_s is None  # nor the age of the snapshot that carries the pacer counters
    fake.counters = COUNTERS | {"status_age_seconds": 2.5}
    assert gimbal.can_counters().pacer_age_s == 2.5
    fake.counters = COUNTERS | {"status_age_seconds": 2.5, "can_transport": COUNTERS["can_transport"] | {"age_seconds": 0.0}}
    assert gimbal.can_counters().pacer_age_s == 0.0  # a runtime that reads the counters for each page dates them itself
    fake.counters = {"can_transport": COUNTERS["can_transport"], "encoder_feedback": {"receive": {"received_frames": 6, "unrelated_frames": 0, "receive_errors": 3, "invalid_frames": 2}, "adapter": {"bell": 4}}}
    assert (gimbal.can_counters().rx_errors, gimbal.can_counters().rx_invalid, gimbal.can_counters().adapter_bell) == (3, 2, 4)
    fake.counters = {"can_transport": {}}  # an older runtime without the counters: the observation is secondary
    assert gimbal.can_counters() is None
    assert HttpGimbal("http://127.0.0.1:1", None, timeout=0.3).can_counters() is None


@pytest.mark.parametrize("release", [None, {}, IDENTITY | {"release_id": None}])
def test_a_runtime_that_cannot_name_its_release_is_an_error(server, release) -> None:
    fake, url = server
    fake.release = release
    with pytest.raises(BenchmarkError, match="names no runtime release"):
        HttpGimbal(url, None).release_identity()


@pytest.fixture()
def installed(monkeypatch, request):
    """The control API that the release tooling installs, behind its real handler; only what would talk to CAN or the host is replaced."""
    api = bare_api()
    api.runtime_identity = IDENTITY
    api._mutation_idempotency = MutationIdempotencyGate(OWNER)
    api._status_lock, api._status_payload, api._status_updated_at = threading.Lock(), {}, 0.0
    api.experiment_runtime = SimpleNamespace(snapshot=dict)
    for part in ("system_health_snapshot", "observability_snapshot"):
        setattr(api, part, dict)
    api._can_transport_payload = lambda: {"f5_pacer": {"frames_sent": round(time.monotonic() * 1000)}}  # 1000 frames a second
    api._encoder_feedback_payload = lambda: {"receive": {"received_frames": 5, "unrelated_frames": 0}}
    api._status_response_cache = StatusResponseCache(api._build_status_response, ttl_seconds=getattr(request, "param", 0.0))
    monkeypatch.setattr(state_helpers, "camera_status", dict)
    api._active_speed_nodes = lambda: []
    api.request_status_refresh = lambda: None
    api.set_can_enable = lambda node, enabled: {"node_id": node, "enabled": enabled}
    api.set_encoder_auto_return = lambda node, period_ms, _allow_unsafe: (HTTPStatus.OK, {"node_id": node, "period_ms": period_ms})
    api.capture_position_reference = lambda node, **_limits: api.motion_runtime.capture_reference(node, coordinate_counts=0, speed_rpm=0)
    httpd, thread, url = _serve_api(api)
    yield url
    httpd.shutdown()
    httpd.server_close()
    join(thread)


def test_the_installed_control_api_names_its_release_and_serves_every_route_a_run_uses(installed) -> None:
    gimbal = HttpGimbal(installed, None)
    assert gimbal.release_identity() == {
        "release_id": "r7", "artifact_sha256": "c" * 64, "process_started_at": "2026-10-12T03:00:00Z", "process_instance_id": OWNER,
    }
    for node in (1, 2):
        gimbal.enable_axis(node)
        gimbal.set_encoder_auto_return(node, 0)
        gimbal.capture_reference(node)
    assert gimbal.motion_snapshot()["axes"]["1"]["reference_captured"]
    assert gimbal.can_counters().rx_frames == 5
    gimbal.confirm_enabled(200, 100)
    assert gimbal.start_path([(3.0, 2.0)], 5.0, 200, 100)["status"] == "accepted"
    assert gimbal.path_state() == "running"
    assert gimbal.encoder_rows(1, 0) == gimbal.command_rows(1, 0) == ([], 0)
    gimbal.cancel_path()
    with pytest.raises(ApiError, match="409"):  # the axis has not come to rest: the route answers, and refuses
        gimbal.release(1)


def test_a_path_start_may_take_far_longer_than_an_ordinary_request(server, monkeypatch) -> None:
    fake, url = server
    fake.stall_posts = 1  # the runtime plans the whole path before it answers: 0.6 s here is "long" against a 0.3 s read timeout
    gimbal = HttpGimbal(url, None, timeout=0.3)
    with pytest.raises(ApiError):
        gimbal.enable_axis(1)  # an ordinary command gives up on the stall ...
    fake.stall_posts = 1
    assert gimbal.start_path([(10.0, -5.0)], 4.0, 200)["path"]["duration_seconds"] == 2.5  # ... a path start waits for it


def test_the_polling_rate_is_sent_with_the_path_only_when_asked_for(server) -> None:
    fake, url = server
    gimbal = HttpGimbal(url, None)
    gimbal.start_path([(10.0, -5.0)], 4.0, 500)
    assert "encoder_poll_hz" not in [r for r in fake.requests if r[1] == "/api/motion/position/path"][-1][2]
    response = gimbal.start_path([(10.0, -5.0)], 4.0, 500, encoder_poll_hz=250)
    assert [r for r in fake.requests if r[1] == "/api/motion/position/path"][-1][2]["encoder_poll_hz"] == 250 and response["encoder_poll_hz"] == 250


def test_the_enable_probe_asks_the_runtime_to_take_the_polling_rate_and_refuses_one_that_ignores_it(server) -> None:
    fake, url = server
    gimbal = HttpGimbal(url, None)
    gimbal.confirm_enabled(rate_hz=500, encoder_poll_hz=250)
    probe = [r for r in fake.requests if r[1] == "/api/motion/position/path"][-1][2]
    assert probe["update_rate_hz"] == 500 and probe["encoder_poll_hz"] == 250
    gimbal.confirm_enabled()
    assert "encoder_poll_hz" not in [r for r in fake.requests if r[1] == "/api/motion/position/path"][-1][2]  # a run without polling probes as it always did
    fake.echo_poll = False
    with pytest.raises(BenchmarkError, match="predates slot polling"):
        gimbal.confirm_enabled(rate_hz=500, encoder_poll_hz=250)
    gimbal.confirm_enabled(rate_hz=500)  # without a polling rate there is nothing to echo


def test_a_counter_reading_covers_the_whole_request_it_came_from(server) -> None:
    _, url = server
    gimbal = HttpGimbal(url, None)
    gimbal.clock = iter([10.0, 13.0]).__next__  # when the request was sent, and when its answer was there
    reading = gimbal.can_counters()
    assert (reading.t - reading.t_error_s, reading.t + reading.t_error_s) == (10.0, 13.0)


def test_the_slot_poll_counters_are_read_from_the_pacer_and_the_feedback_axes(server) -> None:
    fake, url = server
    fake.counters = {
        "can_transport": {"f5_pacer": {"frames_sent": 1000, "relayed_writes": 40, "polls_scheduled": 520, "polls_sent": 500, "polls_fenced": 15, "polls_failed": 2, "slot_polls": {"skipped": 4, "errors": 1}}},
        "encoder_feedback": {"receive": {"received_frames": 5000, "unrelated_frames": 7}, "axes": {"1": {"poll_timeouts": 3, "poll_ambiguous_replies": 1}, "2": {"poll_timeouts": 2, "poll_ambiguous_replies": 0}}},
    }
    reading = HttpGimbal(url, None).can_counters()
    assert (reading.polls_scheduled, reading.polls_sent, reading.polls_fenced, reading.polls_failed) == (520, 500, 15, 2)
    assert (reading.poll_slots_skipped, reading.poll_timeouts, reading.poll_ambiguous_replies) == (5, 5, 1)


@pytest.mark.parametrize("installed", [1.0], indirect=True)  # the lifetime the runtime gives its shared status page
def test_a_shared_status_page_is_dated_by_when_it_was_built(installed) -> None:
    HttpGimbal(installed, None).status()  # another poller has the page built
    time.sleep(0.7)

    gimbal = HttpGimbal(installed, None)
    reading = gimbal.can_counters()

    counted_at = reading.f5_stream_frames / 1000
    assert abs(reading.t - reading.pacer_age_s - counted_at) < reading.t_error_s + 0.2
    assert abs(gimbal._offset_ms) < 200, "both ends of this test share one clock"
