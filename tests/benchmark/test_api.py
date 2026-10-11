from __future__ import annotations

import json
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from benchmark.api import ApiError, HttpGimbal, parse_plan
from benchmark.port import BenchmarkError, SetupLost

OWNER = "ab" * 16
PLAN = {
    "duration_seconds": 2.5, "minimum_duration_seconds_from_configured_limits": 2.0,
    "planned_peaks_by_axis": {
        "1": {"velocity_degrees_per_second": 10.0, "acceleration_degrees_per_second_squared": 20.0, "jerk_degrees_per_second_cubed": 30.0},
        "2": {"velocity_degrees_per_second": 1.0, "acceleration_degrees_per_second_squared": 2.0, "jerk_degrees_per_second_cubed": 3.0},
    },
}


PREVIEW = {  # the preview's own shape: peaks live under axes[n].peaks, the minimum duration has a shorter name
    "status": "ok", "duration_seconds": 2.5, "minimum_duration_seconds": 2.0,
    "axes": {
        "1": {"peaks": PLAN["planned_peaks_by_axis"]["1"], "limits": {}},
        "2": {"peaks": PLAN["planned_peaks_by_axis"]["2"], "limits": {}},
    },
}


class Fake:
    def __init__(self) -> None:
        self.requests: list[tuple[str, str, dict | None, str | None]] = []
        self.refuse_start = 0  # answer this many path starts with the "axes not settled" 409
        self.preview_blocked = 0  # answer this many previews with "blocked: not idle and settled"
        self.preview_missing_reference = False
        self.refuse_limits = 0  # answer this many limit changes with the "idle and settled" 409
        self.unconfirmed_starts = 0  # answer this many path starts with "CAN enable must be confirmed"
        self.bad_reference = False
        self.can_timeouts = 0  # answer this many reference captures with the 400 "no CAN response" the API gives a silent servo
        self.stall_reads = 0  # hold this many GETs past the client's timeout (a runtime stuck behind a CAN timeout)
        self.stall_posts = 0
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
                self._send(200, {"gimbal": {"control_owner_instance_id": OWNER, "control_owner_time_unix_ms": int(time.time() * 1000)}})
            elif self.path.startswith("/api/motion/position/path/status"):
                self._send(200, {"path": {"state": "running"}})
            elif self.path.startswith("/api/motion/position/preview"):
                if fake.preview_blocked > 0:
                    fake.preview_blocked -= 1
                    self._send(200, {"status": "blocked", "reason": "T_ref scaling requires both axes idle and settled"})
                elif fake.preview_missing_reference:
                    self._send(200, {"status": "blocked", "reason": "capture a position reference for axis 1 first"})
                else:
                    self._send(200, PREVIEW)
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
            elif self.path == "/api/motion/limits" and fake.refuse_limits > 0:
                fake.refuse_limits -= 1
                self._send(409, {"reason": "limits can only change while the axis is idle and settled"})
            elif self.path == "/api/motion/position/path" and body["action"] == "start" and fake.unconfirmed_starts > 0:
                fake.unconfirmed_starts -= 1
                self._send(409, {"status": "blocked", "reason": "CAN enable must be confirmed for both axes"})
            elif self.path == "/api/motion/position/path" and body["action"] == "start" and fake.refuse_start > 0:
                fake.refuse_start -= 1
                self._send(409, {"error": "active_t_ref_target_not_supported"})
            elif self.path == "/api/motion/position/path" and body["action"] == "start":
                self._send(200, {"path": PLAN})
            else:
                self._send(200, {"status": "ok"})

    httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield fake, f"http://127.0.0.1:{httpd.server_port}"
    httpd.shutdown()
    httpd.server_close()


def test_parse_plan_reads_peaks_from_either_nesting() -> None:
    nested, flat = parse_plan({"path": PLAN}), parse_plan(PLAN)
    assert nested.duration_s == flat.duration_s == 2.5 and nested.peaks[1] == (10.0, 20.0, 30.0) and nested.minimum_duration_s == 2.0
    with pytest.raises(BenchmarkError, match="no duration/peaks"):
        parse_plan({"path": {"duration_seconds": 1.0}})


def test_every_mutation_carries_a_well_formed_idempotency_key(server) -> None:
    fake, url = server
    gimbal = HttpGimbal(url, None)
    gimbal.set_limits(1, 60.0, 300.0, 3000.0)
    gimbal.cancel_path()
    keys = [key for method, _, _, key in fake.requests if method == "POST"]
    assert len(keys) == 2 and all(re.fullmatch(rf"{OWNER}\.[0-9a-z]+\.[0-9a-f]{{32}}", key) for key in keys) and keys[0] != keys[1]
    assert fake.requests[1][2] == {"node_id": 1, "max_velocity_dps": 60.0, "max_acceleration_dps2": 300.0, "max_jerk_dps3": 3000.0}


def test_start_path_waits_out_the_not_settled_conflict_and_sends_the_documented_body(server) -> None:
    fake, url = server
    fake.refuse_start = 2
    plan = HttpGimbal(url, None).start_path([(10.0, -5.0)], 4.0, 200)
    starts = [r for r in fake.requests if r[1] == "/api/motion/position/path"]
    assert len(starts) == 3 and plan.duration_s == 2.5
    assert starts[-1][2] == {"action": "start", "t_ref_seconds": 4.0, "update_rate_hz": 200, "waypoints": [{"pan_degrees": 10.0, "tilt_degrees": -5.0}]}


def test_start_path_waits_for_a_missed_enable_ack_to_be_refilled(server, monkeypatch) -> None:
    fake, url = server
    monkeypatch.setattr("benchmark.api.time.sleep", lambda _s: None)
    fake.unconfirmed_starts = 3
    plan = HttpGimbal(url, None).start_path([(10.0, -5.0)], 4.0, 200)
    assert len([r for r in fake.requests if r[1] == "/api/motion/position/path"]) == 4 and plan.duration_s == 2.5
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


def test_limit_changes_wait_for_the_axis_to_settle(server) -> None:
    fake, url = server
    fake.refuse_limits = 2
    HttpGimbal(url, None).set_limits(1, 60.0, 300.0, 3000.0)
    assert len([r for r in fake.requests if r[1] == "/api/motion/limits"]) == 3


def test_preview_shape_is_parsed_and_a_busy_planner_is_waited_for(server) -> None:
    fake, url = server
    fake.preview_blocked = 2
    plan = HttpGimbal(url, None).preview(10.0, 5.0, 4.0, 200)
    assert plan.duration_s == 2.5 and plan.minimum_duration_s == 2.0 and plan.peaks[1] == (10.0, 20.0, 30.0)
    assert len([r for r in fake.requests if "/preview" in r[1]]) == 3
    fake.preview_missing_reference = True
    with pytest.raises(BenchmarkError, match="capture a position reference"):
        HttpGimbal(url, None).preview(10.0, 5.0, 4.0, 200)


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


def test_confirm_enabled_probes_with_a_path_that_plans_nothing_and_names_a_lost_ack(server) -> None:
    fake, url = server
    gimbal = HttpGimbal(url, None)
    gimbal.confirm_enabled()
    probe = [r for r in fake.requests if r[0] == "POST"][-1][2]
    assert probe["action"] == "start" and probe["waypoints"] == [{"pan_degrees": 0.0, "tilt_degrees": 0.0}]
    fake.unconfirmed_starts = 1
    with pytest.raises(SetupLost, match="enable ack"):
        gimbal.confirm_enabled()
