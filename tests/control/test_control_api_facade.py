from __future__ import annotations

import importlib.util
import hashlib
import json
from http import HTTPStatus
from http.server import ThreadingHTTPServer
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from gimbalctl.service.control_rpc import (
    ControlRpcNotSent,
    ControlRpcOutcomeUnknown,
    ControlRpcTimeout,
    RpcReply,
    UnixJsonRpcClient,
)
from gimbalctl.motion.runtime import PlannedMotionRuntime
from control.control_rpc_support import running_rpc_server
from waiting import LONGER_THAN_A_STOP, join


TEST_OWNER_ID = "d" * 32


def _noop_speed_trace() -> SimpleNamespace:
    return SimpleNamespace(
        extend_sample_window=lambda *args, **kwargs: None,
        clear_sample_window=lambda *args, **kwargs: None,
        wake=lambda: None,
    )



def control_key(value: str) -> str:
    timestamp_ms = time.time_ns() // 1_000_000
    timestamp = ""
    digits = "0123456789abcdefghijklmnopqrstuvwxyz"
    while timestamp_ms:
        timestamp_ms, remainder = divmod(timestamp_ms, 36)
        timestamp = digits[remainder] + timestamp
    nonce = hashlib.sha256(value.encode()).hexdigest()[:32]
    return f"{TEST_OWNER_ID}.{timestamp}.{nonce}"


FACADE_PATH = Path(__file__).parents[2] / "tools" / "gimbal_control_api_facade.py"
SPEC = importlib.util.spec_from_file_location("gimbal_control_api_facade_test", FACADE_PATH)
assert SPEC is not None and SPEC.loader is not None
facade_module = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = facade_module
SPEC.loader.exec_module(facade_module)


class FakeRpcClient:
    def __init__(self, response=None, error=None):
        self.response = response or {
            "http_status": 200,
            "body": {"status": "ok", "axes": [], "motor_power": {"enabled": True}},
            "runtime": {"release_id": "core-release"},
        }
        self.error = error
        self.calls = []

    def call(self, operation, payload, *, request_id, timeout=None):
        self.timeout = timeout
        self.calls.append((operation, payload, request_id))
        if self.error:
            raise self.error
        return self.response


def test_status_route_keeps_public_shape_and_adds_camera_without_recording(monkeypatch) -> None:
    client = FakeRpcClient({
        "http_status": 200,
        "body": {"status": "ok", "axes": [], "motor_power": {"enabled": True}, "control_owner_instance_id": TEST_OWNER_ID},
        "runtime": {"process_instance_id": TEST_OWNER_ID},
    })
    monkeypatch.setattr(
        facade_module.gimbal_camera_host,
        "camera_status",
        lambda: {"enabled": False, "state": "inactive"},
    )
    facade = facade_module.GimbalFacade(client, {"release_id": "api-release"})

    reply = facade.get("/api/status", {}, "status-req-001")

    assert reply.status == HTTPStatus.OK
    assert reply.body["status"] == "ok"
    assert reply.body["gimbal"]["camera"]["state"] == "inactive"
    assert reply.body["gimbal"]["control_owner_instance_id"] == TEST_OWNER_ID
    assert reply.body["gimbal"]["recording"] == {"enabled": False, "state": "錄影功能已移除"}
    assert client.calls == [("health.snapshot", {}, "status-req-001")]


def test_facade_starts_and_closes_its_camera_status_cache(monkeypatch, capsys) -> None:
    events: list[str] = []
    identity_arguments: dict[str, object] = {}

    class FakeCache:
        def start(self) -> None:
            events.append("camera_start")

        def close(self) -> None:
            events.append("camera_close")

    class FakeServer:
        def __init__(self, *_args, **_kwargs) -> None:
            self.facade = None

        def serve_forever(self) -> None:
            events.append("serve")
            raise KeyboardInterrupt

        def server_close(self) -> None:
            events.append("server_close")

    def runtime_identity(main_file, *, component, artifact_paths):
        identity_arguments.update(
            main_file=main_file,
            component=component,
            artifact_paths=artifact_paths,
        )
        return {"release_id": "facade-test"}

    monkeypatch.setattr(facade_module, "ThreadingHTTPServer", FakeServer)
    monkeypatch.setattr(facade_module.gimbal_camera_host, "CAMERA_STATUS_CACHE", FakeCache())
    monkeypatch.setattr(facade_module, "runtime_release_identity", runtime_identity)
    monkeypatch.setattr(facade_module.sys, "argv", ["gimbal_control_api_facade", "--port", "0"])

    assert facade_module.main() == 0

    assert events == ["camera_start", "serve", "server_close", "camera_close"]
    assert identity_arguments["component"] == "gimbal-api-facade"
    assert Path(facade_module.gimbal_camera_host.__file__) in identity_arguments["artifact_paths"]
    capsys.readouterr()


def test_motor_speed_route_passes_exact_request_identity_once() -> None:
    client = FakeRpcClient({"http_status": 200, "body": {"status": "ok"}, "runtime": {}})
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post(
        "/api/motor/speed",
        {"node_id": "1", "speed_rpm": "125", "wait_seconds": 2, "operator_claim": "c1"},
        "speed-req-abc",
        "100.64.0.8",
    )

    assert reply.status == HTTPStatus.OK
    assert client.calls == [
        (
            "motor.speed",
            {
                "node_id": 1,
                "client": "100.64.0.8",
                "angular_velocity_rad_s": pytest.approx(125 * 2 * 3.141592653589793 / 360),
                "wait_seconds": 2.0,
                "operator_claim": "c1",
            },
            "speed-req-abc",
        )
    ]


def test_motor_speed_route_passes_canonical_platform_rate_unchanged() -> None:
    client = FakeRpcClient({"http_status": 200, "body": {"status": "ok"}, "runtime": {}})
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post(
        "/api/motor/speed",
        {"node_id": 2, "angular_velocity_rad_s": -0.25, "wait_seconds": 1.5},
        "speed-req-rads-01",
        None,
    )

    assert reply.status == HTTPStatus.OK
    operation, payload, request_id = client.calls[0]
    assert operation == "motor.speed"
    assert payload["angular_velocity_rad_s"] == -0.25
    assert payload["node_id"] == 2
    assert request_id == "speed-req-rads-01"
    assert payload["wait_seconds"] == client.timeout == 1.5, "the facade must not give up before its sender does"


@pytest.mark.parametrize(
    ("path", "payload", "operation", "expected_payload"),
    [
        (
            "/api/motion/position/reference",
            {"node_id": "2", "minimum_angle_deg": -90, "maximum_angle_deg": 180},
            "motion.reference",
            {"node_id": 2, "minimum_angle_deg": -90.0, "maximum_angle_deg": 180.0},
        ),
        (
            "/api/motion/position/target",
            {"node_id": 2, "target_degrees": 45.5, "wait_seconds": 2.0},
            "motion.target",
            {"node_id": 2, "target_degrees": 45.5, "wait_seconds": 2.0},
        ),
        (
            "/api/motor/speed/claim",
            {"node_id": 1, "replaces": None, "wait_seconds": 2.0},
            "motor.speed_claim",
            {"node_id": 1, "replaces": None, "wait_seconds": 2.0},
        ),
        (
            "/api/motion/position/stop",
            {"node_id": 1},
            "motion.stop",
            {"node_id": 1},
        ),
        (
            "/api/motion/position/release",
            {"node_id": 1},
            "motion.release",
            {"node_id": 1},
        ),
    ],
)
def test_planned_position_routes_proxy_one_mutation(
    path, payload, operation, expected_payload
) -> None:
    client = FakeRpcClient({"http_status": 200, "body": {"status": "ok"}, "runtime": {}})
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post(path, payload, "position-req-001", "100.64.0.8")

    assert reply.status == HTTPStatus.OK
    assert client.calls == [(operation, expected_payload, "position-req-001")]


def test_planned_position_routes_reject_boolean_angle_values() -> None:
    client = FakeRpcClient()
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post(
        "/api/motion/position/target",
        {"node_id": 2, "target_degrees": True},
        "position-req-002",
        "100.64.0.8",
    )

    assert reply.status == HTTPStatus.BAD_REQUEST
    assert client.calls == []


def test_pose_path_facade_uses_status_and_mutation_rpc_allowlist() -> None:
    client = FakeRpcClient({"http_status": 200, "body": {"status": "accepted"}, "runtime": {}})
    facade = facade_module.GimbalFacade(client, {})

    status = facade.get("/api/motion/position/path/status", {}, "path-status-001")
    started = facade.post(
        "/api/motion/position/path",
        {
            "action": "start",
            "wait_seconds": 2,
            "waypoints": [{"pan_degrees": 10, "tilt_degrees": -20}],
            "t_ref_seconds": 2.0,
            "update_rate_hz": 200,
        },
        "path-start-0001",
        "100.64.0.8",
    )
    retargeted = facade.post(
        "/api/motion/position/path",
        {
            "action": "retarget_latest",
            "wait_seconds": 2,
            "waypoints": [{"pan_degrees": -5, "tilt_degrees": 8}],
        },
        "path-retarget-01",
        "100.64.0.8",
    )
    cancelled = facade.post(
        "/api/motion/position/path",
        {"action": "cancel"},
        "path-cancel-0001",
        "100.64.0.8",
    )

    assert status.status == HTTPStatus.OK
    assert started.status == retargeted.status == cancelled.status == HTTPStatus.OK
    assert [call[:2] for call in client.calls] == [
        ("motion_path.snapshot", {}),
        (
            "motion.path",
            {
                "action": "start",
                "wait_seconds": 2,
                "waypoints": [{"pan_degrees": 10.0, "tilt_degrees": -20.0}],
                "t_ref_seconds": 2.0,
                "update_rate_hz": 200,
            },
        ),
        (
            "motion.path",
            {
                "action": "retarget_latest",
                "wait_seconds": 2,
                "waypoints": [{"pan_degrees": -5.0, "tilt_degrees": 8.0}],
            },
        ),
        ("motion.path", {"action": "cancel"}),
    ]
    assert client.calls[1][2] == "path-start-0001"
    assert client.calls[2][2] == "path-retarget-01"
    assert client.calls[3][2] == "path-cancel-0001"


def test_path_start_facade_forwards_encoder_poll_hz_and_refuses_a_bad_one_before_the_rpc() -> None:
    client = FakeRpcClient({"http_status": 200, "body": {"status": "accepted"}, "runtime": {}})
    facade = facade_module.GimbalFacade(client, {})
    path = {"action": "start", "wait_seconds": 2, "waypoints": [{"pan_degrees": 10, "tilt_degrees": -20}], "t_ref_seconds": 2.0, "update_rate_hz": 200}

    assert facade.post("/api/motion/position/path", {**path, "encoder_poll_hz": 100}, "path-poll-00001", "100.64.0.8").status == HTTPStatus.OK
    assert client.calls[-1][1]["encoder_poll_hz"] == 100
    calls_before = len(client.calls)
    for bad in (150, 25, 400, True, "100"):
        reply = facade.post("/api/motion/position/path", {**path, "encoder_poll_hz": bad}, f"path-poll-bad-{bad!r}", "100.64.0.8")
        assert reply.status == HTTPStatus.BAD_REQUEST and "encoder_poll_hz" in reply.body["message"], bad
    assert len(client.calls) == calls_before


def test_pose_path_facade_rejects_cancel_payload_fields_other_than_action() -> None:
    client = FakeRpcClient()
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post(
        "/api/motion/position/path",
        {"action": "cancel", "t_ref_seconds": 1.0},
        "path-cancel-invalid",
        "100.64.0.8",
    )

    assert reply.status == HTTPStatus.BAD_REQUEST
    assert "cancel accepts only the action field" in reply.body["message"]
    assert client.calls == []


def test_real_facade_rpc_core_path_supports_t_ref_conflict_and_latest_wins_runtime() -> None:
    core_path = Path(__file__).parents[2] / "tools" / "gimbal_control_core.py"
    core_spec = importlib.util.spec_from_file_location("gimbal_control_core_path_integration", core_path)
    assert core_spec is not None and core_spec.loader is not None
    core_module = importlib.util.module_from_spec(core_spec)
    sys.modules[core_spec.name] = core_module
    core_spec.loader.exec_module(core_module)

    state = object.__new__(facade_module.api.ApiState)
    state._motor_command_gate = threading.RLock()
    state._position_setpoint_gate = threading.RLock()
    state._experiment_lock = threading.RLock()
    state._experiment_session_id = None
    state._experiment_motion_mode = None
    state._can_enabled_lock = threading.Lock()
    state._can_enabled_cache = {1: True, 2: True}
    state.speed_lease_registry = facade_module.api.SpeedLeaseRegistry(
        facade_module.api.AXES,
        lease_seconds=facade_module.api.SPEED_LEASE_SECONDS,
    )
    state._speed_trace = _noop_speed_trace()
    state.motion_runtime = PlannedMotionRuntime()
    state._f5_stream = facade_module.api.PacedF5Stream(state.motion_runtime, state._position_setpoint_gate)
    state._t_ref_path_diagnostics = None
    state.motor_power = SimpleNamespace(read=lambda: SimpleNamespace(logical_on=True))
    state.speed_claims = []
    state.speed_leases = []
    state._claim_speed = lambda node_id: state.speed_claims.append(node_id)
    state._set_speed_lease = lambda node_id, value: state.speed_leases.append((node_id, value))
    state._record_event = lambda *args, **kwargs: None
    state.request_status_refresh = lambda: None
    state.position_control_service = state._build_position_control_service()
    for node_id, bounds in ((1, (-60, 60)), (2, (-180, 180))):
        state.motion_runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=bounds[0],
            maximum_angle_deg=bounds[1],
            now=0.0,
        )

    operations = core_module.ControlOperations(state, {"process_instance_id": TEST_OWNER_ID})
    with running_rpc_server(operations, owner_id=TEST_OWNER_ID) as (socket_path, _):
        http_server = ThreadingHTTPServer(("127.0.0.1", 0), facade_module.Handler)
        http_server.facade = facade_module.GimbalFacade(UnixJsonRpcClient(socket_path, default_timeout=LONGER_THAN_A_STOP), {})
        http_thread = threading.Thread(target=http_server.serve_forever, daemon=True)
        http_thread.start()
        base_url = f"http://127.0.0.1:{http_server.server_port}"

        def post_path(payload: dict[str, object], key: str):
            request = Request(
                f"{base_url}/api/motion/position/path",
                data=json.dumps(payload).encode(),
                headers={"Content-Type": "application/json", "Idempotency-Key": control_key(key)},
                method="POST",
            )
            try:
                with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
                    return response.status, json.loads(response.read())
            except HTTPError as error:
                return error.code, json.loads(error.read())

        try:
            with urlopen(f"{base_url}/api/motion/position/path/status", timeout=LONGER_THAN_A_STOP) as response:
                status = json.loads(response.read())
            assert status["capabilities"]["latest_pose_retarget"] is True
            assert status["capabilities"]["t_ref_active_retargeting"] is False

            idle_retarget_status, idle_retarget = post_path(
                {
                    "action": "retarget_latest",
                    "wait_seconds": 2,
                    "waypoints": [{"pan_degrees": -8, "tilt_degrees": 6}],
                },
                "tref-path-integration-idle-retarget",
            )
            assert idle_retarget_status == HTTPStatus.CONFLICT
            assert idle_retarget["status"] == "blocked"
            assert "requires a running coordinated path" in idle_retarget["reason"]
            assert state.motion_runtime.snapshot()["axes"]["1"]["target_degrees"] == 0.0

            start_status, started = post_path(
                {
                    "action": "start",
                    "wait_seconds": 2,
                    "waypoints": [{"pan_degrees": 12, "tilt_degrees": 18}],
                    "t_ref_seconds": 2.0,
                    "update_rate_hz": 200,
                    "encoder_poll_hz": 100,
                },
                "tref-path-integration-start",
            )
            assert start_status == HTTPStatus.OK
            assert started["status"] == "accepted"
            assert started["encoder_poll_hz"] == 100  # the runtime says it took the field
            assert state._f5_stream.slot_polling  # armed under the same admission that accepted the path
            assert state.motion_runtime.snapshot()["coordinated_path"]["state"] == "running"

            conflict_status, conflict = post_path(
                {
                    "action": "start",
                    "wait_seconds": 2,
                    "waypoints": [{"pan_degrees": -12, "tilt_degrees": 5}],
                    "t_ref_seconds": 1.0,
                    "update_rate_hz": 200,
                },
                "tref-path-integration-conflict",
            )
            assert conflict_status == HTTPStatus.CONFLICT
            assert conflict["error"] == "active_t_ref_target_not_supported"
            assert conflict["available_action"] == "retarget_latest"
            assert "did not replace the moving target" in conflict["message"]
            assert state.motion_runtime.snapshot()["axes"]["1"]["target_degrees"] == 12.0

            retarget_status, retargeted = post_path(
                {
                    "action": "retarget_latest",
                    "wait_seconds": 2,
                    "waypoints": [{"pan_degrees": -8, "tilt_degrees": 6}],
                },
                "tref-path-integration-retarget",
            )
            assert retarget_status == HTTPStatus.OK
            assert retargeted["path"]["supersedes_active_path"] is True
            assert retargeted["control"]["t_ref_applied"] is False
            assert state.motion_runtime.snapshot()["axes"]["1"]["target_degrees"] == -8.0
            assert state.motion_runtime.snapshot()["axes"]["2"]["target_degrees"] == 6.0

            cancel_status, cancelled = post_path(
                {"action": "cancel"},
                "tref-path-integration-cancel",
            )
            assert cancel_status == HTTPStatus.OK
            assert cancelled["status"] == "stopping"
            assert cancelled["motion"]["coordinated_stop"] is True
            assert {
                axis["state"] for axis in cancelled["motion"]["axes"].values()
            } == {"stopping"}
        finally:
            http_server.shutdown()
            http_server.server_close()
            join(http_thread)
            assert not http_thread.is_alive()


def test_timeout_after_submit_is_reported_as_unknown_and_not_retried() -> None:
    timeout = ControlRpcTimeout("motor-req-001", may_have_run=True)
    client = FakeRpcClient(error=timeout)
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post(
        "/api/motor/enable",
        {"node_id": 1, "enabled": True},
        "motor-req-001",
        "100.64.0.8",
    )

    assert reply.status == HTTPStatus.GATEWAY_TIMEOUT
    assert reply.body["outcome_unknown"] is True
    assert reply.body["request_id"] == "motor-req-001"
    assert "read /api/status" in reply.body["recovery"]
    assert len(client.calls) == 1


def test_transport_reset_after_submit_is_reported_as_unknown() -> None:
    failure = ControlRpcOutcomeUnknown("motor-reset-001", "connection reset after submission")
    client = FakeRpcClient(error=failure)
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post(
        "/api/motor/stop",
        {"node_id": 1},
        "motor-reset-001",
        "100.64.0.8",
    )

    assert reply.status == HTTPStatus.BAD_GATEWAY
    assert reply.body["request_id"] == "motor-reset-001"
    assert reply.body["outcome_unknown"] is True
    assert reply.body["not_sent"] is False
    assert len(client.calls) == 1


def test_connect_failure_is_reported_as_not_sent() -> None:
    failure = ControlRpcNotSent("motor-connect-001", "connection refused")
    client = FakeRpcClient(error=failure)
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post(
        "/api/motor/stop",
        {"node_id": 1},
        "motor-connect-001",
        "100.64.0.8",
    )

    assert reply.status == HTTPStatus.SERVICE_UNAVAILABLE
    assert reply.body["request_id"] == "motor-connect-001"
    assert reply.body["not_sent"] is True
    assert reply.body["outcome_unknown"] is False


def test_manual_motor_power_cut_field_is_preserved() -> None:
    client = FakeRpcClient()
    facade = facade_module.GimbalFacade(client, {})
    field = facade_module.api.MANUAL_POWER_CUT_CONFIRMATION_FIELD

    reply = facade.post(
        "/api/power/motor",
        {"enabled": False, field: True},
        "power-req-001",
        "100.64.0.8",
    )

    assert reply.status == HTTPStatus.OK
    assert client.calls == [("motor.power", {"enabled": False, field: True}, "power-req-001")]


def test_camera_power_remains_local_and_never_crosses_can_socket() -> None:
    client = FakeRpcClient()
    facade = facade_module.GimbalFacade(
        client,
        {},
        camera_controller=lambda enabled: {"status": "ok", "camera": {"enabled": enabled}},
    )

    reply = facade.post("/api/camera/power", {"enabled": True}, "camera-req-1", None)

    assert reply.body == {"status": "ok", "camera": {"enabled": True}}
    assert client.calls == []


def test_camera_power_uses_host_adapter_by_default(monkeypatch) -> None:
    client = FakeRpcClient()
    calls: list[bool] = []
    monkeypatch.setattr(
        facade_module.gimbal_camera_host,
        "set_camera_power",
        lambda enabled: calls.append(enabled) or {"status": "ok", "camera": {"enabled": enabled}},
    )
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post("/api/camera/power", {"enabled": True}, "camera-req-2", None)

    assert reply.body == {"status": "ok", "camera": {"enabled": True}}
    assert calls == [True]
    assert client.calls == []


def test_camera_power_error_keeps_legacy_gpio_error_name(monkeypatch) -> None:
    client = FakeRpcClient()

    def fail_camera_start(_enabled: bool) -> dict[str, object]:
        raise facade_module.gimbal_camera_host.GpioError("camera service start failed")

    monkeypatch.setattr(facade_module.gimbal_camera_host, "set_camera_power", fail_camera_start)
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post("/api/camera/power", {"enabled": True}, "camera-req-error", None)

    assert reply.status == HTTPStatus.BAD_REQUEST
    assert reply.body["error"] == "GpioError"
    assert reply.body["message"] == "camera service start failed"
    assert client.calls == []


def test_fan_route_remains_owned_by_separate_fan_service(monkeypatch) -> None:
    client = FakeRpcClient()
    monkeypatch.setattr(facade_module.state_helpers, "_fan_payload", lambda: {"mode": "auto"})
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post("/api/power/fan", {"enabled": True}, "fan-req-001", None)

    assert reply.body["status"] == "blocked"
    assert reply.body["fan"] == {"mode": "auto"}
    assert client.calls == []


def test_release_diagnostics_returns_both_running_process_identities() -> None:
    client = FakeRpcClient(
        {
            "http_status": 200,
            "body": {"status": "ok", "release": {"release_id": "core-123", "artifact_sha256": "abc"}},
            "runtime": {"release_id": "core-123"},
        }
    )
    facade = facade_module.GimbalFacade(client, {"release_id": "facade-456", "artifact_sha256": "def"})

    reply = facade.get("/api/diagnostics/release", {}, "diagnostic-req-1")

    assert reply.body["facade"]["release_id"] == "facade-456"
    assert reply.body["control_core"]["release_id"] == "core-123"
    assert client.calls[0][0] == "release.snapshot"


def test_real_http_handler_preserves_json_status_and_request_id_header() -> None:
    client = FakeRpcClient()
    identity = {"release_id": "api-release"}
    server = ThreadingHTTPServer(("127.0.0.1", 0), facade_module.Handler)
    server.facade = facade_module.GimbalFacade(client, identity)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        with urlopen(f"http://127.0.0.1:{server.server_port}/api/status", timeout=LONGER_THAN_A_STOP) as response:
            payload = json.loads(response.read())
            assert response.status == 200
            assert response.headers["Content-Type"] == "application/json; charset=utf-8"
            assert response.headers["X-Request-ID"].startswith("req-")
            assert payload["status"] == "ok"
    finally:
        server.shutdown()
        server.server_close()
        join(thread)
        assert not thread.is_alive()


def test_real_http_handler_forwards_idempotency_key_unchanged_to_rpc() -> None:
    client = FakeRpcClient()
    server = ThreadingHTTPServer(("127.0.0.1", 0), facade_module.Handler)
    server.facade = facade_module.GimbalFacade(client, {})
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    key = "motor-stop:retry-0001"
    request = Request(
        f"http://127.0.0.1:{server.server_port}/api/motor/stop",
        data=b'{"node_id":1}',
        headers={"Content-Type": "application/json", "Idempotency-Key": key},
        method="POST",
    )
    try:
        with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
            body = json.loads(response.read())
            assert response.status == 200
            assert response.headers["X-Request-ID"] == key
            assert body["status"] == "ok"
    finally:
        server.shutdown()
        server.server_close()
        join(thread)
        assert not thread.is_alive()

    assert client.calls == [("motor.stop", {"node_id": 1}, key)]


def test_real_http_handler_rejects_invalid_idempotency_key_before_rpc() -> None:
    client = FakeRpcClient()
    server = ThreadingHTTPServer(("127.0.0.1", 0), facade_module.Handler)
    server.facade = facade_module.GimbalFacade(client, {})
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    request = Request(
        f"http://127.0.0.1:{server.server_port}/api/motor/stop",
        data=b'{"node_id":1}',
        headers={"Content-Type": "application/json", "Idempotency-Key": "bad key"},
        method="POST",
    )
    try:
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=LONGER_THAN_A_STOP)
        assert error.value.code == HTTPStatus.BAD_REQUEST
        body = json.loads(error.value.read())
        assert "Idempotency-Key" in body["message"]
    finally:
        server.shutdown()
        server.server_close()
        join(thread)
        assert not thread.is_alive()

    assert client.calls == []


def test_real_http_handler_rejects_multiple_idempotency_keys() -> None:
    from email.message import Message

    headers = Message()
    headers["Idempotency-Key"] = "motor-key-0001"
    headers["Idempotency-Key"] = "motor-key-0002"

    with pytest.raises(ValueError, match="exactly one Idempotency-Key"):
        facade_module.Handler._resolve_idempotency_key(headers)


def test_real_http_handler_requires_idempotency_key_before_mutation() -> None:
    client = FakeRpcClient()
    server = ThreadingHTTPServer(("127.0.0.1", 0), facade_module.Handler)
    server.facade = facade_module.GimbalFacade(client, {})
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    request = Request(
        f"http://127.0.0.1:{server.server_port}/api/motor/stop",
        data=b'{"node_id":1}',
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=LONGER_THAN_A_STOP)
        assert error.value.code == HTTPStatus.PRECONDITION_REQUIRED
        body = json.loads(error.value.read())
        assert "Idempotency-Key" in body["message"]
    finally:
        server.shutdown()
        server.server_close()
        join(thread)
        assert not thread.is_alive()
    assert client.calls == []


def test_http_retry_returns_first_rpc_result_and_conflicting_payload_never_replays() -> None:
    control_actions = []

    def control_handler(operation, payload, request_id):
        control_actions.append((operation, payload, request_id))
        return RpcReply(202, {"status": "accepted", "sequence": len(control_actions)})

    with running_rpc_server(control_handler, owner_id=TEST_OWNER_ID) as (socket_path, _):
        http_server = ThreadingHTTPServer(("127.0.0.1", 0), facade_module.Handler)
        http_server.facade = facade_module.GimbalFacade(UnixJsonRpcClient(socket_path, default_timeout=LONGER_THAN_A_STOP), {})
        http_thread = threading.Thread(target=http_server.serve_forever, daemon=True)
        http_thread.start()
        key = control_key("speed-retry-integration-01")
        url = f"http://127.0.0.1:{http_server.server_port}/api/motor/speed"

        def post_speed(speed_rpm: int):
            request = Request(
                url,
                data=json.dumps({"node_id": 1, "speed_rpm": speed_rpm, "wait_seconds": 2}).encode(),
                headers={"Content-Type": "application/json", "Idempotency-Key": key},
                method="POST",
            )
            try:
                with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
                    return response.status, json.loads(response.read())
            except HTTPError as error:
                return error.code, json.loads(error.read())

        try:
            first_status, first_body = post_speed(125)
            replay_status, replay_body = post_speed(125)
            conflict_status, conflict_body = post_speed(250)
        finally:
            http_server.shutdown()
            http_server.server_close()
            join(http_thread)
            assert not http_thread.is_alive()

    assert first_status == replay_status == HTTPStatus.ACCEPTED
    assert replay_body == first_body
    assert first_body["sequence"] == 1
    assert conflict_status == HTTPStatus.CONFLICT
    assert "different operation or payload" in conflict_body["message"]
    assert len(control_actions) == 1
    assert control_actions[0][2] == key


def test_limits_routes_proxy_one_read_and_one_mutation_and_preview_validates_its_query() -> None:
    client = FakeRpcClient({"http_status": 200, "body": {"status": "ok"}, "runtime": {}})
    facade = facade_module.GimbalFacade(client, {})

    reply = facade.post(
        "/api/motion/limits",
        {"node_id": 1, "max_jerk_dps3": 250, "max_velocity_dps": None},
        "limits-req-001",
        "100.64.0.8",
    )
    assert reply.status == HTTPStatus.OK
    operation, payload = client.calls[-1][0], client.calls[-1][1]
    assert operation == "motion.limits" and payload == {"node_id": 1, "max_jerk_dps3": 250.0}

    empty = facade.post("/api/motion/limits", {"node_id": 1}, "limits-req-002", "100.64.0.8")
    assert empty.status == HTTPStatus.BAD_REQUEST

    facade.get("/api/motion/limits", {}, "limits-req-003")
    assert client.calls[-1][0] == "motion_limits.snapshot"
    facade.get("/api/motion/position/preview", {"pan": ["30"], "tilt": ["20"], "t_ref": ["60"], "rate": ["100"]}, "limits-req-004")
    assert client.calls[-1][0] == "motion_preview.snapshot"
    assert client.calls[-1][1] == {"pan": 30.0, "tilt": 20.0, "t_ref": 60.0, "rate": 100.0, "points": 400.0}
    bad = facade.get("/api/motion/position/preview", {"pan": ["x"]}, "limits-req-005")
    assert bad.status == HTTPStatus.BAD_REQUEST
