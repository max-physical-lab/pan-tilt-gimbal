"""One operator commands an axis's speed at a time: what a previous one still has on its way writes nothing."""

from __future__ import annotations

import json
import time
from io import BytesIO
from pathlib import Path
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import gimbal_control_core as core
import pytest
from control.control_safety_support import speed_state_with_fake_bus
from control.motion_api_support import TEST_CONTROL_OWNER_ID, _capture_both_position_references, _mutation_headers, _serve_api
from gimbalctl.service.control_rpc import RPC_SCHEMA, UnixJsonRpcServer
from waiting import LONGER_THAN_A_STOP

OPERATIONS = {"/api/motor/speed": "motor.speed", "/api/motor/speed/claim": "motor.speed_claim",
              "/api/motor/speed/heartbeat": "motor.speed_heartbeat", "/api/motor/stop": "motor.stop"}


class Axis:
    """Axis 1 behind a real boundary, idempotency gate included, with a bus that counts the speeds written to it."""

    def __init__(self) -> None:
        self.writes: list[int] = []
        self.state = speed_state_with_fake_bus(SimpleNamespace(
            send_speed=lambda _node, *, speed_rpm, **_rest: self.writes.append(speed_rpm),
            read_speed=lambda _node, *, timeout: SimpleNamespace(rpm=self.writes[-1]),
        ))
        self.state._record_event = lambda *_args, **_kwargs: None
        self.state.invalidate_status_response = self.state.request_status_refresh = lambda: None
        self.state.position_control_service = self.state._build_position_control_service()

    def claim(self, replaces: str | None, key: str | None = None, wait: float = 30) -> dict:
        return self.send("/api/motor/speed/claim", {"replaces": replaces, "wait_seconds": wait}, key)

    def speed(self, claim: str | None, rpm: int = 12, key: str | None = None) -> dict:
        return self.send("/api/motor/speed", {"speed_rpm": rpm, "wait_seconds": 30, "operator_claim": claim}, key)

    def heartbeat(self, generation: int) -> str:
        return self.send("/api/motor/speed/heartbeat", {"speed_rpm": 12, "lease_generation": generation})["status"]

    def held(self) -> str | None:
        return self.state._speed_safety_payload()["axes"]["1"]["operator_claim"]


class HttpAxis(Axis):
    def __init__(self) -> None:
        super().__init__()
        self.server, _thread, self.url = _serve_api(self.state)

    def send(self, path: str, body: dict, key: str | None = None) -> dict:
        headers = _mutation_headers() | ({"Idempotency-Key": key} if key else {})
        try:
            with urlopen(Request(self.url + path, json.dumps({"node_id": 1, **body}).encode(), headers), timeout=LONGER_THAN_A_STOP) as reply:
                return {"http": reply.status, **json.load(reply)}
        except HTTPError as error:
            return {"http": error.code, **json.load(error)}

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()


class RpcAxis(Axis):
    def __init__(self) -> None:
        super().__init__()
        identity = {"process_instance_id": TEST_CONTROL_OWNER_ID}
        self.server = UnixJsonRpcServer(Path("/nonexistent"), core.ControlOperations(self.state, identity), runtime_identity=identity)

    def send(self, path: str, body: dict, key: str | None = None) -> dict:
        request = {"schema": RPC_SCHEMA, "request_id": key or new_key(), "operation": OPERATIONS[path], "payload": {"node_id": 1, **body}}
        out = BytesIO()
        self.server._handle_connection(BytesIO(json.dumps(request).encode() + b"\n"), out)
        reply = json.loads(out.getvalue())
        return {"http": reply["http_status"], **reply["body"]}

    def close(self) -> None:
        pass


def new_key() -> str:
    return _mutation_headers()["Idempotency-Key"]


@pytest.fixture(params=[HttpAxis, RpcAxis])
def axis(request: pytest.FixtureRequest):
    axis = request.param()
    yield axis
    axis.close()


def refusal(reply: dict) -> tuple[int, str]:
    return reply["http"], reply["reason"]


def test_a_speed_held_back_until_another_operator_took_over_writes_nothing(axis) -> None:
    held_key = new_key()  # issued while A still has the axis, delivered after B took it
    a = axis.claim(None)["operator_claim"]
    lease_a = axis.speed(a)["lease_generation"]
    b = axis.claim(axis.held())["operator_claim"]
    assert axis.heartbeat(lease_a) == "stale"
    lease_b = axis.speed(b)["lease_generation"]
    writes = len(axis.writes)

    assert refusal(axis.speed(a, rpm=99, key=held_key)) == (409, "not_axis_operator")

    assert len(axis.writes) == writes
    assert axis.heartbeat(lease_b) == "renewed"
    assert axis.speed(b)["status"] == "ok"


def test_a_speed_without_a_claim_writes_nothing(axis) -> None:
    assert refusal(axis.speed(None)) == (409, "not_axis_operator")
    axis.claim(None)
    assert refusal(axis.speed(None)) == (409, "not_axis_operator")
    assert axis.writes == []


def test_a_claim_held_back_until_another_operator_took_over_does_not_take_the_axis_back(axis) -> None:
    b = axis.claim(None)["operator_claim"]
    assert refusal(axis.claim(None)) == (409, "operator_claim_changed")
    assert axis.held() == b and axis.speed(b)["status"] == "ok"


def test_a_claim_whose_sender_has_gone_does_not_take_the_axis(axis, monkeypatch: pytest.MonkeyPatch) -> None:
    b = axis.claim(None)["operator_claim"]
    held_key, now = new_key(), time.time
    monkeypatch.setattr("gimbalctl.service.mutation_idempotency.time.time", lambda: now() + 3)
    assert refusal(axis.claim(b, key=held_key, wait=2.5)) == (409, "request_expired_before_start")
    assert axis.held() == b


def test_a_takeover_leaves_the_running_lease_to_expire(axis) -> None:
    axis.speed(axis.claim(None)["operator_claim"])
    expires_at = axis.state.speed_lease_registry.snapshot(1).expires_at
    axis.claim(axis.held())
    assert axis.state.speed_lease_registry.snapshot(1).expires_at == expires_at > 0


def test_an_operator_keeps_the_axis_through_their_own_zero_speed(axis) -> None:
    a = axis.claim(None)["operator_claim"]
    assert [axis.speed(a, rpm)["status"] for rpm in (12, 0, -7)] == ["ok"] * 3
    assert axis.writes == [12, 0, 7]


def _stop(axis) -> None:
    assert axis.send("/api/motor/stop", {})["status"] == "ok"


def _position_reference(axis) -> None:
    bus = SimpleNamespace(
        read_encoder=lambda _node, *, timeout: SimpleNamespace(axis=0), read_speed=lambda _node, *, timeout: SimpleNamespace(rpm=0),
        read_subdivision=lambda _node, *, timeout: 16, read_enable=lambda _node, *, timeout: True,
    )
    axis.state.bus_session = speed_state_with_fake_bus(bus).bus_session
    axis.state._set_can_enabled = lambda *_args: None
    assert axis.state.capture_position_reference(1)["status"] == "ok"
    assert axis.state.release_position_reference(1)["motion"]["released"]


def _path(axis) -> None:
    _capture_both_position_references(axis.state)
    assert axis.state.set_planned_waypoints([{1: 5.0, 2: 5.0}])["status"] == "accepted"
    axis.state.motion_runtime.deactivate_all(ended_by="test")


def _power_off(axis) -> None:
    axis.state._clear_speed_leases()


@pytest.mark.parametrize("event", [_stop, _position_reference, _path, _power_off])
def test_a_speed_still_on_its_way_when_the_axis_was_taken_away_or_stopped_writes_nothing(axis, event) -> None:
    a = axis.claim(None)["operator_claim"]
    axis.speed(a)
    event(axis)
    assert axis.held() is None
    writes = len(axis.writes)
    assert refusal(axis.speed(a)) == (409, "not_axis_operator")
    assert len(axis.writes) == writes
