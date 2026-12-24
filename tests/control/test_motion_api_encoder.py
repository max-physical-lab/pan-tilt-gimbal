"""Tests for encoder auto-return API, capture lifecycle, and motor power reconciliation."""

from __future__ import annotations

import json
import queue
import threading
from contextlib import contextmanager
from http import HTTPStatus
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import gimbal_control_api as control_api_module
import pytest
from control.motion_api_support import FakeCanSession, _fake_auto_return_api, _mutation_headers, _serve_api, bare_api
from gimbal_control_api import ApiState
from gimbalctl.can.frames import CanFrame
from gimbalctl.hardware.gpio import GpioState
from waiting import LONGER_THAN_A_STOP, join


def test_encoder_auto_return_api_reports_measured_rx_and_interlocks() -> None:
    api, calls = _fake_auto_return_api()
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motor/encoder-auto-return",
            data=b'{"node_id":1,"period_ms":20}',
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
            configured = json.load(response)
            assert response.status == HTTPStatus.OK
        assert calls == [(1, 20)]
        assert configured["configuration_acknowledged"] is True
        assert configured["rx_measurement"]["state"] == "waiting_for_first_auto_return_sample"
        assert configured["rx_measurement"]["measured_rate_hz"] is None

        api._experiment_session_id = "active-session"
        blocked_request = Request(
            f"{base_url}/api/motor/encoder-auto-return",
            data=b'{"node_id":1,"period_ms":0}',
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(blocked_request, timeout=LONGER_THAN_A_STOP)
        assert error.value.code == HTTPStatus.CONFLICT
        assert json.loads(error.value.read())["reason"] == "a CAN experiment owns the control channel"
        assert calls == [(1, 20)]
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


@pytest.mark.parametrize("interlock", ["motion", "speed_lease", "power_off"])
def test_encoder_auto_return_api_refuses_other_motion_interlocks(interlock: str) -> None:
    api, calls = _fake_auto_return_api()
    if interlock == "motion":
        api.motion_runtime.has_active_motion = lambda: True
    elif interlock == "speed_lease":
        api._active_speed_nodes = lambda: [2]
    else:
        api.motor_power.read = lambda: SimpleNamespace(logical_on=False)

    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motor/encoder-auto-return",
            data=b'{"node_id":2,"period_ms":25}',
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=LONGER_THAN_A_STOP)
        assert error.value.code == HTTPStatus.CONFLICT
        assert json.loads(error.value.read())["status"] == "blocked"
        assert calls == []
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


@pytest.mark.parametrize(
    "payload",
    [
        b'{"node_id":3,"period_ms":20}', b'{"node_id":1,"period_ms":65536}', b'{"node_id":true,"period_ms":20}',
        b'{"node_id":1,"period_ms":1}', b'{"node_id":2,"period_ms":2}', b'{"node_id":1,"period_ms":3}',  # collides with F5 on the shared CAN ID
    ],
)
def test_encoder_auto_return_api_rejects_invalid_axis_and_period(payload: bytes) -> None:
    api, calls = _fake_auto_return_api()
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motor/encoder-auto-return",
            data=payload,
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=LONGER_THAN_A_STOP)
        with error.value:
            assert error.value.code == HTTPStatus.BAD_REQUEST
        assert calls == []
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def _post_auto_return(api: ApiState, payload: bytes) -> tuple[int, dict]:
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(f"{base_url}/api/motor/encoder-auto-return", data=payload, headers=_mutation_headers(), method="POST")
        try:
            with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
                return response.status, json.load(response)
        except HTTPError as error:
            with error:
                return error.code, json.loads(error.read())
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_an_explicit_override_lifts_the_collision_floor_and_leaves_a_trace() -> None:
    api, calls = _fake_auto_return_api()
    events: list[tuple] = []
    api._record_event = lambda *args, **kwargs: events.append((args, kwargs))
    status, _ = _post_auto_return(api, b'{"node_id":1,"period_ms":2,"allow_unsafe_period":true}')
    assert status == HTTPStatus.OK and calls == [(1, 2)]
    assert events[0][0] == ("encoder_auto_return_unsafe_period",) and events[0][1]["details"] == {"node_id": 1, "period_ms": 2}


@pytest.mark.parametrize("payload", [b'{"node_id":1,"period_ms":2,"allow_unsafe_period":"yes"}', b'{"node_id":1,"period_ms":2,"allow_unsafe_period":1}',
                                     b'{"node_id":1,"period_ms":2,"allow_unsafe_period":false}', b'{"node_id":1,"period_ms":20,"extra":true}'])
def test_only_a_literal_true_lifts_the_floor_and_unknown_keys_are_refused(payload: bytes) -> None:
    api, calls = _fake_auto_return_api()
    status, _ = _post_auto_return(api, payload)
    assert status == HTTPStatus.BAD_REQUEST and calls == []


def test_the_override_is_not_needed_and_not_recorded_for_a_safe_period() -> None:
    api, calls = _fake_auto_return_api()
    events: list[tuple] = []
    api._record_event = lambda *args, **kwargs: events.append((args, kwargs))
    status, _ = _post_auto_return(api, b'{"node_id":2,"period_ms":4,"allow_unsafe_period":true}')
    assert status == HTTPStatus.OK and calls == [(2, 4)] and all(e[0] != ("encoder_auto_return_unsafe_period",) for e in events)


def test_explicit_motor_power_on_reconciles_auto_return_through_existing_owner() -> None:
    class FakeBus:
        def __init__(self) -> None:
            self.frames: queue.Queue[CanFrame] = queue.Queue()
            self.sent: list[CanFrame] = []
            self.rx_owner: object | None = None
            self.closed = False

        def __enter__(self):
            return self

        def claim_receive_owner(self, owner: object) -> None:
            self.rx_owner = owner

        def release_receive_owner(self, owner: object) -> None:
            assert owner is self.rx_owner
            self.rx_owner = None

        def send(self, frame: CanFrame, *, timeout: float = 1.0, deadline_monotonic=None) -> None:
            del timeout, deadline_monotonic
            self.sent.append(frame)
            payload = bytes((0x01, frame.data[1], 0x01))
            checksum = (frame.arbitration_id + sum(payload)) & 0xFF
            self.frames.put(CanFrame(frame.arbitration_id, payload + bytes((checksum,))))

        def receive(self, timeout: float, *, owner: object | None = None):
            assert owner is self.rx_owner
            try:
                return self.frames.get(timeout=timeout)
            except queue.Empty:
                return None

        def close(self) -> None:
            assert self.rx_owner is None
            self.closed = True

    class FakePower:
        def __init__(self) -> None:
            self.enabled = False

        def read(self):
            return GpioState(17, int(self.enabled), self.enabled, "GPIO17")

        def set(self, enabled: bool):
            self.enabled = enabled
            return self.read()

    api = bare_api()
    bus = FakeBus()
    api.io_lock = threading.Lock()
    api._can_session = control_api_module.CanBusSessionService(
        control_api_module.CanBusSessionPorts(
            open_bus=lambda: bus,
            motor_power_is_on=lambda: api.motor_power.read().logical_on,
            record_event=lambda *_args, **_kwargs: None,
            mark_transport_recovering=lambda: None,
        )
    )
    api.channel = "fake"
    api._transport_lock = threading.Lock()
    api._can_reopen_count = 0
    api._can_transport_state = "not_required"
    api.open_bus = lambda: bus
    api.motor_power = FakePower()
    api._clear_speed_leases = lambda **_kwargs: None
    api._publish_motor_power_observation = lambda *_args, **_kwargs: None
    actual_bus_session = ApiState.bus_session.__get__(api, ApiState)

    @contextmanager
    def assert_locked_bus_session():
        assert api.io_lock.locked(), "power-on CAN owner reconciliation must hold io_lock"
        with actual_bus_session() as active_bus:
            yield active_bus

    api.bus_session = assert_locked_bus_session
    api._motor_power_service = api._build_motor_power_service()

    result = api.set_motor_power(True)

    assert result["enabled"] is True
    assert result["status"] == "ok"
    assert result["encoder_auto_return_reconciliation"] == {"state": "disabled_acknowledged"}
    assert [frame.data[0] for frame in bus.sent] == [0x01, 0x01]
    assert api.current_can_owner().feedback_snapshot()["axes"]["1"]["auto_return_state"] == "disabled"

    api._drop_bus()
    assert bus.closed


def test_status_reports_auto_return_unknown_before_can_owner_starts() -> None:
    api = object.__new__(ApiState)
    api._can_session = FakeCanSession()
    feedback = api._encoder_feedback_payload()
    assert feedback["state"] == "not_started"
    assert feedback["axes"]["1"]["auto_return_state"] == "unknown"
    assert feedback["axes"]["1"]["auto_return_uncertain"] is True
    assert feedback["axes"]["1"]["latest"] is None
