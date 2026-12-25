"""Tests for HTTP lifecycle replay, control mutations, and motor power mutations via HTTP."""

from __future__ import annotations

import json
from http import HTTPStatus
from http.client import HTTPConnection
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import gimbal_control_api as control_api_module
import pytest
from control.motion_api_support import _mutation_headers, _serve_api
from gimbalctl.hardware.gpio import GpioError
from waiting import LONGER_THAN_A_STOP, join


def test_control_mutation_requires_valid_owner_key_and_replays_result() -> None:
    calls: list[int] = []
    state = SimpleNamespace(
        dispatch_motor_command=lambda _path, node_id, _command, **_kwargs: (
            calls.append(node_id) or HTTPStatus.OK,
            {"status": "stopped", "sequence": len(calls)},
        ),
        request_status_refresh=lambda: None,
    )
    server, thread, base_url = _serve_api(state)
    try:
        missing_key = Request(
            f"{base_url}/api/motor/stop",
            data=b'{"node_id":1}',
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(missing_key, timeout=LONGER_THAN_A_STOP)
        assert error.value.code == HTTPStatus.PRECONDITION_REQUIRED

        duplicate_key_connection = HTTPConnection("127.0.0.1", server.server_port, timeout=LONGER_THAN_A_STOP)
        body = b'{"node_id":1}'
        duplicate_key_connection.putrequest("POST", "/api/motor/stop")
        duplicate_key_connection.putheader("Content-Type", "application/json")
        duplicate_key_connection.putheader("Content-Length", str(len(body)))
        duplicate_key_connection.putheader("Idempotency-Key", _mutation_headers()["Idempotency-Key"])
        duplicate_key_connection.putheader("Idempotency-Key", _mutation_headers()["Idempotency-Key"])
        duplicate_key_connection.endheaders(body)
        duplicate_key_response = duplicate_key_connection.getresponse()
        assert duplicate_key_response.status == HTTPStatus.BAD_REQUEST
        duplicate_key_response.read()
        duplicate_key_connection.close()

        stale_request = Request(
            f"{base_url}/api/motor/stop",
            data=b'{"node_id":1}',
            headers=_mutation_headers("f" * 32),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(stale_request, timeout=LONGER_THAN_A_STOP)
        assert error.value.code == HTTPStatus.CONFLICT
        assert json.loads(error.value.read())["error"] == "stale_control_owner"

        headers = _mutation_headers()
        first_request = Request(
            f"{base_url}/api/motor/stop",
            data=b'{"node_id":1}',
            headers=headers,
            method="POST",
        )
        with urlopen(first_request, timeout=LONGER_THAN_A_STOP) as response:
            first = json.load(response)
            assert response.status == HTTPStatus.OK
        with urlopen(first_request, timeout=LONGER_THAN_A_STOP) as response:
            replay = json.load(response)
            assert response.status == HTTPStatus.OK
        assert replay == first
        assert calls == [1]

        conflicting_request = Request(
            f"{base_url}/api/motor/stop",
            data=b'{"node_id":2}',
            headers=headers,
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(conflicting_request, timeout=LONGER_THAN_A_STOP)
        with error.value:
            assert error.value.code == HTTPStatus.CONFLICT
        assert calls == [1]
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_camera_power_needs_no_key_and_names_the_failure(monkeypatch) -> None:
    calls: list[bool] = []

    def set_camera_power(enabled: bool) -> dict[str, object]:
        calls.append(enabled)
        if enabled:
            raise GpioError("camera service start failed")
        return {"status": "ok"}

    monkeypatch.setattr(control_api_module, "set_camera_power", set_camera_power)
    state = SimpleNamespace(request_status_refresh=lambda: None, invalidate_status_response=lambda: None)
    server, thread, base_url = _serve_api(state)
    try:
        with urlopen(Request(f"{base_url}/api/camera/power", data=b'{"enabled":false}'), timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response) == {"status": "ok"}
        with pytest.raises(HTTPError) as error:
            urlopen(Request(f"{base_url}/api/camera/power", data=b'{"enabled":true}'), timeout=LONGER_THAN_A_STOP)
        assert error.value.code == HTTPStatus.BAD_REQUEST
        assert json.load(error.value) == {"status": "error", "error": "GpioError", "message": "camera service start failed"}
        assert calls == [False, True]
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_motor_power_mutation_uses_owner_key_gate() -> None:
    calls: list[tuple[bool, bool]] = []
    state = SimpleNamespace(
        set_motor_power=lambda enabled, *, manual_confirmation: calls.append(
            (enabled, manual_confirmation)
        )
        or {"status": "accepted", "enabled": enabled},
        request_status_refresh=lambda: None,
    )
    server, thread, base_url = _serve_api(state)
    try:
        request = Request(
            f"{base_url}/api/power/motor",
            data=b'{"enabled":false,"manual_confirmation":true}',
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
            payload = json.load(response)
            assert response.status == HTTPStatus.OK
        assert payload["enabled"] is False
        assert calls == [(False, True)]
    finally:
        server.shutdown()
        server.server_close()
        join(thread)
