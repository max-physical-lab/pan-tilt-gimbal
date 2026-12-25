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


def test_stationary_encoder_capture_http_lifecycle_and_mutation_replay() -> None:
    calls = []

    class FakeCapture:
        def start(self, *, poll_interval_ms=None, poll_interval_us=None):
            calls.append(("start", poll_interval_ms, poll_interval_us))
            return SimpleNamespace(as_dict=lambda: {
                "state": "capturing",
                "session_id": "stationary-1",
                "poll_interval_ms": poll_interval_ms,
                "poll_interval_us": poll_interval_us,
            })

        def status(self):
            return SimpleNamespace(as_dict=lambda: {"state": "capturing", "session_id": "stationary-1"})

        def cancel(self):
            calls.append(("cancel", None))
            return SimpleNamespace(as_dict=lambda: {"state": "cancelled", "finalization": {"sealed": True}})

        def finalize(self):
            calls.append(("finalize", None))
            return SimpleNamespace(as_dict=lambda: {"state": "completed", "finalization": {"sealed": True}})

    state = SimpleNamespace(
        stationary_encoder_capture=FakeCapture(),
        start_stationary_encoder_capture=lambda interval=None, *, poll_interval_us=None: (
            state.stationary_encoder_capture.start(
                poll_interval_ms=interval,
                poll_interval_us=poll_interval_us,
            ).as_dict()
        ),
        finish_stationary_encoder_capture=lambda *, cancel: (
            state.stationary_encoder_capture.cancel()
            if cancel
            else state.stationary_encoder_capture.finalize()
        ).as_dict(),
    )
    server, thread, base_url = _serve_api(state)
    try:
        start = Request(
            f"{base_url}/api/experiment/encoder-poll-capture",
            data=b'{"action":"start","poll_interval_ms":50}',
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(start, timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response)["capture"]["state"] == "capturing"

        with urlopen(f"{base_url}/api/experiment/encoder-poll-capture/status", timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response)["capture"]["session_id"] == "stationary-1"

        final_headers = _mutation_headers()
        final_request = Request(
            f"{base_url}/api/experiment/encoder-poll-capture",
            data=b'{"action":"finalize"}',
            headers=final_headers,
            method="POST",
        )
        with urlopen(final_request, timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response)["capture"]["finalization"]["sealed"] is True
        replay = Request(
            f"{base_url}/api/experiment/encoder-poll-capture",
            data=b'{"action":"finalize"}',
            headers=final_headers,
            method="POST",
        )
        with urlopen(replay, timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response)["capture"]["state"] == "completed"
        microsecond_start = Request(
            f"{base_url}/api/experiment/encoder-poll-capture",
            data=b'{"action":"start","poll_interval_us":12500}',
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(microsecond_start, timeout=LONGER_THAN_A_STOP) as response:
            capture = json.load(response)["capture"]
            assert capture["poll_interval_us"] == 12_500
            assert capture["poll_interval_ms"] is None
        assert calls == [
            ("start", 50, None),
            ("finalize", None),
            ("start", None, 12_500),
        ]
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_auto_return_capture_http_lifecycle_and_mutation_replay() -> None:
    calls = []

    class FakeCapture:
        def start(self, *, period_ms=50):
            calls.append(("start", period_ms))
            return SimpleNamespace(as_dict=lambda: {"state": "capturing", "session_id": "auto-1"})

        def status(self):
            return SimpleNamespace(as_dict=lambda: {"state": "capturing", "session_id": "auto-1"})

        def cancel(self):
            calls.append(("cancel", None))
            return SimpleNamespace(as_dict=lambda: {"state": "cancelled", "finalization": {"sealed": True}})

        def finalize(self):
            calls.append(("finalize", None))
            return SimpleNamespace(as_dict=lambda: {"state": "completed", "finalization": {"sealed": True}})

    state = SimpleNamespace(
        auto_return_encoder_capture=FakeCapture(),
        start_auto_return_encoder_capture=lambda period: state.auto_return_encoder_capture.start(
            period_ms=period
        ).as_dict(),
        finish_auto_return_encoder_capture=lambda *, cancel: (
            state.auto_return_encoder_capture.cancel()
            if cancel
            else state.auto_return_encoder_capture.finalize()
        ).as_dict(),
    )
    server, thread, base_url = _serve_api(state)
    try:
        start = Request(
            f"{base_url}/api/experiment/encoder-auto-return-capture",
            data=b'{"action":"start","period_ms":50}',
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(start, timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response)["capture"]["state"] == "capturing"
        with urlopen(f"{base_url}/api/experiment/encoder-auto-return-capture/status", timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response)["capture"]["session_id"] == "auto-1"

        headers = _mutation_headers()
        request = Request(
            f"{base_url}/api/experiment/encoder-auto-return-capture",
            data=b'{"action":"finalize"}',
            headers=headers,
            method="POST",
        )
        with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response)["capture"]["finalization"]["sealed"] is True
        replay = Request(
            f"{base_url}/api/experiment/encoder-auto-return-capture",
            data=b'{"action":"finalize"}',
            headers=headers,
            method="POST",
        )
        with urlopen(replay, timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response)["capture"]["state"] == "completed"
        assert calls == [("start", 50), ("finalize", None)]
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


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
