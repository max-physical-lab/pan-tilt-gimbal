from __future__ import annotations

from http import HTTPStatus

import control_runtime.encoder_poll_capture_routes as encoder_poll_capture_routes


class _Capture:
    def status(self):
        return self

    def as_dict(self):
        return {"state": "idle"}


class _ApiState:
    stationary_encoder_capture = _Capture()

    def __init__(self) -> None:
        self.started: list[tuple[int | None, int | None]] = []
        self.finished: list[bool] = []

    def start_stationary_encoder_capture(
        self,
        poll_interval_ms: int | None = None,
        *,
        poll_interval_us: int | None = None,
    ) -> dict[str, object]:
        if poll_interval_ms is not None and not 20 <= poll_interval_ms <= 1000:
            raise ValueError("poll_interval_ms out of range")
        if poll_interval_us is not None and not 1000 <= poll_interval_us <= 1_000_000:
            raise ValueError("poll_interval_us out of range")
        self.started.append((poll_interval_ms, poll_interval_us))
        return {"poll_interval_ms": poll_interval_ms, "poll_interval_us": poll_interval_us}

    def finish_stationary_encoder_capture(self, *, cancel: bool) -> dict[str, object]:
        self.finished.append(cancel)
        return {"cancelled": cancel}


def test_poll_capture_route_accepts_exact_microseconds_and_legacy_milliseconds() -> None:
    state = _ApiState()

    status, body = encoder_poll_capture_routes.post_response(
        state,
        {"action": "start", "poll_interval_us": 12_500},
    )
    assert status == HTTPStatus.OK
    assert body["capture"] == {"poll_interval_ms": None, "poll_interval_us": 12_500}

    status, body = encoder_poll_capture_routes.post_response(
        state,
        {"action": "start", "poll_interval_ms": 50},
    )
    assert status == HTTPStatus.OK
    assert body["capture"] == {"poll_interval_ms": 50, "poll_interval_us": None}
    assert state.started == [(None, 12_500), (50, None)]


def test_poll_capture_route_rejects_ambiguous_or_invalid_interval_schema() -> None:
    state = _ApiState()
    for payload in (
        {"action": "start", "poll_interval_ms": 50, "poll_interval_us": 12_500},
        {"action": "start", "poll_interval_us": True},
        {"action": "start", "poll_interval_ms": "50"},
        {"action": "start", "poll_interval_us": 500},
        {"action": "start", "unknown": 1},
    ):
        status, body = encoder_poll_capture_routes.post_response(state, payload)
        assert status == HTTPStatus.BAD_REQUEST
        assert body["status"] == "error"
    assert state.started == []


def test_poll_capture_route_preserves_cancel_and_finalize_contract() -> None:
    state = _ApiState()

    cancel_status, _ = encoder_poll_capture_routes.post_response(state, {"action": "cancel"})
    finalize_status, _ = encoder_poll_capture_routes.post_response(state, {"action": "finalize"})

    assert cancel_status == finalize_status == HTTPStatus.OK
    assert state.finished == [True, False]
