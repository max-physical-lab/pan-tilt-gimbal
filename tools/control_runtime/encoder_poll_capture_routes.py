"""HTTP adapter for stationary Encoder polling capture actions."""

from __future__ import annotations

from http import HTTPStatus
from typing import Any, Mapping, Protocol


class PollCaptureApiState(Protocol):
    stationary_encoder_capture: Any

    def start_stationary_encoder_capture(
        self,
        poll_interval_ms: int | None = None,
        *,
        poll_interval_us: int | None = None,
    ) -> dict[str, Any]: ...

    def finish_stationary_encoder_capture(self, *, cancel: bool) -> dict[str, Any]: ...


def status_response(state: PollCaptureApiState) -> dict[str, Any]:
    return {"status": "ok", "capture": state.stationary_encoder_capture.status().as_dict()}


def post_response(
    state: PollCaptureApiState,
    payload: Mapping[str, Any],
) -> tuple[HTTPStatus, dict[str, Any]]:
    action = payload.get("action")
    try:
        if action == "start":
            if set(payload) - {"action", "poll_interval_ms", "poll_interval_us"}:
                raise ValueError("start accepts action and at most one poll interval field")
            has_poll_interval_ms = "poll_interval_ms" in payload
            has_poll_interval_us = "poll_interval_us" in payload
            if has_poll_interval_ms and has_poll_interval_us:
                raise ValueError("provide only one of poll_interval_ms or poll_interval_us")
            poll_interval_ms = payload.get("poll_interval_ms")
            poll_interval_us = payload.get("poll_interval_us")
            if has_poll_interval_ms and type(poll_interval_ms) is not int:
                raise ValueError("poll_interval_ms must be an integer")
            if has_poll_interval_us and type(poll_interval_us) is not int:
                raise ValueError("poll_interval_us must be an integer")
            if has_poll_interval_us:
                capture = state.start_stationary_encoder_capture(
                    poll_interval_us=poll_interval_us,
                )
            elif has_poll_interval_ms:
                capture = state.start_stationary_encoder_capture(poll_interval_ms)
            else:
                capture = state.start_stationary_encoder_capture()
        elif action == "cancel":
            if set(payload) != {"action"}:
                raise ValueError("cancel accepts only action")
            capture = state.finish_stationary_encoder_capture(cancel=True)
        elif action == "finalize":
            if set(payload) != {"action"}:
                raise ValueError("finalize accepts only action")
            capture = state.finish_stationary_encoder_capture(cancel=False)
        else:
            raise ValueError("action must be start, cancel, or finalize")
    except ValueError as error:
        return HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(error)}
    except RuntimeError as error:
        return HTTPStatus.CONFLICT, {"status": "error", "message": str(error)}
    return HTTPStatus.OK, {"status": "ok", "capture": capture}
