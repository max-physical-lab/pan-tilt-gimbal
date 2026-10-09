"""HTTP adapter for stationary Encoder auto-return capture actions."""

from __future__ import annotations

from http import HTTPStatus
from typing import Any, Mapping, Protocol

from gimbalctl.encoder.stationary_preflight_evidence import AutoReturnPreflightError


class AutoReturnCaptureApiState(Protocol):
    auto_return_encoder_capture: Any

    def start_auto_return_encoder_capture(self, period_ms: int) -> dict[str, Any]: ...

    def finish_auto_return_encoder_capture(self, *, cancel: bool) -> dict[str, Any]: ...


def status_response(state: AutoReturnCaptureApiState) -> dict[str, Any]:
    return {"status": "ok", "capture": state.auto_return_encoder_capture.status().as_dict()}


def post_response(
    state: AutoReturnCaptureApiState,
    payload: Mapping[str, Any],
) -> tuple[HTTPStatus, dict[str, Any]]:
    action = payload.get("action")
    try:
        if action == "start":
            if set(payload) - {"action", "period_ms"}:
                raise ValueError("start accepts action and optional period_ms")
            period_ms = payload.get("period_ms", 50)
            if type(period_ms) is not int:
                raise ValueError("period_ms must be an integer")
            capture = state.start_auto_return_encoder_capture(period_ms)
        elif action == "cancel":
            if set(payload) != {"action"}:
                raise ValueError("cancel accepts only action")
            capture = state.finish_auto_return_encoder_capture(cancel=True)
        elif action == "finalize":
            if set(payload) != {"action"}:
                raise ValueError("finalize accepts only action")
            capture = state.finish_auto_return_encoder_capture(cancel=False)
        else:
            raise ValueError("action must be start, cancel, or finalize")
    except AutoReturnPreflightError as error:
        return HTTPStatus.CONFLICT, {
            "status": "error",
            "error_code": error.error_code,
            "message": error.legacy_message,
            "preflight_failure": error.preflight_failure,
        }
    except ValueError as error:
        return HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(error)}
    except RuntimeError as error:
        response: dict[str, Any] = {"status": "error", "message": str(error)}
        if action == "start":
            try:
                snapshot = state.auto_return_encoder_capture.status().as_dict()
            except Exception:
                snapshot = {}
            failure = snapshot.get("preflight_failure")
            if isinstance(failure, Mapping):
                response["preflight_failure"] = dict(failure)
        return HTTPStatus.CONFLICT, response
    return HTTPStatus.OK, {"status": "ok", "capture": capture}
