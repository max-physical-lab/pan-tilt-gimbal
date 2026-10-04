"""Small HTTP payload adapter for the Phase 1 candidate service."""

from __future__ import annotations

from http import HTTPStatus
from typing import Any, Mapping, Protocol

from gimbalctl.phase1_candidate_session import Phase1CandidateRequest


class CandidateApiState(Protocol):
    phase1_candidate_service: Any


def status_response(state: CandidateApiState) -> dict[str, object]:
    return state.phase1_candidate_service.snapshot()


def post_response(
    state: CandidateApiState,
    payload: Mapping[str, Any],
) -> tuple[HTTPStatus, dict[str, object]]:
    action = payload.get("action")
    try:
        if action == "start":
            expected = {
                "action", "axis", "target_degrees", "t_ref_seconds",
                "update_rate_hz", "torque_release_canary_confirmed",
            }
            if set(payload) != expected:
                raise ValueError("start requires exactly the candidate fields")
            request = Phase1CandidateRequest(
                axis=payload["axis"],
                target_degrees=payload["target_degrees"],
                t_ref_seconds=payload["t_ref_seconds"],
                update_rate_hz=payload["update_rate_hz"],
                torque_release_canary_confirmed=payload["torque_release_canary_confirmed"],
            )
            result = state.phase1_candidate_service.start(request)
            return HTTPStatus.ACCEPTED, result
        if action == "cancel":
            if set(payload) - {"action", "session_id"}:
                raise ValueError("cancel accepts only action and optional session_id")
            session_id = payload.get("session_id")
            if session_id is not None and (not isinstance(session_id, str) or not session_id):
                raise ValueError("session_id must be a non-empty string when provided")
            return HTTPStatus.OK, state.phase1_candidate_service.cancel(session_id)
        raise ValueError("action must be start or cancel")
    except ValueError as error:
        return HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(error)}
    except RuntimeError as error:
        return HTTPStatus.CONFLICT, {"status": "error", "message": str(error)}
