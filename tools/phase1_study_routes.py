"""HTTP payload boundary for Phase 1 rate qualification and search sessions."""

from __future__ import annotations

from http import HTTPStatus
from typing import Any, Mapping, Protocol

from gimbalctl.phase1_study_coordinator_contracts import StudyStage
from gimbalctl.phase1_study_path import PanTiltWaypoint, Phase1StudyPath, TorqueReleaseCanaryAcknowledgement


class StudyApiState(Protocol):
    phase1_study_service: Any


def status_response(state: StudyApiState) -> dict[str, object]:
    return state.phase1_study_service.snapshot()


def archive_response(state: StudyApiState, session_id: str) -> tuple[HTTPStatus, dict[str, object]]:
    try:
        return HTTPStatus.OK, state.phase1_study_service.read_archive(session_id)
    except ValueError as error:
        return HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(error)}
    except FileNotFoundError as error:
        return HTTPStatus.NOT_FOUND, {"status": "error", "message": str(error)}


def post_response(
    state: StudyApiState, payload: Mapping[str, Any]
) -> tuple[HTTPStatus, dict[str, object]]:
    action = payload.get("action")
    try:
        if action == "start":
            expected = {
                "action", "waypoints", "torque_release_canary_confirmation",
                "torque_release_canary_acknowledged_at_utc",
            }
            if set(payload) not in (expected, expected | {"stage"}):
                raise ValueError("start requires Phase 1 path fields and an optional stage")
            path = _path(payload)
            stage = (
                _stage(payload["stage"])
                if "stage" in payload
                else StudyStage.RATE_QUALIFICATION_ONLY
            )
            return HTTPStatus.ACCEPTED, state.phase1_study_service.start(path, stage=stage)
        if action == "cancel":
            if set(payload) - {"action", "session_id"}:
                raise ValueError("cancel accepts only action and optional session_id")
            session_id = payload.get("session_id")
            if session_id is not None and (not isinstance(session_id, str) or not session_id):
                raise ValueError("session_id must be a non-empty string when provided")
            return HTTPStatus.OK, state.phase1_study_service.cancel(session_id)
        if action == "recover_cleanup":
            if set(payload) != {"action", "session_id"}:
                raise ValueError("recover_cleanup requires action and session_id")
            session_id = payload.get("session_id")
            if not isinstance(session_id, str) or not session_id:
                raise ValueError("session_id must be a non-empty string")
            result = state.phase1_study_service.recover_cleanup(session_id)
            return (HTTPStatus.OK if result["cleanup_recovered"] else HTTPStatus.CONFLICT), result
        raise ValueError("action must be start, cancel, or recover_cleanup")
    except (TypeError, ValueError) as error:
        return HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(error)}
    except RuntimeError as error:
        return HTTPStatus.CONFLICT, {"status": "error", "message": str(error)}


def _path(payload: Mapping[str, Any]) -> Phase1StudyPath:
    raw_waypoints = payload["waypoints"]
    if not isinstance(raw_waypoints, list):
        raise ValueError("waypoints must be an array")
    waypoints = []
    for index, item in enumerate(raw_waypoints):
        if not isinstance(item, Mapping) or set(item) != {"pan_degrees", "tilt_degrees"}:
            raise ValueError(f"waypoints[{index}] requires pan_degrees and tilt_degrees")
        waypoints.append(PanTiltWaypoint(item["pan_degrees"], item["tilt_degrees"]))
    acknowledgement = TorqueReleaseCanaryAcknowledgement(
        payload["torque_release_canary_confirmation"],
        payload["torque_release_canary_acknowledged_at_utc"],
    )
    return Phase1StudyPath(tuple(waypoints), acknowledgement)


def _stage(value: Any) -> StudyStage:
    if not isinstance(value, str):
        raise ValueError("stage must be a supported Phase 1 study stage")
    try:
        return StudyStage(value)
    except ValueError as error:
        raise ValueError("stage must be rate_qualification_only or rate_and_t_ref_search") from error
