from __future__ import annotations

from http import HTTPStatus

import pytest

from gimbalctl.phase1.path import TORQUE_RELEASE_CANARY_CONFIRMATION
from gimbalctl.phase1.coordinator_contracts import StudyStage
from tools.phase1_api import study_routes as phase1_study_routes


class _Service:
    def __init__(self) -> None:
        self.path = None
        self.stage = None
        self.cancelled = None

    def start(self, path, *, stage):
        self.path = path
        self.stage = stage
        return {"status": "accepted", "session": {"session_id": "phase1-rate-test"}}

    def cancel(self, session_id=None):
        self.cancelled = session_id
        return {"status": "ok", "session": {"session_id": session_id}}

    def snapshot(self):
        return {"status": "ok", "experiment": None}

    def recover_cleanup(self, session_id):
        return {"status": "ok", "session_id": session_id, "cleanup_recovered": True,
                "lease_retained": False}


class _State:
    def __init__(self) -> None:
        self.phase1_study_service = _Service()


def _payload() -> dict[str, object]:
    return {
        "action": "start",
        "waypoints": [
            {"pan_degrees": 20, "tilt_degrees": 35},
            {"pan_degrees": -20, "tilt_degrees": 0},
        ],
        "torque_release_canary_confirmation": TORQUE_RELEASE_CANARY_CONFIRMATION,
        "torque_release_canary_acknowledged_at_utc": "2026-10-05T00:00:00Z",
    }


def test_start_route_builds_rate_only_coupled_round_trip_plan() -> None:
    state = _State()
    status, body = phase1_study_routes.post_response(state, _payload())

    assert status is HTTPStatus.ACCEPTED
    assert body["status"] == "accepted"
    path = state.phase1_study_service.path
    assert path.round_trip_waypoints[0].pan_degrees == 0
    assert path.round_trip_waypoints[-1].tilt_degrees == 0
    assert state.phase1_study_service.stage is StudyStage.RATE_QUALIFICATION_ONLY


def test_start_route_accepts_combined_rate_and_t_ref_stage() -> None:
    state = _State()
    payload = _payload()
    payload["stage"] = StudyStage.RATE_AND_T_REF_SEARCH.value

    status, _body = phase1_study_routes.post_response(state, payload)

    assert status is HTTPStatus.ACCEPTED
    assert state.phase1_study_service.stage is StudyStage.RATE_AND_T_REF_SEARCH


@pytest.mark.parametrize(
    "mutate",
    [
        lambda payload: payload.update(extra=True),
        lambda payload: payload.update(torque_release_canary_confirmation=""),
        lambda payload: payload.update(torque_release_canary_acknowledged_at_utc="2026-10-05T00:00:00"),
        lambda payload: payload.update(planner_minimum_seconds=2.0),
        lambda payload: payload.update(stage="unsupported"),
        lambda payload: payload.update(stage=1),
        lambda payload: payload.update(stage=None),
        lambda payload: payload.update(waypoints=[{"pan_degrees": 61, "tilt_degrees": 0}]),
    ],
)
def test_start_route_rejects_invalid_or_unreviewed_input(mutate) -> None:
    state = _State()
    payload = _payload()
    mutate(payload)

    status, _body = phase1_study_routes.post_response(state, payload)

    assert status is HTTPStatus.BAD_REQUEST
    assert state.phase1_study_service.path is None


def test_cancel_route_and_read_status_share_one_study_service() -> None:
    state = _State()

    status, body = phase1_study_routes.post_response(
        state, {"action": "cancel", "session_id": "phase1-rate-test"}
    )

    assert status is HTTPStatus.OK
    assert body["session"]["session_id"] == "phase1-rate-test"
    assert state.phase1_study_service.cancelled == "phase1-rate-test"
    assert phase1_study_routes.status_response(state) == {
        "status": "ok", "experiment": None
    }


def test_cleanup_recovery_route_requires_exact_retained_session_id() -> None:
    state = _State()

    status, body = phase1_study_routes.post_response(
        state, {"action": "recover_cleanup", "session_id": "phase1-rate-test"}
    )

    assert status is HTTPStatus.OK
    assert body["cleanup_recovered"] is True
    assert state.phase1_study_service.recover_cleanup("phase1-rate-test") == body
