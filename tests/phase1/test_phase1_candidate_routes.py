from __future__ import annotations

from http import HTTPStatus

import pytest

from gimbalctl.phase1.candidate.session import Phase1CandidateRequest
from tools import gimbal_control_api
from tools.phase1_api import candidate_routes as phase1_candidate_routes


class _Service:
    def __init__(self) -> None:
        self.started: Phase1CandidateRequest | None = None
        self.cancelled: str | None = None

    def start(self, request: Phase1CandidateRequest) -> dict[str, object]:
        self.started = request
        return {"status": "accepted"}

    def cancel(self, session_id: str | None = None) -> dict[str, object]:
        self.cancelled = session_id
        return {"status": "ok"}

    def snapshot(self) -> dict[str, object]:
        return {"status": "ok", "experiment": None}


class _State:
    def __init__(self) -> None:
        self.phase1_candidate_service = _Service()


def test_phase1_candidate_start_routes_strict_client_owned_fields_only() -> None:
    state = _State()
    status, body = phase1_candidate_routes.post_response(
        state,
        {
            "action": "start",
            "axis": 1,
            "target_degrees": 12.0,
            "t_ref_seconds": 4.0,
            "update_rate_hz": 200,
            "torque_release_canary_confirmed": True,
        },
    )
    assert status == HTTPStatus.ACCEPTED
    assert body == {"status": "accepted"}
    assert state.phase1_candidate_service.started == Phase1CandidateRequest(
        axis=1,
        target_degrees=12.0,
        t_ref_seconds=4.0,
        update_rate_hz=200,
        torque_release_canary_confirmed=True,
    )


@pytest.mark.parametrize(
    "extra",
    [
        {"encoder_reference": 10},
        {"path": [{"pan_degrees": 10, "tilt_degrees": 0}]},
        {"owner_instance_id": "client-controlled"},
    ],
)
def test_phase1_candidate_start_rejects_client_owned_reference_or_path(extra) -> None:
    state = _State()
    status, _body = phase1_candidate_routes.post_response(
        state,
        {
            "action": "start",
            "axis": 1,
            "target_degrees": 12.0,
            "t_ref_seconds": 4.0,
            "update_rate_hz": 200,
            "torque_release_canary_confirmed": True,
            **extra,
        },
    )
    assert status == HTTPStatus.BAD_REQUEST
    assert state.phase1_candidate_service.started is None


def test_cancel_routes_only_session_identity_and_status_is_read_only() -> None:
    state = _State()
    status, _body = phase1_candidate_routes.post_response(
        state, {"action": "cancel", "session_id": "phase1-one"}
    )
    assert status == HTTPStatus.OK
    assert state.phase1_candidate_service.cancelled == "phase1-one"
    assert phase1_candidate_routes.status_response(state) == {
        "status": "ok", "experiment": None
    }


def test_candidate_post_is_covered_by_existing_idempotency_gate() -> None:
    assert gimbal_control_api._is_control_mutation_path(
        "/api/experiment/phase1-candidate"
    )
