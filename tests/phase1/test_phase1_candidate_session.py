from __future__ import annotations

import threading

from gimbalctl.phase1.candidate.session import (
    CandidateState,
    Phase1CandidateRequest,
    Phase1CandidateSession,
)
from waiting import LONGER_THAN_A_STOP, wait_until


class _Operation:
    def __init__(self) -> None:
        self.cancelled = threading.Event()

    def run(self, cancelled: threading.Event) -> dict[str, object]:
        wait_until(self.cancelled.is_set)
        assert cancelled.is_set()
        return {"status": "cancelled", "reason": "controlled_stop_completed"}

    def cancel(self) -> str:
        self.cancelled.set()
        return "stop_accepted"


class _RejectedCancelOperation(_Operation):
    def cancel(self) -> str:
        raise RuntimeError("owner did not accept stop")


class _FinalizingOperation(_Operation):
    def __init__(self) -> None:
        super().__init__()
        self.finalization_ready = threading.Event()
        self.finish_finalization = threading.Event()

    def run(self, cancelled: threading.Event) -> dict[str, object]:
        self.finalization_ready.set()
        wait_until(self.finish_finalization.is_set)
        assert not cancelled.is_set()
        return {"status": "complete"}

    def cancel(self) -> str:
        return "too_late_finalizing"


def test_candidate_session_cancel_waits_for_operation_terminal_result() -> None:
    operation = _Operation()
    session = Phase1CandidateSession("phase1-test", operation)
    started = session.start()
    assert started.state == CandidateState.RUNNING
    cancelling = session.cancel()
    assert cancelling.state == CandidateState.CANCELLING
    terminal = session.wait(timeout_seconds=LONGER_THAN_A_STOP)
    assert terminal.state == CandidateState.CANCELLED
    assert terminal.worker_running is False
    assert terminal.result == {"status": "cancelled", "reason": "controlled_stop_completed"}
    assert cancelling.cancellation_control_state == "stop_accepted"


def test_candidate_session_does_not_claim_cancelling_before_stop_acceptance() -> None:
    operation = _RejectedCancelOperation()
    session = Phase1CandidateSession("phase1-test", operation)
    session.start()

    try:
        session.cancel()
    except RuntimeError as error:
        assert "did not accept stop" in str(error)
    else:
        raise AssertionError("cancel must surface an unaccepted stop")

    snapshot = session.status()
    assert snapshot.state == CandidateState.RUNNING
    assert snapshot.cancellation_requested is False
    assert snapshot.cancellation_control_state is None
    operation.cancelled.set()
    session.wait(timeout_seconds=LONGER_THAN_A_STOP)


def test_candidate_session_cancel_during_finalization_is_a_no_op() -> None:
    operation = _FinalizingOperation()
    session = Phase1CandidateSession("phase1-test", operation)
    session.start()
    wait_until(operation.finalization_ready.is_set)

    snapshot = session.cancel()

    assert snapshot.state == CandidateState.RUNNING
    assert snapshot.cancellation_requested is False
    assert snapshot.cancellation_control_state == "too_late_finalizing"
    operation.finish_finalization.set()
    session.wait(timeout_seconds=LONGER_THAN_A_STOP)


def test_candidate_request_requires_supervised_safe_pan_target() -> None:
    request = Phase1CandidateRequest(
        axis=1,
        target_degrees=60.0,
        t_ref_seconds=2.0,
        update_rate_hz=100,
        torque_release_canary_confirmed=True,
    )
    assert request.target_degrees == 60.0
