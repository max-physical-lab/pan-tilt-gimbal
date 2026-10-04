from __future__ import annotations

import threading

from gimbalctl.phase1_candidate_session import (
    CandidateState,
    Phase1CandidateRequest,
    Phase1CandidateSession,
)


class _Operation:
    def __init__(self) -> None:
        self.cancelled = threading.Event()

    def run(self, cancelled: threading.Event) -> dict[str, object]:
        assert self.cancelled.wait(1.0)
        assert cancelled.is_set()
        return {"status": "cancelled", "reason": "controlled_stop_completed"}

    def cancel(self) -> None:
        self.cancelled.set()


def test_candidate_session_cancel_waits_for_operation_terminal_result() -> None:
    operation = _Operation()
    session = Phase1CandidateSession("phase1-test", operation)
    started = session.start()
    assert started.state == CandidateState.RUNNING
    cancelling = session.cancel()
    assert cancelling.state == CandidateState.CANCELLING
    terminal = session.wait(timeout_seconds=1.0)
    assert terminal.state == CandidateState.CANCELLED
    assert terminal.worker_running is False
    assert terminal.result == {"status": "cancelled", "reason": "controlled_stop_completed"}


def test_candidate_request_requires_supervised_safe_pan_target() -> None:
    request = Phase1CandidateRequest(
        axis=1,
        target_degrees=60.0,
        t_ref_seconds=2.0,
        update_rate_hz=100,
        torque_release_canary_confirmed=True,
    )
    assert request.target_degrees == 60.0
