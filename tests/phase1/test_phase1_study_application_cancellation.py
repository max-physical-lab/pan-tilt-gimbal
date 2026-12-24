from __future__ import annotations

import threading

from gimbalctl.phase1.application import Phase1StudySessionState
from gimbalctl.phase1.coordinator_contracts import RateTrialCancelled, RateTrialRequest
from phase1_study_application_helpers import (
    FakeRatePort,
    _FakeOperation,
    _application,
    _read_events,
    passing_rate_trial,
)
from waiting import LONGER_THAN_A_STOP, join, wait_until


def test_cancel_stops_next_port_call_and_seals_partial_archive(tmp_path) -> None:
    entered = threading.Event()
    release = threading.Event()
    delegate_returned = threading.Event()

    def first_trial(request: RateTrialRequest):
        entered.set()
        wait_until(release.is_set, 3)
        delegate_returned.set()
        return RateTrialCancelled("interrupted by active cancel", (2, 1))

    active_cancellations = []
    rate_port = FakeRatePort(first_trial, cancel_behavior=release.set)

    def interrupt_active():
        assert not delegate_returned.is_set()
        active_cancellations.append(True)
        release.set()

    app = _application(
        tmp_path,
        rate_port=rate_port,
        cancel_active=interrupt_active,
    )
    app.start()
    wait_until(entered.is_set, 3)
    running = app.status()
    assert running.current_rate_trial == rate_port.calls[0]
    assert running.rate_trials_started == 1
    cancel_done = threading.Event()
    cancel_results = []
    cancel_thread = threading.Thread(target=lambda: (cancel_results.append(app.cancel()), cancel_done.set()))
    cancel_thread.start()
    wait_until(cancel_done.is_set, 3)
    join(cancel_thread)
    cancelling = cancel_results[0]
    assert cancelling.state is Phase1StudySessionState.CANCELLING
    done = app.wait(LONGER_THAN_A_STOP)

    assert active_cancellations == [True]
    assert len(rate_port.calls) == 1
    assert done.state is Phase1StudySessionState.CANCELLED
    assert done.result is not None and done.result.outcome.value == "cancelled"
    assert done.finalization is not None and done.finalization.sealed
    assert not done.finalization.complete
    assert done.finalization.manifest is not None
    assert done.finalization.manifest["state"] == "partial"
    events = _read_events(done.archive_directory)
    terminal = next(row["data"] for row in events if row["name"] == "rate_trial_port_finished")
    assert terminal["target_rate_hz"] == 100
    assert terminal["trial_number"] == 1
    assert terminal["successful_writes_per_segment"] == [2, 1]


def test_cancel_callback_failure_wins_terminal_outcome_and_archive(tmp_path) -> None:
    entered = threading.Event()
    release = threading.Event()
    delegate_returned = threading.Event()

    def first_trial(request):
        entered.set()
        wait_until(release.is_set, 3)
        delegate_returned.set()
        return passing_rate_trial(request.target_rate_hz)

    def fail_cancel():
        assert not delegate_returned.is_set()
        release.set()
        raise OSError("stop request failed")

    app = _application(
        tmp_path,
        rate_port=FakeRatePort(first_trial, cancel_behavior=release.set),
        cancel_active=fail_cancel,
    )
    app.start()
    wait_until(entered.is_set, 3)
    cancel_thread = threading.Thread(target=app.cancel)
    cancel_thread.start()
    join(cancel_thread)
    done = app.wait(LONGER_THAN_A_STOP)
    assert done.state is Phase1StudySessionState.FAILED
    assert done.result is not None and done.result.outcome.value == "failed"
    assert "stop request failed" in done.result.reason
    assert done.archive_directory is not None
    finished = next(
        row["data"] for row in _read_events(done.archive_directory) if row["name"] == "study_session_finished"
    )
    assert finished["outcome"] == "failed"
    assert done.finalization is not None and done.finalization.manifest["state"] == "partial"


def test_cancel_during_operation_admission_interrupts_registered_handle(tmp_path) -> None:
    on_start_entered = threading.Event()
    release_on_start = threading.Event()
    start_entered = threading.Event()
    wait_entered = threading.Event()
    interrupted = threading.Event()
    operations = []

    class AdmissionPort:
        def start_rate_trial(self, request):
            start_entered.set()

            def wait_for_result():
                wait_entered.set()
                wait_until(interrupted.is_set, 3)
                return RateTrialCancelled("handle interrupted", (1, 0))

            operation = _FakeOperation(wait_for_result, interrupted.set)
            operations.append(operation)
            return operation

    app = _application(tmp_path, rate_port=AdmissionPort())
    registered = app._rate_port._on_start

    def pause_after_registration(request):
        registered(request)
        on_start_entered.set()
        wait_until(release_on_start.is_set, 3)

    app._rate_port._on_start = pause_after_registration
    app.start()
    wait_until(on_start_entered.is_set, 3)

    cancel_started = threading.Event()
    cancel_done = threading.Event()
    cancel_thread = threading.Thread(target=lambda: (cancel_started.set(), app.cancel(), cancel_done.set()))
    cancel_thread.start()
    wait_until(cancel_started.is_set, 3)
    assert not cancel_done.wait(0.05)

    # Cancellation cannot slip between registration and delegate admission.
    # Releasing on_start admits the delegate and registers its handle under
    # the same gate; cancel then interrupts that exact handle.
    release_on_start.set()
    wait_until(start_entered.is_set, 3)
    wait_until(wait_entered.is_set, 3)
    wait_until(cancel_done.is_set, 3)
    join(cancel_thread)
    done = app.wait(LONGER_THAN_A_STOP)

    assert operations[0].cancel_calls == 1
    assert done.state is Phase1StudySessionState.CANCELLED
    assert done.archive_directory is not None
    assert len([row for row in _read_events(done.archive_directory) if row["name"] == "rate_trial_started"]) == 1


def test_overlapping_cancel_calls_interrupt_once_and_share_callback_completion(tmp_path) -> None:
    entered = threading.Event()
    release_cancel = threading.Event()
    callback_entered = threading.Event()
    wait_for_interrupt = threading.Event()

    def make_port_result(request):
        entered.set()
        wait_until(wait_for_interrupt.is_set, 3)
        return RateTrialCancelled("cancelled", (1, 1))

    def delayed_interrupt():
        callback_entered.set()
        wait_until(release_cancel.is_set, 3)
        wait_for_interrupt.set()

    port = FakeRatePort(make_port_result, cancel_behavior=delayed_interrupt)
    app = _application(tmp_path, rate_port=port)
    app.start()
    wait_until(entered.is_set, 3)

    first_done = threading.Event()
    second_entered = threading.Event()
    second_done = threading.Event()
    first = threading.Thread(target=lambda: (app.cancel(), first_done.set()))
    second = threading.Thread(target=lambda: (second_entered.set(), app.cancel(), second_done.set()))
    first.start()
    wait_until(callback_entered.is_set, 3)
    second.start()
    wait_until(second_entered.is_set, 3)
    assert not second_done.wait(0.05)
    assert not first_done.is_set()
    assert len(port.calls) == 1

    release_cancel.set()
    wait_until(first_done.is_set, 3)
    wait_until(second_done.is_set, 3)
    join(first)
    join(second)
    done = app.wait(LONGER_THAN_A_STOP)
    assert done.state is Phase1StudySessionState.CANCELLED
    # The fake handle receives one cancel even though two callers overlap.
    # FakeRatePort retains the returned handle for this assertion.
    assert port.operations[0].cancel_calls == 1
