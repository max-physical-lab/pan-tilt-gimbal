from __future__ import annotations

import threading
from typing import Any

import pytest

from tools.control_runtime.encoder_capture_coordinator import (
    EncoderCaptureCoordinator,
    EncoderCaptureCoordinatorPorts,
)


class Gate:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self.depth = threading.local()

    def __enter__(self):
        self._lock.acquire()
        self.depth.value = getattr(self.depth, "value", 0) + 1
        return self

    def __exit__(self, *_args):
        self.depth.value -= 1
        self._lock.release()

    @property
    def held_by_current_thread(self) -> bool:
        return getattr(self.depth, "value", 0) > 0


class Capture:
    def __init__(self, gate: Gate, kind: str) -> None:
        self.gate = gate
        self.kind = kind
        self.payload: dict[str, Any] = {
            "state": "idle",
            "evidence": None,
            "finalization": None,
            "disable_acknowledged": {},
        }
        self.fail_start = False
        self.request_error: Exception | None = None
        self.finish_started: threading.Event | None = None
        self.finish_continue: threading.Event | None = None
        self.calls: list[str] = []

    def start(self, **_kwargs):
        self.calls.append("start")
        self.payload = {
            "state": "capturing",
            "evidence": {"workers_running": True, "poll_worker_running": self.kind == "poll"},
            "finalization": None,
            "disable_acknowledged": {"1": False, "2": False} if self.kind == "auto" else {},
        }
        if self.fail_start:
            raise RuntimeError("partial startup")
        return type("Snapshot", (), {"as_dict": lambda _self: self.payload})()

    def status(self):
        return type("Snapshot", (), {"as_dict": lambda _self: self.payload})()

    def request_cancel_for_control_stop(self):
        self.calls.append("request_cancel")
        if self.request_error:
            raise self.request_error
        self.payload["state"] = "finalizing"
        return self.status()

    def request_cancel_for_shutdown(self):
        return self.request_cancel_for_control_stop()

    def cancel(self):
        return self._finish("cancelled")

    def finalize(self):
        return self._finish("completed")

    def _finish(self, state: str):
        assert not self.gate.held_by_current_thread
        self.calls.append(state)
        if self.finish_started is not None:
            self.finish_started.set()
        if self.finish_continue is not None:
            assert self.finish_continue.wait(timeout=2)
        self.payload = {
            "state": state,
            "evidence": {"workers_running": False, "poll_worker_running": False},
            "finalization": {"sealed": True, "complete": state == "completed"},
            "disable_acknowledged": {"1": True, "2": True} if self.kind == "auto" else {},
        }
        return self.status()


def build_coordinator(gate: Gate):
    polling = Capture(gate, "poll")
    auto_return = Capture(gate, "auto")
    events: list[tuple[str, dict[str, Any]]] = []
    coordinator = EncoderCaptureCoordinator(EncoderCaptureCoordinatorPorts(
        motor_command_gate=gate,
        polling_capture=lambda: polling,
        auto_return_capture=lambda: auto_return,
        record_event=lambda name, **kwargs: events.append((name, kwargs)),
    ))
    return coordinator, polling, auto_return, events


def test_polling_and_auto_return_reservation_are_mutually_exclusive() -> None:
    gate = Gate()
    coordinator, polling, auto_return, _events = build_coordinator(gate)

    coordinator.start_polling()
    assert coordinator.is_reserved() is True
    with pytest.raises(RuntimeError, match="already owns"):
        coordinator.start_auto_return()
    assert auto_return.calls == []

    polling.payload.update({
        "evidence": {"workers_running": False, "poll_worker_running": False},
        "finalization": {"sealed": True},
    })
    coordinator.finish_polling(cancel=False)
    assert coordinator.is_reserved() is False


def test_partial_start_failure_keeps_reservation_until_capture_is_sealed() -> None:
    gate = Gate()
    coordinator, polling, _auto_return, _events = build_coordinator(gate)
    polling.fail_start = True

    with pytest.raises(RuntimeError, match="partial startup"):
        coordinator.start_polling()
    assert coordinator.is_reserved() is True

    polling.payload.update({
        "evidence": {"workers_running": False, "poll_worker_running": False},
        "finalization": {"sealed": True},
    })
    coordinator.finish_polling(cancel=True)
    assert coordinator.is_reserved() is False


def test_start_failure_without_evidence_releases_reservation() -> None:
    gate = Gate()
    coordinator, polling, _auto_return, _events = build_coordinator(gate)
    polling.start = lambda **_kwargs: (_ for _ in ()).throw(RuntimeError("preflight rejected"))

    with pytest.raises(RuntimeError, match="preflight rejected"):
        coordinator.start_polling()
    assert coordinator.is_reserved() is False


def test_capture_getter_failure_does_not_claim_reservation() -> None:
    gate = Gate()
    _coordinator, polling, auto_return, _events = build_coordinator(gate)
    coordinator = EncoderCaptureCoordinator(EncoderCaptureCoordinatorPorts(
        motor_command_gate=gate,
        polling_capture=lambda: (_ for _ in ()).throw(RuntimeError("getter failed")),
        auto_return_capture=lambda: auto_return,
        record_event=lambda *_args, **_kwargs: None,
    ))

    with pytest.raises(RuntimeError, match="getter failed"):
        coordinator.start_polling()
    assert coordinator.is_reserved() is False
    assert polling.calls == []


@pytest.mark.parametrize("kind", ["polling", "auto_return"])
def test_finish_without_evidence_keeps_reservation(kind: str) -> None:
    gate = Gate()
    coordinator, _polling, _auto_return, _events = build_coordinator(gate)
    if kind == "polling":
        coordinator.start_polling()
        capture = _polling
        finish = coordinator.finish_polling
    else:
        coordinator.start_auto_return()
        capture = _auto_return
        finish = coordinator.finish_auto_return
    capture._finish = lambda _state: type("Snapshot", (), {"as_dict": lambda _self: {
        "state": "failed",
        "evidence": None,
        "finalization": None,
        "configuration_acknowledged": {},
        "disable_acknowledged": {},
    }})()

    finish(cancel=True)
    assert coordinator.is_reserved() is True


@pytest.mark.parametrize(
    ("kind", "evidence"),
    [
        ("polling", {"workers_running": False}),
        ("auto_return", {"poll_worker_running": False}),
    ],
)
def test_finish_requires_explicit_worker_exit(kind: str, evidence: dict[str, bool]) -> None:
    gate = Gate()
    coordinator, polling, auto_return, _events = build_coordinator(gate)
    capture = polling if kind == "polling" else auto_return
    if kind == "polling":
        coordinator.start_polling()
        finish = coordinator.finish_polling
    else:
        coordinator.start_auto_return()
        finish = coordinator.finish_auto_return
    capture._finish = lambda _state: type("Snapshot", (), {"as_dict": lambda _self: {
        "state": "failed",
        "evidence": evidence,
        "finalization": {"sealed": True},
        "disable_acknowledged": {"1": True, "2": True},
    }})()

    finish(cancel=True)
    assert coordinator.is_reserved() is True


def test_auto_return_start_failure_requires_acknowledged_partial_cleanup() -> None:
    gate = Gate()
    coordinator, _polling, auto_return, _events = build_coordinator(gate)
    auto_return.payload = {
        "state": "failed",
        "evidence": None,
        "configuration_acknowledged": {"1": True, "2": False},
        "disable_acknowledged": {"1": True, "2": False},
    }
    auto_return.start = lambda **_kwargs: (_ for _ in ()).throw(
        RuntimeError("partial setup failed")
    )

    with pytest.raises(RuntimeError, match="partial setup failed"):
        coordinator.start_auto_return()
    assert coordinator.is_reserved() is True
    assert coordinator.owner_close_blocked() is True


def test_auto_return_start_failure_releases_after_all_disables_acknowledged() -> None:
    gate = Gate()
    coordinator, _polling, auto_return, _events = build_coordinator(gate)
    auto_return.payload = {
        "state": "failed",
        "evidence": None,
        "configuration_acknowledged": {"1": True, "2": False},
        "disable_acknowledged": {"1": True, "2": True},
    }
    auto_return.start = lambda **_kwargs: (_ for _ in ()).throw(
        RuntimeError("partial setup failed")
    )

    with pytest.raises(RuntimeError, match="partial setup failed"):
        coordinator.start_auto_return()
    assert coordinator.is_reserved() is False


@pytest.mark.parametrize("kind", ["polling", "auto_return"])
def test_cancel_finalizes_without_holding_motor_command_gate(kind: str) -> None:
    gate = Gate()
    coordinator, polling, auto_return, _events = build_coordinator(gate)
    capture = polling if kind == "polling" else auto_return
    if kind == "polling":
        coordinator.start_polling()
    else:
        coordinator.start_auto_return()
    capture.finish_started = threading.Event()
    capture.finish_continue = threading.Event()

    worker = threading.Thread(
        target=(coordinator.finish_polling if kind == "polling" else coordinator.finish_auto_return),
        kwargs={"cancel": True},
    )
    worker.start()
    assert capture.finish_started.wait(timeout=1)
    with gate:
        pass
    assert coordinator.is_reserved() is True
    capture.finish_continue.set()
    worker.join(timeout=1)
    assert not worker.is_alive()
    assert coordinator.is_reserved() is False


def test_auto_return_keeps_reservation_when_disable_ack_is_unconfirmed() -> None:
    gate = Gate()
    coordinator, _polling, auto_return, _events = build_coordinator(gate)
    coordinator.start_auto_return()
    auto_return._finish = lambda _state: type("Snapshot", (), {"as_dict": lambda _self: {
        "state": "failed",
        "evidence": {"workers_running": False},
        "finalization": {"sealed": True},
        "disable_acknowledged": {"1": True, "2": False},
    }})()

    coordinator.finish_auto_return(cancel=True)
    assert coordinator.is_reserved() is True
    assert coordinator.owner_close_blocked() is True


def test_emergency_cancel_request_precedes_background_finalize_and_gate_is_free() -> None:
    gate = Gate()
    coordinator, polling, _auto_return, _events = build_coordinator(gate)
    coordinator.start_polling()
    polling.finish_started = threading.Event()
    polling.finish_continue = threading.Event()

    coordinator.request_cancel_for_stop(source="emergency_stop")
    assert polling.calls[:2] == ["start", "request_cancel"]
    assert polling.finish_started.wait(timeout=1)
    with gate:
        pass
    polling.finish_continue.set()
    finalizer = coordinator.finalizer_thread
    assert finalizer is not None
    finalizer.join(timeout=1)
    assert not finalizer.is_alive()
    assert coordinator.is_reserved() is False


def test_capture_request_cancel_failure_is_reported_and_still_finalized() -> None:
    gate = Gate()
    coordinator, polling, _auto_return, events = build_coordinator(gate)
    coordinator.start_polling()
    polling.request_error = OSError("request queue unavailable")

    coordinator.request_cancel_for_stop(source="emergency_stop")
    finalizer = coordinator.finalizer_thread
    assert finalizer is not None
    finalizer.join(timeout=1)
    assert not finalizer.is_alive()
    assert coordinator.is_reserved() is False
    assert any(name == "stationary_capture_cancel_request_failed" for name, _ in events)


def test_finalize_failure_event_preserves_capture_status_and_owner_retention() -> None:
    gate = Gate()
    coordinator, polling, _auto_return, events = build_coordinator(gate)
    coordinator.start_polling()
    polling.cancel = lambda: (_ for _ in ()).throw(OSError("archive finalization failed"))

    coordinator.request_cancel_for_stop(source="emergency_stop")
    finalizer = coordinator.finalizer_thread
    assert finalizer is not None
    finalizer.join(timeout=1)
    assert not finalizer.is_alive()
    assert coordinator.is_reserved() is True

    event = next(
        data for name, data in events
        if name == "stationary_capture_cancel_finalize_failed"
    )
    assert event["details"]["capture"]["state"] == "finalizing"
    assert event["details"]["capture"]["evidence"]["workers_running"] is True
    assert event["details"]["owner_retained"] is True


def test_owner_close_is_blocked_until_capture_finalization_and_reservation_release() -> None:
    gate = Gate()
    coordinator, polling, _auto_return, _events = build_coordinator(gate)
    coordinator.start_polling()
    assert coordinator.owner_close_blocked() is True

    polling.payload.update({
        "evidence": {"workers_running": False, "poll_worker_running": False},
        "finalization": {"sealed": True},
    })
    coordinator.finish_polling(cancel=False)
    assert coordinator.owner_close_blocked() is False


def test_owner_close_fails_closed_when_worker_status_is_incomplete() -> None:
    gate = Gate()
    coordinator, polling, _auto_return, _events = build_coordinator(gate)
    polling.payload = {"state": "failed", "evidence": {"workers_running": None}}

    assert coordinator.owner_close_blocked() is True
