"""Tests for service lifecycle, shutdown coordination, bus recycling, and status polling."""

from __future__ import annotations

import signal
import sys
import threading
import types
from pathlib import Path

import gimbal_control_api as control_api_module
import pytest
from control.motion_api_support import _status_loop_api
from control_runtime import state_constants
from gimbal_control_api import ApiState
from gimbalctl.encoder.feedback_models import AutoReturnCleanupError


def test_api_main_routes_sigterm_through_cleanup_and_restores_handler(monkeypatch) -> None:
    events: list[str] = []
    installed_handlers: dict[int, object] = {}

    class FakeState:
        def close(self) -> None:
            events.append("state_close")

    class FakeServer:
        def __init__(self, *_args, **_kwargs) -> None:
            self.state = FakeState()

        def serve_forever(self) -> None:
            handler = installed_handlers[signal.SIGTERM]
            handler(signal.SIGTERM, None)

        def server_close(self) -> None:
            events.append("server_close")

    class FakeCameraCache:
        def start(self) -> None:
            events.append("camera_start")

        def close(self) -> None:
            events.append("camera_close")

    def fake_signal(signum, handler):
        events.append("install_sigterm" if handler is control_api_module._handle_sigterm else "restore_sigterm")
        previous = installed_handlers.get(signum, "previous")
        installed_handlers[signum] = handler
        return previous

    monkeypatch.setattr(control_api_module, "ThreadingHTTPServer", FakeServer)
    monkeypatch.setattr(control_api_module, "ApiState", lambda **_kwargs: FakeState())
    monkeypatch.setattr(control_api_module, "_CAMERA_STATUS_CACHE", FakeCameraCache())
    monkeypatch.setattr(control_api_module.signal, "signal", fake_signal)
    monkeypatch.setattr(sys, "argv", ["gimbal_control_api", "--port", "0"])

    assert control_api_module.main() == 0
    assert events == [
        "camera_start",
        "install_sigterm",
        "state_close",
        "server_close",
        "camera_close",
        "restore_sigterm",
    ]


def test_shutdown_retries_unconfirmed_auto_return_cleanup(monkeypatch) -> None:
    class RetryState:
        def __init__(self) -> None:
            self.close_attempts = 0

        def close(self) -> None:
            self.close_attempts += 1
            if self.close_attempts < 3:
                raise AutoReturnCleanupError("disable ACK not received")

    state = RetryState()
    monkeypatch.setattr(control_api_module.time, "sleep", lambda _seconds: None)
    control_api_module._close_state_with_auto_return_retry(
        state, timeout=3.0, retry_interval=0.0
    )
    assert state.close_attempts == 3


def test_shutdown_retry_window_starts_after_slow_initial_cleanup(monkeypatch) -> None:
    now = [0.0]

    class SlowRetryState:
        def __init__(self) -> None:
            self.close_attempts = 0

        def close(self) -> None:
            self.close_attempts += 1
            if self.close_attempts == 1:
                # Model the runtime/worker shutdown that precedes owner cleanup.
                now[0] += 10.0
                raise AutoReturnCleanupError("first owner disable ACK timed out")
            if self.close_attempts == 2:
                raise AutoReturnCleanupError("transient second disable failure")

    state = SlowRetryState()

    def fake_sleep(seconds: float) -> None:
        now[0] += seconds

    monkeypatch.setattr(control_api_module.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(control_api_module.time, "sleep", fake_sleep)
    control_api_module._close_state_with_auto_return_retry(
        state, timeout=3.0, retry_interval=0.25
    )

    assert state.close_attempts == 3
    assert now[0] >= 10.25


def test_control_service_templates_allow_the_explicit_shutdown_wait_budget() -> None:
    root = Path(__file__).parents[2]
    units = (
        root / "deploy" / "units" / "pan-tilt-gimbal-api.service",
        root / "deploy" / "units" / "pan-tilt-gimbal-control.service",
    )

    def stop_timeout_seconds(path: Path) -> int:
        values = [
            line.partition("=")[2]
            for line in path.read_text(encoding="utf-8").splitlines()
            if line.startswith("TimeoutStopSec=")
        ]
        assert len(values) == 1
        return int(values[0])

    assert control_api_module.API_SHUTDOWN_EXPLICIT_WAIT_BUDGET_SECONDS == 75.0
    assert all(stop_timeout_seconds(unit) == 90 for unit in units)
    assert all(
        stop_timeout_seconds(unit) > control_api_module.API_SHUTDOWN_EXPLICIT_WAIT_BUDGET_SECONDS
        for unit in units
    )
    assert all(
        stop_timeout_seconds(unit) - control_api_module.API_SHUTDOWN_EXPLICIT_WAIT_BUDGET_SECONDS >= 15
        for unit in units
    )
    docs = (root / "docs" / "gimbal-can.md").read_text(encoding="utf-8")
    assert "TimeoutStopSec=90" in docs
    assert "75 秒" in docs
    assert "不證明 Lyra 現在安裝或運行哪個 owner／unit" in docs
    release_docs = (root / "docs" / "gimbal-release.md").read_text(encoding="utf-8")
    assert "outside the control-runtime adapter's exact artifact closure" in release_docs
    assert "the API component's apply path is refused" in release_docs


@pytest.mark.parametrize("failure", [AutoReturnCleanupError("disable ACK unconfirmed"), RuntimeError("unexpected")])
def test_status_loop_survives_a_failing_bus_recycle(monkeypatch, failure) -> None:
    """A dead status thread freezes every readback; a recycle failure must never kill it."""

    def recycle(payload):
        raise failure

    api, iterations = _status_loop_api(recycle)
    monkeypatch.setattr(state_constants, "STATUS_REFRESH_INTERVAL", 0.001)
    thread = threading.Thread(target=api._status_loop, daemon=True)
    thread.start()
    for _ in range(100):
        api._status_wakeup.set()
        thread.join(timeout=0.02)
        if not thread.is_alive():
            break
    assert not thread.is_alive() and len(iterations) >= 3
    assert api._status_payload is not None, "the loop kept publishing snapshots"


def _recycling_api(drop):
    api = object.__new__(ApiState)
    api._transport_lock = threading.Lock()
    api._can_failure_streak = state_constants.CAN_RECOVERY_FAILURES
    api._can_transport_state = "degraded"
    api._motor_command_gate = threading.Lock()
    api._experiment_lock = threading.Lock()
    api._experiment_session_id = None
    api._experiment_motion_mode = None
    api.io_lock = threading.Lock()
    api.events = []
    api._record_event = lambda name, **kwargs: api.events.append((name, kwargs))
    api._can_session = types.SimpleNamespace(drop=drop)
    return api


PAYLOAD = {"motor_power": {"enabled": True}, "axes": [{"online": False}]}


def test_a_recycle_replaces_the_bus_without_waiting_for_drive_acknowledgements() -> None:
    drops = []
    api = _recycling_api(lambda *, force=False: drops.append(force))
    api._recycle_bus_if_needed(PAYLOAD)

    assert drops == [True], "the dead bus cannot carry the 0x01 disable ACK the polite close waits for (2026-10-12)"
    assert api._can_transport_state == "recovering" and api._can_failure_streak == 0


def test_recycles_back_off_twice_as_long_each_time_until_an_axis_answers(monkeypatch) -> None:
    drops = []
    api = _recycling_api(lambda *, force=False: drops.append(force))
    clock = [1000.0]
    monkeypatch.setattr(control_api_module.time, "monotonic", lambda: clock[0])
    waits = []
    for _ in range(6):
        api._can_failure_streak = state_constants.CAN_RECOVERY_FAILURES
        before = len(drops)
        api._recycle_bus_if_needed(PAYLOAD)
        assert len(drops) == before + 1
        waits.append(api._can_recycle_retry_after - clock[0])
        api._can_failure_streak = state_constants.CAN_RECOVERY_FAILURES
        api._recycle_bus_if_needed(PAYLOAD)
        assert len(drops) == before + 1, "inside the back-off window the recycle is not repeated"
        clock[0] = api._can_recycle_retry_after + 0.1
    base, cap = state_constants.CAN_RECYCLE_RETRY_BACKOFF_SECONDS, state_constants.CAN_RECYCLE_BACKOFF_MAX_SECONDS
    assert waits == pytest.approx([min(base * 2**i, cap) for i in range(6)]) and waits[-1] == pytest.approx(cap)

    api._mark_can_success()
    api._can_failure_streak = state_constants.CAN_RECOVERY_FAILURES
    api._recycle_bus_if_needed(PAYLOAD)
    assert api._can_recycle_retry_after - clock[0] == pytest.approx(base), "an answering axis restarts the schedule"


def test_a_failed_forced_drop_consumes_its_attempt_instead_of_retrying_every_refresh(monkeypatch) -> None:
    drops = []

    def drop(*, force=False):
        drops.append(force)
        raise OSError("tty close failed")

    api = _recycling_api(drop)
    clock = [1000.0]
    monkeypatch.setattr(control_api_module.time, "monotonic", lambda: clock[0])
    api._recycle_bus_if_needed(PAYLOAD)
    api._can_failure_streak = state_constants.CAN_RECOVERY_FAILURES
    api._recycle_bus_if_needed(PAYLOAD)

    assert drops == [True], "inside the back-off window the recycle is not retried"
    assert api._can_failure_streak == state_constants.CAN_RECOVERY_FAILURES
    assert [name for name, _ in api.events] == ["can_bus_recycle_deferred"]
    assert api.events[0][1]["reason"] == "forced_drop_failed"
    clock[0] += state_constants.CAN_RECYCLE_RETRY_BACKOFF_SECONDS + 1
    api._recycle_bus_if_needed(PAYLOAD)
    assert drops == [True, True]


def test_the_motion_loop_survives_a_bus_that_cannot_even_be_dropped() -> None:
    """An exception escaping the loop's failure handler would end the only thread that moves the gimbal."""

    def refuse(*, force=False):
        raise OSError("tty close failed")

    api = _recycling_api(refuse)
    api._drop_dead_bus(swallow=True)
    with pytest.raises(OSError, match="tty close failed"):
        api._drop_dead_bus()
