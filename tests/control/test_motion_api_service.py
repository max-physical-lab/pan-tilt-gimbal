"""Tests for service lifecycle, shutdown coordination, bus recycling, and status polling."""

from __future__ import annotations

import signal
import sys
import threading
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


def test_failed_recycle_consumes_its_attempt_instead_of_retrying_every_refresh() -> None:
    api = object.__new__(ApiState)
    api._transport_lock = threading.Lock()
    api._can_failure_streak = state_constants.CAN_RECOVERY_FAILURES
    api._can_transport_state = "degraded"
    api._motor_command_gate = threading.Lock()
    api._experiment_lock = threading.Lock()
    api._experiment_session_id = None
    api._experiment_motion_mode = None
    api.io_lock = threading.Lock()
    events = []
    api._record_event = lambda name, **kwargs: events.append(name)
    drops = []

    def drop_bus():
        drops.append(1)
        raise AutoReturnCleanupError("disable ACK unconfirmed")

    api._drop_bus = drop_bus
    payload = {"motor_power": {"enabled": True}, "axes": [{"online": False}]}
    api._recycle_bus_if_needed(payload)
    api._recycle_bus_if_needed(payload)

    assert drops == [1], "one failed attempt resets the streak; the next needs fresh failures"
    assert api._can_failure_streak == 0
    assert "can_bus_recycle_deferred" in events


def test_failed_recycle_backs_off_before_the_next_attempt(monkeypatch) -> None:
    api = object.__new__(ApiState)
    api._transport_lock = threading.Lock()
    api._can_failure_streak = state_constants.CAN_RECOVERY_FAILURES
    api._can_transport_state = "degraded"
    api._motor_command_gate = threading.Lock()
    api._experiment_lock = threading.Lock()
    api._experiment_session_id = None
    api._experiment_motion_mode = None
    api.io_lock = threading.Lock()
    api._record_event = lambda *_args, **_kwargs: None
    drops = []

    def drop_bus():
        drops.append(1)
        raise AutoReturnCleanupError("disable ACK unconfirmed")

    api._drop_bus = drop_bus
    payload = {"motor_power": {"enabled": True}, "axes": [{"online": False}]}
    clock = [1000.0]
    monkeypatch.setattr(control_api_module.time, "monotonic", lambda: clock[0])
    api._recycle_bus_if_needed(payload)
    api._can_failure_streak = state_constants.CAN_RECOVERY_FAILURES
    api._recycle_bus_if_needed(payload)
    assert drops == [1], "inside the backoff window the recycle is not retried"
    clock[0] += state_constants.CAN_RECYCLE_RETRY_BACKOFF_SECONDS + 1
    api._can_failure_streak = state_constants.CAN_RECOVERY_FAILURES
    api._recycle_bus_if_needed(payload)
    assert drops == [1, 1]
