"""Tests for the shutdown order, the CAN owner close and the bus recycle."""

from __future__ import annotations

import threading
import types
from types import SimpleNamespace

import gimbal_control_api as control_api_module
import pytest
from control_runtime import state_constants
from control_runtime.speed_lease_registry import SpeedLeaseRegistry
from gimbal_control_api import ApiState
from gimbalctl.encoder.feedback_models import AutoReturnCleanupError
from waiting import join


def test_shutdown_stops_the_workers_once_and_retries_only_the_owner_close(monkeypatch: pytest.MonkeyPatch) -> None:
    api = object.__new__(ApiState)
    calls: list[str] = []
    api._shutdown_workers_stopped = False
    api.motion_runtime = SimpleNamespace(has_active_motion=lambda *_args: False)
    api.speed_lease_registry = SpeedLeaseRegistry((1, 2), lease_seconds=1.5)
    api.position_control_service = SimpleNamespace(overtake=lambda _what: None)
    api.job_journal = SimpleNamespace(close=lambda: calls.append("jobs"))
    api.io_lock = threading.Lock()
    api._status_wakeup = threading.Event()
    for name in ("safety", "motor_power", "motion_control", "status", "health"):
        setattr(api, f"_{name}_stop", threading.Event())
        setattr(api, f"_{name}_thread", SimpleNamespace(join=lambda *, timeout, name=name: calls.append(name)))
    api._speed_trace = SimpleNamespace(request_stop=lambda: None, join=lambda _timeout: calls.append("speed_trace"))

    def drop_bus() -> None:
        assert api.io_lock.locked()
        calls.append("drop")
        if calls.count("drop") == 1:
            raise AutoReturnCleanupError("initial disable ACK timed out")

    api._drop_bus = drop_bus
    monkeypatch.setattr(control_api_module.time, "sleep", lambda _seconds: None)

    control_api_module._close_state_with_auto_return_retry(api, timeout=2.5, retry_interval=0.0)

    assert calls == ["safety", "motor_power", "motion_control", "jobs", "speed_trace", "status", "health", "drop", "drop"]


def test_shutdown_does_not_retry_an_owner_close_that_failed_for_another_reason() -> None:
    api = object.__new__(ApiState)
    api._shutdown_workers_stopped = True
    api.io_lock = threading.Lock()
    attempts: list[str] = []

    def drop_bus() -> None:
        attempts.append("drop")
        raise OSError("serial device disappeared")

    api._drop_bus = drop_bus
    with pytest.raises(OSError, match="serial device disappeared"):
        control_api_module._close_state_with_auto_return_retry(api, timeout=2.5, retry_interval=0.0)

    assert attempts == ["drop"]


def test_can_recycle_waits_for_a_command_admitted_under_the_motor_gate() -> None:
    api = object.__new__(ApiState)
    drops = []
    api._motor_command_gate = threading.RLock()
    api._transport_lock = threading.Lock()
    api._can_failure_streak = state_constants.CAN_RECOVERY_FAILURES
    api._can_transport_state = "degraded"
    api.io_lock = threading.Lock()
    api._can_session = types.SimpleNamespace(drop=lambda *, force=False: drops.append(("drop", force)))
    payload = {
        "motor_power": {"enabled": True},
        "axes": [
            {"online": False, "collision": False},
            {"online": False, "collision": False},
        ],
    }

    with api._motor_command_gate:
        worker = threading.Thread(target=lambda: ApiState._recycle_bus_if_needed(api, payload))
        worker.start()
        worker.join(0.05)
        assert worker.is_alive() and drops == []
    join(worker)

    assert not worker.is_alive()
    assert drops == [("drop", True)]  # a recycle never waits for drive acknowledgements over the bus it is replacing
    assert api._can_failure_streak == 0
