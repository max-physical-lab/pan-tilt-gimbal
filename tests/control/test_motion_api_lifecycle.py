"""Tests for API lifecycle management, session closing, owner reaper, and shutdown coordination."""

from __future__ import annotations

import threading
import types
import time
from types import SimpleNamespace

import gimbal_control_api as control_api_module
from control_runtime import state_constants
from gimbal_control_api import ApiState
from gimbalctl.encoder.feedback_models import AutoReturnCleanupError
from waiting import join, wait_until


def test_api_close_cancels_capture_before_dropping_owner_and_retains_owner_if_worker_lives() -> None:
    api = object.__new__(ApiState)
    calls = []
    workers_running = threading.Event()
    workers_running.set()
    bus_dropped = threading.Event()
    finalize_started = threading.Event()
    finalize_release = threading.Event()
    api._shutdown_workers_stopped = False
    class CaptureService:
        def start(self, **_kwargs):
            return self.status()

        def request_cancel_for_control_stop(self):
            calls.append(("request_cancel", {}))

        def request_cancel_for_shutdown(self):
            calls.append(("request_cancel", {}))

        def status(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "cancelled",
                "evidence": {
                    "workers_running": workers_running.is_set(),
                    "poll_worker_running": False,
                },
                "finalization": {"sealed": not workers_running.is_set()},
        })

        def cancel(self):
            calls.append(("cancel", True))
            finalize_started.set()
            wait_until(finalize_release.is_set)
            workers_running.clear()
            return SimpleNamespace(as_dict=lambda: {
                "state": "cancelled",
                "evidence": {"workers_running": False, "poll_worker_running": False},
                "finalization": {"sealed": True},
            })

    api.stationary_encoder_capture = CaptureService()
    api.auto_return_encoder_capture = SimpleNamespace(
        status=lambda: SimpleNamespace(as_dict=lambda: {"state": "idle", "evidence": None})
    )
    api.experiment_runtime = SimpleNamespace(close=lambda **_kwargs: None)
    api.motion_runtime = SimpleNamespace(has_active_motion=lambda *_args: False, take_path_ends=lambda: [])
    api.speed_lease_registry = control_api_module.SpeedLeaseRegistry((1, 2), lease_seconds=1.5)
    api._record_event = lambda name, **kwargs: calls.append((name, kwargs))
    api._motor_command_gate = threading.RLock()
    api._position_setpoint_gate = threading.RLock()
    api._can_owner_close_lock = threading.Lock()
    api._can_owner_close_requested = False
    api._can_owner_close_complete = False
    api._can_owner_close_attempted = False
    api._can_owner_close_reaper = None
    api._shutdown_started_at = time.monotonic()
    api.encoder_capture_coordinator = control_api_module.EncoderCaptureCoordinator(
        control_api_module.EncoderCaptureCoordinatorPorts(
            motor_command_gate=api._motor_command_gate,
            polling_capture=lambda: api.stationary_encoder_capture,
            auto_return_capture=lambda: api.auto_return_encoder_capture,
            record_event=lambda *args, **kwargs: api._record_event(*args, **kwargs),
        )
    )
    api.encoder_capture_coordinator.start_polling()
    for name in (
        "_safety_stop", "_motor_power_stop", "_motion_control_stop",
        "_status_stop", "_health_stop", "_status_wakeup",
    ):
        setattr(api, name, threading.Event())
    for name in (
        "_safety_thread", "_motor_power_thread", "_motion_control_thread",
        "_status_thread", "_health_thread",
    ):
        setattr(api, name, SimpleNamespace(join=lambda **_kwargs: None))
    api._speed_trace = SimpleNamespace(
        request_stop=lambda: None,
        join=lambda *_args, **_kwargs: None,
        clear_sample_window=lambda *_args, **_kwargs: None,
    )
    api.io_lock = threading.Lock()
    api._drop_bus = lambda: (calls.append(("drop_bus", {})), bus_dropped.set())

    api.close()

    assert calls[0] == ("request_cancel", {})
    wait_until(finalize_started.is_set)
    assert calls[-1][0] == "stationary_capture_shutdown_owner_close_deferred"
    assert not any(name == "drop_bus" for name, _ in calls)
    reaper = api._can_owner_close_reaper
    assert reaper is not None and reaper.is_alive()
    finalize_release.set()
    wait_until(bus_dropped.is_set)
    finalizer = api._stationary_capture_finalize_thread
    assert finalizer is not None
    join(finalizer)
    assert not finalizer.is_alive()
    join(reaper)
    assert not reaper.is_alive()
    assert [name for name, _ in calls].count("drop_bus") == 1

    api.close()
    assert [name for name, _ in calls].count("drop_bus") == 1


def test_stationary_capture_owner_reaper_retries_auto_return_ack_and_closes_once() -> None:
    api = object.__new__(ApiState)
    events = []
    attempts = []
    api._shutdown_started_at = time.monotonic()
    api._shutdown_workers_stopped = True
    api._can_owner_close_lock = threading.Lock()
    api._can_owner_close_requested = True
    api._can_owner_close_complete = False
    api._can_owner_close_attempted = False
    api.stationary_encoder_capture = SimpleNamespace(
        status=lambda: SimpleNamespace(as_dict=lambda: {
            "evidence": {"workers_running": False, "poll_worker_running": False},
        })
    )
    api.io_lock = threading.Lock()
    api._record_event = lambda name, **kwargs: events.append((name, kwargs))

    def drop_bus():
        attempts.append("drop")
        if len(attempts) == 1:
            raise AutoReturnCleanupError("transient disable ACK timeout")

    api._drop_bus = drop_bus
    ApiState._reap_can_owner_after_capture(api)

    assert attempts == ["drop", "drop"]
    assert api._can_owner_close_complete is True
    assert not any("owner_close_failed" in name for name, _ in events)


def test_sync_shutdown_retries_auto_return_ack_through_existing_close_policy(monkeypatch) -> None:
    api = object.__new__(ApiState)
    attempts = []
    api._shutdown_started_at = time.monotonic()
    api._shutdown_workers_stopped = True
    api._can_owner_close_lock = threading.Lock()
    api._can_owner_close_requested = False
    api._can_owner_close_complete = False
    api._can_owner_close_attempted = False
    api.stationary_encoder_capture = SimpleNamespace(
        status=lambda: SimpleNamespace(as_dict=lambda: {
            "evidence": {"workers_running": False, "poll_worker_running": False},
        })
    )
    api.io_lock = threading.Lock()
    api._record_event = lambda *_args, **_kwargs: None

    def drop_bus():
        attempts.append("drop")
        if len(attempts) == 1:
            raise AutoReturnCleanupError("initial disable ACK timed out")

    api._drop_bus = drop_bus
    api.close = lambda: ApiState._request_orderly_can_owner_close(api)
    monkeypatch.setattr(control_api_module.time, "sleep", lambda _seconds: None)

    control_api_module._close_state_with_auto_return_retry(
        api, timeout=2.5, retry_interval=0.0
    )

    assert attempts == ["drop", "drop"]
    assert api._can_owner_close_complete is True


def test_stationary_capture_owner_reaper_does_not_drop_bus_before_shutdown_workers_stop() -> None:
    api = object.__new__(ApiState)
    calls = []
    api._shutdown_started_at = time.monotonic()
    api._shutdown_workers_stopped = False
    api._can_owner_close_lock = threading.Lock()
    api._can_owner_close_requested = True
    api._can_owner_close_complete = False
    api._can_owner_close_attempted = False
    api.stationary_encoder_capture = SimpleNamespace(
        status=lambda: SimpleNamespace(as_dict=lambda: {
            "evidence": {"workers_running": False, "poll_worker_running": False},
        })
    )
    api.io_lock = threading.Lock()
    api._drop_bus = lambda: calls.append("drop")
    api._record_event = lambda *_args, **_kwargs: None

    ApiState._reap_can_owner_after_capture(api)

    assert calls == []
    assert api._can_owner_close_attempted is False


def test_can_recycle_is_fenced_with_admission_and_deferred_during_workflow() -> None:
    api = object.__new__(ApiState)
    events = []
    drops = []
    api._motor_command_gate = threading.RLock()
    api._experiment_lock = threading.RLock()
    api._experiment_session_id = None
    api._experiment_motion_mode = None
    api._transport_lock = threading.Lock()
    api._can_failure_streak = state_constants.CAN_RECOVERY_FAILURES
    api._can_transport_state = "degraded"
    api.io_lock = threading.Lock()
    api._record_event = lambda name, **kwargs: events.append((name, kwargs))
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
        # Admission publishes its lease under this same gate. Recovery must
        # observe that lease after admission and defer owner replacement.
        with api._experiment_lock:
            api._experiment_session_id = "phase1-test-session"
            api._experiment_motion_mode = "phase1_study"
    join(worker)

    assert not worker.is_alive()
    assert drops == []
    assert events[-1][0] == "can_bus_recycle_deferred"
    assert api._can_failure_streak == state_constants.CAN_RECOVERY_FAILURES

    with api._motor_command_gate, api._experiment_lock:
        api._experiment_session_id = None
        api._experiment_motion_mode = None
    ApiState._recycle_bus_if_needed(api, payload)

    assert drops == [("drop", True)]  # a recycle never waits for drive acknowledgements over the bus it is replacing
    assert api._can_failure_streak == 0


def test_stationary_capture_owner_reaper_does_not_retry_non_ack_close_errors() -> None:
    api = object.__new__(ApiState)
    events = []
    attempts = []
    api._shutdown_started_at = time.monotonic()
    api._shutdown_workers_stopped = True
    api._can_owner_close_lock = threading.Lock()
    api._can_owner_close_requested = True
    api._can_owner_close_complete = False
    api._can_owner_close_attempted = False
    api.stationary_encoder_capture = SimpleNamespace(
        status=lambda: SimpleNamespace(as_dict=lambda: {
            "evidence": {"workers_running": False, "poll_worker_running": False},
        })
    )
    api.io_lock = threading.Lock()
    api._record_event = lambda name, **kwargs: events.append((name, kwargs))

    def drop_bus():
        attempts.append("drop")
        raise OSError("serial device disappeared")

    api._drop_bus = drop_bus
    api._reap_can_owner_after_capture()

    assert attempts == ["drop"]
    assert api._can_owner_close_complete is False
    assert any(name == "stationary_capture_shutdown_owner_close_failed" for name, _ in events)
