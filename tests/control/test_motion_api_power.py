"""Tests for power control, GPIO mutation, motor diagnostics, and power observation."""

from __future__ import annotations

import threading
from contextlib import nullcontext
from types import SimpleNamespace

import pytest
from control.motion_api_support import FakeCanSession, _capture_both_position_references, bare_api
from control_runtime import state_constants, state_power
from control_runtime.state_helpers import _next_due_position_speed_axis
from gimbal_control_api import ApiState
from gimbalctl.hardware.gpio import GpioState
from waiting import join, wait_until


def test_stationary_capture_reservation_serializes_against_gpio_power_mutation() -> None:
    api = bare_api()
    attempted = threading.Event()
    results = []
    worker = threading.Thread(target=lambda: (
        attempted.set(),
        results.append(api.set_motor_power(False, manual_confirmation=True)),
    ))
    with api._motor_command_gate:
        worker.start()
        wait_until(attempted.is_set)
        api._stationary_encoder_capture_reserved = True
    join(worker)

    assert not worker.is_alive()
    assert results[0]["status"] == "capture_owns_can"
    assert api.motor_power.read().logical_on is True


def test_manual_power_off_releases_command_gate_while_phase1_cleanup_runs() -> None:
    api = bare_api()
    power = {"on": True}
    api.motor_power = SimpleNamespace(
        read=lambda: SimpleNamespace(logical_on=power["on"])
    )
    api._motor_power_service = api._build_motor_power_service()
    cleanup_acquired_gate = threading.Event()
    calls = []

    class StudyService:
        def prepare_power_off(self, *, timeout_seconds):
            calls.append(("prepare", timeout_seconds, api._power_off_in_progress))

            def cleanup_needs_can_gate():
                with api._motor_command_gate:
                    cleanup_acquired_gate.set()

            worker = threading.Thread(target=cleanup_needs_can_gate)
            worker.start()
            join(worker)
            assert not worker.is_alive(), "power-off waited while holding CAN command gate"
            return {"session_id": "phase1-rate-test", "session": {"worker_running": False}}

        def confirm_power_cut(self, session_id, *, timeout_seconds, pre_cut_can_results=None):
            calls.append(("confirm", session_id, power["on"], pre_cut_can_results))
            return {"status": "resolved", "lease_retained": False}

    api.phase1_study_service = StudyService()

    def set_power_unlocked(enabled, *, manual_confirmation=False):
        assert api._motor_command_gate._is_owned()
        power["on"] = enabled
        return {"status": "ok", "enabled": enabled}

    api._motor_power_service._set_power_unlocked = set_power_unlocked
    result = api.set_motor_power(False, manual_confirmation=True)

    assert result["status"] == "ok"
    assert result["phase1_study_power_cut_resolution"]["lease_retained"] is False
    assert cleanup_acquired_gate.is_set()
    assert calls == [
        ("prepare", 35.0, True),
        ("confirm", "phase1-rate-test", False, None),
    ]
    assert api._power_off_in_progress is False


def test_manual_power_off_cuts_gpio_when_can_io_lock_is_stuck(monkeypatch) -> None:
    api = bare_api()
    gpio = {"on": True}
    api.motor_power = SimpleNamespace(
        read=lambda: SimpleNamespace(logical_on=gpio["on"]),
        set=lambda enabled: (
            gpio.__setitem__("on", enabled)
            or GpioState(pin=17, physical_level=int(enabled), logical_on=enabled, raw="fake")
        ),
    )
    api.io_lock = threading.Lock()
    api._clear_speed_leases = lambda **_kwargs: None
    api._publish_motor_power_observation = lambda _gpio: None
    api.motion_runtime = SimpleNamespace(deactivate_all=lambda **_kwargs: None, take_path_ends=lambda: [])
    api._motor_power_service = api._build_motor_power_service()
    api.io_lock.acquire()
    monkeypatch.setattr(state_constants, "POWER_CUT_IO_LOCK_TIMEOUT", 0.01)
    try:
        result = api._motor_power_service._set_power_unlocked(False, manual_confirmation=True)
    finally:
        api.io_lock.release()

    assert gpio["on"] is False
    assert result["enabled"] is False
    assert result["can_before_manual_power_cut"] == [
        {
            "node_id": 1,
            "status": "can_io_lock_timeout_hardware_cut_continues",
            "stop_command": "not_sent",
            "stop_readback_rpm": None,
            "disable_ack_statuses": None,
        },
        {
            "node_id": 2,
            "status": "can_io_lock_timeout_hardware_cut_continues",
            "stop_command": "not_sent",
            "stop_readback_rpm": None,
            "disable_ack_statuses": None,
        },
    ]


def test_position_speed_feedback_due_axis_selection_is_round_robin() -> None:
    assert _next_due_position_speed_axis([1, 2], None) == 1
    assert _next_due_position_speed_axis([1, 2], 1) == 2
    assert _next_due_position_speed_axis([1, 2], 2) == 1
    assert _next_due_position_speed_axis([2], 1) == 2
    assert _next_due_position_speed_axis([], 1) is None


def test_motor_subdivision_diagnostic_uses_api_bus_and_requires_relaxed_drive() -> None:
    api = bare_api()
    api.io_lock = threading.Lock()
    api._active_speed_nodes = lambda: []
    api._experiment_session_id = None
    api._control_priority = threading.Event()
    calls: list[str] = []

    class FakeBus:
        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            calls.append(f"enable:{node_id}")
            return False

        def read_speed(self, node_id: int, *, timeout: float, collect_window: float) -> SimpleNamespace:
            calls.append(f"speed:{node_id}")
            return SimpleNamespace(rpm=0)

        def read_subdivision(self, node_id: int, *, timeout: float) -> int:
            calls.append(f"subdivision:{node_id}")
            return 12

    api.bus_session = lambda: nullcontext(FakeBus())

    result = api.read_motor_subdivision(2)

    assert result["status"] == "ok"
    assert result["motor_subdivision"] == 12
    assert result["can_enabled"] is False
    assert result["speed_rpm"] == 0
    assert calls == ["enable:2", "speed:2", "subdivision:2"]


def test_position_reference_captures_motor_subdivision_for_f5_scaling() -> None:
    api = bare_api()
    api.io_lock = threading.Lock()
    api._control_priority = threading.Event()
    api._experiment_session_id = None

    class FakeBus:
        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            return True

        def read_encoder(self, node_id: int, *, timeout: float) -> SimpleNamespace:
            return SimpleNamespace(axis=0)

        def read_speed(self, node_id: int, *, timeout: float) -> SimpleNamespace:
            return SimpleNamespace(rpm=0)

        def read_subdivision(self, node_id: int, *, timeout: float) -> int:
            return 12

    api.bus_session = lambda: nullcontext(FakeBus())

    result = api.capture_position_reference(2)

    assert result["status"] == "ok"
    assert result["motion"]["motor_subdivision"] == 12
    assert result["motion"]["f5_speed_limit_rpm"] == 7
    assert result["motion"]["f5_speed_command_scale"] == 0.97
    assert result["motion"]["f5_effective_speed_limit_degrees_per_second"] == 14.0


def test_motion_power_guard_uses_fresh_cache_and_fails_closed_when_stale() -> None:
    api = object.__new__(ApiState)
    api._can_session = FakeCanSession()
    api._motor_power_observation_lock = threading.Lock()
    api._motor_power_observation = GpioState(
        pin=17,
        physical_level=1,
        logical_on=True,
        raw="GPIO17 high",
    )
    api._motor_power_observed_at = 10.0
    api._motor_power_observation_error = None

    class _UnexpectedGpioRead:
        @staticmethod
        def read() -> None:
            raise AssertionError("motion loop must not spawn a GPIO read subprocess")

    api.motor_power = _UnexpectedGpioRead()
    assert api._motion_motor_power_state(now=10.05) == (True, None)
    assert api._motion_motor_power_state(now=10.2) == (
        None,
        "GPIO17 power observation is stale",
    )

    api._publish_motor_power_observation(
        GpioState(pin=17, physical_level=0, logical_on=False, raw="GPIO17 low"),
        observed_at=10.2,
    )
    api._publish_motor_power_observation(
        GpioState(pin=17, physical_level=1, logical_on=True, raw="GPIO17 high"),
        observed_at=10.19,
    )
    assert api._motion_motor_power_state(now=10.21) == (False, None)

    api._publish_motor_power_observation(
        None,
        error="GpioError: pinctrl failed",
        observed_at=10.22,
    )
    assert api._motion_motor_power_state(now=10.23) == (
        None,
        "GpioError: pinctrl failed",
    )


def test_motor_power_observation_time_starts_after_gpio_read(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    api = object.__new__(ApiState)
    api._motor_power_observation_lock = threading.Lock()
    api._motor_power_observation = None
    api._motor_power_observed_at = 0.0
    api._motor_power_observation_error = None

    class _Clock:
        now = 10.0

        @classmethod
        def monotonic(cls) -> float:
            return cls.now

    class _StopAfterOneRead:
        waits = 0

        def wait(self, _timeout: float) -> bool:
            self.waits += 1
            return self.waits > 1

    class _SlowGpio:
        @staticmethod
        def read() -> GpioState:
            _Clock.now += 0.2
            return GpioState(pin=17, physical_level=1, logical_on=True, raw="GPIO17 high")

    monkeypatch.setattr(state_power, "time", _Clock)
    api._motor_power_stop = _StopAfterOneRead()
    api.motor_power = _SlowGpio()

    api._motor_power_observation_loop()

    assert api._motor_power_observed_at == 10.2
    assert api._motion_motor_power_state(now=10.2) == (True, None)


@pytest.mark.parametrize(("faulted", "expected"), [(True, "fault"), (False, "power_off")])
def test_manual_power_off_does_not_turn_an_unfinished_path_into_a_complete_one(faulted: bool, expected: str) -> None:
    api = bare_api()
    gpio = {"on": True}
    api.motor_power = SimpleNamespace(
        read=lambda: SimpleNamespace(logical_on=gpio["on"]),
        set=lambda enabled: (
            gpio.__setitem__("on", enabled)
            or GpioState(pin=17, physical_level=int(enabled), logical_on=enabled, raw="fake")
        ),
    )
    api._publish_motor_power_observation = lambda _gpio: None
    api._clear_motion_sample_window = lambda: None
    api._best_effort_power_cut_can_cleanup = lambda: ([], None)
    api._motor_power_service = api._build_motor_power_service()
    _capture_both_position_references(api)
    path_id = api.set_planned_waypoints([{1: 10.0, 2: 5.0}])["path"]["path_id"]
    if faulted:
        api.motion_runtime.fail(1, "drive did not answer")

    assert api.set_motor_power(False, manual_confirmation=True)["status"] == "ok"

    assert gpio["on"] is False
    path = api.motion_path_status_snapshot()["path"]
    assert (path["path_id"], path["state"]) == (path_id, expected)
