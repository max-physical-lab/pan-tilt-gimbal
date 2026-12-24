"""Tests for auto-return preflight validation and stationary capture initialization."""

from __future__ import annotations

import threading
from http import HTTPStatus
from types import SimpleNamespace

import pytest
from control.motion_api_support import _preflight_api_with_fake_owner, bare_api
from control_runtime.state_helpers import _parse_motion_waypoints
from waiting import join, wait_until


def test_motion_waypoint_payload_requires_finite_pan_and_tilt_pairs() -> None:
    assert _parse_motion_waypoints(
        [{"pan_degrees": -10, "tilt_degrees": 45}, {"pan_degrees": 0.5, "tilt_degrees": -1.25}]
    ) == [{1: -10.0, 2: 45.0}, {1: 0.5, 2: -1.25}]

    for invalid in (
        None,
        [],
        [True],
        [{"pan_degrees": True, "tilt_degrees": 1}],
        [{"pan_degrees": 1, "tilt_degrees": float("nan")}],
        [{"pan_degrees": 10**10000, "tilt_degrees": 1}],
        [{"pan_degrees": 1, "tilt_degrees": 2, "speed": 20}],
    ):
        with pytest.raises(ValueError):
            _parse_motion_waypoints(invalid)
    with pytest.raises(ValueError, match="1 to 64"):
        _parse_motion_waypoints(
            [{"pan_degrees": index, "tilt_degrees": index} for index in range(65)]
        )


def test_auto_return_preflight_captures_timed_source_readbacks_for_both_axes() -> None:
    class FakeBus:
        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            return False

        def read_speed(self, node_id: int, *, timeout: float, collect_window: float):
            return SimpleNamespace(rpm=0)

    api = _preflight_api_with_fake_owner(FakeBus())
    result = api._stationary_encoder_capture_preflight()

    assert result["ready"] is True
    assert result["reason_code"] is None
    assert result["motor_commands_sent"] is False
    assert set(result["axes"]) == {"1", "2"}
    for axis in result["axes"].values():
        assert axis["can_enabled"] is False
        assert axis["speed_rpm"] == 0
        assert axis["auto_return"] == {"state": "disabled", "uncertain": False, "period_ms": None}
        assert [read["field"] for read in axis["readbacks"]] == [
            "can_enabled",
            "speed_rpm",
            "auto_return_status",
        ]
        for read in axis["readbacks"]:
            assert read["source"]
            assert read["started_at_utc"] and read["finished_at_utc"]
            assert read["finished_monotonic_ns"] >= read["started_monotonic_ns"]


def test_auto_return_preflight_preserves_partial_axis_reads_after_can_error() -> None:
    calls: list[tuple[str, int]] = []

    class FakeBus:
        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            calls.append(("enable", node_id))
            if node_id == 1:
                raise TimeoutError("enable response timeout")
            return False

        def read_speed(self, node_id: int, *, timeout: float, collect_window: float):
            calls.append(("speed", node_id))
            return SimpleNamespace(rpm=0)

    api = _preflight_api_with_fake_owner(FakeBus())
    result = api._stationary_encoder_capture_preflight()

    assert result["ready"] is False
    assert result["reason"] == "axis_1_status_read_failed"
    assert result["reason_code"] == "axis_status_read_failed"
    assert calls == [("enable", 1), ("speed", 1), ("enable", 2), ("speed", 2)]
    first_axis = result["axes"]["1"]
    assert first_axis["can_enabled"] is None
    assert first_axis["speed_rpm"] == 0
    failed_read = first_axis["readbacks"][0]
    assert failed_read["value"] is None
    assert failed_read["source"] == "bus_session.read_enable"
    assert failed_read["error"] == "TimeoutError: enable response timeout"
    assert result["axes"]["2"]["can_enabled"] is False
    assert result["axes"]["2"]["speed_rpm"] == 0
    assert result["auto_return"] == {"1": "disabled", "2": "disabled"}


@pytest.mark.parametrize(
    ("metrics", "expected_code", "blocked_axis"),
    [
        (
            {1: SimpleNamespace(auto_return_state="disabled", auto_return_uncertain=False, auto_return_period_ms=None)},
            "auto_return_status_axis_unavailable",
            "2",
        ),
        (
            {
                1: SimpleNamespace(auto_return_state=None, auto_return_uncertain=None, auto_return_period_ms=None),
                2: SimpleNamespace(auto_return_state="disabled", auto_return_uncertain=False, auto_return_period_ms=None),
            },
            "auto_return_status_unknown",
            "1",
        ),
    ],
)
def test_auto_return_preflight_marks_missing_or_unknown_metrics(
    metrics, expected_code: str, blocked_axis: str
) -> None:
    class FakeBus:
        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            return False

        def read_speed(self, node_id: int, *, timeout: float, collect_window: float):
            return SimpleNamespace(rpm=0)

    api = _preflight_api_with_fake_owner(FakeBus())
    api.current_can_owner().encoder_feedback.metrics = lambda: SimpleNamespace(axes=metrics)

    result = api._stationary_encoder_capture_preflight()

    assert result["ready"] is False
    assert result["reason_code"] == expected_code
    row = result["axes"][blocked_axis]["readbacks"][-1]
    assert row["field"] == "auto_return_status"
    assert row["source"] == "owner.encoder_feedback.metrics"
    assert row["error"] is not None
    assert row["value"]["state"] is None


@pytest.mark.parametrize(
    ("gate", "expected"),
    [
        ("power", "motor_power_gpio17_is_off"),
        ("motion", "planned_motion_or_reference_is_active"),
        ("speed", "speed_control_lease_is_active"),
        ("experiment", "another_experiment_owns_can"),
        ("channel", "can_control_channel_busy"),
        ("owner", "existing_can_owner_not_running"),
    ],
)
def test_auto_return_preflight_gate_refusals_have_stable_reason_codes(gate, expected) -> None:
    class FakeBus:
        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            return False

        def read_speed(self, node_id: int, *, timeout: float, collect_window: float):
            return SimpleNamespace(rpm=0)

    api = _preflight_api_with_fake_owner(FakeBus())
    if gate == "power":
        api.motor_power = SimpleNamespace(read=lambda: SimpleNamespace(logical_on=False))
    elif gate == "motion":
        api.motion_runtime.has_active_motion = lambda: True
    elif gate == "speed":
        api._active_speed_nodes = lambda: [1]
    elif gate == "experiment":
        api._experiment_session_id = "other-session"
    elif gate == "channel":
        api.io_lock.acquire()
    elif gate == "owner":
        api.current_can_owner().running = False

    try:
        result = api._stationary_encoder_capture_preflight()
    finally:
        if gate == "channel":
            api.io_lock.release()
    assert result["ready"] is False
    assert result["reason"] == expected
    assert result["reason_code"] == expected
    assert result["observation_finished_monotonic_ns"] >= result["observation_started_monotonic_ns"]


def test_preflight_failure_releases_api_stationary_capture_reservation() -> None:
    api = bare_api()

    class FailingCaptureService:
        def start(self, *, poll_interval_ms: int = 50):
            del poll_interval_ms
            raise RuntimeError("axis_1_must_be_disabled_and_stopped")

        def status(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "failed",
                "evidence": None,
                "finalization": None,
            })

    api.stationary_encoder_capture = FailingCaptureService()
    with pytest.raises(RuntimeError, match="axis_1_must_be_disabled_and_stopped"):
        api.start_stationary_encoder_capture()
    assert api._stationary_encoder_capture_reserved is False


def test_stationary_encoder_capture_reserves_commands_and_emergency_stop_invalidates_first() -> None:
    api = bare_api()
    api._stationary_encoder_capture_reserved = True
    calls = []
    finalize_started = threading.Event()
    finalize_release = threading.Event()
    class CaptureService:
        def request_cancel_for_control_stop(self):
            calls.append(("invalidate_request", None))
            return SimpleNamespace(state="finalizing")

        def cancel(self):
            assert not api._motor_command_gate._is_owned()
            calls.append(("finalize", {"cancel": True, "emergency_stop": False}))
            finalize_started.set()
            wait_until(finalize_release.is_set)
            return SimpleNamespace(as_dict=lambda: {
                "state": "cancelled",
                "evidence": {"workers_running": False, "poll_worker_running": False},
                "finalization": {"sealed": True, "complete": False},
            })

        def status(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "finalizing",
                "evidence": {"workers_running": True, "poll_worker_running": True},
            })

    api.stationary_encoder_capture = CaptureService()

    status, rejected = api.dispatch_motor_command(
        "/api/motor/enable", 1, lambda: calls.append(("enable", {})) or {"status": "ok"}
    )
    assert status == HTTPStatus.CONFLICT
    assert rejected["status"] == "error"
    assert calls == []
    power_result = api.set_motor_power(False, manual_confirmation=True)
    assert power_result["status"] == "capture_owns_can"
    assert power_result["enabled"] is True
    assert calls == []

    status, stopped = api.dispatch_motor_command(
        "/api/motor/stop", 1, lambda: calls.append(("stop", {})) or {"status": "stopped"}
    )
    assert status == HTTPStatus.OK
    assert stopped["status"] == "stopped"
    assert calls[:2] == [("invalidate_request", None), ("stop", {})]
    wait_until(finalize_started.is_set)
    assert calls[0][0] == "invalidate_request"
    assert calls[1] == ("stop", {})
    assert not finalize_release.is_set()
    finalize_release.set()
    assert api._stationary_capture_finalize_thread is not None
    join(api._stationary_capture_finalize_thread)
    assert not api._stationary_capture_finalize_thread.is_alive()
    assert calls[-1] == ("finalize", {"cancel": True, "emergency_stop": False})


def test_api_state_experiment_guard_reads_capture_reservation_under_command_gate() -> None:
    api = bare_api()
    api._stationary_encoder_capture_reserved = True
    conflict = api.stationary_capture_experiment_conflict()
    assert conflict is not None
    assert "stationary Encoder capture owns CAN polling" in conflict["message"]
