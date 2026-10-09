from __future__ import annotations

import threading
import sys
import json
import math
import os
import queue
import signal
import time
import uuid
from contextlib import contextmanager, nullcontext
from http import HTTPStatus
from http.client import HTTPConnection
from types import SimpleNamespace
from pathlib import Path
from http.server import ThreadingHTTPServer
from threading import Thread
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

sys.path.insert(0, str(Path(__file__).parents[2] / "tools"))

from gimbalctl.can.frames import CanFrame
from gimbalctl.can.f5_pacer_constants import F5_PACER_PLAN_AHEAD_SECONDS, STATUS_FENCED, STATUS_SENT
from gimbalctl.can.f5_pacer_protocol import F5PacerError, FrameReceipt, StreamFrame
from gimbalctl.can.tx_scheduler import PositionWriteReceipt
from gimbalctl.hardware.gpio import GpioState
from gimbalctl.encoder.feedback_models import AutoReturnCleanupError
from gimbalctl.service.mutation_idempotency import MutationIdempotencyGate
import gimbal_control_api as control_api_module
from control_runtime.state_helpers import _next_due_position_speed_axis, _parse_motion_waypoints
from gimbal_control_api import ApiState, Handler
from gimbalctl.motion.coordinated_planner import CoordinatedWaypointPlanner
from gimbalctl.motion.value_types import AxisLimits
from gimbalctl.motion.runtime import PlannedMotionRuntime
from control_runtime import state_constants
from control_runtime import state_diagnostics
from control_runtime import state_helpers
from control_runtime import state_motion_loop
from control_runtime import state_power


TEST_CONTROL_OWNER_ID = "0123456789abcdef0123456789abcdef"


class FakeCanSession:
    def __init__(self, owner=None, bus=None) -> None:
        self.owner = owner
        self.bus = bus

    def current_owner(self):
        return self.owner

    def current_bus(self):
        return self.bus

    def current_pacer(self):
        return None

    def ensure_pacer(self):
        return None

    def session(self):
        return nullcontext(self.bus)

    def drop(self):
        self.owner = None
        self.bus = None


def _mutation_headers(owner_id: str = TEST_CONTROL_OWNER_ID) -> dict[str, str]:
    timestamp_ms = time.time_ns() // 1_000_000
    digits = "0123456789abcdefghijklmnopqrstuvwxyz"
    encoded = ""
    while timestamp_ms:
        timestamp_ms, remainder = divmod(timestamp_ms, 36)
        encoded = digits[remainder] + encoded
    return {
        "Content-Type": "application/json",
        "Idempotency-Key": f"{owner_id}.{encoded}.{uuid.uuid4().hex}",
    }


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


def _preflight_api_with_fake_owner(bus):
    api = bare_api()
    api.io_lock = threading.Lock()
    api._active_speed_nodes = lambda: []
    metrics = SimpleNamespace(
        axes={
            axis: SimpleNamespace(
                auto_return_state="disabled",
                auto_return_uncertain=False,
                auto_return_period_ms=None,
            )
            for axis in (1, 2)
        }
    )
    feedback = SimpleNamespace(axis_to_node={1: 1, 2: 2}, metrics=lambda: metrics)
    api._can_session.owner = SimpleNamespace(running=True, encoder_feedback=feedback)
    api.bus_session = lambda: nullcontext(bus)
    return api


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


def bare_api() -> ApiState:
    api = object.__new__(ApiState)
    api._motor_command_gate = threading.RLock()
    api._position_setpoint_gate = threading.RLock()
    api._experiment_lock = threading.RLock()
    api._power_off_in_progress = False
    api._experiment_session_id = None
    api._experiment_motion_mode = None
    idle_capture = SimpleNamespace(
        status=lambda: SimpleNamespace(as_dict=lambda: {
            "state": "idle",
            "evidence": None,
            "finalization": None,
            "disable_acknowledged": {},
        })
    )
    api.stationary_encoder_capture = idle_capture
    api.auto_return_encoder_capture = idle_capture
    api.encoder_capture_coordinator = control_api_module.EncoderCaptureCoordinator(
        control_api_module.EncoderCaptureCoordinatorPorts(
            motor_command_gate=api._motor_command_gate,
            polling_capture=lambda: api.stationary_encoder_capture,
            auto_return_capture=lambda: api.auto_return_encoder_capture,
            record_event=lambda *args, **kwargs: api._record_event(*args, **kwargs),
        )
    )
    api._can_session = FakeCanSession()
    api._can_enabled_lock = threading.Lock()
    api._can_enabled_cache = {1: True, 2: True}
    api.speed_lease_registry = control_api_module.SpeedLeaseRegistry(
        state_constants.AXES,
        lease_seconds=state_constants.SPEED_LEASE_SECONDS,
    )
    api.motion_runtime = PlannedMotionRuntime()
    api._f5_stream = control_api_module.PacedF5Stream(api.motion_runtime, api._position_setpoint_gate)
    api._position_command_writer = control_api_module.PositionCommandWriter(
        is_current=lambda setpoint: api.motion_runtime.is_current(setpoint),
        send_position=lambda bus, setpoint, timeout: api._send_position_setpoint(
            bus,
            node_id=setpoint.node_id,
            target_counts=setpoint.target_coordinate_counts,
            speed_rpm=setpoint.speed_limit_rpm,
            acceleration=setpoint.acceleration,
            write_timeout=timeout,
        ),
        record_attempt=lambda setpoint, attempt: api.motion_runtime.record_write_attempt(
            setpoint,
            attempt=attempt,
        ),
        monotonic_ns=lambda: control_api_module.time.monotonic_ns(),
    )
    api._t_ref_path_diagnostics = None
    api.motor_power = SimpleNamespace(read=lambda: SimpleNamespace(logical_on=True))
    api.io_lock = threading.Lock()
    api.bus_session = lambda: nullcontext()
    api.speed_claims = []
    api.speed_leases = []
    api._claim_speed = lambda node_id: api.speed_claims.append(node_id)
    api._set_speed_lease = lambda node_id, value: api.speed_leases.append((node_id, value))
    api._record_event = lambda *args, **kwargs: None
    api.request_status_refresh = lambda: None
    api.position_control_service = api._build_position_control_service()
    api._motor_power_service = api._build_motor_power_service()
    api._speed_trace = api._build_speed_motion_trace()
    return api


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


def test_position_feedback_cycle_uses_single_api_owner_and_source_timestamps() -> None:
    api = bare_api()
    api.runtime_identity = {"process_instance_id": "owner-unique-id"}
    now = time.monotonic()

    class TimedBus:
        calls = []

        def read_encoder(self, node_id, **kwargs):
            self.calls.append(("0x31", node_id, kwargs))
            return SimpleNamespace(
                axis=321,
                request_attempts=1,
                raw_frame=CanFrame(
                    node_id,
                    b"\x31",
                    received_at_monotonic=now + 0.002,
                    request_started_at_monotonic=now,
                ),
            )

        def read_speed(self, node_id, **kwargs):
            self.calls.append(("0x32", node_id, kwargs))
            return SimpleNamespace(
                rpm=0,
                raw_frame=CanFrame(
                    node_id,
                    b"\x32",
                    received_at_monotonic=now + 0.004,
                    request_started_at_monotonic=now + 0.002,
                ),
            )

    bus = TimedBus()
    coordinate, speed, cycle = state_motion_loop.capture_motion_feedback_cycle(
        api.motion_runtime,
        bus,
        1,
        owner_instance_id="owner-unique-id",
        timeout_seconds=0.5,
    )

    assert [item[0] for item in bus.calls] == ["0x31", "0x32"]
    assert coordinate.axis == 321 and speed.rpm == 0
    assert cycle.status.value == "complete"
    assert cycle.read_cycle_id == 1
    assert cycle.owner_instance_id == "owner-unique-id"
    assert cycle.encoder_received_monotonic_ns == round((now + 0.002) * 1e9)
    assert cycle.speed_received_monotonic_ns == round((now + 0.004) * 1e9)


def test_position_feedback_cycle_keeps_partial_encoder_when_speed_fails() -> None:
    api = bare_api()
    api.runtime_identity = {"process_instance_id": "owner-unique-id"}
    now = time.monotonic()

    class SpeedFailureBus:
        def read_encoder(self, node_id, **kwargs):
            return SimpleNamespace(
                axis=987,
                raw_frame=CanFrame(
                    node_id,
                    b"\x31",
                    received_at_monotonic=now + 0.001,
                    request_started_at_monotonic=now,
                ),
            )

        def read_speed(self, node_id, **kwargs):
            raise state_motion_loop.CanTimeout("speed response missing")

    with pytest.raises(state_motion_loop.CanTimeout, match="speed response missing"):
        state_motion_loop.capture_motion_feedback_cycle(
            api.motion_runtime,
            SpeedFailureBus(),
            2,
            owner_instance_id="owner-unique-id",
            timeout_seconds=0.5,
        )

    cycles = api.motion_runtime.feedback_cycle_snapshot(2)["cycles"]
    assert len(cycles) == 1
    assert cycles[0]["status"] == "partial"
    assert cycles[0]["coordinate_counts"] == 987
    assert cycles[0]["speed_rpm"] is None
    assert cycles[0]["is_fresh"] is False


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
            assert finalize_release.wait(timeout=2)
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
    assert finalize_started.wait(timeout=1)
    assert calls[0][0] == "invalidate_request"
    assert calls[1] == ("stop", {})
    assert not finalize_release.is_set()
    finalize_release.set()
    assert api._stationary_capture_finalize_thread is not None
    api._stationary_capture_finalize_thread.join(timeout=1)
    assert not api._stationary_capture_finalize_thread.is_alive()
    assert calls[-1] == ("finalize", {"cancel": True, "emergency_stop": False})


def test_emergency_stop_passes_while_capture_archive_finalization_is_blocked() -> None:
    api = bare_api()
    api._stationary_encoder_capture_reserved = True
    archive_started = threading.Event()
    archive_release = threading.Event()
    calls = []

    class CaptureService:
        def request_cancel_for_control_stop(self):
            calls.append("cancel_requested")
            return SimpleNamespace(state="finalizing")

        def cancel(self):
            archive_started.set()
            assert archive_release.wait(timeout=2)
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
    api._invalidate_stationary_capture_for_emergency_stop()
    assert archive_started.wait(timeout=1)

    status, stopped = api.dispatch_motor_command(
        "/api/motor/stop", 1,
        lambda: calls.append("motor_stop") or {"status": "stopped"},
    )

    assert status == HTTPStatus.OK
    assert stopped["status"] == "stopped"
    assert calls == ["cancel_requested", "cancel_requested", "motor_stop"]
    assert not archive_release.is_set()
    archive_release.set()
    finalizer = api._stationary_capture_finalize_thread
    assert finalizer is not None
    finalizer.join(timeout=1)
    assert not finalizer.is_alive()
    assert api._stationary_encoder_capture_reserved is False


def test_emergency_stop_continues_when_capture_invalidation_raises() -> None:
    api = bare_api()
    api._stationary_encoder_capture_reserved = True
    calls = []

    def fail_invalidation(**kwargs):
        calls.append(("invalidate", kwargs))
        raise OSError("archive queue unavailable")

    class CaptureService:
        def request_cancel_for_control_stop(self):
            return fail_invalidation()

        def cancel(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "cancelled",
                "evidence": {"workers_running": False, "poll_worker_running": False},
                "finalization": {"sealed": True},
            })

        def status(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "finalizing",
                "evidence": {"workers_running": True, "poll_worker_running": True},
            })

    api.stationary_encoder_capture = CaptureService()
    api._record_event = lambda name, **kwargs: calls.append((name, kwargs))

    status, result = api.dispatch_motor_command(
        "/api/motor/stop", 1, lambda: calls.append(("stop", {})) or {"status": "stopped"}
    )

    assert status == HTTPStatus.OK
    assert result == {"status": "stopped"}
    assert calls[0] == ("invalidate", {})
    assert calls[1] == ("stop", {})
    assert api._stationary_capture_finalize_thread is not None
    api._stationary_capture_finalize_thread.join(timeout=1)
    assert calls[2][0] == "stationary_capture_cancel_request_failed"


def test_planned_position_emergency_stop_continues_when_capture_invalidation_raises() -> None:
    api = bare_api()
    api._stationary_encoder_capture_reserved = True
    calls = []
    class CaptureService:
        def request_cancel_for_control_stop(self):
            raise OSError("archive queue unavailable")

        def cancel(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "cancelled",
                "evidence": {"workers_running": False, "poll_worker_running": False},
                "finalization": {"sealed": True},
            })

        def status(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "finalizing",
                "evidence": {"workers_running": True, "poll_worker_running": True},
            })

    api.stationary_encoder_capture = CaptureService()
    api._record_event = lambda name, **kwargs: calls.append((name, kwargs))

    status, result = api.dispatch_motion_command(
        "/api/motion/position/stop", 1,
        lambda: calls.append(("stop", {})) or {"status": "stopped"},
    )

    assert status == HTTPStatus.OK
    assert result == {"status": "stopped"}
    assert calls[0] == ("stop", {})
    assert api._stationary_capture_finalize_thread is not None
    api._stationary_capture_finalize_thread.join(timeout=1)
    assert calls[1][0] == "stationary_capture_cancel_request_failed"


def test_stationary_capture_reservation_blocks_all_motion_experiment_starts() -> None:
    calls = []

    class Runtime:
        def start(self, *args, **kwargs):
            calls.append((args, kwargs))
            return {"state": "preflight"}

    guard_calls = []
    state = SimpleNamespace(
        _motor_command_gate=threading.RLock(),
        stationary_capture_experiment_conflict=lambda: guard_calls.append(True) or {
            "status": "error",
            "message": "stationary Encoder capture owns CAN polling",
        },
        experiment_runtime=Runtime(),
    )
    server, thread, base_url = _serve_api(state)
    starts = (
        ("/api/experiment/sine-matrix", {"action": "start", "seed": 1}),
    )
    try:
        for path, payload in starts:
            request = Request(
                f"{base_url}{path}",
                data=json.dumps(payload).encode(),
                headers=_mutation_headers(),
                method="POST",
            )
            with pytest.raises(HTTPError) as error:
                urlopen(request, timeout=2)
            assert error.value.code == HTTPStatus.CONFLICT
            assert json.loads(error.value.read())["message"] == "stationary Encoder capture owns CAN polling"
        assert len(guard_calls) == len(starts)
        assert calls == []
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def test_api_state_experiment_guard_reads_capture_reservation_under_command_gate() -> None:
    api = bare_api()
    api._stationary_encoder_capture_reserved = True
    conflict = api.stationary_capture_experiment_conflict()
    assert conflict is not None
    assert "stationary Encoder capture owns CAN polling" in conflict["message"]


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
            assert finalize_release.wait(timeout=2)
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
    api.motion_runtime = SimpleNamespace(has_active_motion=lambda *_args: False)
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
    assert finalize_started.wait(timeout=1)
    assert calls[-1][0] == "stationary_capture_shutdown_owner_close_deferred"
    assert not any(name == "drop_bus" for name, _ in calls)
    reaper = api._can_owner_close_reaper
    assert reaper is not None and reaper.is_alive()
    finalize_release.set()
    assert bus_dropped.wait(timeout=1)
    finalizer = api._stationary_capture_finalize_thread
    assert finalizer is not None
    finalizer.join(timeout=1)
    assert not finalizer.is_alive()
    reaper.join(timeout=1)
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
    api._drop_bus = lambda: drops.append("drop")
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
    worker.join(timeout=1)

    assert not worker.is_alive()
    assert drops == []
    assert events[-1][0] == "can_bus_recycle_deferred"
    assert api._can_failure_streak == state_constants.CAN_RECOVERY_FAILURES

    with api._motor_command_gate, api._experiment_lock:
        api._experiment_session_id = None
        api._experiment_motion_mode = None
    ApiState._recycle_bus_if_needed(api, payload)

    assert drops == ["drop"]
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
        assert attempted.wait(timeout=1)
        api._stationary_encoder_capture_reserved = True
    worker.join(timeout=1)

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
            worker.join(timeout=1)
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
    api.motion_runtime = SimpleNamespace(deactivate_all=lambda: None)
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


def test_api_starts_path_under_one_owner_and_clears_both_speed_leases() -> None:
    api = bare_api()
    for node_id in (1, 2):
        api.motion_runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )

    result = api.set_planned_waypoints([{1: 10.0, 2: 20.0}])
    assert result["status"] == "accepted"
    assert [api.speed_lease_registry.snapshot(axis).generation for axis in (1, 2)] == [1, 1]
    assert all(api.speed_lease_registry.snapshot(axis).expires_at == 0 for axis in (1, 2))
    assert api.motion_runtime.has_active_motion()


def test_api_refuses_new_waypoint_path_while_another_experiment_owns_can() -> None:
    api = bare_api()
    api._experiment_session_id = "active-session"
    result = api.set_planned_waypoints([{1: 10.0, 2: 20.0}])
    assert result == {"status": "blocked", "reason": "a CAN experiment owns the control channel"}
    assert not api.motion_runtime.has_active_motion()


def test_api_selects_update_rate_without_changing_f6_speed_path() -> None:
    api = bare_api()
    result = api.set_planned_position_update_rate(200)
    assert result["status"] == "ok"
    assert result["requested_update_rate_hz"] == 200
    assert result["applies_to"] == "planned-position F5 update loop only"


def _capture_both_position_references(api: ApiState) -> None:
    for node_id in (1, 2):
        api.motion_runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-60 if node_id == 1 else None,
            maximum_angle_deg=60 if node_id == 1 else None,
            now=0.0,
        )


class _ContendedRLock:
    """RLock probe for deterministic owner/write interleaving tests."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._state_lock = threading.Lock()
        self._owner: int | None = None
        self._depth = 0
        self.acquisitions_by_thread: dict[int, int] = {}
        self.contended = threading.Event()

    def __enter__(self) -> _ContendedRLock:
        thread_id = threading.get_ident()
        with self._state_lock:
            if self._owner is not None and self._owner != thread_id:
                self.contended.set()
        self._lock.acquire()
        with self._state_lock:
            self.acquisitions_by_thread[thread_id] = (
                self.acquisitions_by_thread.get(thread_id, 0) + 1
            )
            if self._owner == thread_id:
                self._depth += 1
            else:
                self._owner = thread_id
                self._depth = 1
        return self

    def __exit__(self, *_exc: object) -> None:
        with self._state_lock:
            self._depth -= 1
            if self._depth == 0:
                self._owner = None
            self._lock.release()


def _independent_normalized_curve_length(planner: CoordinatedWaypointPlanner) -> float:
    """Dense Simpson oracle independent of the production curve integrator."""

    sample_count = 16_384
    segment_lengths = []
    boundaries = planner.normalized_segment_boundaries
    for left, right in zip(boundaries, boundaries[1:]):
        step = (right - left) / sample_count
        speeds = []
        for index in range(sample_count + 1):
            sample = planner.sample_normalized(left + step * index)
            speeds.append(
                math.hypot(
                    math.radians(sample[2][1]),
                    math.cos(math.radians(sample[2][0]))
                    * math.radians(sample[1][1]),
                )
            )
        weighted = math.fsum(
            (1 if index in (0, sample_count) else 4 if index % 2 else 2) * speed
            for index, speed in enumerate(speeds)
        )
        segment_lengths.append(weighted * step / 3.0)
    return math.fsum(segment_lengths)


def _planner_from_motion_snapshot(
    snapshot: dict[str, object], waypoints: list[dict[int, float]]
) -> CoordinatedWaypointPlanner:
    axes = snapshot["axes"]
    assert isinstance(axes, dict)
    limits = {}
    starts = {}
    for axis in (1, 2):
        state = axes[str(axis)]
        assert isinstance(state, dict)
        angle_range = state["position_range_degrees"]
        assert isinstance(angle_range, dict)
        limits[axis] = AxisLimits(
            max_velocity_dps=state["max_velocity_degrees_per_second"],
            max_acceleration_dps2=state["max_acceleration_degrees_per_second_squared"],
            max_jerk_dps3=state["max_jerk_degrees_per_second_cubed"],
            minimum_angle_deg=angle_range["minimum"],
            maximum_angle_deg=angle_range["maximum"],
        )
        starts[axis] = (
            0.0
            if state["state"] == "ready"
            else state["planned_position_degrees"]
        )
    return CoordinatedWaypointPlanner(limits, starts, waypoints)


def test_operator_t_ref_path_is_one_coupled_request_and_reports_scale_diagnostics() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    waypoints = [{1: 10.0, 2: 20.0}]
    shape_planner = _planner_from_motion_snapshot(api.motion_runtime.snapshot(), waypoints)
    expected_length = _independent_normalized_curve_length(shape_planner)
    expected_duration = 0.2 * expected_length / math.pi
    original_set_waypoints = api.motion_runtime.set_waypoints
    calls: list[tuple[list[dict[int, float]], float | None]] = []

    def record_set_waypoints(destinations, *, requested_duration_seconds=None, now=None):
        calls.append((destinations, requested_duration_seconds))
        return original_set_waypoints(
            destinations,
            requested_duration_seconds=requested_duration_seconds,
            now=now,
        )

    api.motion_runtime.set_waypoints = record_set_waypoints
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "start",
                    "waypoints": [{"pan_degrees": 10, "tilt_degrees": 20}],
                    "t_ref_seconds": 0.2,
                    "update_rate_hz": 500,
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(request, timeout=2) as response:
            result = json.load(response)
            assert response.status == 200

        assert len(calls) == 1
        assert calls[0][0] == [{1: 10.0, 2: 20.0}]
        assert calls[0][1] == pytest.approx(expected_duration)
        assert result["path"]["duration_seconds"] == pytest.approx(expected_duration)
        elapsed = 0.0
        for progress in (0.13, 0.37, 0.64, 0.91):
            next_elapsed = expected_duration * progress
            api.motion_runtime.step(next_elapsed - elapsed, now=next_elapsed)
            actual_snapshot = api.motion_runtime.snapshot(now=next_elapsed)
            actual_axes = actual_snapshot["axes"]
            expected_sample = shape_planner.sample_normalized(progress)
            for axis in (1, 2):
                assert actual_axes[str(axis)]["planned_position_degrees"] == pytest.approx(
                    expected_sample[axis][0]
                )
            elapsed = next_elapsed
        assert api.motion_runtime.snapshot()["requested_update_rate_hz"] == 500
        assert [api.speed_lease_registry.snapshot(axis).generation for axis in (1, 2)] == [1, 1]
        assert api.motion_runtime.has_active_motion()
        assert result["path"]["state"] == "running"
        assert result["path"]["time_scaling"]["requested_duration_seconds"] == pytest.approx(
            expected_duration
        )
        assert result["path"]["time_scaling"]["planner_minimum_duration_seconds_from_configured_limits"] == pytest.approx(
            result["path"]["minimum_duration_seconds_from_configured_limits"]
        )
        assert result["path"]["time_scaling"]["requested_duration_below_planner_minimum"] is True

        with urlopen(f"{base_url}/api/motion/position/path/status", timeout=2) as response:
            status = json.load(response)
        assert status["capabilities"]["t_ref_path_scaling"] is True
        assert status["capabilities"]["latest_pose_retarget"] is True
        assert status["capabilities"]["t_ref_active_retargeting"] is False
        assert status["path"]["time_scaling"]["metric"] == "normalized_coordinated_planner_curve_length_radians"
        assert status["path"]["time_scaling"]["path_length_radians"] == pytest.approx(
            expected_length, rel=1e-8
        )
        assert status["path"]["time_scaling"]["duration_is_requested_scale_not_an_achieved_or_safe_time"] is True
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def test_operator_active_t_ref_start_returns_409_with_latest_action_contract() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    server, thread, base_url = _serve_api(api)
    try:
        first_request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "start",
                    "waypoints": [{"pan_degrees": 15, "tilt_degrees": 20}],
                    "t_ref_seconds": 1.0,
                    "update_rate_hz": 200,
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(first_request, timeout=2) as response:
            assert response.status == 200
        assert api.motion_runtime.has_active_motion()

        replacement_request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "start",
                    "waypoints": [{"pan_degrees": -15, "tilt_degrees": 5}],
                    "t_ref_seconds": 1.0,
                    "update_rate_hz": 200,
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(replacement_request, timeout=2)
        payload = json.loads(error.value.read())
        assert error.value.code == 409
        assert payload["error"] == "active_t_ref_target_not_supported"
        assert payload["available_action"] == "retarget_latest"
        assert "did not replace the moving target" in payload["message"]
        assert api.motion_runtime.snapshot()["axes"]["1"]["target_degrees"] == pytest.approx(15)
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def test_operator_latest_pose_action_replaces_active_coupled_target_without_t_ref() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    initial = api.set_planned_waypoints([{1: 15.0, 2: 20.0}])
    assert initial["status"] == "accepted"
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "retarget_latest",
                    "waypoints": [{"pan_degrees": -15, "tilt_degrees": 5}],
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(request, timeout=2) as response:
            payload = json.load(response)
            assert response.status == 200
        assert payload["status"] == "accepted"
        assert payload["path"]["supersedes_active_path"] is True
        assert payload["control"] == {
            "mode": "latest_wins_static_pose",
            "time_policy": "shortest_feasible_under_configured_velocity_acceleration_and_jerk_limits",
            "t_ref_applied": False,
            "requested_duration_applied": False,
        }
        assert payload["path"]["waypoints"] == [{"1": -15.0, "2": 5.0}]
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def test_operator_latest_pose_action_rejects_t_ref_instead_of_ignoring_it() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "retarget_latest",
                    "waypoints": [{"pan_degrees": 10, "tilt_degrees": 20}],
                    "t_ref_seconds": 0.5,
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=2)
        payload = json.loads(error.value.read())
        assert error.value.code == 400
        assert "does not apply t_ref_seconds" in payload["message"]
        assert not api.motion_runtime.has_active_motion()
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def test_operator_path_cancel_rejects_additional_fields_without_cancelling() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    started = api.set_planned_t_ref_path(
        [{1: 10.0, 2: 15.0}],
        t_ref_seconds=2.0,
        update_rate_hz=200,
    )
    assert started["status"] == "accepted"
    active_path = api.motion_runtime.snapshot()["coordinated_path"]
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps({"action": "cancel", "t_ref_seconds": 1.0}).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=2)
        payload = json.loads(error.value.read())
        assert error.value.code == HTTPStatus.BAD_REQUEST
        assert "cancel accepts only the action field" in payload["message"]
        assert api.motion_runtime.snapshot()["coordinated_path"] == active_path
        assert api.motion_runtime.has_active_motion()
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


@pytest.mark.parametrize("mutation", ["retarget", "stop"])
def test_position_setpoint_write_serializes_generation_change(mutation: str) -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    setpoint = api.motion_runtime.step(0.01)[0]

    gate = _ContendedRLock()
    api._position_setpoint_gate = gate
    api.position_control_service = api._build_position_control_service()
    can_write_started = threading.Event()
    finish_can_write = threading.Event()
    mutation_finished = threading.Event()
    write_results: list[bool] = []
    mutation_results: list[dict[str, object]] = []

    class BlockingBus:
        def send_absolute_position(self, _node_id: int, **_kwargs: object) -> None:
            can_write_started.set()
            if not finish_can_write.wait(timeout=2):
                raise AssertionError("test did not release the blocked CAN write")

    bus = BlockingBus()
    writer = threading.Thread(
        target=lambda: write_results.append(api._write_position_setpoint(bus, setpoint)),
        daemon=True,
    )
    writer.start()
    assert can_write_started.wait(timeout=1)

    def mutate_generation() -> None:
        if mutation == "retarget":
            result = api.set_latest_planned_pose([{1: -10.0, 2: 5.0}])
        else:
            result = api.stop_planned_position(1)
        mutation_results.append(result)
        mutation_finished.set()

    mutator = threading.Thread(target=mutate_generation, daemon=True)
    mutator.start()
    assert gate.contended.wait(timeout=1), "generation mutation never reached the write gate"
    assert not mutation_finished.is_set()

    finish_can_write.set()
    writer.join(timeout=2)
    mutator.join(timeout=2)
    assert not writer.is_alive()
    assert not mutator.is_alive()
    assert write_results == [True]
    assert gate.acquisitions_by_thread[writer.ident] == 1
    assert mutation_results
    assert not api.motion_runtime.is_current(setpoint)


def test_stale_position_setpoint_is_skipped_without_creating_an_attempt() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    stale_setpoint = api.motion_runtime.step(0.01)[0]
    api.motion_runtime.set_waypoints([{1: -10.0, 2: 5.0}])
    attempted_nodes: set[int] = set()

    def unexpected_write(*_args: object, **_kwargs: object) -> None:
        raise AssertionError("stale setpoint must not begin a CAN write")

    api._send_position_setpoint = unexpected_write
    api._write_position_setpoints(
        object(),  # type: ignore[arg-type]
        [stale_setpoint],
        attempted_nodes=attempted_nodes,
    )

    assert attempted_nodes == set()
    trace = api.motion_runtime.trace_snapshot(stale_setpoint.node_id)
    assert trace["latest_sequence"] == 0
    assert trace["samples"] == []


def test_position_write_failure_is_recorded_once_without_success_accounting() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    setpoint = api.motion_runtime.step(0.01)[0]
    attempted_nodes: set[int] = set()

    def failed_write(*_args: object, **_kwargs: object) -> None:
        raise TimeoutError("CAN TX deadline exceeded")

    api._send_position_setpoint = failed_write
    with pytest.raises(TimeoutError, match="CAN TX deadline"):
        api._write_position_setpoints(
            object(),  # type: ignore[arg-type]
            [setpoint],
            attempted_nodes=attempted_nodes,
        )

    trace = api.motion_runtime.trace_snapshot(setpoint.node_id)
    row = trace["samples"][0]
    axis = api.motion_runtime.snapshot()["axes"][str(setpoint.node_id)]
    assert attempted_nodes == {setpoint.node_id}
    assert trace["latest_sequence"] == 1
    assert row["write_status"] == "write_error"
    assert row["write_error_type"] == "TimeoutError"
    assert row["write_error_message"] == "CAN TX deadline exceeded"
    assert row["attempt_completed_monotonic_seconds"] >= row[
        "attempt_started_monotonic_seconds"
    ]
    assert row["attempt_duration_ms"] >= 0
    assert row["write_timing_source"] == "attempt_envelope"
    assert row["write_started_monotonic_seconds"] is None
    assert row["write_completed_monotonic_seconds"] is None
    assert row["can_write_duration_ms"] is None
    assert axis["successful_f5_write_count"] == 0
    assert axis["f5_write_error_count"] == 1


def test_position_write_without_can_receipt_keeps_wire_timing_null() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    setpoint = api.motion_runtime.step(0.01)[0]
    api._send_position_setpoint = lambda *_args, **_kwargs: None

    api._write_position_setpoints(object(), [setpoint])  # type: ignore[arg-type]

    row = api.motion_runtime.trace_snapshot(setpoint.node_id)["samples"][0]
    assert row["write_status"] == "success"
    assert row["write_timing_source"] == "attempt_envelope"
    assert row["attempt_duration_ms"] >= 0
    assert row["write_started_monotonic_seconds"] is None
    assert row["write_completed_monotonic_seconds"] is None
    assert row["can_write_duration_ms"] is None


def test_position_write_receipt_populates_only_exact_wire_timing(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    setpoint = api.motion_runtime.step(0.01)[0]
    ticks = iter((1_000_000_000, 1_005_000_000))
    monkeypatch.setattr(control_api_module.time, "monotonic_ns", lambda: next(ticks))
    api._send_position_setpoint = lambda *_args, **_kwargs: PositionWriteReceipt(
        sequence=7,
        node_id=setpoint.node_id,
        target_counts=setpoint.target_coordinate_counts,
        requested_at_monotonic_ns=1_000_000_000,
        write_started_at_monotonic_ns=1_001_000_000,
        write_completed_at_monotonic_ns=1_003_000_000,
    )

    api._write_position_setpoints(object(), [setpoint])  # type: ignore[arg-type]

    row = api.motion_runtime.trace_snapshot(setpoint.node_id)["samples"][0]
    assert row["write_status"] == "success"
    assert row["write_timing_source"] == "can_tx_receipt"
    assert row["attempt_started_monotonic_seconds"] == pytest.approx(1.0)
    assert row["attempt_completed_monotonic_seconds"] == pytest.approx(1.005)
    assert row["attempt_duration_ms"] == pytest.approx(5.0)
    assert row["write_started_monotonic_seconds"] == pytest.approx(1.001)
    assert row["write_completed_monotonic_seconds"] == pytest.approx(1.003)
    assert row["can_write_duration_ms"] == pytest.approx(2.0)


def test_two_axis_trajectory_tick_finishes_both_old_writes_before_retarget() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    setpoints = api.motion_runtime.step(0.01)
    assert {setpoint.node_id for setpoint in setpoints} == {1, 2}

    gate = _ContendedRLock()
    api._position_setpoint_gate = gate
    api.position_control_service = api._build_position_control_service()
    first_write_started = threading.Event()
    finish_first_write = threading.Event()
    mutation_finished = threading.Event()
    events: list[str] = []
    events_lock = threading.Lock()
    write_results: list[set[int]] = []

    def add_event(name: str) -> None:
        with events_lock:
            events.append(name)

    class BlockingFirstAxisBus:
        def send_absolute_position(self, node_id: int, **_kwargs: object) -> None:
            if node_id == 1:
                add_event("pan_write_started")
                first_write_started.set()
                if not finish_first_write.wait(timeout=2):
                    raise AssertionError("test did not release the blocked Pan write")
                add_event("pan_write_finished")
            else:
                add_event("tilt_write_finished")

    bus = BlockingFirstAxisBus()
    writer = threading.Thread(
        target=lambda: write_results.append(api._write_position_setpoints(bus, setpoints)),
        daemon=True,
    )
    writer.start()
    assert first_write_started.wait(timeout=1)

    def retarget() -> None:
        result = api.set_latest_planned_pose([{1: -10.0, 2: 5.0}])
        assert result["status"] == "accepted"
        add_event("retarget_accepted")
        mutation_finished.set()

    mutator = threading.Thread(target=retarget, daemon=True)
    mutator.start()
    assert gate.contended.wait(timeout=1), "retarget never reached the trajectory write gate"
    assert not mutation_finished.is_set()
    finish_first_write.set()
    writer.join(timeout=2)
    mutator.join(timeout=2)

    assert not writer.is_alive()
    assert not mutator.is_alive()
    assert mutation_finished.is_set()
    assert write_results == [{1, 2}]
    assert gate.acquisitions_by_thread[writer.ident] == 1
    assert events.index("pan_write_started") < events.index("pan_write_finished")
    assert events.index("pan_write_finished") < events.index("tilt_write_finished")
    assert events.index("tilt_write_finished") < events.index("retarget_accepted")
    assert all(not api.motion_runtime.is_current(setpoint) for setpoint in setpoints)
    for setpoint in setpoints:
        row = api.motion_runtime.trace_snapshot(setpoint.node_id)["samples"][0]
        assert row["write_status"] == "success"
        assert row["path_id"] == setpoint.path_id
        assert row["path_progress_normalized"] == pytest.approx(
            setpoint.path_progress_normalized
        )
        assert row["path_segment_index"] == setpoint.path_segment_index
        assert row["attempt_completed_monotonic_seconds"] >= row[
            "attempt_started_monotonic_seconds"
        ]


def test_control_loop_writes_the_planned_tick_before_planning_the_next() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_update_rate(500)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    api._motion_control_stop = threading.Event()
    api._control_priority = threading.Event()
    api.current_can_owner = lambda: None
    api._motion_motor_power_state = lambda **_kwargs: (True, None)
    # No 0x32 speed readback falls due inside this short window.
    api._position_speed_feedback_at = {1: math.inf, 2: math.inf}
    api._last_position_speed_feedback_axis = None
    events: list[tuple] = []
    runtime_step = api.motion_runtime.step

    def step(dt: float, *, now: float):
        setpoints = runtime_step(dt, now=now)
        events.append(("step", now, time.monotonic(), tuple(setpoints)))
        return setpoints

    def write(_bus, setpoints, *_args) -> set[int]:
        events.append(("write", time.monotonic(), tuple(setpoints)))
        if sum(event[0] == "write" for event in events) == 6:
            api._motion_control_stop.set()
        return {setpoint.node_id for setpoint in setpoints}

    api.motion_runtime.step = step
    api._write_position_setpoints = write
    loop = threading.Thread(target=api._motion_control_loop, daemon=True)
    loop.start()
    loop.join(timeout=5)
    assert not loop.is_alive()

    # Tick 1 has nothing prepared, so it plans for now and writes at once.
    assert [event[0] for event in events[:2]] == ["step", "write"]
    assert events[1][2] == events[0][3]
    # Every later tick opens with the write of the setpoints planned at the
    # end of the previous tick, for that tick's scheduled deadline.
    for index in range(2, len(events) - 1, 2):
        planned, written = events[index], events[index + 1]
        assert planned[0] == "step" and written[0] == "write"
        assert written[2] == planned[3]
        assert written[1] >= planned[1] - 0.001
    # Planned deadlines lie on the update grid (a loaded host may skip slots).
    period = api.motion_runtime.update_period_seconds
    deadlines = [event[1] for event in events if event[0] == "step"][1:]
    for earlier, later in zip(deadlines, deadlines[1:]):
        slots = (later - earlier) / period
        assert slots >= 1 - 1e-6
    assert any(event[1] > event[2] for event in events if event[0] == "step")


class LoopPacer:
    """In-process stand-in for the pacer child: emits a frame once its deadline passed."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.pending: list[StreamFrame] = []
        self.schedules: list[tuple[int, list[StreamFrame]]] = []
        self.fences: list[int | None] = []
        self.fenced: list[FrameReceipt] = []
        self.hold = False
        self.fail_schedule: Exception | None = None
        self.running = True

    def schedule(self, frames: list[StreamFrame]) -> None:
        if self.fail_schedule is not None:
            raise self.fail_schedule
        with self.lock:
            self.schedules.append((time.monotonic_ns(), list(frames)))
            self.pending.extend(frames)

    def fence(self, node_id: int | None) -> None:
        with self.lock:
            self.fences.append(node_id)
            dropped = [frame for frame in self.pending if node_id is None or frame.node_id == node_id]
            self.pending = [frame for frame in self.pending if frame not in dropped]
            self.fenced.extend(FrameReceipt(f.frame_id, f.node_id, STATUS_FENCED, 0, 0) for f in dropped)

    def drain_receipts(self) -> list[FrameReceipt]:
        now = time.monotonic_ns()
        with self.lock:
            receipts, self.fenced = self.fenced, []
            if self.hold:
                return receipts
            due = [frame for frame in self.pending if frame.deadline_ns <= now]
            self.pending = [frame for frame in self.pending if frame.deadline_ns > now]
        return receipts + [
            FrameReceipt(f.frame_id, f.node_id, STATUS_SENT, f.deadline_ns + 10_000, f.deadline_ns + 40_000)
            for f in due
        ]


def _paced_api(pacer: LoopPacer) -> ApiState:
    api = bare_api()
    _capture_both_position_references(api)
    api.motion_runtime.set_update_rate(500)
    api._motion_control_stop = threading.Event()
    api._control_priority = threading.Event()
    api.current_can_owner = lambda: None
    api._motion_motor_power_state = lambda **_kwargs: (True, None)
    api._position_speed_feedback_at = {1: math.inf, 2: math.inf}
    api._last_position_speed_feedback_axis = None
    # Like the real session, the pacer exists only once the loop asked for it.
    attached: list[LoopPacer] = []
    api._can_session.ensure_pacer = lambda: attached.append(pacer) or pacer
    api._can_session.current_pacer = lambda: pacer if attached else None

    def inline_write(*_args):
        raise AssertionError("with a pacer attached no F5 may be written inline")

    api._write_position_setpoints = inline_write
    return api


def _run_loop_until(api: ApiState, condition, *, timeout: float = 5.0) -> None:
    loop = threading.Thread(target=api._motion_control_loop, daemon=True)
    loop.start()
    deadline = time.monotonic() + timeout
    try:
        while not condition() and time.monotonic() < deadline:
            time.sleep(0.002)
        assert condition(), "control loop did not reach the expected state"
    finally:
        api._motion_control_stop.set()
        loop.join(timeout=5)
    assert not loop.is_alive()


@pytest.mark.parametrize(("rate_hz", "needed"), [(500, 120), (100, 40)])
def test_paced_loop_plans_ahead_on_an_exact_grid_and_records_wire_receipts(rate_hz: int, needed: int) -> None:
    pacer = LoopPacer()
    api = _paced_api(pacer)
    api.motion_runtime.set_update_rate(rate_hz)
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    _run_loop_until(api, lambda: sum(len(batch) for _at, batch in pacer.schedules) >= needed)

    period_ns = round(api.motion_runtime.update_period_seconds * 1e9)
    horizon_ns = round(F5_PACER_PLAN_AHEAD_SECONDS * 1e9)
    for submitted_at, frames in pacer.schedules:
        # Never planned into the past, never beyond the horizon.
        assert max(frame.deadline_ns for frame in frames) <= submitted_at + horizon_ns
    for node_id in (1, 2):
        deadlines = [frame.deadline_ns for _at, frames in pacer.schedules for frame in frames if frame.node_id == node_id]
        gaps = [later - earlier for earlier, later in zip(deadlines, deadlines[1:])]
        # One frame per grid slot; a loaded host may skip whole slots only.
        assert gaps and all(gap > 0 and gap % period_ns == 0 for gap in gaps)
        trace = api.motion_runtime.trace_snapshot(node_id, limit=2048)["samples"]
        assert trace and all(sample["write_timing_source"] == "can_tx_receipt" for sample in trace)
        assert [sample["write_status"] for sample in trace] == ["success"] * len(trace)
    axis = api.motion_runtime.snapshot()["axes"]["1"]
    assert axis["scheduled_tick_count"] >= needed // 2


def test_paced_loop_holds_endpoint_readback_until_the_last_frame_left(monkeypatch) -> None:
    pacer = LoopPacer()
    pacer.hold = True
    api = _paced_api(pacer)
    holds: list[object] = []
    captures: list[int] = []
    api._write_position_setpoint = lambda _bus, setpoint: holds.append(setpoint) or True
    api.runtime_identity = {"process_instance_id": TEST_CONTROL_OWNER_ID}

    def capture(_runtime, _bus, node_id, **_kwargs):
        with pacer.lock:
            captures.append(len(pacer.pending))
        api._motion_control_stop.set()
        raise state_motion_loop.CanTimeout("stop the test loop")

    monkeypatch.setattr(state_motion_loop, "capture_motion_feedback_cycle", capture)
    api.motion_runtime.set_waypoints([{1: 0.5, 2: 0.5}], requested_duration_seconds=0.2)
    loop = threading.Thread(target=api._motion_control_loop, daemon=True)
    loop.start()
    try:
        deadline = time.monotonic() + 5
        while api.motion_runtime.has_trajectory_in_progress() and time.monotonic() < deadline:
            time.sleep(0.002)
        assert not api.motion_runtime.has_trajectory_in_progress()
        time.sleep(0.15)
        # The planner finished, but its last frames are still queued for the drive.
        assert pacer.pending and holds == [] and captures == []
        pacer.hold = False
        loop.join(timeout=5)
    finally:
        api._motion_control_stop.set()
        loop.join(timeout=5)
    assert not loop.is_alive()
    assert captures and set(captures) == {0}
    assert holds == []


def test_paced_loop_fences_queued_frames_when_motor_power_drops() -> None:
    pacer = LoopPacer()
    pacer.hold = True
    api = _paced_api(pacer)
    events: list[tuple[str, str]] = []
    api._record_event = lambda event, **kwargs: events.append((event, kwargs["reason"]))
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    loop = threading.Thread(target=api._motion_control_loop, daemon=True)
    loop.start()
    try:
        deadline = time.monotonic() + 5
        while not pacer.pending and time.monotonic() < deadline:
            time.sleep(0.002)
        assert pacer.pending
        api._motion_motor_power_state = lambda **_kwargs: (False, "GPIO17 motor power became unavailable")
        while pacer.fences != [None] and time.monotonic() < deadline:
            time.sleep(0.002)
        time.sleep(0.1)
    finally:
        api._motion_control_stop.set()
        loop.join(timeout=5)
    assert not loop.is_alive()
    assert pacer.fences == [None] and pacer.pending == []
    assert {api.motion_runtime.state_for_axis(node_id) for node_id in (1, 2)} == {"fault"}
    assert events == [("planned_position_fault", "motor_power_unavailable_during_motion")]
    assert not api._f5_stream.has_inflight()
    # The next stream anchors afresh instead of "catching up" since the cut.
    assert api._f5_stream._next_deadline_ns is None


def test_paced_loop_fails_streaming_axes_and_stops_them_when_the_pacer_fails() -> None:
    pacer = LoopPacer()
    api = _paced_api(pacer)
    stops: list[int] = []
    failures: list[str] = []
    events: list[str] = []
    bus = SimpleNamespace(send_speed=lambda node_id, **_kwargs: stops.append(node_id))
    api.bus_session = lambda: nullcontext(bus)
    api._mark_can_failure = failures.append
    api._record_event = lambda event, **kwargs: events.append(kwargs["reason"])
    api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])
    pacer.fail_schedule = F5PacerError(32, "F5 pacer control write failed")
    _run_loop_until(api, lambda: sorted(stops) == [1, 2])
    assert {api.motion_runtime.state_for_axis(node_id) for node_id in (1, 2)} == {"fault"}
    assert failures and "F5PacerError" in failures[0]
    assert "can_position_update_failed" in events


def test_pacer_start_honours_the_kill_switch_and_records_its_scheduling(monkeypatch) -> None:
    api = bare_api()
    events: list[tuple[str, dict]] = []
    api._record_event = lambda event, **kwargs: events.append((event, kwargs["details"]))
    read_fd, write_fd = os.pipe()
    bus = SimpleNamespace(fileno=lambda: write_fd)
    try:
        monkeypatch.setenv(state_constants.F5_PACER_ENV, "0")
        assert api._start_f5_pacer(bus) is None
        monkeypatch.delenv(state_constants.F5_PACER_ENV)
        pacer = api._start_f5_pacer(bus)
        assert pacer is not None
        try:
            assert pacer.status()["state"] == "running"
        finally:
            pacer.close()
    finally:
        os.close(read_fd)
        os.close(write_fd)
    assert [event for event, _details in events] == ["f5_pacer_started"]
    details = events[0][1]
    assert details["pid"] == pacer.pid and details["plan_ahead_ms"] == F5_PACER_PLAN_AHEAD_SECONDS * 1000
    assert details["sched_policy"] in {"SCHED_FIFO", "SCHED_OTHER"}


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({}, "t_ref_seconds"),
        ({"t_ref_seconds": 0}, "t_ref_seconds"),
        ({"t_ref_seconds": True}, "t_ref_seconds"),
        ({"t_ref_seconds": 1, "update_rate_hz": 501}, "update_rate_hz"),
        ({"t_ref_seconds": 1, "update_rate_hz": True}, "update_rate_hz"),
        (
            {
                "t_ref_seconds": 1,
                "update_rate_hz": 500,
                "requested_duration_seconds": 1,
            },
            "research-only",
        ),
    ],
)
def test_operator_path_endpoint_rejects_invalid_scale_rate_and_research_duration(
    overrides: dict[str, object],
    message: str,
) -> None:
    api = bare_api()
    _capture_both_position_references(api)
    server, thread, base_url = _serve_api(api)
    try:
        payload = {
            "action": "start",
            "waypoints": [{"pan_degrees": 5, "tilt_degrees": 5}],
            "update_rate_hz": 500,
            **overrides,
        }
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(payload).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=2)
        assert error.value.code == 400
        assert message in json.loads(error.value.read())["message"]
        assert not api.motion_runtime.has_active_motion()
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def test_operator_path_is_blocked_during_experiment_without_moving_axes() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api._experiment_session_id = "research-session"
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "start",
                    "waypoints": [{"pan_degrees": 5, "tilt_degrees": 5}],
                    "t_ref_seconds": 1,
                    "update_rate_hz": 500,
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=2)
        assert error.value.code == 409
        assert "experiment owns" in json.loads(error.value.read())["message"]
        assert not api.motion_runtime.has_active_motion()
        assert api.speed_claims == []
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def test_operator_t_ref_path_handles_no_motion_without_zero_duration_planner() -> None:
    api = bare_api()
    _capture_both_position_references(api)

    result = api.set_planned_t_ref_path(
        [{1: 0.0, 2: 0.0}],
        t_ref_seconds=1.0,
        update_rate_hz=200,
    )

    assert result["status"] == "already_at_target"
    assert result["path"]["duration_seconds"] == 0.0
    assert result["path"]["time_scaling"]["path_length_radians"] == 0.0
    assert not api.motion_runtime.has_active_motion()
    assert api.motion_runtime.snapshot()["requested_update_rate_hz"] == 200
    assert api.speed_claims == []

    server, thread, base_url = _serve_api(api)
    try:
        with urlopen(f"{base_url}/api/motion/position/path/status", timeout=2) as response:
            status = json.load(response)
        assert status["capabilities"]["t_ref_path_scaling"] is True
        assert status["path"]["state"] == "already_at_target"
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def test_operator_t_ref_path_rejects_zero_sphere_length_motor_motion_without_fallback() -> None:
    api = bare_api()

    class PoleRuntime:
        def __init__(self) -> None:
            self.waypoint_calls = 0

        @staticmethod
        def snapshot() -> dict[str, object]:
            return {
                "requested_update_rate_hz": 100,
                "axes": {
                    "1": {
                        "reference_captured": True,
                        "state": "ready",
                        "position_range_degrees": {"minimum": -1000, "maximum": 1000},
                        "max_velocity_degrees_per_second": 15.0,
                        "max_acceleration_degrees_per_second_squared": 20.0,
                        "max_jerk_degrees_per_second_cubed": 80.0,
                    },
                    "2": {
                        "reference_captured": True,
                        "state": "settled",
                        "planned_position_degrees": 90.0,
                        "feedback_age_seconds": 0.1,
                        "position_range_degrees": {"minimum": -360, "maximum": 360},
                        "max_velocity_degrees_per_second": 15.0,
                        "max_acceleration_degrees_per_second_squared": 20.0,
                        "max_jerk_degrees_per_second_cubed": 80.0,
                    },
                },
            }

        def set_update_rate(self, rate: int) -> dict[str, int]:
            return {"requested_update_rate_hz": rate}

        def set_waypoints(self, *args, **kwargs) -> None:
            self.waypoint_calls += 1
            raise AssertionError("degenerate spherical paths must never reach the planner")

    runtime = PoleRuntime()
    api.motion_runtime = runtime
    api.position_control_service = api._build_position_control_service()

    result = api.set_planned_t_ref_path(
        [{1: 360.0, 2: 90.0}],
        t_ref_seconds=1.0,
        update_rate_hz=500,
    )

    assert result["status"] == "blocked"
    assert result["reason"] == "unit_sphere_metric_cannot_parameterize_zero_length_planner_curve"
    assert result["time_scaling"]["path_length_radians"] == 0.0
    assert runtime.waypoint_calls == 0


def test_operator_t_ref_duration_preserves_tilt_winding() -> None:
    api = bare_api()
    _capture_both_position_references(api)

    result = api.set_planned_t_ref_path(
        [{1: 0.0, 2: 360.0}],
        t_ref_seconds=0.5,
        update_rate_hz=500,
    )

    assert result["status"] == "accepted"
    scaling = result["path"]["time_scaling"]
    assert scaling["path_length_radians"] == pytest.approx(2.0 * math.pi)
    assert scaling["requested_duration_seconds"] == pytest.approx(1.0)
    assert result["path"]["waypoints"] == [{1: 0.0, 2: 360.0}]


def test_operator_t_ref_uses_fresh_settled_software_pose_as_path_origin() -> None:
    api = bare_api()

    class SettledRuntime:
        calls: list[tuple[list[dict[int, float]], float | None]] = []

        @staticmethod
        def snapshot() -> dict[str, object]:
            return {
                "requested_update_rate_hz": 100,
                "axes": {
                    "1": {
                        "reference_captured": True,
                        "state": "settled",
                        "planned_position_degrees": 40.0,
                        "feedback_age_seconds": 0.1,
                        "position_range_degrees": {"minimum": -360, "maximum": 360},
                        "max_velocity_degrees_per_second": 15.0,
                        "max_acceleration_degrees_per_second_squared": 20.0,
                        "max_jerk_degrees_per_second_cubed": 80.0,
                    },
                    "2": {
                        "reference_captured": True,
                        "state": "settled",
                        "planned_position_degrees": 30.0,
                        "feedback_age_seconds": 0.2,
                        "position_range_degrees": {"minimum": -360, "maximum": 360},
                        "max_velocity_degrees_per_second": 15.0,
                        "max_acceleration_degrees_per_second_squared": 20.0,
                        "max_jerk_degrees_per_second_cubed": 80.0,
                    },
                },
            }

        @staticmethod
        def set_update_rate(rate: int) -> dict[str, int]:
            return {"requested_update_rate_hz": rate}

        def set_waypoints(
            self,
            destinations: list[dict[int, float]],
            *,
            requested_duration_seconds: float,
        ) -> dict[str, object]:
            self.calls.append((destinations, requested_duration_seconds))
            return {
                "status": "accepted",
                "path": {"minimum_duration_seconds_from_configured_limits": 3.0},
                "motion": {},
            }

    runtime = SettledRuntime()
    api.motion_runtime = runtime
    api.position_control_service = api._build_position_control_service()

    result = api.set_planned_t_ref_path(
        [{1: 50.0, 2: 40.0}],
        t_ref_seconds=2.0,
        update_rate_hz=500,
    )

    expected_length = _independent_normalized_curve_length(
        _planner_from_motion_snapshot(
            runtime.snapshot(), [{1: 50.0, 2: 40.0}]
        )
    )
    assert len(runtime.calls) == 1
    assert runtime.calls[0][0] == [{1: 50.0, 2: 40.0}]
    assert runtime.calls[0][1] == pytest.approx(2.0 * expected_length / math.pi)
    assert result["path"]["time_scaling"]["requested_duration_below_planner_minimum"] is True


def test_operator_t_ref_path_rejects_stale_settled_encoder_feedback() -> None:
    api = bare_api()

    class StaleRuntime:
        update_rate_calls = 0
        waypoint_calls = 0

        @staticmethod
        def snapshot() -> dict[str, object]:
            return {
                "requested_update_rate_hz": 100,
                "axes": {
                    "1": {
                        "reference_captured": True,
                        "state": "settled",
                        "planned_position_degrees": 10.0,
                        "feedback_age_seconds": 2.0,
                    },
                    "2": {"reference_captured": True, "state": "ready"},
                },
            }

        def set_update_rate(self, rate: int) -> dict[str, int]:
            self.update_rate_calls += 1
            return {"requested_update_rate_hz": rate}

        def set_waypoints(self, *args, **kwargs) -> None:
            self.waypoint_calls += 1
            raise AssertionError("stale feedback must block before path planning")

    runtime = StaleRuntime()
    api.motion_runtime = runtime
    api._refresh_settled_axis_feedback = lambda: None  # the fresh read failed or is unavailable
    api.position_control_service = api._build_position_control_service()

    result = api.set_planned_t_ref_path(
        [{1: 11.0, 2: 1.0}],
        t_ref_seconds=1.0,
        update_rate_hz=500,
    )

    assert result["status"] == "blocked"
    assert "encoder feedback is stale" in result["reason"]
    assert runtime.update_rate_calls == 0
    assert runtime.waypoint_calls == 0


def test_operator_t_ref_adapter_explicitly_rejects_retiming_an_active_target() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    started = api.set_planned_t_ref_path(
        [{1: 20.0, 2: 15.0}],
        t_ref_seconds=2.0,
        update_rate_hz=500,
    )
    assert started["status"] == "accepted"
    api.motion_runtime.step(0.01, now=0.01)
    active_path = api.motion_runtime.snapshot(now=0.01)["coordinated_path"]

    blocked = api.set_planned_t_ref_path(
        [{1: -10.0, 2: 5.0}],
        t_ref_seconds=1.0,
        update_rate_hz=200,
    )

    assert blocked["status"] == "blocked"
    assert "active targets cannot be retimed" in blocked["reason"]
    assert api.motion_runtime.snapshot(now=0.01)["coordinated_path"] == active_path
    assert api.motion_runtime.snapshot()["requested_update_rate_hz"] == 500


def test_stationary_encoder_capture_http_lifecycle_and_mutation_replay() -> None:
    calls = []

    class FakeCapture:
        def start(self, *, poll_interval_ms=None, poll_interval_us=None):
            calls.append(("start", poll_interval_ms, poll_interval_us))
            return SimpleNamespace(as_dict=lambda: {
                "state": "capturing",
                "session_id": "stationary-1",
                "poll_interval_ms": poll_interval_ms,
                "poll_interval_us": poll_interval_us,
            })

        def status(self):
            return SimpleNamespace(as_dict=lambda: {"state": "capturing", "session_id": "stationary-1"})

        def cancel(self):
            calls.append(("cancel", None))
            return SimpleNamespace(as_dict=lambda: {"state": "cancelled", "finalization": {"sealed": True}})

        def finalize(self):
            calls.append(("finalize", None))
            return SimpleNamespace(as_dict=lambda: {"state": "completed", "finalization": {"sealed": True}})

    state = SimpleNamespace(
        stationary_encoder_capture=FakeCapture(),
        start_stationary_encoder_capture=lambda interval=None, *, poll_interval_us=None: (
            state.stationary_encoder_capture.start(
                poll_interval_ms=interval,
                poll_interval_us=poll_interval_us,
            ).as_dict()
        ),
        finish_stationary_encoder_capture=lambda *, cancel: (
            state.stationary_encoder_capture.cancel()
            if cancel
            else state.stationary_encoder_capture.finalize()
        ).as_dict(),
    )
    server, thread, base_url = _serve_api(state)
    try:
        start = Request(
            f"{base_url}/api/experiment/encoder-poll-capture",
            data=b'{"action":"start","poll_interval_ms":50}',
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(start, timeout=2) as response:
            assert json.load(response)["capture"]["state"] == "capturing"

        with urlopen(f"{base_url}/api/experiment/encoder-poll-capture/status", timeout=2) as response:
            assert json.load(response)["capture"]["session_id"] == "stationary-1"

        final_headers = _mutation_headers()
        final_request = Request(
            f"{base_url}/api/experiment/encoder-poll-capture",
            data=b'{"action":"finalize"}',
            headers=final_headers,
            method="POST",
        )
        with urlopen(final_request, timeout=2) as response:
            assert json.load(response)["capture"]["finalization"]["sealed"] is True
        replay = Request(
            f"{base_url}/api/experiment/encoder-poll-capture",
            data=b'{"action":"finalize"}',
            headers=final_headers,
            method="POST",
        )
        with urlopen(replay, timeout=2) as response:
            assert json.load(response)["capture"]["state"] == "completed"
        microsecond_start = Request(
            f"{base_url}/api/experiment/encoder-poll-capture",
            data=b'{"action":"start","poll_interval_us":12500}',
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(microsecond_start, timeout=2) as response:
            capture = json.load(response)["capture"]
            assert capture["poll_interval_us"] == 12_500
            assert capture["poll_interval_ms"] is None
        assert calls == [
            ("start", 50, None),
            ("finalize", None),
            ("start", None, 12_500),
        ]
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def test_auto_return_capture_http_lifecycle_and_mutation_replay() -> None:
    calls = []

    class FakeCapture:
        def start(self, *, period_ms=50):
            calls.append(("start", period_ms))
            return SimpleNamespace(as_dict=lambda: {"state": "capturing", "session_id": "auto-1"})

        def status(self):
            return SimpleNamespace(as_dict=lambda: {"state": "capturing", "session_id": "auto-1"})

        def cancel(self):
            calls.append(("cancel", None))
            return SimpleNamespace(as_dict=lambda: {"state": "cancelled", "finalization": {"sealed": True}})

        def finalize(self):
            calls.append(("finalize", None))
            return SimpleNamespace(as_dict=lambda: {"state": "completed", "finalization": {"sealed": True}})

    state = SimpleNamespace(
        auto_return_encoder_capture=FakeCapture(),
        start_auto_return_encoder_capture=lambda period: state.auto_return_encoder_capture.start(
            period_ms=period
        ).as_dict(),
        finish_auto_return_encoder_capture=lambda *, cancel: (
            state.auto_return_encoder_capture.cancel()
            if cancel
            else state.auto_return_encoder_capture.finalize()
        ).as_dict(),
    )
    server, thread, base_url = _serve_api(state)
    try:
        start = Request(
            f"{base_url}/api/experiment/encoder-auto-return-capture",
            data=b'{"action":"start","period_ms":50}',
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(start, timeout=2) as response:
            assert json.load(response)["capture"]["state"] == "capturing"
        with urlopen(f"{base_url}/api/experiment/encoder-auto-return-capture/status", timeout=2) as response:
            assert json.load(response)["capture"]["session_id"] == "auto-1"

        headers = _mutation_headers()
        request = Request(
            f"{base_url}/api/experiment/encoder-auto-return-capture",
            data=b'{"action":"finalize"}',
            headers=headers,
            method="POST",
        )
        with urlopen(request, timeout=2) as response:
            assert json.load(response)["capture"]["finalization"]["sealed"] is True
        replay = Request(
            f"{base_url}/api/experiment/encoder-auto-return-capture",
            data=b'{"action":"finalize"}',
            headers=headers,
            method="POST",
        )
        with urlopen(replay, timeout=2) as response:
            assert json.load(response)["capture"]["state"] == "completed"
        assert calls == [("start", 50), ("finalize", None)]
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


class _QuietHandler(Handler):
    def log_message(self, format: str, *args: object) -> None:
        pass


def _serve_api(state: object) -> tuple[ThreadingHTTPServer, Thread, str]:
    if not hasattr(state, "_mutation_idempotency"):
        state._mutation_idempotency = MutationIdempotencyGate(TEST_CONTROL_OWNER_ID)
    server = ThreadingHTTPServer(("127.0.0.1", 0), _QuietHandler)
    server.state = state  # type: ignore[attr-defined]
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, thread, f"http://127.0.0.1:{server.server_port}"


def test_status_snapshot_exposes_owner_epoch_and_clock(monkeypatch) -> None:
    api = object.__new__(ApiState)
    api._status_lock = threading.Lock()
    api._status_payload = {"status_refreshing": False}
    api._status_updated_at = time.monotonic()
    api.system_health_snapshot = lambda: {}
    api.observability_snapshot = lambda: {}
    api.experiment_runtime = SimpleNamespace(snapshot=lambda: {})
    expected_motion_snapshot = PlannedMotionRuntime().snapshot()
    api.motion_runtime = SimpleNamespace(
        has_active_motion=lambda: False,
        snapshot=lambda: expected_motion_snapshot,
    )
    api._encoder_feedback_payload = lambda: {}
    api.runtime_identity = {"process_instance_id": TEST_CONTROL_OWNER_ID}
    monkeypatch.setattr(state_diagnostics, "_read_imu_observer_status", lambda: {})

    snapshot = api.status_snapshot()

    assert snapshot["control_owner_instance_id"] == TEST_CONTROL_OWNER_ID
    assert isinstance(snapshot["control_owner_time_unix_ms"], int)
    assert snapshot["control_owner_time_unix_ms"] > 0
    assert snapshot["motion_control"] == expected_motion_snapshot

    api.status_snapshot = lambda: dict(snapshot)
    api._status_response_cache = control_api_module.StatusResponseCache(api._build_status_response, ttl_seconds=0.0)
    monkeypatch.setattr(state_helpers, "camera_status", lambda: {})
    server, thread, base_url = _serve_api(api)
    try:
        with urlopen(f"{base_url}/api/status", timeout=2) as response:
            payload = json.load(response)
        assert payload["gimbal"]["control_owner_instance_id"] == TEST_CONTROL_OWNER_ID
        assert payload["gimbal"]["control_owner_time_unix_ms"] == snapshot["control_owner_time_unix_ms"]
        assert payload["gimbal"]["motion_control"] == expected_motion_snapshot
        assert tuple(payload["gimbal"]["motion_control"]) == tuple(expected_motion_snapshot)
        assert "schema_version" not in payload["gimbal"]["motion_control"]
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_control_mutation_requires_valid_owner_key_and_replays_result() -> None:
    calls: list[int] = []
    state = SimpleNamespace(
        dispatch_motor_command=lambda _path, node_id, _command, **_kwargs: (
            calls.append(node_id) or HTTPStatus.OK,
            {"status": "stopped", "sequence": len(calls)},
        ),
        request_status_refresh=lambda: None,
    )
    server, thread, base_url = _serve_api(state)
    try:
        missing_key = Request(
            f"{base_url}/api/motor/stop",
            data=b'{"node_id":1}',
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(missing_key, timeout=2)
        assert error.value.code == HTTPStatus.PRECONDITION_REQUIRED

        duplicate_key_connection = HTTPConnection("127.0.0.1", server.server_port, timeout=2)
        body = b'{"node_id":1}'
        duplicate_key_connection.putrequest("POST", "/api/motor/stop")
        duplicate_key_connection.putheader("Content-Type", "application/json")
        duplicate_key_connection.putheader("Content-Length", str(len(body)))
        duplicate_key_connection.putheader("Idempotency-Key", _mutation_headers()["Idempotency-Key"])
        duplicate_key_connection.putheader("Idempotency-Key", _mutation_headers()["Idempotency-Key"])
        duplicate_key_connection.endheaders(body)
        duplicate_key_response = duplicate_key_connection.getresponse()
        assert duplicate_key_response.status == HTTPStatus.BAD_REQUEST
        duplicate_key_response.read()
        duplicate_key_connection.close()

        stale_request = Request(
            f"{base_url}/api/motor/stop",
            data=b'{"node_id":1}',
            headers=_mutation_headers("f" * 32),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(stale_request, timeout=2)
        assert error.value.code == HTTPStatus.CONFLICT
        assert json.loads(error.value.read())["error"] == "stale_control_owner"

        headers = _mutation_headers()
        first_request = Request(
            f"{base_url}/api/motor/stop",
            data=b'{"node_id":1}',
            headers=headers,
            method="POST",
        )
        with urlopen(first_request, timeout=2) as response:
            first = json.load(response)
            assert response.status == HTTPStatus.OK
        with urlopen(first_request, timeout=2) as response:
            replay = json.load(response)
            assert response.status == HTTPStatus.OK
        assert replay == first
        assert calls == [1]

        conflicting_request = Request(
            f"{base_url}/api/motor/stop",
            data=b'{"node_id":2}',
            headers=headers,
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(conflicting_request, timeout=2)
        with error.value:
            assert error.value.code == HTTPStatus.CONFLICT
        assert calls == [1]
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_motor_power_mutation_uses_owner_key_gate() -> None:
    calls: list[tuple[bool, bool]] = []
    state = SimpleNamespace(
        set_motor_power=lambda enabled, *, manual_confirmation: calls.append(
            (enabled, manual_confirmation)
        )
        or {"status": "accepted", "enabled": enabled},
        request_status_refresh=lambda: None,
    )
    server, thread, base_url = _serve_api(state)
    try:
        request = Request(
            f"{base_url}/api/power/motor",
            data=b'{"enabled":false,"manual_confirmation":true}',
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(request, timeout=2) as response:
            payload = json.load(response)
            assert response.status == HTTPStatus.OK
        assert payload["enabled"] is False
        assert calls == [(False, True)]
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def _fake_auto_return_api() -> tuple[ApiState, list[tuple[int, int]]]:
    api = object.__new__(ApiState)
    api._motor_command_gate = threading.RLock()
    api._experiment_lock = threading.RLock()
    api._experiment_session_id = None
    api._mutation_idempotency = MutationIdempotencyGate(TEST_CONTROL_OWNER_ID)
    api.motion_runtime = SimpleNamespace(has_active_motion=lambda: False)
    api._active_speed_nodes = lambda: []
    api.motor_power = SimpleNamespace(read=lambda: SimpleNamespace(logical_on=True))
    api._control_priority = threading.Event()
    api.io_lock = threading.Lock()
    bus = object()
    calls: list[tuple[int, int]] = []
    axis = {
        "auto_return_sample_count": 0,
        "auto_return_measured_rate_hz": None,
        "auto_return_mean_period_seconds": None,
        "auto_return_latest_age_seconds": None,
        "latest": None,
    }
    owner = SimpleNamespace(
        bus=bus,
        running=True,
        encoder_feedback=SimpleNamespace(
            configure_auto_return=lambda node_id, *, period_ms: calls.append((node_id, period_ms))
        ),
        feedback_snapshot=lambda: {"state": "running", "axes": {"1": dict(axis), "2": dict(axis)}},
    )
    api._can_session = FakeCanSession(owner, bus)
    api.bus_session = lambda: nullcontext(bus)
    api._record_event = lambda *_args, **_kwargs: None
    return api, calls


def test_encoder_auto_return_api_reports_measured_rx_and_interlocks() -> None:
    api, calls = _fake_auto_return_api()
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motor/encoder-auto-return",
            data=b'{"node_id":1,"period_ms":20}',
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(request, timeout=2) as response:
            configured = json.load(response)
            assert response.status == HTTPStatus.OK
        assert calls == [(1, 20)]
        assert configured["configuration_acknowledged"] is True
        assert configured["rx_measurement"]["state"] == "waiting_for_first_auto_return_sample"
        assert configured["rx_measurement"]["measured_rate_hz"] is None

        api._experiment_session_id = "active-session"
        blocked_request = Request(
            f"{base_url}/api/motor/encoder-auto-return",
            data=b'{"node_id":1,"period_ms":0}',
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(blocked_request, timeout=2)
        assert error.value.code == HTTPStatus.CONFLICT
        assert json.loads(error.value.read())["reason"] == "a CAN experiment owns the control channel"
        assert calls == [(1, 20)]
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


@pytest.mark.parametrize("interlock", ["motion", "speed_lease", "power_off"])
def test_encoder_auto_return_api_refuses_other_motion_interlocks(interlock: str) -> None:
    api, calls = _fake_auto_return_api()
    if interlock == "motion":
        api.motion_runtime.has_active_motion = lambda: True
    elif interlock == "speed_lease":
        api._active_speed_nodes = lambda: [2]
    else:
        api.motor_power.read = lambda: SimpleNamespace(logical_on=False)

    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motor/encoder-auto-return",
            data=b'{"node_id":2,"period_ms":25}',
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=2)
        assert error.value.code == HTTPStatus.CONFLICT
        assert json.loads(error.value.read())["status"] == "blocked"
        assert calls == []
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


@pytest.mark.parametrize(
    "payload",
    [b'{"node_id":3,"period_ms":20}', b'{"node_id":1,"period_ms":65536}', b'{"node_id":true,"period_ms":20}'],
)
def test_encoder_auto_return_api_rejects_invalid_axis_and_period(payload: bytes) -> None:
    api, calls = _fake_auto_return_api()
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motor/encoder-auto-return",
            data=payload,
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=2)
        with error.value:
            assert error.value.code == HTTPStatus.BAD_REQUEST
        assert calls == []
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_explicit_motor_power_on_reconciles_auto_return_through_existing_owner() -> None:
    class FakeBus:
        def __init__(self) -> None:
            self.frames: queue.Queue[CanFrame] = queue.Queue()
            self.sent: list[CanFrame] = []
            self.rx_owner: object | None = None
            self.closed = False

        def __enter__(self):
            return self

        def claim_receive_owner(self, owner: object) -> None:
            self.rx_owner = owner

        def release_receive_owner(self, owner: object) -> None:
            assert owner is self.rx_owner
            self.rx_owner = None

        def send(self, frame: CanFrame, *, timeout: float = 1.0, deadline_monotonic=None) -> None:
            del timeout, deadline_monotonic
            self.sent.append(frame)
            payload = bytes((0x01, frame.data[1], 0x01))
            checksum = (frame.arbitration_id + sum(payload)) & 0xFF
            self.frames.put(CanFrame(frame.arbitration_id, payload + bytes((checksum,))))

        def receive(self, timeout: float, *, owner: object | None = None):
            assert owner is self.rx_owner
            try:
                return self.frames.get(timeout=timeout)
            except queue.Empty:
                return None

        def close(self) -> None:
            assert self.rx_owner is None
            self.closed = True

    class FakePower:
        def __init__(self) -> None:
            self.enabled = False

        def read(self):
            return GpioState(17, int(self.enabled), self.enabled, "GPIO17")

        def set(self, enabled: bool):
            self.enabled = enabled
            return self.read()

    api = bare_api()
    bus = FakeBus()
    api.io_lock = threading.Lock()
    api._can_session = control_api_module.CanBusSessionService(
        control_api_module.CanBusSessionPorts(
            open_bus=lambda: bus,
            motor_power_is_on=lambda: api.motor_power.read().logical_on,
            record_event=lambda *_args, **_kwargs: None,
            mark_transport_recovering=lambda: None,
        )
    )
    api.channel = "fake"
    api._transport_lock = threading.Lock()
    api._can_reopen_count = 0
    api._can_transport_state = "not_required"
    api.open_bus = lambda: bus
    api.motor_power = FakePower()
    api._clear_speed_leases = lambda **_kwargs: None
    api._publish_motor_power_observation = lambda *_args, **_kwargs: None
    actual_bus_session = ApiState.bus_session.__get__(api, ApiState)

    @contextmanager
    def assert_locked_bus_session():
        assert api.io_lock.locked(), "power-on CAN owner reconciliation must hold io_lock"
        with actual_bus_session() as active_bus:
            yield active_bus

    api.bus_session = assert_locked_bus_session
    api._motor_power_service = api._build_motor_power_service()

    result = api.set_motor_power(True)

    assert result["enabled"] is True
    assert result["status"] == "ok"
    assert result["encoder_auto_return_reconciliation"] == {"state": "disabled_acknowledged"}
    assert [frame.data[0] for frame in bus.sent] == [0x01, 0x01]
    assert api.current_can_owner().feedback_snapshot()["axes"]["1"]["auto_return_state"] == "disabled"

    api._drop_bus()
    assert bus.closed


def test_status_reports_auto_return_unknown_before_can_owner_starts() -> None:
    api = object.__new__(ApiState)
    api._can_session = FakeCanSession()
    feedback = api._encoder_feedback_payload()
    assert feedback["state"] == "not_started"
    assert feedback["axes"]["1"]["auto_return_state"] == "unknown"
    assert feedback["axes"]["1"]["auto_return_uncertain"] is True
    assert feedback["axes"]["1"]["latest"] is None


@pytest.mark.parametrize(
    ("capture_reserved", "expected_request_next"),
    [(False, True), (True, False)],
)
def test_background_status_refresh_suppresses_poll_producer_only_during_capture(
    monkeypatch: pytest.MonkeyPatch,
    capture_reserved: bool,
    expected_request_next: bool,
) -> None:
    api = bare_api()
    api.io_lock = threading.Lock()
    api.channel = "fake"
    api.motor_power = SimpleNamespace(
        read=lambda: GpioState(17, 1, True, "GPIO17 high")
    )
    api._control_priority = threading.Event()
    api._axis_retry_after = {1: 0.0, 2: 0.0}
    api._axis_status_cache = {}
    api._axis_status_lock = threading.Lock()
    api._active_speed_nodes = lambda: []
    api._speed_safety_payload = lambda: {"axes": {}}
    api._transport_lock = threading.Lock()
    api._can_transport_state = "ready"
    api._can_failure_streak = 0
    api._can_last_success_at = 0.0
    api._can_last_error = None
    api._can_reopen_count = 0
    api.bus_session = lambda: nullcontext(FakeStatusBus())
    api._stationary_encoder_capture_reserved = capture_reserved
    api._update_encoder_velocity = lambda *_args, **_kwargs: {
        "state": "warming",
        "sample_count": 1,
        "window_seconds": 0.0,
        "delta_counts": None,
        "rpm": 0.0,
        "degrees_per_second": 0.0,
    }
    requests: list[tuple[int, bool]] = []

    class FakeStatusBus:
        def read_enable(self, _node_id: int, *, timeout: float) -> bool:
            return False

        def read_multi_turn_encoder(self, node_id: int, *, timeout: float):
            return SimpleNamespace(value=100, carry=0, cumulative_counts=100, cumulative_degrees=2.2)

        def read_encoder(self, node_id: int, *, timeout: float):
            return SimpleNamespace(axis=100, motor_degrees=2.2)

        def read_speed(self, node_id: int, *, timeout: float):
            return SimpleNamespace(rpm=0)

        def read_angle_error(self, node_id: int, *, timeout: float) -> float:
            return 0.0

    def read_raw_observation(_bus, _owner, node_id, *, timeout, request_next, **_kwargs):
        requests.append((node_id, request_next))
        return {
            "raw_counts_0x35": 100,
            "received_at_monotonic_seconds": time.monotonic(),
            "sequence": 1,
        }

    monkeypatch.setattr(state_motion_loop, "read_raw_encoder_observation", read_raw_observation)

    snapshot = api.motor_status()

    assert [request for _, request in requests] == [expected_request_next, expected_request_next]
    assert [node_id for node_id, _ in requests] == [1, 2]
    assert [axis["raw_encoder_counts"] for axis in snapshot["axes"]] == [100, 100]


def test_reserved_status_read_preserves_prior_inflight_poll_sample(monkeypatch: pytest.MonkeyPatch) -> None:
    """A pre-reservation response remains observable without being paired to a new request."""
    api = bare_api()
    api._stationary_encoder_capture_reserved = True
    calls: list[bool] = []
    prior_sample = {
        "node_id": 1,
        "source": "poll",
        "request_sequence": 17,
        "sequence": 42,
        "raw_encoder_counts": 100,
    }

    def read_raw_observation(_bus, _owner, _node_id, *, request_next, **_kwargs):
        calls.append(request_next)
        return prior_sample

    monkeypatch.setattr(state_motion_loop, "read_raw_encoder_observation", read_raw_observation)

    observed = api._raw_encoder_observation(
        object(), 1, timeout=0.01, request_next=True
    )

    assert calls == [False]
    assert observed["source"] == "poll"
    assert observed["request_sequence"] == 17
    assert observed["sequence"] == 42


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


def test_invalid_trace_query_returns_400_instead_of_service_unavailable() -> None:
    state = SimpleNamespace(motion_runtime=PlannedMotionRuntime())
    server, thread, base_url = _serve_api(state)
    try:
        with pytest.raises(HTTPError) as error:
            urlopen(f"{base_url}/api/motion/position/speed-trace?axis=not-an-axis", timeout=2)
        assert error.value.code == 400
        payload = json.loads(error.value.read())
        assert payload["error"] == "ValueError"
        assert "invalid literal" in payload["message"]
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_motor_subdivision_diagnostic_route_returns_axis_readback() -> None:
    state = SimpleNamespace(
        read_motor_subdivision=lambda axis: {
            "status": "ok",
            "node_id": axis,
            "motor_subdivision": 12,
        }
    )
    server, thread, base_url = _serve_api(state)
    try:
        with urlopen(f"{base_url}/api/diagnostics/motor-subdivision?axis=2", timeout=2) as response:
            payload = json.loads(response.read())
        assert payload["node_id"] == 2
        assert payload["motor_subdivision"] == 12
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


@pytest.mark.parametrize("study", ("motion-speed-ladder", "motion-duration-study"))
def test_retired_study_routes_return_gone_and_cannot_start_or_cancel_motion(study: str) -> None:
    calls: list[object] = []
    state = SimpleNamespace(
        _motor_command_gate=threading.RLock(),
        stationary_capture_experiment_conflict=lambda: calls.append("preflight") or None,
    )
    server, thread, base_url = _serve_api(state)
    try:
        for route in (f"/api/experiment/{study}", f"/api/experiment/{study}/status"):
            for action in ("start", "cancel"):
                for headers in (_mutation_headers(), {"Content-Type": "application/json"}):
                    request = Request(
                        f"{base_url}{route}",
                        data=json.dumps({"action": action, "seed": 7}).encode(),
                        headers=headers,
                        method="POST",
                    )
                    with pytest.raises(HTTPError) as error:
                        urlopen(request, timeout=2)
                    assert error.value.code == HTTPStatus.GONE
                    body = json.loads(error.value.read())
                    assert body["error"] == "study_retired"
                    assert body["replacement"] == "/api/experiment/phase1-rate-study"
            with pytest.raises(HTTPError) as error:
                urlopen(f"{base_url}{route}", timeout=2)
            assert error.value.code == HTTPStatus.GONE
            assert json.loads(error.value.read())["error"] == "study_retired"
        assert calls == []
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_duration_study_manifest_and_artifact_routes_remain_read_only(tmp_path: Path) -> None:
    from gimbalctl.motion.studies.duration_archive import MotionDurationStudyArchiveReader

    session_id = "0b8cf2f1-6b0e-4a0c-9d2f-3f6c9d6a1e11"
    session = tmp_path / f"motion-duration-20261005T000000Z-{session_id}"
    session.mkdir()
    (session / "summary.json").write_text('{"historical": true}\n', encoding="utf-8")
    manifest = {
        "schema": "pan-tilt-gimbal.motion-duration-study.manifest.v1",
        "session_id": session_id,
        "artifacts": {"summary.json": {"sha256": "x"}},
    }
    (session / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    state = SimpleNamespace(motion_duration_study_archive=MotionDurationStudyArchiveReader(tmp_path))
    server, thread, base_url = _serve_api(state)
    try:
        with urlopen(
            f"{base_url}/api/experiment/motion-duration-study/manifest?session_id={session_id}",
            timeout=2,
        ) as response:
            assert json.load(response)["manifest"] == manifest
        with urlopen(
            f"{base_url}/api/experiment/motion-duration-study/artifact?session_id={session_id}&path=summary.json",
            timeout=2,
        ) as response:
            assert response.read() == b'{"historical": true}\n'
        with pytest.raises(HTTPError) as error:
            urlopen(
                f"{base_url}/api/experiment/motion-duration-study/artifact?session_id={session_id}&path=other.json",
                timeout=2,
            )
        assert error.value.code == HTTPStatus.NOT_FOUND
        assert not hasattr(state, "motion_duration_study_runtime")
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_speed_ladder_manifest_and_artifact_routes_remain_read_only(tmp_path: Path) -> None:
    from gimbalctl.motion.studies.speed_ladder_archive import MotionSpeedLadderArchiveReader

    session_id = "f55d8d38-8ebf-4b55-87bf-9c75d06a5fd9"
    session = tmp_path / f"motion-speed-ladder-20261005T000000Z-{session_id}"
    session.mkdir()
    (session / "summary.json").write_text('{"historical": true}\n', encoding="utf-8")
    manifest = {
        "schema": "pan-tilt-gimbal.motion-speed-ladder.archive.v1",
        "session_id": session_id,
        "files": [{"path": "summary.json"}],
    }
    (session / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    state = SimpleNamespace(motion_speed_ladder_archive=MotionSpeedLadderArchiveReader(tmp_path))
    server, thread, base_url = _serve_api(state)
    try:
        with urlopen(
            f"{base_url}/api/experiment/motion-speed-ladder/manifest?session_id={session_id}",
            timeout=2,
        ) as response:
            assert json.load(response)["manifest"] == manifest
        with urlopen(
            f"{base_url}/api/experiment/motion-speed-ladder/artifact?session_id={session_id}&path=summary.json",
            timeout=2,
        ) as response:
            assert response.read() == b'{"historical": true}\n'
        assert not hasattr(state, "motion_speed_ladder_runtime")
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def _status_loop_api(recycle):
    api = object.__new__(ApiState)
    api._status_stop = threading.Event()
    api._status_wakeup = threading.Event()
    api._status_lock = threading.Lock()
    api._status_payload = None
    api._status_updated_at = None
    iterations = []

    def motor_status():
        iterations.append(len(iterations))
        if len(iterations) >= 3:
            api._status_stop.set()
        return {"axes": [], "motor_power": {"enabled": True}}

    api.motor_status = motor_status
    api._update_can_transport_health = lambda payload: None
    api._recycle_bus_if_needed = recycle
    api._observe_status_health = lambda payload: None
    api._speed_safety_payload = lambda: {}
    api._can_transport_payload = lambda: {"state": "degraded"}
    api._encoder_feedback_payload = lambda: {}
    api._record_event = lambda *_args, **_kwargs: None
    api._status_wakeup.set()
    return api, iterations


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


def test_limits_and_preview_routes_expose_the_runtime_and_apply_panel_changes() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    server, thread, base_url = _serve_api(api)
    try:
        with urlopen(f"{base_url}/api/motion/limits", timeout=2) as response:
            overview = json.load(response)
        pan = overview["axes"]["1"]
        assert pan["editable"] is True and pan["current"]["max_velocity_dps"] == 15.0
        assert pan["f5"]["driver_max_motor_rpm"] == 3000

        request = Request(
            f"{base_url}/api/motion/limits",
            data=json.dumps({"node_id": 1, "max_acceleration_dps2": 60.0, "max_jerk_dps3": 300.0}).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(request, timeout=2) as response:
            changed = json.load(response)
        assert changed["status"] == "ok" and changed["max_acceleration_dps2"] == 60.0
        with urlopen(f"{base_url}/api/motion/limits", timeout=2) as response:
            assert json.load(response)["axes"]["1"]["current"]["max_jerk_dps3"] == 300.0

        too_high = Request(
            f"{base_url}/api/motion/limits",
            data=json.dumps({"node_id": 1, "max_velocity_dps": 5000}).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as rejected:
            urlopen(too_high, timeout=2)
        assert rejected.value.code in {400, 409}

        with urlopen(f"{base_url}/api/motion/position/preview?pan=30&tilt=20&t_ref=60&rate=100&points=120", timeout=2) as response:
            preview = json.load(response)
        assert preview["status"] == "ok" and len(preview["time"]) == 120
        assert preview["axes"]["1"]["limits"]["max_acceleration_dps2"] == 60.0, "the preview uses the live limits"
        assert preview["axes"]["1"]["position"][-1] == pytest.approx(30.0, abs=1e-5)
        with pytest.raises(HTTPError) as bad:
            urlopen(f"{base_url}/api/motion/position/preview?pan=30&tilt=20&t_ref=60&rate=250", timeout=2)
        assert bad.value.code == 400
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def _status_api(monkeypatch, pad: int = 4000):
    api = object.__new__(ApiState)
    builds: list[int] = []

    def snapshot():
        builds.append(1)
        return {"n": len(builds), "pad": "x" * pad}

    api.status_snapshot = snapshot
    api._status_response_cache = control_api_module.StatusResponseCache(api._build_status_response, ttl_seconds=60.0)
    monkeypatch.setattr(state_helpers, "camera_status", lambda: {})
    return api, builds


def test_status_is_built_once_for_many_pollers_and_served_with_etag_and_gzip(monkeypatch) -> None:
    import gzip
    from http.client import HTTPConnection

    api, builds = _status_api(monkeypatch)
    server, thread, base_url = _serve_api(api)
    try:
        host, port = base_url.removeprefix("http://").split(":")
        connection = HTTPConnection(host, int(port), timeout=3)
        # Several requests reuse one TCP connection (keep-alive).
        connection.request("GET", "/api/status", headers={"Accept-Encoding": "gzip"})
        first = connection.getresponse()
        raw = first.read()
        socket_before = connection.sock
        assert first.getheader("Content-Encoding") == "gzip" and len(raw) < 1000
        payload = json.loads(gzip.decompress(raw))
        assert payload["gimbal"]["n"] == 1
        etag = first.getheader("ETag")
        connection.request("GET", "/api/status", headers={"If-None-Match": etag})
        second = connection.getresponse()
        assert second.status == 304 and second.read() == b""
        connection.request("GET", "/api/status")
        third = connection.getresponse()
        assert json.loads(third.read())["gimbal"]["n"] == 1 and third.getheader("Content-Encoding") is None
        assert connection.sock is socket_before and len(builds) == 1
        # Health reuses the same build.
        connection.request("GET", "/api/health")
        assert connection.getresponse().read() and len(builds) == 1
        connection.close()
    finally:
        server.shutdown()
        thread.join(2)
        server.server_close()


def test_events_and_mutations_invalidate_the_shared_status(monkeypatch) -> None:
    api, builds = _status_api(monkeypatch, pad=10)
    api.status_response()
    api.status_response()
    assert len(builds) == 1
    api.invalidate_status_response()
    api.status_response()
    assert len(builds) == 2


def test_a_published_status_sweep_and_the_post_mutation_placeholder_both_invalidate_the_cache(monkeypatch) -> None:
    import threading

    api, builds = _status_api(monkeypatch, pad=10)
    api._status_lock = threading.Lock()
    api._status_wakeup = threading.Event()
    api._initial_status = lambda: {"status_refreshing": True}
    api.status_response()
    assert len(builds) == 1
    # A stop wipes the readback to the placeholder: readers must rebuild, not reuse the old body.
    api.request_status_refresh()
    api.status_response()
    assert len(builds) == 2
    api.status_response()
    assert len(builds) == 2

    # The sweep that replaces the placeholder is visible immediately, not after the cache TTL.
    api.motor_status = lambda: {"axes": [], "status_refreshing": False}
    api._update_can_transport_health = lambda payload: None
    api._recycle_bus_if_needed = lambda payload: None
    api._observe_status_health = lambda payload: None
    api._speed_safety_payload = lambda: {}
    api._can_transport_payload = lambda: {}
    api._encoder_feedback_payload = lambda: {}
    api._refresh_status_once()
    api.status_response()
    assert len(builds) == 3
