"""Shared test fixtures, fake implementations, and helper functions for motion API tests."""

from __future__ import annotations

import math
import threading
import time
import uuid
from contextlib import nullcontext
from http.server import ThreadingHTTPServer
from threading import Thread
from types import SimpleNamespace

import gimbal_control_api as control_api_module
from control_runtime import state_constants, state_helpers
from gimbal_control_api import ApiState, Handler
from gimbalctl.can.f5_pacer_constants import STATUS_FENCED, STATUS_SENT
from gimbalctl.can.f5_pacer_protocol import FrameReceipt, StreamFrame
from gimbalctl.motion.coordinated_planner import CoordinatedWaypointPlanner
from gimbalctl.motion.runtime import PlannedMotionRuntime
from gimbalctl.motion.value_types import AxisLimits
from gimbalctl.service.mutation_idempotency import MutationIdempotencyGate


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
        self.on_emit = None  # called with each frame the stand-in "writes", in wire order (a servo answering a poll)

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
            self.fenced.extend(FrameReceipt(f.frame_id, f.node_id, STATUS_FENCED, 0, 0, kind=f.kind) for f in dropped)

    def drain_receipts(self) -> list[FrameReceipt]:
        now = time.monotonic_ns()
        with self.lock:
            receipts, self.fenced = self.fenced, []
            if self.hold:
                return receipts
            due = [frame for frame in self.pending if frame.deadline_ns <= now]
            self.pending = [frame for frame in self.pending if frame.deadline_ns > now]
        if self.on_emit is not None:
            for frame in due:
                self.on_emit(frame)
        return receipts + [
            FrameReceipt(f.frame_id, f.node_id, STATUS_SENT, f.deadline_ns + 10_000, f.deadline_ns + 40_000, kind=f.kind)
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
