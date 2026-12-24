"""Fixtures for ApiState construction."""

from __future__ import annotations

import threading
from contextlib import contextmanager
from types import SimpleNamespace

import gimbal_control_api as control_api_module
from control_runtime import state_constants
from control_runtime.control_event_journal import ControlEventJournal
from control_runtime.state_constants import AXES, MOTOR_POWER_GPIO
from gimbal_control_api import ApiState, EncoderVelocityEstimator
from gimbalctl.motion.runtime import PlannedMotionRuntime


def bare_state() -> ApiState:
    state = object.__new__(ApiState)
    # Match the owner lookup contract without duplicating session state.
    state._can_session = SimpleNamespace(
        current_owner=lambda: None,
        current_bus=lambda: None,
        current_pacer=lambda: None,
    )
    state.motion_runtime = PlannedMotionRuntime()
    state.io_lock = threading.Lock()
    state.speed_lease_registry = control_api_module.SpeedLeaseRegistry(
        AXES,
        lease_seconds=state_constants.SPEED_LEASE_SECONDS,
    )
    state._can_enabled_cache = {node_id: None for node_id in AXES}
    state._can_enabled_lock = threading.Lock()
    state.motor_power = SimpleNamespace(
        read=lambda: SimpleNamespace(
            pin=MOTOR_POWER_GPIO,
            physical_level=1,
            logical_on=True,
            raw="17: op -- pd | hi",
        )
    )
    state._control_priority = threading.Event()
    state.motion_runtime = PlannedMotionRuntime()
    state._motor_command_gate = threading.RLock()
    state._position_setpoint_gate = threading.RLock()
    state._experiment_lock = threading.RLock()
    state._experiment_session_id = None
    state._experiment_motion_mode = None
    idle_capture = SimpleNamespace(
        status=lambda: SimpleNamespace(as_dict=lambda: {
            "state": "idle", "evidence": None, "finalization": None,
            "disable_acknowledged": {},
        })
    )
    state.stationary_encoder_capture = idle_capture
    state.auto_return_encoder_capture = idle_capture
    state.encoder_capture_coordinator = control_api_module.EncoderCaptureCoordinator(
        control_api_module.EncoderCaptureCoordinatorPorts(
            motor_command_gate=state._motor_command_gate,
            polling_capture=lambda: state.stationary_encoder_capture,
            auto_return_capture=lambda: state.auto_return_encoder_capture,
            record_event=lambda *args, **kwargs: None,
        )
    )
    state._axis_status_lock = threading.Lock()
    state._axis_status_cache = {}
    state._axis_retry_after = {node_id: 0.0 for node_id in AXES}
    state._encoder_velocity_estimators = {
        node_id: EncoderVelocityEstimator() for node_id in AXES
    }
    state._motion_health_lock = threading.Lock()
    from control_runtime.state_helpers import MotionHealth

    state._motion_health = {node_id: MotionHealth() for node_id in AXES}
    state._speed_trace = state._build_speed_motion_trace()
    state._transport_lock = threading.Lock()
    state._can_transport_state = "not_required"
    state._can_last_success_at = 0.0
    state._can_last_error = None
    state._can_failure_streak = 0
    state._can_reopen_count = 0
    state._status_failure_streak = 0
    state._event_lock = threading.Lock()
    state._event_journal = ControlEventJournal(None, history_limit=256, max_bytes=4 * 1024 * 1024)
    state._last_power_transition = None
    state.position_control_service = state._build_position_control_service()
    return state


def claimed(state: ApiState, axis: int = 1) -> str:
    """Make the test the axis's operator, whoever held it before."""

    claim = state.speed_lease_registry.take_over(axis, state.speed_lease_registry.snapshot(axis).operator_claim)
    assert claim is not None
    return claim


def speed_state_with_fake_bus(bus: object) -> ApiState:
    state = bare_state()
    state.io_lock = threading.Lock()
    state._can_enabled_cache = {node_id: True for node_id in AXES}
    state.motor_power = type(
        "FakePower",
        (),
        {
            "read": lambda self: SimpleNamespace(
                pin=17,
                physical_level=1,
                logical_on=True,
                raw="17: op -- pd | hi",
            )
        },
    )()

    @contextmanager
    def fake_session():
        yield bus

    state.bus_session = fake_session
    state._motor_power_service = state._build_motor_power_service()
    return state
