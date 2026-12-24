#!/usr/bin/env python3
"""Pi-side control API for the two-axis SERVO42D gimbal and camera live view.

The camera integration is intentionally only a live WebRTC service switch;
there is no recording, retention, file listing, or download path here.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import shutil
import stat
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.can.bus import SlcanBus, find_canable_channel  # noqa: E402
from gimbalctl.can.errors import GimbalCanError  # noqa: E402
from gimbalctl.service.mutation_idempotency import MutationIdempotencyGate, request_deadline, validate_idempotency_key  # noqa: E402
from gimbalctl.can.f5_pacer_stream import PacedF5Stream  # noqa: E402
from gimbalctl.service.status_response_cache import RESPONSE_AGE_HEADER, StatusResponseCache  # noqa: E402
from gimbalctl.encoder.velocity import EncoderVelocityEstimator, EncoderVelocityTracker  # noqa: E402
from gimbalctl.encoder.feedback_models import AutoReturnCleanupError  # noqa: E402
from gimbalctl.encoder.stationary_capture import StationaryEncoderCaptureService  # noqa: E402
from gimbalctl.encoder.auto_return_capture import AutoReturnEncoderCaptureService  # noqa: E402
import control_runtime.encoder_auto_return_capture_routes as encoder_auto_return_capture_routes  # noqa: E402
import control_runtime.encoder_poll_capture_routes as encoder_poll_capture_routes  # noqa: E402
import phase1_api.candidate_routes as phase1_candidate_routes  # noqa: E402
from phase1_api.candidate_api_adapter import Phase1CandidateApiAdapter  # noqa: E402
from phase1_api.candidate_service import Phase1CandidateService  # noqa: E402
import phase1_api.study_routes as phase1_study_routes  # noqa: E402
from phase1_api.study_api_adapter import Phase1StudyApiAdapter  # noqa: E402
from phase1_api.study_service import Phase1StudyService  # noqa: E402
from control_runtime.position_command_writer import PositionCommandWriter  # noqa: E402
from control_runtime.can_bus_session import CanBusSessionPorts, CanBusSessionService  # noqa: E402
from control_runtime.encoder_capture_coordinator import (  # noqa: E402
    EncoderCaptureCoordinator,
    EncoderCaptureCoordinatorPorts,
)
from control_runtime.speed_lease_registry import SpeedLeaseRegistry  # noqa: E402
from gimbalctl.motion.speed_units import (  # noqa: E402
    F6SpeedCommand,
    motor_rpm_to_platform_rad_s,
    platform_rad_s_to_f6,
)
from gimbalctl.hardware.gpio import GpioError, GpioState, PinctrlLine  # noqa: E402
from gimbalctl.sweep.runtime import SineSweepRuntime  # noqa: E402
from gimbalctl.sweep.runtime_records import SweepRuntimeError  # noqa: E402
from gimbalctl.motion.studies.speed_ladder_archive import MotionSpeedLadderArchiveReader  # noqa: E402
from gimbalctl.motion.studies.duration_archive import MotionDurationStudyArchiveReader  # noqa: E402
from gimbalctl.motion.runtime import PlannedMotionRuntime  # noqa: E402
from gimbalctl.motion.value_types import CommandRefused  # noqa: E402
from gimbalctl.service.release_identity import runtime_release_identity  # noqa: E402
import gimbal_camera_host  # noqa: E402
from control_runtime.control_event_journal import ControlEventJournal  # noqa: E402

from control_runtime.state_can_transport import ApiStateCanTransportMixin  # noqa: E402
from control_runtime.state_constants import (  # noqa: E402
    API_SHUTDOWN_AUTO_RETURN_RETRY_INTERVAL_SECONDS,
    API_SHUTDOWN_AUTO_RETURN_RETRY_SECONDS,
    API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS,
    API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS,
    API_SHUTDOWN_WORKER_JOIN_TIMEOUTS_SECONDS,
    AXES,
    CAN_STATUS_TIMEOUT,
    EVENT_STATUS_LIMIT,
    MANUAL_POWER_CUT_CONFIRMATION_FIELD,
    MAX_SPEED_RPM,
    MOTOR_POWER_GPIO,
    SPEED_ACCELERATION,
    SPEED_LEASE_SECONDS,
    _CAMERA_STATUS_CACHE,
)
from control_runtime.state_diagnostics import _read_system_health  # noqa: E402
from control_runtime.state_experiment_capture import ApiStateExperimentCaptureMixin  # noqa: E402
from control_runtime.state_f5_stream import ApiStateF5StreamMixin  # noqa: E402
from control_runtime.state_helpers import (  # noqa: E402
    MissingIdempotencyKey,
    MotionHealth,
    _fan_payload,
    _is_control_mutation_path,
    _parse_motion_waypoints,
    _parse_path_rates,
    _parse_t_ref_seconds,
    _validate_axis,
    set_camera_power,
)
from control_runtime.state_motion_loop import ApiStateMotionLoopMixin  # noqa: E402
from control_runtime.state_motor_status import ApiStateMotorStatusMixin  # noqa: E402
from control_runtime.state_position_reference import ApiStatePositionReferenceMixin  # noqa: E402
from control_runtime.state_power import ApiStatePowerMixin  # noqa: E402
from control_runtime.state_shutdown import ApiStateShutdownMixin  # noqa: E402
from control_runtime.state_speed_commands import ApiStateSpeedCommandsMixin  # noqa: E402
from control_runtime.state_speed_safety import ApiStateSpeedSafetyMixin  # noqa: E402
from control_runtime.state_stationary_capture import ApiStateStationaryCaptureMixin  # noqa: E402
from control_runtime.state_status_health import ApiStateStatusHealthMixin  # noqa: E402


RETIRED_STUDY_PATHS = frozenset({
    "/api/experiment/motion-duration-study",
    "/api/experiment/motion-duration-study/status",
    "/api/experiment/motion-speed-ladder",
    "/api/experiment/motion-speed-ladder/status",
})
RETIRED_STUDY_BODY = {
    "status": "error",
    "error": "study_retired",
    "message": (
        "the legacy cap-ladder and duration-study workflows are retired; "
        "archived sessions remain readable through their manifest/artifact routes"
    ),
    "replacement": "/api/experiment/phase1-rate-study",
}


CONTROL_RUNTIME_ARTIFACT_PATHS = (
    ROOT / "src" / "gimbalctl" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "can" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "encoder" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "hardware" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "motion" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "motion" / "studies" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "archive" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "candidate" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "encoder" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "evidence" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "rate" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "service" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "__init__.py",
    ROOT / "tools" / "control_runtime" / "__init__.py",
    ROOT / "tools" / "phase1_api" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "motion" / "axis_calibration.py",
    ROOT / "src" / "gimbalctl" / "motion" / "speed_units.py",
    ROOT / "src" / "gimbalctl" / "can" / "owner_runtime.py",
    ROOT / "src" / "gimbalctl" / "can" / "rx_dispatcher.py",
    ROOT / "src" / "gimbalctl" / "can" / "tx_scheduler.py",
    ROOT / "src" / "gimbalctl" / "encoder" / "feedback.py",
    ROOT / "src" / "gimbalctl" / "encoder" / "feedback_models.py",
    ROOT / "src" / "gimbalctl" / "encoder" / "feedback_polling.py",
    ROOT / "src" / "gimbalctl" / "encoder" / "feedback_auto_return.py",
    ROOT / "src" / "gimbalctl" / "encoder" / "velocity.py",
    ROOT / "src" / "gimbalctl" / "can" / "bus.py",
    ROOT / "src" / "gimbalctl" / "can" / "errors.py",
    ROOT / "src" / "gimbalctl" / "can" / "clock.py",
    ROOT / "src" / "gimbalctl" / "can" / "frames.py",
    ROOT / "src" / "gimbalctl" / "can" / "codec.py",
    ROOT / "src" / "gimbalctl" / "can" / "bus_io.py",
    ROOT / "src" / "gimbalctl" / "can" / "bus_readers.py",
    ROOT / "src" / "gimbalctl" / "can" / "bus_commands.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "analysis.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "runtime.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "runtime_limits.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "runtime_records.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "runtime_signal.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "runtime_health.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "runtime_motion.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "runtime_setup.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "runtime_cells.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "runtime_session.py",
    ROOT / "src" / "gimbalctl" / "sweep" / "runtime_run.py",
    ROOT / "src" / "gimbalctl" / "hardware" / "gpio.py",
    ROOT / "src" / "gimbalctl" / "motion" / "axis_planner.py",
    ROOT / "src" / "gimbalctl" / "motion" / "coordinated_planner.py",
    ROOT / "src" / "gimbalctl" / "motion" / "coordinated_path_planning.py",
    ROOT / "src" / "gimbalctl" / "motion" / "axis_position_state.py",
    ROOT / "src" / "gimbalctl" / "motion" / "profiles.py",
    ROOT / "src" / "gimbalctl" / "motion" / "value_types.py",
    ROOT / "src" / "gimbalctl" / "motion" / "runtime.py",
    ROOT / "src" / "gimbalctl" / "motion" / "runtime_model.py",
    ROOT / "src" / "gimbalctl" / "motion" / "runtime_configuration.py",
    ROOT / "src" / "gimbalctl" / "motion" / "runtime_references.py",
    ROOT / "src" / "gimbalctl" / "motion" / "runtime_execution.py",
    ROOT / "src" / "gimbalctl" / "motion" / "runtime_feedback_cycles.py",
    ROOT / "src" / "gimbalctl" / "motion" / "runtime_telemetry.py",
    ROOT / "src" / "gimbalctl" / "motion" / "runtime_diagnostics.py",
    ROOT / "src" / "gimbalctl" / "motion" / "feedback_cycle.py",
    ROOT / "src" / "gimbalctl" / "motion" / "feedback_cycle_capture.py",
    ROOT / "src" / "gimbalctl" / "motion" / "axis_profiles.py",
    ROOT / "src" / "gimbalctl" / "motion" / "position_feedback.py",
    ROOT / "src" / "gimbalctl" / "motion" / "position_coordinates.py",
    ROOT / "src" / "gimbalctl" / "motion" / "position_controller.py",
    ROOT / "src" / "gimbalctl" / "motion" / "snapshot.py",
    ROOT / "src" / "gimbalctl" / "motion" / "send_trace.py",
    ROOT / "src" / "gimbalctl" / "motion" / "coordinated_retarget.py",
    ROOT / "src" / "gimbalctl" / "motion" / "operator_path.py",
    ROOT / "src" / "gimbalctl" / "motion" / "pointing_geometry.py",
    ROOT / "src" / "gimbalctl" / "motion" / "trajectory_polynomial.py",
    ROOT / "src" / "gimbalctl" / "motion" / "f5_feedforward.py",
    ROOT / "src" / "gimbalctl" / "can" / "f5_pacer.py",
    ROOT / "src" / "gimbalctl" / "can" / "f5_pacer_constants.py",
    ROOT / "src" / "gimbalctl" / "can" / "f5_pacer_protocol.py",
    ROOT / "src" / "gimbalctl" / "can" / "f5_pacer_core.py",
    ROOT / "src" / "gimbalctl" / "can" / "f5_pacer_runner.py",
    ROOT / "src" / "gimbalctl" / "can" / "f5_pacer_stream.py",
    ROOT / "src" / "gimbalctl" / "service" / "status_response_cache.py",
    ROOT / "src" / "gimbalctl" / "motion" / "studies" / "speed_ladder_archive.py",
    ROOT / "src" / "gimbalctl" / "motion" / "studies" / "duration_archive.py",
    ROOT / "src" / "gimbalctl" / "service" / "mutation_idempotency.py",
    ROOT / "src" / "gimbalctl" / "service" / "release_identity.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "archive" / "store.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "archive" / "reader.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "archive" / "sealing.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "archive" / "verification.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "capture_session.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "encoder" / "capture.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "encoder" / "evidence.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "evidence" / "session.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "archive" / "evidence.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "archive" / "evidence_schema.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "evidence" / "window.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "evidence" / "reducer.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "motion_acceptance.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "rate" / "qualification.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "rate" / "workflow.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "path.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "search_policy.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "validation.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "session_ports.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "session_recorder.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "candidate" / "session.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "candidate" / "control.py",
    ROOT / "src" / "gimbalctl" / "can" / "owner_control.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "control.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "coordinator.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "coordinator_contracts.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "tref_search.py",
    ROOT / "src" / "gimbalctl" / "phase1" / "application.py",
    ROOT / "src" / "gimbalctl" / "encoder" / "stationary_capture.py",
    ROOT / "src" / "gimbalctl" / "encoder" / "stationary_preflight_evidence.py",
    ROOT / "src" / "gimbalctl" / "encoder" / "stationary_preflight_probe.py",
    ROOT / "src" / "gimbalctl" / "encoder" / "auto_return_capture.py",
    ROOT / "tools" / "control_runtime" / "can_bus_session.py",
    ROOT / "tools" / "control_runtime" / "encoder_capture_coordinator.py",
    ROOT / "tools" / "control_runtime" / "encoder_poll_grid.py",
    ROOT / "tools" / "control_runtime" / "speed_lease_registry.py",
    ROOT / "tools" / "control_runtime" / "position_control_service.py",
    ROOT / "tools" / "control_runtime" / "position_command_writer.py",
    ROOT / "tools" / "control_runtime" / "motor_power_service.py",
    ROOT / "tools" / "control_runtime" / "control_event_journal.py",
    ROOT / "tools" / "control_runtime" / "speed_motion_trace.py",
    ROOT / "tools" / "gimbal_control_api.py",
    ROOT / "tools" / "control_runtime" / "state_constants.py",
    ROOT / "tools" / "control_runtime" / "state_helpers.py",
    ROOT / "tools" / "control_runtime" / "state_diagnostics.py",
    ROOT / "tools" / "control_runtime" / "state_speed_commands.py",
    ROOT / "tools" / "control_runtime" / "state_speed_safety.py",
    ROOT / "tools" / "control_runtime" / "state_motion_loop.py",
    ROOT / "tools" / "control_runtime" / "state_position_reference.py",
    ROOT / "tools" / "control_runtime" / "state_power.py",
    ROOT / "tools" / "control_runtime" / "state_can_transport.py",
    ROOT / "tools" / "control_runtime" / "state_experiment_capture.py",
    ROOT / "tools" / "control_runtime" / "state_stationary_capture.py",
    ROOT / "tools" / "control_runtime" / "state_f5_stream.py",
    ROOT / "tools" / "control_runtime" / "state_status_health.py",
    ROOT / "tools" / "control_runtime" / "state_shutdown.py",
    ROOT / "tools" / "control_runtime" / "state_motor_status.py",
    ROOT / "tools" / "control_runtime" / "encoder_auto_return_capture_routes.py",
    ROOT / "tools" / "phase1_api" / "candidate_routes.py",
    ROOT / "tools" / "phase1_api" / "candidate_api_adapter.py",
    ROOT / "tools" / "control_runtime" / "monolithic_can_owner_adapter.py",
    ROOT / "tools" / "phase1_api" / "study_api_adapter.py",
    ROOT / "tools" / "phase1_api" / "study_service.py",
    ROOT / "tools" / "phase1_api" / "study_routes.py",
    ROOT / "tools" / "phase1_api" / "rate_trial_port.py",
    ROOT / "tools" / "phase1_api" / "rate_trial_operation.py",
    ROOT / "tools" / "phase1_api" / "study_candidate_port.py",
    ROOT / "tools" / "phase1_api" / "candidate_service.py",
    ROOT / "tools" / "phase1_api" / "candidate_operation.py",
    ROOT / "tools" / "phase1_api" / "candidate_feedback.py",
    ROOT / "tools" / "phase1_api" / "candidate_cleanup.py",
    ROOT / "tools" / "phase1_api" / "candidate_capture.py",
    ROOT / "tools" / "control_runtime" / "motion_trace_capture.py",
    ROOT / "tools" / "phase1_api" / "candidate_window.py",
    ROOT / "tools" / "phase1_api" / "candidate_evidence.py",
    ROOT / "tools" / "control_runtime" / "encoder_poll_capture_routes.py",
    ROOT / "tools" / "gimbal_camera_host.py",
)

POSITION_ENCODER_CAPTURE_INTERVAL_SECONDS = 0.1
# CPython lets a running thread keep the GIL for 5 ms by default, which delayed the
# F5 control thread behind HTTP/status work (500 Hz frame interval p99 6-8 ms).
GIL_SWITCH_INTERVAL_SECONDS = 0.0005
# One serialized /api/status shared by every poller (panel, TFT, fan, IMU); any
# mutation or recorded event invalidates it, so reads after writes are fresh.
STATUS_RESPONSE_TTL_SECONDS = 1.0


API_SHUTDOWN_FIRST_AUTO_RETURN_DISABLE_TIMEOUT_SECONDS = 3.0
# The final in-flight retry may pass the retry deadline; round the reviewed
# 1.9-second maximum up to keep the documented aggregate conservative.
API_SHUTDOWN_RETRY_IN_FLIGHT_OVERRUN_SECONDS = 2.0
API_SHUTDOWN_EXPLICIT_WAIT_BUDGET_SECONDS = (
    3 * API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS
    + API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS
    + sum(API_SHUTDOWN_WORKER_JOIN_TIMEOUTS_SECONDS)
    + API_SHUTDOWN_FIRST_AUTO_RETURN_DISABLE_TIMEOUT_SECONDS
    + API_SHUTDOWN_AUTO_RETURN_RETRY_SECONDS
    + API_SHUTDOWN_RETRY_IN_FLIGHT_OVERRUN_SECONDS
)
EVENT_HISTORY_LIMIT = 256
EVENT_JOURNAL_PATH = ROOT / "var" / "gimbal-events.jsonl"
EVENT_JOURNAL_MAX_BYTES = 4 * 1024 * 1024
EXPERIMENT_DATA_ROOT = Path("/var/lib/pan-tilt-gimbal-imu-observer/experiments")


class ApiState(
    ApiStateSpeedCommandsMixin,
    ApiStateSpeedSafetyMixin,
    ApiStateMotionLoopMixin,
    ApiStatePositionReferenceMixin,
    ApiStatePowerMixin,
    ApiStateCanTransportMixin,
    ApiStateExperimentCaptureMixin,
    ApiStateStationaryCaptureMixin,
    ApiStateF5StreamMixin,
    ApiStateStatusHealthMixin,
    ApiStateShutdownMixin,
    ApiStateMotorStatusMixin,
):
    def __init__(self, *, channel: str | None = None, safe_start: bool = True) -> None:
        self.runtime_identity = runtime_release_identity(
            Path(__file__),
            component="gimbal-control-runtime",
            artifact_paths=CONTROL_RUNTIME_ARTIFACT_PATHS,
        )
        self._mutation_idempotency = MutationIdempotencyGate(
            self.runtime_identity["process_instance_id"]
        )
        self.channel = channel
        self.io_lock = threading.Lock()
        self._transport_lock = threading.Lock()
        self._can_transport_state = "not_required"
        self._can_last_success_at = 0.0
        self._can_last_error: str | None = None
        self._can_failure_streak = 0
        self._can_reopen_count = 0
        self.speed_lease_registry = SpeedLeaseRegistry(
            AXES,
            lease_seconds=SPEED_LEASE_SECONDS,
        )
        self._can_enabled_lock = threading.RLock()
        self._control_priority = threading.Event()
        self.motion_runtime = PlannedMotionRuntime()
        self._position_command_writer = PositionCommandWriter(
            is_current=lambda setpoint: self.motion_runtime.is_current(setpoint),
            send_position=lambda bus, setpoint, timeout: self._send_position_setpoint(
                bus,
                node_id=setpoint.node_id,
                target_counts=setpoint.target_coordinate_counts,
                speed_rpm=setpoint.speed_limit_rpm,
                acceleration=setpoint.acceleration,
                write_timeout=timeout,
            ),
            record_attempt=lambda setpoint, attempt: self.motion_runtime.record_write_attempt(
                setpoint,
                attempt=attempt,
            ),
            monotonic_ns=lambda: time.monotonic_ns(),
        )
        self._t_ref_path_diagnostics: dict[str, Any] | None = None
        self._position_speed_feedback_at = {node_id: 0.0 for node_id in AXES}
        self._last_position_speed_feedback_axis: int | None = None
        self._can_enabled_cache: dict[int, bool | None] = {node_id: None for node_id in AXES}
        self._axis_status_lock = threading.Lock()
        self._axis_status_cache: dict[int, dict[str, Any]] = {}
        self._axis_retry_after = {node_id: 0.0 for node_id in AXES}
        self._encoder_velocity_estimators = {
            node_id: EncoderVelocityEstimator() for node_id in AXES
        }
        self._encoder_velocity_tracker = EncoderVelocityTracker(self._encoder_velocity_estimators)
        self._motion_health_lock = threading.Lock()
        self._motion_health = {node_id: MotionHealth() for node_id in AXES}
        self.motor_power = PinctrlLine(MOTOR_POWER_GPIO, active_high=True)
        self._can_session = CanBusSessionService(
            CanBusSessionPorts(
                open_bus=self.open_bus,
                motor_power_is_on=self._session_motor_power_is_on,
                record_event=self._record_event,
                mark_transport_recovering=self._mark_can_transport_recovering,
                start_tx_pacer=self._start_f5_pacer,
            )
        )
        self._motor_power_observation_lock = threading.Lock()
        self._motor_power_observation: GpioState | None = self.motor_power.read()
        self._motor_power_observed_at = time.monotonic()
        self._motor_power_observation_error: str | None = None
        self._event_lock = threading.Lock()
        self._last_power_transition: dict[str, Any] | None = None
        event_journal_path = Path(os.environ.get("GIMBAL_EVENT_JOURNAL", str(EVENT_JOURNAL_PATH)))
        self._event_journal = ControlEventJournal(
            event_journal_path,
            history_limit=EVENT_HISTORY_LIMIT,
            max_bytes=EVENT_JOURNAL_MAX_BYTES,
        )
        self._restore_last_power_transition()
        self._status_lock = threading.Lock()
        self._status_wakeup = threading.Event()
        self._status_stop = threading.Event()
        self._status_updated_at = 0.0
        self._shutdown_workers_stopped = False
        self._can_owner_close_lock = threading.Lock()
        self._can_owner_close_requested = False
        self._can_owner_close_complete = False
        self._can_owner_close_attempted = False
        self._can_owner_close_reaper: threading.Thread | None = None
        self._shutdown_started_at: float | None = None
        self._status_failure_streak = 0
        self._health_lock = threading.Lock()
        self._health_stop = threading.Event()
        self._system_health_payload = _read_system_health()
        self._system_health_updated_at = time.monotonic()
        self._motor_command_gate = threading.RLock()
        self._power_off_in_progress = False
        # Linearize generation changes with each complete trajectory F5 tick.
        # Callers hold this only around runtime mutations; the motion writer
        # acquires the CAN channel before entering this gate.
        self._position_setpoint_gate = threading.RLock()
        # Plans paced F5 frames ahead; only the motion control thread uses it.
        self._f5_stream = PacedF5Stream(self.motion_runtime, self._position_setpoint_gate)
        self._experiment_lock = threading.RLock()
        self._experiment_session_id: str | None = None
        self._experiment_motion_mode: str | None = None
        self.position_control_service = self._build_position_control_service()
        self._status_response_cache = StatusResponseCache(
            self._build_status_response, ttl_seconds=STATUS_RESPONSE_TTL_SECONDS
        )
        self.stationary_encoder_capture = StationaryEncoderCaptureService(
            archive_root=EXPERIMENT_DATA_ROOT,
            preflight=self._stationary_encoder_capture_preflight,
            current_owner=self.current_can_owner,
        )
        self.auto_return_encoder_capture = AutoReturnEncoderCaptureService(
            archive_root=EXPERIMENT_DATA_ROOT,
            preflight=self._stationary_encoder_capture_preflight,
            current_owner=self.current_can_owner,
        )
        self.encoder_capture_coordinator = EncoderCaptureCoordinator(
            EncoderCaptureCoordinatorPorts(
                motor_command_gate=self._motor_command_gate,
                polling_capture=lambda: self.stationary_encoder_capture,
                auto_return_capture=lambda: self.auto_return_encoder_capture,
                record_event=self._record_event,
            )
        )
        self.experiment_runtime = SineSweepRuntime(
            experiment_root=EXPERIMENT_DATA_ROOT,
            preflight=self._experiment_preflight,
            monitor=self._experiment_monitor,
            read_encoder=self._experiment_read_encoder,
            send_speed=self._experiment_send_speed,
            send_position=self._experiment_send_position,
            renew_lease=self._experiment_renew_lease,
            set_active=self._experiment_set_active,
            relax_after_use=self._experiment_relax_after_use,
            imu_capture=self._experiment_imu_capture,
        )
        self.motion_speed_ladder_archive = MotionSpeedLadderArchiveReader(EXPERIMENT_DATA_ROOT)
        self.motion_duration_study_archive = MotionDurationStudyArchiveReader(EXPERIMENT_DATA_ROOT)
        self.phase1_candidate_service = Phase1CandidateService(
            Phase1CandidateApiAdapter(self),
            archive_root=EXPERIMENT_DATA_ROOT,
        )
        self.phase1_study_service = Phase1StudyService(
            Phase1StudyApiAdapter(self),
            archive_root=EXPERIMENT_DATA_ROOT,
        )
        self._motor_power_service = self._build_motor_power_service()
        self._status_payload = self._initial_status()
        self._record_event(
            "service_started",
            source="service",
            reason="api_process_started",
        )
        self._safety_stop = threading.Event()
        self._motor_power_stop = threading.Event()
        self._motion_control_stop = threading.Event()
        self._speed_trace = self._build_speed_motion_trace()
        self._safety_thread = threading.Thread(
            target=self._safety_loop,
            name="gimbal-safety-watchdog",
            daemon=True,
        )
        self._motor_power_thread = threading.Thread(
            target=self._motor_power_observation_loop,
            name="gimbal-motor-power-readback",
            daemon=True,
        )
        self._motion_control_thread = threading.Thread(
            target=self._motion_control_loop,
            name="gimbal-planned-position",
            daemon=True,
        )
        self._status_thread = threading.Thread(
            target=self._status_loop,
            name="gimbal-status",
            daemon=True,
        )
        self._health_thread = threading.Thread(
            target=self._health_loop,
            name="system-health",
            daemon=True,
        )
        # Startup recovery can publish a stop-tail trace; initialize its
        # synchronization primitives and worker handles before invoking it.
        if safe_start:
            self._safe_stop_on_start()
        else:
            self._record_event(
                "control_owner_handoff_started",
                source="startup_guard",
                reason="preflighted_one_time_handoff_without_motor_commands",
                details={"gpio17_changed": False, "can_command_sent": False},
            )
        self._safety_thread.start()
        self._motor_power_thread.start()
        self._motion_control_thread.start()
        self._speed_trace.start()
        self._status_thread.start()
        self._health_thread.start()
        self._status_wakeup.set()

    def open_bus(self) -> SlcanBus:
        return SlcanBus(self.channel or find_canable_channel())

    def dispatch_motor_command(
        self,
        path: str,
        node_id: int,
        command: Callable[[], dict[str, Any]],
        *,
        speed_rpm: int | None = None,
    ) -> tuple[HTTPStatus, dict[str, Any]]:
        """Atomically arbitrate manual CAN commands against the Pan sweep."""

        with self._motor_command_gate:
            is_stop = path == "/api/motor/stop" or (
                path == "/api/motor/speed" and speed_rpm == 0
            )
            if getattr(self, "_power_off_in_progress", False) and not is_stop:
                return HTTPStatus.CONFLICT, {
                    "status": "error",
                    "message": "motor power-off transition blocks new motor commands",
                }
            if self.stationary_capture_reserved():
                if not is_stop:
                    return HTTPStatus.CONFLICT, {
                        "status": "error",
                        "message": "stationary Encoder capture owns CAN polling; finish or cancel it before motor commands",
                    }
                self._invalidate_stationary_capture_for_emergency_stop()
            if self.motion_runtime.has_reference(node_id):
                if is_stop:
                    return HTTPStatus.ACCEPTED, self.stop_planned_position(node_id)
                return HTTPStatus.CONFLICT, {
                    "status": "error",
                    "message": "axis is in planned-position mode; release its position reference before using speed, zero, or CAN-enable controls",
                    "motion": self.motion_runtime.snapshot()["axes"][str(node_id)],
                }
            with self._experiment_lock:
                active = self._experiment_session_id is not None
            if not active:
                return HTTPStatus.OK, command()
            pan_stop = node_id == 1 and (
                path == "/api/motor/stop"
                or (path == "/api/motor/speed" and speed_rpm == 0)
            )
            if pan_stop:
                result = self.experiment_runtime.cancel()
                return HTTPStatus.ACCEPTED, {
                    "status": "cancelling_experiment",
                    "experiment": result,
                }
            # A stop for the other axis remains a valid safety command; the
            # Pan trajectory owns all other motion/configuration commands.
            tilt_stop = node_id == 2 and (
                path == "/api/motor/stop"
                or (path == "/api/motor/speed" and speed_rpm == 0)
            )
            if tilt_stop:
                return HTTPStatus.OK, command()
            return HTTPStatus.CONFLICT, {
                "status": "error",
                "message": "Pan is reserved by the active experiment; cancel it before another CAN control command",
            }

    def dispatch_motion_command(
        self,
        path: str,
        node_id: int,
        command: Callable[[], dict[str, Any]],
    ) -> tuple[HTTPStatus, dict[str, Any]]:
        """Serialize planned-mode state changes against experiments and manual commands."""

        _validate_axis(node_id)
        with self._motor_command_gate:
            if self.stationary_capture_reserved():
                if path != "/api/motion/position/stop":
                    return HTTPStatus.CONFLICT, {
                        "status": "error",
                        "message": "stationary Encoder capture owns CAN polling; finish or cancel it before motion commands",
                    }
                self._invalidate_stationary_capture_for_emergency_stop()
            with self._experiment_lock:
                if self._experiment_session_id is not None:
                    return HTTPStatus.CONFLICT, {
                        "status": "error",
                        "message": "a CAN experiment owns the control channel; cancel it before planned-position control",
                    }
            result = command()
            if path != "/api/motion/stop":
                self.request_status_refresh()
            motion = result.get("motion") if isinstance(result, dict) else None
            if (
                isinstance(result, dict)
                and result.get("status") in {"blocked", "busy"}
            ) or (isinstance(motion, dict) and motion.get("released") is False):
                return HTTPStatus.CONFLICT, result
            return HTTPStatus.OK, result

    def set_platform_angular_velocity_rad_s(
        self,
        node_id: int,
        angular_velocity_rad_s: float,
        *,
        request_id: str | None = None,
        client: str | None = None,
        acceleration: int = SPEED_ACCELERATION,
        f6_command: F6SpeedCommand | None = None,
        start_by: float | None = None,
        operator_claim: str | None = None,
    ) -> dict[str, Any]:
        """Set an F6 speed using the public platform-side rad/s unit."""
        command = f6_command or platform_rad_s_to_f6(node_id, angular_velocity_rad_s)
        if (
            command.node_id != node_id
            or command.requested_platform_rad_s != angular_velocity_rad_s
        ):
            raise ValueError("precomputed F6 command does not match angular_velocity_rad_s")
        if abs(command.motor_rpm) > MAX_SPEED_RPM:
            max_rate = motor_rpm_to_platform_rad_s(
                node_id, MAX_SPEED_RPM if command.motor_rpm > 0 else -MAX_SPEED_RPM
            )
            raise ValueError(
                "angular_velocity_rad_s exceeds the configured command limit "
                f"of {max_rate:.6g} rad/s for axis {node_id}"
            )
        started_at = time.monotonic()
        try:
            with self._control_command():
                result = self._set_speed(
                    node_id,
                    command.motor_rpm,
                    requested_angular_velocity_rad_s=command.requested_platform_rad_s,
                    request_id=request_id,
                    client=client,
                    acceleration=acceleration,
                    start_by=start_by,
                    operator_claim=operator_claim,
                )
        except (GimbalCanError, GpioError, OSError, ValueError) as exc:
            self._speed_trace.record_command(
                node_id,
                command.motor_rpm,
                {"status": "error"},
                request_id=request_id,
                client=client,
                started_at=started_at,
                error=f"{type(exc).__name__}: {exc}",
            )
            raise
        self._speed_trace.record_command(
            node_id,
            command.motor_rpm,
            result,
            request_id=request_id,
            client=client,
            started_at=started_at,
        )
        result.update(
            {
                "requested_angular_velocity_rad_s": command.requested_platform_rad_s,
                "f6_speed_field_rpm": command.speed_field_rpm,
                "f6_motor_speed_rpm": command.motor_rpm,
                "effective_commanded_platform_angular_velocity_rad_s": (
                    command.effective_platform_rad_s
                ),
                "driver_readback_speed_rpm": result.get("speed_readback_rpm"),
                "readback_platform_angular_velocity_rad_s": (
                    None
                    if result.get("speed_readback_rpm") is None
                    else motor_rpm_to_platform_rad_s(
                        node_id, result["speed_readback_rpm"]
                    )
                ),
            }
        )
        return result

    def zero(self, node_id: int) -> dict[str, Any]:
        _validate_axis(node_id)
        motion_runtime = getattr(self, "motion_runtime", None)
        if motion_runtime is not None and motion_runtime.has_reference(node_id):
            return {
                "status": "blocked",
                "node_id": node_id,
                "reason": "release planned-position mode before changing the encoder zero",
            }
        if not self.motor_power.read().logical_on:
            self._clear_speed_leases()
            return {
                "status": "blocked",
                "node_id": node_id,
                "reason": "motor_power_gpio17_is_off",
            }
        with self.io_lock:
            with self.bus_session() as bus:
                before = bus.read_encoder(node_id, timeout=CAN_STATUS_TIMEOUT)
                try:
                    ack_statuses = bus.set_current_position_zero(node_id)
                    if not ack_statuses:
                        return {
                            "status": "zero_command_outcome_unknown",
                            "node_id": node_id,
                            "before_coordinate_counts": before.axis,
                            "error": "zero command received no acknowledgement",
                            "recovery": "read_status_before_any_retry",
                        }
                    after = bus.read_encoder(node_id, timeout=CAN_STATUS_TIMEOUT)
                except (GimbalCanError, OSError) as exc:
                    return {
                        "status": "zero_command_outcome_unknown",
                        "node_id": node_id,
                        "before_coordinate_counts": before.axis,
                        "error": f"{type(exc).__name__}: {exc}",
                        "recovery": "read_status_before_any_retry",
                    }
        return {
            "status": "ok",
            "node_id": node_id,
            "before_coordinate_counts": before.axis,
            "after_coordinate_counts": after.axis,
            "ack_statuses": ack_statuses,
            "meaning": "current_position_is_now_coordinate_zero",
        }

    def set_fan(self, enabled: bool) -> dict[str, Any]:
        # Cooling is owned by the separate pan-tilt-gimbal-fan-api service; this motor
        # API must never pretend the fan is hardwired or accept stale controls.
        return {
            "status": "blocked",
            "enabled": None,
            "fan": _fan_payload(),
            "reason": "fan_control_is_owned_by_gimbal_fan_api",
            "meaning": "use the separate Pi board-cooling fan API",
        }


CameraStatusCache = gimbal_camera_host.CameraStatusCache


class Handler(BaseHTTPRequestHandler):
    server_version = "SERVO42DGimbal/0.2"
    # Keep-alive: every poller used to open a fresh TCP connection per request.
    # Each response carries Content-Length; a request whose body was not read
    # closes its connection (see do_POST).
    protocol_version = "HTTP/1.1"
    timeout = 60

    @property
    def state(self) -> ApiState:
        return self.server.state  # type: ignore[attr-defined]

    def do_GET(self) -> None:  # noqa: N802
        self._active_request_id = f"req-{time.time_ns():x}"
        path = urlparse(self.path).path
        try:
            if path == "/api/health":
                snapshot = self.state.status_response().value["gimbal"]
                self._json(
                    HTTPStatus.OK,
                    {
                        "status": "ok",
                        "service": "servo42d-gimbal-api",
                        "scope": "gimbal-and-camera-live-view",
                        "motor_power": snapshot.get("motor_power"),
                        "can_transport": snapshot.get("can_transport"),
                        "safety": snapshot.get("safety"),
                        "observability": snapshot.get("observability"),
                        "system_health": snapshot.get("system_health"),
                        "experiment": snapshot.get("experiment"),
                        "status_age_seconds": snapshot.get("status_age_seconds"),
                    },
                )
                return
            if path == "/api/status":
                self._send_cached(self.state.status_response())
                return
            if path == "/api/diagnostics/motor-subdivision":
                query = parse_qs(urlparse(self.path).query, keep_blank_values=True)
                raw_axis = query.get("axis", [None])[0]
                if raw_axis is None:
                    raise ValueError("axis is required")
                result = self.state.read_motor_subdivision(int(raw_axis))
                status = HTTPStatus.OK if result.get("status") == "ok" else HTTPStatus.CONFLICT
                self._json(status, result)
                return
            if path in {"/api/experiment/sine-matrix", "/api/experiment/sine-matrix/status"}:
                self._json(HTTPStatus.OK, {"status": "ok", "experiment": self.state.experiment_runtime.snapshot()})
                return
            if path == "/api/experiment/encoder-poll-capture/status":
                self._json(HTTPStatus.OK, encoder_poll_capture_routes.status_response(self.state))
                return
            if path == "/api/experiment/encoder-auto-return-capture/status":
                self._json(HTTPStatus.OK, encoder_auto_return_capture_routes.status_response(self.state))
                return
            if path in {
                "/api/experiment/phase1-candidate",
                "/api/experiment/phase1-candidate/status",
            }:
                self._json(HTTPStatus.OK, phase1_candidate_routes.status_response(self.state))
                return
            if path in {"/api/experiment/phase1-rate-study", "/api/experiment/phase1-rate-study/status"}:
                self._json(HTTPStatus.OK, phase1_study_routes.status_response(self.state))
                return
            if path == "/api/experiment/phase1-rate-study/archive":
                query = parse_qs(urlparse(self.path).query, keep_blank_values=True)
                session_id = query.get("session_id", [None])[0]
                if session_id is None:
                    self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": "session_id is required"})
                    return
                status, body = phase1_study_routes.archive_response(self.state, session_id)
                self._json(status, body)
                return
            if path == "/api/experiment/phase1-rate-study/archive/artifact":
                query = parse_qs(urlparse(self.path).query, keep_blank_values=True)
                session_id = query.get("session_id", [None])[0]
                name = query.get("name", [None])[0]
                if not isinstance(session_id, str) or not isinstance(name, str):
                    self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": "session_id and name are required"})
                    return
                try:
                    artifact = self.state.phase1_study_service.archive_artifact_path(session_id, name)
                except ValueError as error:
                    self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(error)})
                    return
                except FileNotFoundError as error:
                    self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": str(error)})
                    return
                self._file(artifact)
                return
            if path in RETIRED_STUDY_PATHS:
                self._json(HTTPStatus.GONE, RETIRED_STUDY_BODY)
                return
            if path == "/api/experiment/motion-duration-study/manifest":
                query = parse_qs(urlparse(self.path).query, keep_blank_values=True)
                try:
                    manifest = self.state.motion_duration_study_archive.read_manifest(
                        query.get("session_id", [None])[0]
                    )
                except FileNotFoundError as exc:
                    self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": str(exc)})
                    return
                self._json(HTTPStatus.OK, {"status": "ok", "manifest": manifest})
                return
            if path == "/api/experiment/motion-duration-study/artifact":
                query = parse_qs(urlparse(self.path).query, keep_blank_values=True)
                session_id = query.get("session_id", [None])[0]
                artifact = query.get("path", [None])[0]
                if not isinstance(session_id, str) or not isinstance(artifact, str):
                    raise ValueError("session_id and path are required")
                try:
                    artifact_path = self.state.motion_duration_study_archive.artifact_path(session_id, artifact)
                except FileNotFoundError as exc:
                    self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": str(exc)})
                    return
                self._file(artifact_path)
                return
            if path == "/api/experiment/motion-speed-ladder/manifest":
                query = parse_qs(urlparse(self.path).query, keep_blank_values=True)
                raw_session_id = query.get("session_id", [None])[0]
                try:
                    manifest = self.state.motion_speed_ladder_archive.read_manifest(raw_session_id)
                except FileNotFoundError as exc:
                    self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": str(exc)})
                    return
                self._json(HTTPStatus.OK, {"status": "ok", "manifest": manifest})
                return
            if path == "/api/experiment/motion-speed-ladder/artifact":
                query = parse_qs(urlparse(self.path).query, keep_blank_values=True)
                session_id = query.get("session_id", [None])[0]
                artifact = query.get("path", [None])[0]
                if not isinstance(session_id, str) or not isinstance(artifact, str):
                    raise ValueError("session_id and path are required")
                try:
                    artifact_path = self.state.motion_speed_ladder_archive.artifact_path(
                        session_id,
                        artifact,
                    )
                except FileNotFoundError as exc:
                    self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": str(exc)})
                    return
                self._file(artifact_path)
                return
            if path == "/api/motion-trace":
                query = parse_qs(urlparse(self.path).query)
                raw_limit = query.get("limit", ["512"])[0]
                raw_node_id = query.get("axis", [None])[0]
                node_id = int(raw_node_id) if raw_node_id is not None else None
                trace = self.state.motion_trace_snapshot(
                    limit=int(raw_limit),
                    node_id=node_id,
                )
                self._json(HTTPStatus.OK, {"status": "ok", **trace})
                return
            if path == "/api/motion/position/trace":
                query = parse_qs(urlparse(self.path).query)
                raw_node_id = query.get("axis", [None])[0]
                if raw_node_id is None:
                    raise ValueError("axis is required")
                trace = self.state.motion_runtime.trace_snapshot(
                    int(raw_node_id),
                    after_sequence=int(query.get("after_sequence", ["0"])[0]),
                    limit=int(query.get("limit", ["512"])[0]),
                )
                self._json(HTTPStatus.OK, {"status": "ok", **trace})
                return
            if path == "/api/motion/position/speed-trace":
                query = parse_qs(urlparse(self.path).query)
                raw_node_id = query.get("axis", [None])[0]
                if raw_node_id is None:
                    raise ValueError("axis is required")
                trace = self.state.motion_runtime.speed_trace_snapshot(
                    int(raw_node_id),
                    after_sequence=int(query.get("after_sequence", ["0"])[0]),
                    limit=int(query.get("limit", ["2048"])[0]),
                )
                self._json(HTTPStatus.OK, {"status": "ok", **trace})
                return
            if path == "/api/motion/position/encoder-trace":
                query = parse_qs(urlparse(self.path).query)
                raw_node_id = query.get("axis", [None])[0]
                if raw_node_id is None:
                    raise ValueError("axis is required")
                trace = self.state.motion_runtime.encoder_trace_snapshot(
                    int(raw_node_id),
                    after_sequence=int(query.get("after_sequence", ["0"])[0]),
                    limit=int(query.get("limit", ["2048"])[0]),
                )
                self._json(HTTPStatus.OK, {"status": "ok", **trace})
                return
            if path == "/api/motion/position/path/status":
                self._json(HTTPStatus.OK, self.state.motion_path_status_snapshot())
                return
            if path == "/api/motion/limits":
                self._json(HTTPStatus.OK, self.state.motion_limits_snapshot())
                return
            if path == "/api/motion/position/preview":
                self._json(HTTPStatus.OK, self._motion_preview(parse_qs(urlparse(self.path).query)))
                return
            if path == "/api/events":
                query = parse_qs(urlparse(self.path).query)
                raw_limit = query.get("limit", [str(EVENT_STATUS_LIMIT)])[0]
                self._json(HTTPStatus.OK, {"status": "ok", **self.state.events_snapshot(int(raw_limit))})
                return
            self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})
        except ValueError as exc:
            self._json(
                HTTPStatus.BAD_REQUEST,
                {"status": "error", "error": type(exc).__name__, "message": str(exc)},
            )
        except (GimbalCanError, GpioError, OSError) as exc:
            self._json(
                HTTPStatus.SERVICE_UNAVAILABLE,
                {"status": "error", "error": type(exc).__name__, "message": str(exc)},
            )

    def _motion_preview(self, query: dict[str, list[str]]) -> dict[str, Any]:
        def number(name: str) -> float:
            try:
                return float(query[name][0])
            except (KeyError, IndexError, ValueError) as exc:
                raise ValueError(f"{name} must be a number") from exc

        waypoints = _parse_motion_waypoints([{"pan_degrees": number("pan"), "tilt_degrees": number("tilt")}])
        return self.state.preview_t_ref_path(
            waypoints,
            t_ref_seconds=_parse_t_ref_seconds(number("t_ref")),
            update_rate_hz=int(number("rate")),
            points=int(query.get("points", ["400"])[0]),
        )

    def do_POST(self) -> None:  # noqa: N802
        self._body_read = False
        try:
            self._do_post()
        finally:
            # A mutation changes state: the next poll must rebuild the status.
            self.state.invalidate_status_response()
            if int(self.headers.get("Content-Length") or 0) > 0 and not self._body_read:
                # Unread request bytes would corrupt the next request on a
                # kept-alive connection.
                self.close_connection = True

    def _do_post(self) -> None:
        self._active_request_id = f"req-{time.time_ns():x}"
        path = urlparse(self.path).path
        if path in RETIRED_STUDY_PATHS:
            self._json(HTTPStatus.GONE, RETIRED_STUDY_BODY)
            return
        if not _is_control_mutation_path(path):
            try:
                payload = self._read_json()
                self._dispatch_post_request(payload, path)
            except (KeyError, TypeError, ValueError, UnicodeDecodeError) as error:
                status = HTTPStatus.BAD_REQUEST
                self._json(status, {"status": "error", "error": type(error).__name__, "message": str(error)})
            return

        try:
            idempotency_key = self._resolve_idempotency_key(self.headers)
            payload = self._read_json()
        except (KeyError, TypeError, ValueError, UnicodeDecodeError) as error:
            status = HTTPStatus.PRECONDITION_REQUIRED if isinstance(error, MissingIdempotencyKey) else HTTPStatus.BAD_REQUEST
            self._json(status, {"status": "error", "error": type(error).__name__, "message": str(error)})
            return

        self._active_request_id = idempotency_key
        gate = getattr(self.state, "_mutation_idempotency", None)
        if gate is None:
            self._json(
                HTTPStatus.SERVICE_UNAVAILABLE,
                {"status": "error", "message": "mutation idempotency gate is unavailable"},
            )
            return
        try:
            decision = gate.begin(
                idempotency_key,
                path,
                payload,
                lambda status, body: {"http_status": status, "body": body},
            )
        except (TypeError, ValueError) as error:
            self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "error": type(error).__name__, "message": str(error)})
            return
        if decision.response is not None:
            self._write_cached_mutation_response(decision.response)
            return

        claim = decision.claim
        assert claim is not None
        captured: list[tuple[HTTPStatus, object]] = []
        original_json = self._json
        self._json = lambda status, body: captured.append((status, body))  # type: ignore[method-assign]
        try:
            self._dispatch_post_request(payload, path)
            if not captured:
                captured.append((HTTPStatus.INTERNAL_SERVER_ERROR, {
                    "status": "error",
                    "message": "mutation route returned without an HTTP result",
                }))
        except Exception as error:  # noqa: BLE001 - cache any result after a mutation claim.
            captured.append((HTTPStatus.INTERNAL_SERVER_ERROR, {
                "status": "error",
                "error": type(error).__name__,
                "message": str(error),
            }))
        finally:
            self._json = original_json  # type: ignore[method-assign]

        status, body = captured[-1]
        response = {"http_status": int(status), "body": body}
        gate.finish(claim, response)
        original_json(status, body)

    def _write_cached_mutation_response(self, response: Any) -> None:
        if not isinstance(response, dict) or not isinstance(response.get("body"), dict):
            self._json(HTTPStatus.BAD_GATEWAY, {"status": "error", "message": "cached mutation response is invalid"})
            return
        try:
            status = HTTPStatus(response["http_status"])
        except (KeyError, TypeError, ValueError):
            self._json(HTTPStatus.BAD_GATEWAY, {"status": "error", "message": "cached mutation status is invalid"})
            return
        self._json(status, response["body"])

    @staticmethod
    def _resolve_idempotency_key(headers: Any) -> str:
        values = headers.get_all("Idempotency-Key", [])
        if not values:
            raise MissingIdempotencyKey("mutating requests require an Idempotency-Key header")
        if len(values) != 1:
            raise ValueError("provide exactly one Idempotency-Key header")
        return validate_idempotency_key(values[0])

    def _dispatch_post_request(self, payload: dict[str, Any], path: str) -> None:
        client = self.client_address[0] if self.client_address else None
        try:
            if path == "/api/experiment/encoder-poll-capture":
                status, body = encoder_poll_capture_routes.post_response(self.state, payload)
                self._json(status, body)
                return
            if path == "/api/experiment/encoder-auto-return-capture":
                status, body = encoder_auto_return_capture_routes.post_response(self.state, payload)
                self._json(status, body)
                return
            if path == "/api/experiment/phase1-candidate":
                status, body = phase1_candidate_routes.post_response(self.state, payload)
                self._json(status, body)
                return
            if path == "/api/experiment/phase1-rate-study":
                status, body = phase1_study_routes.post_response(self.state, payload)
                self._json(status, body)
                return
            if path == "/api/motor/encoder-auto-return":
                with self.state._motor_command_gate:
                    if self.state.stationary_capture_reserved():
                        self._json(HTTPStatus.CONFLICT, {
                            "status": "error",
                            "message": "stationary Encoder capture owns CAN polling",
                        })
                        return
                if not {"node_id", "period_ms"} <= set(payload) <= {"node_id", "period_ms", "allow_unsafe_period"}:
                    raise ValueError("payload must contain node_id and period_ms, and may add allow_unsafe_period")
                status, result = self.state.set_encoder_auto_return(
                    payload["node_id"],
                    payload["period_ms"],
                    payload.get("allow_unsafe_period", False),
                )
                self._json(status, result)
                return
            if path == "/api/experiment/sine-matrix":
                action = payload.get("action")
                with self.state._motor_command_gate:
                    if action == "start":
                        conflict = self.state.stationary_capture_experiment_conflict()
                        if conflict is not None:
                            self._json(HTTPStatus.CONFLICT, conflict)
                            return
                        seed = payload.get("seed", time.time_ns() % (2**31))
                        result = self.state.experiment_runtime.start(seed)
                    elif action == "cancel":
                        result = self.state.experiment_runtime.cancel()
                    else:
                        raise ValueError("action must be 'start' or 'cancel'")
            elif path in {
                "/api/motor/speed",
                "/api/motor/speed/claim",
                "/api/motor/speed/heartbeat",
                "/api/motor/stop",
                "/api/motor/zero",
                "/api/motor/enable",
            }:
                node_id = int(payload.get("node_id"))
                canonical_rate = None
                speed_rpm = None
                if path in {"/api/motor/speed", "/api/motor/speed/heartbeat"}:
                    if "angular_velocity_rad_s" in payload:
                        if "speed_rpm" in payload:
                            raise ValueError(
                                "send angular_velocity_rad_s or legacy speed_rpm, not both"
                        )
                        canonical_rate = payload["angular_velocity_rad_s"]
                        f6_command = platform_rad_s_to_f6(node_id, canonical_rate)
                        speed_rpm = f6_command.motor_rpm
                    else:
                        speed_rpm = int(payload.get("speed_rpm"))
                        canonical_rate = motor_rpm_to_platform_rad_s(node_id, speed_rpm)
                        f6_command = platform_rad_s_to_f6(node_id, canonical_rate)
                        speed_rpm = f6_command.motor_rpm
                start_by = (
                    request_deadline(self._active_request_id, payload)
                    if path == "/api/motor/speed/claim" or (path == "/api/motor/speed" and speed_rpm != 0)
                    else None
                )

                def command() -> dict[str, Any]:
                    if path == "/api/motor/speed":
                        if canonical_rate is not None:
                            return self.state.set_platform_angular_velocity_rad_s(
                                node_id,
                                canonical_rate,
                                request_id=self._active_request_id,
                                client=client,
                                f6_command=f6_command,
                                start_by=start_by,
                                operator_claim=payload.get("operator_claim"),
                            )
                        raise ValueError("speed request was not normalized")
                    if path == "/api/motor/speed/claim":
                        return self.state.claim_speed_operator(node_id, replaces=payload["replaces"], start_by=start_by)
                    if path == "/api/motor/speed/heartbeat":
                        if canonical_rate is not None:
                            return self.state.renew_platform_speed_lease_rad_s(
                                node_id,
                                canonical_rate,
                                int(payload.get("lease_generation")),
                                f6_command=f6_command,
                            )
                        raise ValueError("heartbeat request was not normalized")
                    if path == "/api/motor/stop":
                        return self.state.stop(node_id)
                    if path == "/api/motor/zero":
                        return self.state.zero(node_id)
                    return self.state.set_can_enable(
                        node_id,
                        self._required_bool(payload, "enabled"),
                    )

                status, result = self.state.dispatch_motor_command(
                    path,
                    node_id,
                    command,
                    speed_rpm=speed_rpm,
                )
                if status not in {HTTPStatus.CONFLICT, HTTPStatus.ACCEPTED} and path not in {
                    "/api/motor/speed",
                    "/api/motor/speed/heartbeat",
                }:
                    self.state.request_status_refresh()
                self._json(status, result)
                return
            elif path == "/api/motion/limits":
                node_id = int(payload.get("node_id"))
                fields = ("max_velocity_dps", "max_acceleration_dps2", "max_jerk_dps3", "f5_speed_command_scale")
                limits = {key: payload[key] for key in fields if payload.get(key) is not None}
                if not limits:
                    raise ValueError("send at least one limit to change")
                status, result = self.state.dispatch_motion_command(
                    path, node_id, lambda: self.state.set_motion_limits(node_id, limits)
                )
                self._json(status, result)
                return
            elif path in {
                "/api/motion/position/reference",
                "/api/motion/position/target",
                "/api/motion/position/stop",
                "/api/motion/position/release",
            }:
                node_id = int(payload.get("node_id"))
                if path == "/api/motion/position/reference":
                    minimum_value = payload.get("minimum_angle_deg")
                    maximum_value = payload.get("maximum_angle_deg")
                    if isinstance(minimum_value, bool) or (
                        minimum_value is not None and not isinstance(minimum_value, (int, float))
                    ):
                        raise ValueError("minimum_angle_deg must be a number")
                    if isinstance(maximum_value, bool) or (
                        maximum_value is not None and not isinstance(maximum_value, (int, float))
                    ):
                        raise ValueError("maximum_angle_deg must be a number")
                    def action() -> dict[str, Any]:
                        return self.state.capture_position_reference(
                            node_id,
                            minimum_angle_deg=None if minimum_value is None else float(minimum_value),
                            maximum_angle_deg=None if maximum_value is None else float(maximum_value),
                        )
                elif path == "/api/motion/position/target":
                    target_value = payload.get("target_degrees")
                    if isinstance(target_value, bool) or not isinstance(target_value, (int, float)):
                        raise ValueError("target_degrees must be a number")
                    start_by = request_deadline(self._active_request_id, payload)
                    def action() -> dict[str, Any]:
                        return self.state.set_planned_position_target(node_id, float(target_value), start_by=start_by)
                elif path == "/api/motion/position/stop":
                    def action() -> dict[str, Any]:
                        return self.state.stop_planned_position(node_id)
                else:
                    def action() -> dict[str, Any]:
                        return self.state.release_position_reference(node_id)
                status, result = self.state.dispatch_motion_command(path, node_id, action)
                self._json(status, result)
                return
            elif path == "/api/motion/position/update-rate":
                value = payload.get("update_rate_hz")
                if isinstance(value, bool) or not isinstance(value, int):
                    raise ValueError("update_rate_hz must be an integer")
                result = self.state.set_planned_position_update_rate(value)
                status = (
                    HTTPStatus.OK
                    if result.get("status") == "ok"
                    else HTTPStatus.CONFLICT
                )
                self._json(status, result)
                return
            elif path == "/api/motion/position/path":
                action_name = payload.get("action")
                if action_name == "start":
                    waypoints = _parse_motion_waypoints(payload.get("waypoints"))
                    if "requested_duration_seconds" in payload:
                        raise ValueError(
                            "requested_duration_seconds is research-only; use t_ref_seconds"
                        )
                    if "experiment_session_id" in payload:
                        raise ValueError(
                            "experiment_session_id is not accepted by the operator path API"
                        )
                    t_ref_seconds = _parse_t_ref_seconds(payload.get("t_ref_seconds"))
                    update_rate_hz, encoder_poll_hz = _parse_path_rates(payload)
                    start_by = request_deadline(self._active_request_id, payload)

                    def command() -> dict[str, Any]:
                        return self.state.set_planned_t_ref_path(
                            waypoints,
                            t_ref_seconds=t_ref_seconds,
                            update_rate_hz=update_rate_hz,
                            encoder_poll_hz=encoder_poll_hz,
                            start_by=start_by,
                        )

                elif action_name == "retarget_latest":
                    if "t_ref_seconds" in payload:
                        raise ValueError(
                            "retarget_latest does not apply t_ref_seconds; use action=start "
                            "when both axes are idle, or omit T_ref to replace the active target"
                        )
                    if "requested_duration_seconds" in payload:
                        raise ValueError(
                            "retarget_latest does not accept requested_duration_seconds"
                        )
                    if "update_rate_hz" in payload:
                        raise ValueError(
                            "retarget_latest uses the currently selected update rate; "
                            "change it separately via /api/motion/position/update-rate"
                        )
                    if "experiment_session_id" in payload:
                        raise ValueError(
                            "experiment_session_id is not accepted by the operator path API"
                        )
                    waypoints = _parse_motion_waypoints(payload.get("waypoints"))
                    if len(waypoints) != 1:
                        raise ValueError(
                            "retarget_latest requires exactly one coupled Pan/Tilt pose"
                        )
                    start_by = request_deadline(self._active_request_id, payload)

                    def command() -> dict[str, Any]:
                        return self.state.set_latest_planned_pose(waypoints, start_by=start_by)

                elif action_name == "cancel":
                    if set(payload) != {"action"}:
                        raise ValueError("cancel accepts only the action field")

                    def command() -> dict[str, Any]:
                        return self.state.stop_planned_position(1)

                else:
                    raise ValueError(
                        "action must be 'start', 'retarget_latest', or 'cancel'"
                    )
                status, result = self.state.dispatch_motion_command(
                    path,
                    1,
                    command,
                )
                self._json(status, result)
                return
            elif path == "/api/power/motor":
                enabled = self._required_bool(payload, "enabled")
                manual_confirmation = (
                    self._required_bool(payload, MANUAL_POWER_CUT_CONFIRMATION_FIELD)
                    if not enabled
                    else False
                )
                result = self.state.set_motor_power(enabled, manual_confirmation=manual_confirmation)
                if result.get("status") == "capture_owns_can":
                    self._json(HTTPStatus.CONFLICT, result)
                    return
            elif path == "/api/power/fan":
                result = self.state.set_fan(self._required_bool(payload, "enabled"))
            elif path == "/api/camera/power":
                result = set_camera_power(self._required_bool(payload, "enabled"))
            else:
                self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})
                return
            # Speed input is a high-rate latest-wins stream.  Waking the full
            # encoder sweep for every slider event would contend with CAN
            # writes; the periodic worker will publish the next readback.
            if path not in {"/api/motor/speed", "/api/motor/speed/heartbeat"}:
                self.state.request_status_refresh()
            self._json(HTTPStatus.OK, result)
        except CommandRefused as exc:
            self._json(HTTPStatus.CONFLICT, exc.body())
        except (KeyError, TypeError, ValueError, GimbalCanError, GpioError, OSError, SweepRuntimeError) as exc:
            self._json(
                HTTPStatus.BAD_REQUEST,
                {"status": "error", "error": type(exc).__name__, "message": str(exc)},
            )

    def _read_json(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0"))
        if length > 4096:
            raise ValueError("request body too large")
        raw = self.rfile.read(length) if length else b"{}"
        self._body_read = True
        value = json.loads(raw.decode("utf-8"))
        if not isinstance(value, dict):
            raise ValueError("request body must be a JSON object")
        return value

    @staticmethod
    def _required_bool(payload: dict[str, Any], key: str) -> bool:
        value = payload.get(key)
        if not isinstance(value, bool):
            raise ValueError(f"{key} must be a JSON boolean")
        return value

    def _json(self, status: HTTPStatus, payload: object) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        request_id = getattr(self, "_active_request_id", None)
        if request_id:
            self.send_header("X-Request-ID", request_id)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_cached(self, cached: Any) -> None:
        """Serve a shared status response: ETag/304, gzip when accepted."""

        etag = cached.etag
        request_id = getattr(self, "_active_request_id", None)
        if etag in (self.headers.get("If-None-Match") or ""):
            self.send_response(HTTPStatus.NOT_MODIFIED)
            body = b""
        else:
            self.send_response(HTTPStatus.OK)
            accepts_gzip = "gzip" in (self.headers.get("Accept-Encoding") or "").lower()
            body = cached.gzip_body if accepts_gzip and cached.gzip_body else cached.body
            if body is cached.gzip_body:
                self.send_header("Content-Encoding", "gzip")
            self.send_header("Content-Type", "application/json; charset=utf-8")
        if request_id:
            self.send_header("X-Request-ID", request_id)
        self.send_header("ETag", etag)
        self.send_header(RESPONSE_AGE_HEADER, f"{time.monotonic() - cached.built_at:.3f}")
        self.send_header("Vary", "Accept-Encoding")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        if body:
            self.wfile.write(body)

    def _file(self, path: Path) -> None:
        before = path.lstat()
        if stat.S_ISLNK(before.st_mode) or not stat.S_ISREG(before.st_mode):
            raise OSError("download path is not a regular file")
        descriptor = os.open(path, os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0))
        source = os.fdopen(descriptor, "rb")
        opened = os.fstat(source.fileno())
        if (opened.st_dev, opened.st_ino) != (before.st_dev, before.st_ino):
            source.close()
            raise OSError("download path changed during open")
        size = opened.st_size
        content_type = {
            ".json": "application/json; charset=utf-8",
            ".jsonl": "application/x-ndjson; charset=utf-8",
            ".sha256": "text/plain; charset=utf-8",
        }.get(path.suffix, "application/octet-stream")
        self.send_response(HTTPStatus.OK)
        request_id = getattr(self, "_active_request_id", None)
        if request_id:
            self.send_header("X-Request-ID", request_id)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(size))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        with source:
            shutil.copyfileobj(source, self.wfile, length=1024 * 1024)

    def log_message(self, format: str, *args: object) -> None:
        # Successful GETs are polled several times a second and were over 85 % of the journal; keep every other request and notice.
        if format == '"%s" %s %s' and str(args[0]).startswith(("GET ", "HEAD ")) and str(args[1]).startswith(("1", "2", "3")):
            return
        request_id = getattr(self, "_active_request_id", "-")
        sys.stderr.write(f"[gimbal-api] {request_id} {format % args}\n")


def _handle_sigterm(_signum: int, _frame: Any) -> None:
    """Route systemd termination through the API's normal cleanup path."""

    raise KeyboardInterrupt


def _close_state_with_auto_return_retry(
    state: ApiState,
    *,
    timeout: float = API_SHUTDOWN_AUTO_RETURN_RETRY_SECONDS,
    retry_interval: float = API_SHUTDOWN_AUTO_RETURN_RETRY_INTERVAL_SECONDS,
) -> None:
    """Retry acknowledged 0x01 disable while the legacy owner still has RX."""

    # Runtime/worker shutdown is intentionally allowed to take longer than the
    # CAN-owner retry window. Start that window only after the first full close
    # reaches and fails the owner cleanup, leaving RX available for retries.
    try:
        state.close()
        return
    except AutoReturnCleanupError:
        deadline = time.monotonic() + timeout

    while True:
        try:
            state.close()
            return
        except AutoReturnCleanupError:
            # A retry can spend up to two per-axis 0x01 ACK timeouts. Leave
            # that bounded transaction budget inside the application window.
            if deadline - time.monotonic() < 1.1:
                raise
            time.sleep(min(retry_interval, max(0.0, deadline - time.monotonic() - 1.1)))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--channel", default=os.environ.get("GIMBAL_CAN_CHANNEL"))
    args = parser.parse_args()
    sys.setswitchinterval(GIL_SWITCH_INTERVAL_SECONDS)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.state = ApiState(channel=args.channel)  # type: ignore[attr-defined]
    _CAMERA_STATUS_CACHE.start()
    print(f"SERVO42D gimbal API listening on http://{args.host}:{args.port}", flush=True)
    previous_sigterm_handler = signal.signal(signal.SIGTERM, _handle_sigterm)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            _close_state_with_auto_return_retry(server.state)  # type: ignore[attr-defined]
        finally:
            server.server_close()
            _CAMERA_STATUS_CACHE.close()
            signal.signal(signal.SIGTERM, previous_sigterm_handler)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
