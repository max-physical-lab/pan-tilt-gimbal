#!/usr/bin/env python3
"""Pi-side control API for the two-axis SERVO42D gimbal and camera live view.

The camera integration is intentionally only a live WebRTC service switch;
there is no recording, retention, file listing, or download path here.
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import os
import re
import signal
import shutil
import stat
import subprocess
import sys
import threading
import time
import uuid
from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass, field
from datetime import datetime, timezone
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Mapping
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.gimbal_can import (  # noqa: E402
    DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
    CanProtocolError,
    CanTimeout,
    GimbalCanError,
    SlcanBus,
    find_canable_channel,
)
from gimbalctl.mutation_idempotency import MutationIdempotencyGate, validate_idempotency_key  # noqa: E402
from gimbalctl.can_owner_runtime import (  # noqa: E402
    CanOwnerRuntime,
    encoder_poll_write_budget_seconds,
    read_raw_encoder_observation,
    send_position_setpoint,
)
from gimbalctl.can_tx_scheduler import PositionWriteReceipt  # noqa: E402
from gimbalctl.encoder_velocity import EncoderVelocityEstimator, EncoderVelocityTracker  # noqa: E402
from gimbalctl.encoder_feedback import AutoReturnCleanupError  # noqa: E402
from gimbalctl.stationary_encoder_capture import StationaryEncoderCaptureService  # noqa: E402
from gimbalctl.auto_return_encoder_capture import AutoReturnEncoderCaptureService  # noqa: E402
from gimbalctl.stationary_capture_preflight_evidence import PreflightFailureCode  # noqa: E402
from gimbalctl.stationary_capture_preflight_probe import collect_stationary_preflight_probe  # noqa: E402
import encoder_auto_return_capture_routes  # noqa: E402
import encoder_poll_capture_routes  # noqa: E402
import phase1_candidate_routes  # noqa: E402
from phase1_candidate_api_adapter import Phase1CandidateApiAdapter  # noqa: E402
from phase1_candidate_service import Phase1CandidateService  # noqa: E402
import phase1_study_routes  # noqa: E402
from phase1_study_api_adapter import Phase1StudyApiAdapter  # noqa: E402
from phase1_study_service import Phase1StudyService  # noqa: E402
from gimbalctl.axis_calibration import (  # noqa: E402
    PAN_GEAR_REDUCTION_RATIO,
    motor_degrees_to_platform_degrees,
    motor_rpm_to_platform_degrees_per_second,
    platform_scale_payload,
)
from gimbalctl.gpio import GpioError, GpioState, PinctrlLine  # noqa: E402
from gimbalctl.gimbal_sweep_runtime import (  # noqa: E402
    EXPERIMENT_SPEED_LEASE_SECONDS,
    F5_ACCELERATION,
    F6_ACCELERATION,
    SineSweepRuntime,
    SweepRuntimeError,
)
from gimbalctl.motion_speed_ladder_runtime import (  # noqa: E402
    MotionSpeedLadderRuntime,
    motion_speed_ladder_f5_command_scale,
)
from gimbalctl.motion_duration_study_runtime import MotionDurationStudyRuntime  # noqa: E402
from gimbalctl.motion_runtime import (  # noqa: E402
    POSITION_FEEDBACK_INTERVAL_SECONDS,
    POSITION_KEEPALIVE_SECONDS,
    PlannedMotionRuntime,
)
from gimbalctl.motion_feedback_cycle import MotionReadbackCycleStatus  # noqa: E402
from gimbalctl.motion_feedback_cycle_capture import capture_motion_feedback_cycle  # noqa: E402
from gimbalctl.motion_trace import PositionWriteAttempt  # noqa: E402
from gimbalctl.operator_motion_path import start_operator_t_ref_path  # noqa: E402
from gimbalctl.release_identity import runtime_release_identity  # noqa: E402
import gimbal_camera_host  # noqa: E402


AXES = {
    1: {"node_id": 1, "name": "Pan / 水平"},
    2: {"node_id": 2, "name": "Tilt / 垂直"},
}
CONTROL_MUTATION_PATH_PREFIXES = (
    "/api/motor/",
    "/api/motion/",
    "/api/experiment/",
)
CONTROL_MUTATION_PATHS = frozenset({"/api/power/motor"})


class MissingIdempotencyKey(ValueError):
    """A motor-control mutation omitted its owner-bound replay key."""


def _is_control_mutation_path(path: str) -> bool:
    return path in CONTROL_MUTATION_PATHS or path.startswith(CONTROL_MUTATION_PATH_PREFIXES)


CONTROL_RUNTIME_ARTIFACT_PATHS = (
    ROOT / "src" / "gimbalctl" / "__init__.py",
    ROOT / "src" / "gimbalctl" / "axis_calibration.py",
    ROOT / "src" / "gimbalctl" / "can_owner_runtime.py",
    ROOT / "src" / "gimbalctl" / "can_rx_dispatcher.py",
    ROOT / "src" / "gimbalctl" / "can_tx_scheduler.py",
    ROOT / "src" / "gimbalctl" / "encoder_feedback.py",
    ROOT / "src" / "gimbalctl" / "encoder_velocity.py",
    ROOT / "src" / "gimbalctl" / "gimbal_can.py",
    ROOT / "src" / "gimbalctl" / "gimbal_sweep.py",
    ROOT / "src" / "gimbalctl" / "gimbal_sweep_runtime.py",
    ROOT / "src" / "gimbalctl" / "gpio.py",
    ROOT / "src" / "gimbalctl" / "motion.py",
    ROOT / "src" / "gimbalctl" / "axis_planner.py",
    ROOT / "src" / "gimbalctl" / "coordinated_planner.py",
    ROOT / "src" / "gimbalctl" / "coordinated_path_planning.py",
    ROOT / "src" / "gimbalctl" / "axis_position_state.py",
    ROOT / "src" / "gimbalctl" / "motion_profiles.py",
    ROOT / "src" / "gimbalctl" / "motion_types.py",
    ROOT / "src" / "gimbalctl" / "motion_runtime.py",
    ROOT / "src" / "gimbalctl" / "motion_feedback_cycle.py",
    ROOT / "src" / "gimbalctl" / "motion_feedback_cycle_capture.py",
    ROOT / "src" / "gimbalctl" / "motion_axis_profiles.py",
    ROOT / "src" / "gimbalctl" / "position_feedback.py",
    ROOT / "src" / "gimbalctl" / "position_coordinates.py",
    ROOT / "src" / "gimbalctl" / "position_controller.py",
    ROOT / "src" / "gimbalctl" / "motion_snapshot.py",
    ROOT / "src" / "gimbalctl" / "motion_trace.py",
    ROOT / "src" / "gimbalctl" / "coordinated_retarget.py",
    ROOT / "src" / "gimbalctl" / "operator_motion_path.py",
    ROOT / "src" / "gimbalctl" / "pointing_geometry.py",
    ROOT / "src" / "gimbalctl" / "trajectory_polynomial.py",
    ROOT / "src" / "gimbalctl" / "motion_speed_ladder_runtime.py",
    ROOT / "src" / "gimbalctl" / "motion_duration_study_runtime.py",
    ROOT / "src" / "gimbalctl" / "mutation_idempotency.py",
    ROOT / "src" / "gimbalctl" / "release_identity.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_archive.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_archive_reader.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_archive_sealing.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_archive_verification.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_capture_session.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_encoder_capture.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_encoder_evidence.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_evidence_session.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_evidence_archive.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_evidence_archive_schema.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_evidence_window.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_evidence_reducer.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_motion_acceptance.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_rate_qualification.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_rate_workflow.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_path.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_search_policy.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_session_ports.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_session_recorder.py",
    ROOT / "src" / "gimbalctl" / "phase1_candidate_session.py",
    ROOT / "src" / "gimbalctl" / "phase1_candidate_control.py",
    ROOT / "src" / "gimbalctl" / "monolithic_can_owner_control.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_control.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_coordinator.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_coordinator_contracts.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_tref_search.py",
    ROOT / "src" / "gimbalctl" / "phase1_study_application.py",
    ROOT / "src" / "gimbalctl" / "stationary_encoder_capture.py",
    ROOT / "src" / "gimbalctl" / "stationary_capture_preflight_evidence.py",
    ROOT / "src" / "gimbalctl" / "stationary_capture_preflight_probe.py",
    ROOT / "src" / "gimbalctl" / "auto_return_encoder_capture.py",
    ROOT / "tools" / "gimbal_control_api.py",
    ROOT / "tools" / "encoder_auto_return_capture_routes.py",
    ROOT / "tools" / "phase1_candidate_routes.py",
    ROOT / "tools" / "phase1_candidate_api_adapter.py",
    ROOT / "tools" / "monolithic_can_owner_adapter.py",
    ROOT / "tools" / "phase1_study_api_adapter.py",
    ROOT / "tools" / "phase1_study_service.py",
    ROOT / "tools" / "phase1_study_routes.py",
    ROOT / "tools" / "phase1_rate_trial_port.py",
    ROOT / "tools" / "phase1_rate_trial_operation.py",
    ROOT / "tools" / "phase1_study_candidate_port.py",
    ROOT / "tools" / "phase1_candidate_service.py",
    ROOT / "tools" / "phase1_candidate_operation.py",
    ROOT / "tools" / "phase1_candidate_feedback.py",
    ROOT / "tools" / "phase1_candidate_cleanup.py",
    ROOT / "tools" / "phase1_candidate_capture.py",
    ROOT / "tools" / "motion_trace_capture.py",
    ROOT / "tools" / "phase1_candidate_window.py",
    ROOT / "tools" / "phase1_candidate_evidence.py",
    ROOT / "tools" / "encoder_poll_capture_routes.py",
    ROOT / "tools" / "gimbal_camera_host.py",
)

# Both installed SERVO42D axes are configured in SR_CLOSE, whose documented
# command ceiling is 1500 RPM. Keep the API and panel within that active mode.
# Non-zero motion still requires explicit motor power + CAN enable.
# This is the drive command ceiling, not a claim that the attached mechanics
# or load have been validated at this speed.
MAX_SPEED_RPM = 1500
SPEED_ACCELERATION = 64
POWER_CUT_CAN_TIMEOUT = 0.25
POWER_CUT_IO_LOCK_TIMEOUT = 0.5
CAN_STATUS_TIMEOUT = 0.25
CAN_COMMAND_TIMEOUT = 0.45
# High-rate F5 traffic can delay a 0x31 reply during endpoint confirmation.
# Allow two retries after the first timed-out request, but still fault closed
# unless one of the three reads returns a fresh encoder coordinate.
POSITION_ENCODER_TIMEOUT_RETRIES = 2
POSITION_SPEED_FEEDBACK_INTERVAL_SECONDS = 0.1
POSITION_SPEED_FEEDBACK_TIMEOUT_SECONDS = 0.25
POSITION_ENCODER_CAPTURE_INTERVAL_SECONDS = 0.1
POSITION_ENCODER_CAPTURE_TIMEOUT_SECONDS = 0.25
ENCODER_FEEDBACK_POLL_INTERVAL_SECONDS = 0.02
MOTOR_POWER_OBSERVATION_INTERVAL_SECONDS = 0.05
MOTION_POWER_OBSERVATION_MAX_AGE_SECONDS = 0.15
SPEED_LEASE_SECONDS = 1.5
SPEED_WATCHDOG_INTERVAL = 0.2
MOTION_TRACE_SAMPLE_INTERVAL = 0.2
POSITION_CONTROL_SPIN_WINDOW_SECONDS = 0.00025


def _next_due_position_speed_axis(
    due_axes: list[int],
    last_selected_axis: int | None,
) -> int | None:
    """Choose a due axis after the previous poll, wrapping at the end."""

    ordered_axes = sorted(set(due_axes))
    if not ordered_axes:
        return None
    if last_selected_axis is None:
        return ordered_axes[0]
    return next(
        (node_id for node_id in ordered_axes if node_id > last_selected_axis),
        ordered_axes[0],
    )


MOTION_TRACE_STOP_TAIL_SECONDS = 2.5
MOTION_TRACE_READ_ERROR_BACKOFF_SECONDS = 1.0
MOTION_TRACE_MAX_SAMPLES = 16384
# A status sweep is a best-effort observation, not proof that a motor stopped
# responding. Require several consecutive full-sweep misses before the status
# watchdog even considers a recovery action.
STATUS_FAILSAFE_STREAK = 5
CAN_RECOVERY_FAILURES = 3
STATUS_LOCK_WAIT = 0.01
# F6 is intentionally one-way. A separate 0x32 readback verifies the latest
# value, but a single missed read must not cut a healthy physical supply.
SPEED_VERIFY_ATTEMPTS = 2
SPEED_VERIFY_FAILURE_LIMIT = 4
SPEED_VERIFY_STALE_SECONDS = 3.0
STOP_VERIFY_ATTEMPTS = 3
# Physical LR7843 power is deliberately manual-only.  Automatic recovery may
# stop/relax a drive and record an unresolved condition, but it must never
# change GPIO17.  This is a policy constant so the contract is visible in
# status payloads and can be asserted by tests.
AUTOMATIC_MOTOR_POWER_CUT = False
MANUAL_POWER_CUT_CONFIRMATION_FIELD = "manual_confirmation"
# Current wiring: GPIO17 drives the LR7843 motor-supply switch.  The fan is
# hardwired always-on and deliberately has no GPIO object or software switch.
MOTOR_POWER_GPIO = 17
STATUS_REFRESH_INTERVAL = 0.8
OFFLINE_AXIS_RETRY_INTERVAL = 5.0
API_SHUTDOWN_AUTO_RETURN_RETRY_SECONDS = 2.5
API_SHUTDOWN_AUTO_RETURN_RETRY_INTERVAL_SECONDS = 0.25
API_SHUTDOWN_FIRST_AUTO_RETURN_DISABLE_TIMEOUT_SECONDS = 3.0
# The final in-flight retry may pass the retry deadline; round the reviewed
# 1.9-second maximum up to keep the documented aggregate conservative.
API_SHUTDOWN_RETRY_IN_FLIGHT_OVERRUN_SECONDS = 2.0
API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS = 15.0
API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS = 15.0
API_SHUTDOWN_WORKER_JOIN_TIMEOUTS_SECONDS = (1.0, 2.5, 1.0, 1.0, 1.0, 1.0)
API_STATIONARY_CAPTURE_REAPER_TIMEOUT_SECONDS = 75.0
API_SHUTDOWN_EXPLICIT_WAIT_BUDGET_SECONDS = (
    3 * API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS
    + API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS
    + sum(API_SHUTDOWN_WORKER_JOIN_TIMEOUTS_SECONDS)
    + API_SHUTDOWN_FIRST_AUTO_RETURN_DISABLE_TIMEOUT_SECONDS
    + API_SHUTDOWN_AUTO_RETURN_RETRY_SECONDS
    + API_SHUTDOWN_RETRY_IN_FLIGHT_OVERRUN_SECONDS
)
OFFLINE_AXIS_PROBE_TIMEOUT = 0.1
SYSTEM_HEALTH_REFRESH_INTERVAL = 5.0
EVENT_HISTORY_LIMIT = 256
EVENT_STATUS_LIMIT = 16
EVENT_JOURNAL_PATH = ROOT / "var" / "gimbal-events.jsonl"
EVENT_JOURNAL_MAX_BYTES = 4 * 1024 * 1024
IMU_OBSERVER_STATUS_PATH = Path("/run/pan-tilt-gimbal-imu-observer/status.json")
IMU_OBSERVER_STATUS_MAX_BYTES = 32 * 1024
IMU_OBSERVER_STATUS_STALE_SECONDS = 3.0
IMU_EXPERIMENT_CAPTURE_REQUEST_PATH = Path("/run/pan-tilt-gimbal-imu-observer/experiment-capture-request.json")
IMU_EXPERIMENT_CAPTURE_STATUS_PATH = Path("/run/pan-tilt-gimbal-imu-observer/experiment-capture-status.json")
EXPERIMENT_DATA_ROOT = Path("/var/lib/pan-tilt-gimbal-imu-observer/experiments")
EXPERIMENT_IO_LOCK_TIMEOUT = 0.020
EXPERIMENT_CAN_WRITE_TIMEOUT = 0.020
EXPERIMENT_CAN_READ_TIMEOUT = 0.020
EXPERIMENT_CAPTURE_COMMAND_TIMEOUT = 3.0
EXPERIMENT_CAPTURE_POLL_SECONDS = 0.010


def _status_refreshing_snapshot(
    cached_refreshing: object,
    age_seconds: float | None,
    motion_active: bool,
) -> bool:
    """Do not present cached CAN axes as current while they cannot be refreshed."""

    return (
        cached_refreshing is True
        or motion_active
        or age_seconds is None
        or age_seconds > STATUS_REFRESH_INTERVAL
    )


@dataclass
class MotionHealth:
    """Per-axis evidence for the latest speed stream command."""

    command_sequence: int = 0
    last_command_at: float = 0.0
    last_command_sent_at: float = 0.0
    last_requested_speed_rpm: int = 0
    last_verified_speed_rpm: int | None = None
    last_verified_at: float = 0.0
    verification_failure_streak: int = 0
    write_failure_streak: int = 0
    verification_state: str = "idle"
    last_error: str | None = None
    last_command_latency_ms: float | None = None
    last_bus_lock_wait_ms: float | None = None
    last_can_write_ms: float | None = None
    last_speed_readback_ms: float | None = None
    command_timing_samples: deque[dict[str, Any]] = field(
        default_factory=lambda: deque(maxlen=64), repr=False
    )
    last_request_id: str | None = None
    last_client: str | None = None


class StatusBusy(RuntimeError):
    """The CAN bus is reserved for an explicit control command."""


def _command_text(command: list[str], *, timeout: float = 1.0) -> str | None:
    try:
        result = subprocess.run(
            command,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    if result.returncode != 0:
        return None
    return (result.stdout or "").strip()


def _read_system_health() -> dict[str, Any]:
    """Read cheap host-health signals without touching GPIO or CAN."""

    payload: dict[str, Any] = {
        "temperature_c": None,
        "load_1m": None,
        "load_5m": None,
        "load_15m": None,
        "uptime_seconds": None,
        "throttled_raw": None,
        "undervoltage_now": None,
        "undervoltage_ever": None,
        "throttled_now": None,
        "throttled_ever": None,
        "tailscale_backend": None,
        "tailscale_ips": [],
        "interfaces": {},
        "warnings": [],
    }
    try:
        payload["uptime_seconds"] = round(float(Path("/proc/uptime").read_text().split()[0]), 1)
    except (OSError, IndexError, ValueError):
        pass
    try:
        payload["load_1m"], payload["load_5m"], payload["load_15m"] = (
            round(value, 2) for value in os.getloadavg()
        )
    except OSError:
        pass

    try:
        milli_celsius = int(Path("/sys/class/thermal/thermal_zone0/temp").read_text())
        payload["temperature_c"] = round(milli_celsius / 1000.0, 1)
    except (OSError, ValueError):
        vcgencmd = shutil.which("vcgencmd")
        if vcgencmd:
            match = re.search(r"([-+]?\d+(?:\.\d+)?)", _command_text([vcgencmd, "measure_temp"]) or "")
            if match:
                payload["temperature_c"] = float(match.group(1))

    vcgencmd = shutil.which("vcgencmd")
    if vcgencmd:
        throttled = _command_text([vcgencmd, "get_throttled"])
        match = re.search(r"0x([0-9a-fA-F]+)", throttled or "")
        if match:
            value = int(match.group(1), 16)
            payload["throttled_raw"] = f"0x{value:x}"
            payload["undervoltage_now"] = bool(value & 0x1)
            payload["throttled_now"] = bool(value & 0x4)
            payload["undervoltage_ever"] = bool(value & 0x10000)
            payload["throttled_ever"] = bool(value & 0x40000)
            if payload["undervoltage_now"] or payload["undervoltage_ever"]:
                payload["warnings"].append("Pi 曾經或目前有欠壓")
            if payload["throttled_now"] or payload["throttled_ever"]:
                payload["warnings"].append("Pi 曾經或目前有降頻")

    tailscale = _command_text(["/usr/bin/tailscale", "status", "--json"], timeout=1.5)
    if tailscale:
        try:
            value = json.loads(tailscale)
            payload["tailscale_backend"] = value.get("BackendState")
            payload["tailscale_ips"] = value.get("TailscaleIPs", [])
        except json.JSONDecodeError:
            payload["tailscale_backend"] = "invalid-status"
    else:
        payload["tailscale_backend"] = "unavailable"
        payload["warnings"].append("Tailscale 狀態無法讀取")

    ip_command = shutil.which("ip")
    ip_output = _command_text([ip_command, "-br", "addr"]) if ip_command else None
    if ip_output:
        for line in ip_output.splitlines():
            fields = line.split(maxsplit=2)
            if len(fields) >= 2:
                payload["interfaces"][fields[0]] = {
                    "state": fields[1],
                    "addresses": fields[2].split() if len(fields) == 3 else [],
                }
    return payload


def _read_imu_observer_status(
    path: Path = IMU_OBSERVER_STATUS_PATH,
    *,
    now_monotonic: float | None = None,
) -> dict[str, Any]:
    """Expose the separate IMU observer's latest read-only sample safely.

    Both Pi services run as chenliangyu; the observer owns I2C and atomically
    publishes a small mode-0600 status file. The API only reads it and never
    opens I2C or changes sensor configuration.
    """

    try:
        raw = path.read_bytes()
        if len(raw) > IMU_OBSERVER_STATUS_MAX_BYTES:
            raise ValueError("observer status exceeds size limit")
        source = json.loads(raw)
    except FileNotFoundError:
        return {"state": "unavailable", "fresh": False, "error": "status_file_missing"}
    except (OSError, UnicodeDecodeError, json.JSONDecodeError, ValueError) as exc:
        return {
            "state": "unavailable",
            "fresh": False,
            "error": f"status_file_unreadable:{type(exc).__name__}",
        }

    if not isinstance(source, dict):
        return {"state": "unavailable", "fresh": False, "error": "status_payload_invalid"}

    try:
        status_monotonic = float(source["status_monotonic"])
    except (KeyError, TypeError, ValueError):
        return {"state": "unavailable", "fresh": False, "error": "status_timestamp_missing"}

    now = time.monotonic() if now_monotonic is None else now_monotonic
    status_age = max(0.0, now - status_monotonic)
    state = source.get("state") if isinstance(source.get("state"), str) else "unknown"
    fresh = state == "sampling_52hz" and status_age <= IMU_OBSERVER_STATUS_STALE_SECONDS
    latest = source.get("latest")
    if not isinstance(latest, dict):
        latest = None
    raw_sample_age = source.get("sample_age_seconds")
    sample_age = (
        max(0.0, float(raw_sample_age))
        if isinstance(raw_sample_age, (int, float)) and math.isfinite(raw_sample_age)
        else None
    )
    return {
        "state": state,
        "fresh": fresh,
        "imu_data_fresh": fresh and source.get("imu_data_fresh") is True,
        "gyro_data_fresh": fresh and source.get("gyro_data_fresh") is True,
        "accel_data_fresh": fresh and source.get("accel_data_fresh") is True,
        "status_age_seconds": round(status_age, 3),
        "sample_age_seconds": sample_age,
        "baseline_valid": source.get("baseline_valid") is True,
        "runtime_release": source.get("runtime_release")
        if isinstance(source.get("runtime_release"), dict)
        else None,
        "yaw_reference_confidence": source.get("yaw_reference_confidence"),
        "latest_classification": source.get("latest_classification"),
        "latest": latest,
        **({"error": source["error"]} if isinstance(source.get("error"), str) else {}),
    }


class ApiState:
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
        self._bus: SlcanBus | None = None
        self._can_owner: CanOwnerRuntime | None = None
        self._transport_lock = threading.Lock()
        self._can_transport_state = "not_required"
        self._can_last_success_at = 0.0
        self._can_last_error: str | None = None
        self._can_failure_streak = 0
        self._can_reopen_count = 0
        self._speed_generation = {node_id: 0 for node_id in AXES}
        self._speed_generation_lock = threading.Lock()
        self._control_priority = threading.Event()
        self.motion_runtime = PlannedMotionRuntime()
        self._t_ref_path_diagnostics: dict[str, Any] | None = None
        self._position_speed_feedback_at = {node_id: 0.0 for node_id in AXES}
        self._last_position_speed_feedback_axis: int | None = None
        self._speed_lease_until = {node_id: 0.0 for node_id in AXES}
        self._speed_lease_speed = {node_id: 0 for node_id in AXES}
        self._speed_heartbeat_at = {node_id: 0.0 for node_id in AXES}
        self._motion_sample_until = {node_id: 0.0 for node_id in AXES}
        self._speed_last_command_at = {node_id: 0.0 for node_id in AXES}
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
        self._motion_trace_lock = threading.Lock()
        self._motion_trace: deque[dict[str, Any]] = deque(maxlen=MOTION_TRACE_MAX_SAMPLES)
        self._motion_trace_dropped = 0
        self._motion_trace_previous: dict[int, tuple[float, int, int | None]] = {}
        self._motion_trace_retry_after = {node_id: 0.0 for node_id in AXES}
        self._motion_trace_session_id = f"{os.getpid()}-{time.time_ns():x}"
        self._motion_trace_started_at = time.monotonic()
        self._motion_trace_sequence = 0
        self._motion_trace_metrics = {"encoder_samples": 0, "busy_skips": 0, "read_errors": 0}
        self.motor_power = PinctrlLine(MOTOR_POWER_GPIO, active_high=True)
        self._motor_power_observation_lock = threading.Lock()
        self._motor_power_observation: GpioState | None = self.motor_power.read()
        self._motor_power_observed_at = time.monotonic()
        self._motor_power_observation_error: str | None = None
        self._event_lock = threading.Lock()
        self._event_sequence = 0
        self._event_history: deque[dict[str, Any]] = deque(maxlen=EVENT_HISTORY_LIMIT)
        self._last_power_transition: dict[str, Any] | None = None
        self._event_journal_path = Path(
            os.environ.get(
                "GIMBAL_EVENT_JOURNAL",
                os.environ.get("Pan-Tilt Gimbal_EVENT_JOURNAL", str(EVENT_JOURNAL_PATH)),
            )
        )
        self._load_persistent_events()
        self._status_lock = threading.Lock()
        self._status_wakeup = threading.Event()
        self._status_stop = threading.Event()
        self._status_updated_at = 0.0
        self._shutdown_workers_stopped = False
        self._stationary_capture_finalize_lock = threading.Lock()
        self._stationary_capture_finalize_thread: threading.Thread | None = None
        self._stationary_capture_invalidation_request_error: str | None = None
        self._stationary_capture_finalize_source = "emergency_stop"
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
        self._experiment_lock = threading.RLock()
        self._experiment_session_id: str | None = None
        self._experiment_motion_mode: str | None = None
        self._stationary_encoder_capture_reserved = False
        self.stationary_encoder_capture = StationaryEncoderCaptureService(
            archive_root=EXPERIMENT_DATA_ROOT,
            preflight=self._stationary_encoder_capture_preflight,
            current_owner=lambda: self._can_owner,
        )
        self.auto_return_encoder_capture = AutoReturnEncoderCaptureService(
            archive_root=EXPERIMENT_DATA_ROOT,
            preflight=self._stationary_encoder_capture_preflight,
            current_owner=lambda: self._can_owner,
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
        self.motion_speed_ladder_runtime = MotionSpeedLadderRuntime(
            experiment_root=EXPERIMENT_DATA_ROOT,
            preflight=self._motion_speed_ladder_preflight,
            monitor=self._motion_speed_ladder_monitor,
            set_active=self._motion_speed_ladder_set_active,
            capture_reference=self._motion_speed_ladder_capture_reference,
            set_can_enabled=self._motion_speed_ladder_set_can_enabled,
            set_velocity_caps=self._motion_speed_ladder_set_velocity_caps,
            set_update_rate=self._motion_speed_ladder_set_update_rate,
            move_target=self._motion_speed_ladder_move_target,
            move_waypoints=self._motion_speed_ladder_move_waypoints,
            stop_motion=self._motion_speed_ladder_stop_motion,
            emergency_stop=self._motion_speed_ladder_emergency_stop,
            release_references=self._motion_speed_ladder_release_references,
            motion_snapshot=self.motion_runtime.snapshot,
            command_trace=lambda axis, after, limit: self.motion_runtime.trace_snapshot(
                axis, after_sequence=after, limit=limit
            ),
            speed_trace=lambda axis, after, limit: self.motion_runtime.speed_trace_snapshot(
                axis, after_sequence=after, limit=limit
            ),
            encoder_trace=lambda axis, after, limit: self.motion_runtime.encoder_trace_snapshot(
                axis, after_sequence=after, limit=limit
            ),
            imu_capture=self._experiment_imu_capture,
        )
        self.motion_duration_study_runtime = MotionDurationStudyRuntime(
            experiment_root=EXPERIMENT_DATA_ROOT,
            preflight=self._motion_duration_study_preflight,
            monitor=self._motion_duration_study_monitor,
            set_active=self._motion_duration_study_set_active,
            capture_reference=self._motion_speed_ladder_capture_reference,
            set_can_enabled=self._motion_speed_ladder_set_can_enabled,
            set_velocity_caps=self._motion_speed_ladder_set_velocity_caps,
            set_update_rate=self._motion_speed_ladder_set_update_rate,
            move_waypoints=self._motion_speed_ladder_move_waypoints,
            stop_motion=self._motion_speed_ladder_stop_motion,
            emergency_stop=self._motion_speed_ladder_emergency_stop,
            release_references=self._motion_speed_ladder_release_references,
            motion_snapshot=self.motion_runtime.snapshot,
            command_trace=lambda axis, after, limit: self.motion_runtime.trace_snapshot(
                axis, after_sequence=after, limit=limit
            ),
            speed_trace=lambda axis, after, limit: self.motion_runtime.speed_trace_snapshot(
                axis, after_sequence=after, limit=limit
            ),
            encoder_trace=lambda axis, after, limit: self.motion_runtime.encoder_trace_snapshot(
                axis, after_sequence=after, limit=limit
            ),
            runtime_identity=lambda: copy.deepcopy(getattr(self, "runtime_identity", None)),
        )
        self.phase1_candidate_service = Phase1CandidateService(
            Phase1CandidateApiAdapter(self),
            archive_root=EXPERIMENT_DATA_ROOT,
        )
        self.phase1_study_service = Phase1StudyService(
            Phase1StudyApiAdapter(self),
            archive_root=EXPERIMENT_DATA_ROOT,
        )
        self._status_payload = self._initial_status()
        self._record_event(
            "service_started",
            source="service",
            reason="api_process_started",
        )
        self._safety_stop = threading.Event()
        self._motor_power_stop = threading.Event()
        self._motion_control_stop = threading.Event()
        self._motion_trace_stop = threading.Event()
        self._motion_trace_wakeup = threading.Event()
        self._motion_trace_thread = threading.Thread(
            target=self._motion_trace_loop,
            name="gimbal-motion-trace",
            daemon=True,
        )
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
        self._motion_trace_thread.start()
        self._status_thread.start()
        self._health_thread.start()
        self._status_wakeup.set()

    def open_bus(self) -> SlcanBus:
        return SlcanBus(self.channel or find_canable_channel())

    def _publish_motor_power_observation(
        self,
        state: GpioState | None,
        *,
        error: str | None = None,
        observed_at: float | None = None,
    ) -> None:
        sample_time = time.monotonic() if observed_at is None else observed_at
        lock = getattr(self, "_motor_power_observation_lock", None)
        if lock is None:
            self._motor_power_observation = state
            self._motor_power_observed_at = sample_time
            self._motor_power_observation_error = error
            return
        power_went_off = False
        with lock:
            if sample_time < self._motor_power_observed_at:
                return
            previous = self._motor_power_observation
            power_went_off = (
                previous is not None
                and previous.logical_on
                and state is not None
                and not state.logical_on
            )
            self._motor_power_observation = state
            self._motor_power_observed_at = sample_time
            self._motor_power_observation_error = error
        if power_went_off:
            owner = getattr(self, "_can_owner", None)
            if owner is not None:
                owner.encoder_feedback.mark_auto_return_unknown()

    def _motion_motor_power_state(
        self,
        *,
        now: float | None = None,
    ) -> tuple[bool | None, str | None]:
        now = time.monotonic() if now is None else now
        with self._motor_power_observation_lock:
            state = self._motor_power_observation
            observed_at = self._motor_power_observed_at
            error = self._motor_power_observation_error
        if state is None:
            return None, error or "GPIO17 power state is unavailable"
        age = now - observed_at
        if age < 0.0 or age > MOTION_POWER_OBSERVATION_MAX_AGE_SECONDS:
            return None, "GPIO17 power observation is stale"
        return state.logical_on, None

    def _motor_power_observation_loop(self) -> None:
        while not self._motor_power_stop.wait(MOTOR_POWER_OBSERVATION_INTERVAL_SECONDS):
            try:
                state = self.motor_power.read()
                error = None
            except GpioError as exc:
                state = None
                error = f"{type(exc).__name__}: {exc}"
            # `pinctrl` runs as a subprocess and may be delayed by the OS.
            # Timestamp the completed observation, not the start of that
            # subprocess, or a valid read can already exceed the freshness
            # limit before it is published.
            self._publish_motor_power_observation(
                state,
                error=error,
                observed_at=time.monotonic(),
            )

    def _experiment_set_active(self, session_id: str | None) -> None:
        # The gate serializes ownership changes against each complete manual
        # motor command, not merely against a preceding state snapshot.
        with self._motor_command_gate, self._experiment_lock:
            if session_id is None:
                self._experiment_session_id = None
                self._experiment_motion_mode = None
                with self._speed_generation_lock:
                    self._speed_lease_until[1] = 0.0
                    self._speed_lease_speed[1] = 0
                    self._speed_last_command_at[1] = 0.0
                    self._motion_sample_until[1] = 0.0
                self._control_priority.clear()
                return
            if self._experiment_session_id not in {None, session_id}:
                raise SweepRuntimeError("another Pan experiment already owns the CAN control channel")
            self._experiment_session_id = session_id
            self._control_priority.set()

    def _motion_speed_ladder_set_active(self, session_id: str | None) -> None:
        """Claim the shared CAN owner without pausing planned-position ticks."""

        self._set_motion_study_active(session_id, "motion_speed_ladder")

    def _motion_duration_study_set_active(self, session_id: str | None) -> None:
        self._set_motion_study_active(session_id, "motion_duration_study")

    def _set_motion_study_active(self, session_id: str | None, mode: str) -> None:
        with self._motor_command_gate, self._experiment_lock:
            if session_id is None:
                if self._experiment_motion_mode != mode:
                    raise SweepRuntimeError(f"{mode} session no longer owns the control channel")
                self._experiment_session_id = None
                self._experiment_motion_mode = None
                with self._speed_generation_lock:
                    for node_id in AXES:
                        self._speed_lease_until[node_id] = 0.0
                        self._speed_lease_speed[node_id] = 0
                        self._speed_last_command_at[node_id] = 0.0
                        self._motion_sample_until[node_id] = 0.0
                return
            if self._experiment_session_id not in {None, session_id}:
                raise SweepRuntimeError("another experiment already owns the CAN control channel")
            self._experiment_session_id = session_id
            self._experiment_motion_mode = mode

    def _motion_duration_study_preflight(self) -> dict[str, Any]:
        """Check motion and host interlocks without depending on the Pan IMU."""
        owner = self._experiment_session_id
        if owner is None or self._experiment_motion_mode != "motion_duration_study":
            return {"ready": False, "reason": "motion duration study does not own the CAN control channel"}
        if not self.motor_power.read().logical_on:
            return {"ready": False, "reason": "motor_power_gpio17_is_off"}
        if self.motion_runtime.has_active_motion() or any(
            self.motion_runtime.has_reference(node_id) for node_id in AXES
        ):
            return {"ready": False, "reason": "planned_position_mode_or_motion_is_already_active"}
        if self.experiment_runtime.snapshot().get("state") in {"preflight", "calibrating", "running", "stopping"}:
            return {"ready": False, "reason": "sine_matrix_session_is_active"}
        health = self.system_health_snapshot()
        age = health.get("age_seconds")
        temperature = health.get("temperature_c")
        if (
            not isinstance(age, (int, float)) or isinstance(age, bool)
            or not math.isfinite(age) or age < 0 or age > 6.0
            or health.get("undervoltage_now") is not False
            or health.get("throttled_now") is not False
            or not isinstance(temperature, (int, float)) or isinstance(temperature, bool)
            or not math.isfinite(temperature) or temperature >= 75.0
        ):
            return {"ready": False, "reason": "system_health_interlock_not_clear", "health": health}
        status = self.motor_status(allow_experiment_preflight=True)
        axis_states = {int(axis["node_id"]): axis for axis in status.get("axes", [])}
        for node_id in AXES:
            axis = axis_states.get(node_id, {})
            can_enabled = axis.get("can_enabled")
            if (
                axis.get("online") is not True
                or (can_enabled is not True and can_enabled is not False)
                or axis.get("collision") is True
                or axis.get("speed_rpm") != 0
            ):
                return {"ready": False, "reason": f"axis_{node_id}_is_not_idle_or_state_unknown", "axes": axis_states}
        return {
            "ready": True,
            "motor_power_gpio17_enabled": True,
            "axes": axis_states,
            "health": health,
            "update_rate_hz": self.motion_runtime.update_rate_hz,
            "imu_used_for_acceptance": False,
            "gpio17_changed": False,
            "encoder_zero_changed": False,
        }

    def _motion_duration_study_monitor(self, session_id: str) -> dict[str, Any]:
        try:
            self._assert_experiment_owner(session_id)
        except SweepRuntimeError as exc:
            return {"ready": False, "reason": str(exc)}
        if not self.motor_power.read().logical_on:
            return {"ready": False, "reason": "motor_power_gpio17_is_off"}
        health = self.system_health_snapshot()
        age = health.get("age_seconds")
        temperature = health.get("temperature_c")
        if (
            not isinstance(age, (int, float)) or isinstance(age, bool)
            or not math.isfinite(age) or age < 0 or age > 6.0
            or health.get("undervoltage_now") is not False
            or health.get("throttled_now") is not False
            or not isinstance(temperature, (int, float)) or isinstance(temperature, bool)
            or not math.isfinite(temperature) or temperature >= 75.0
        ):
            return {"ready": False, "reason": "system_health_interlock_not_clear", "health": health}
        return {"ready": True, "motor_power_gpio17_enabled": True, "health": health}

    def _motion_speed_ladder_preflight(self) -> dict[str, Any]:
        """Check fresh interlocks before the runner enables drives and moves."""

        owner = self._experiment_session_id
        if owner is None or self._experiment_motion_mode != "motion_speed_ladder":
            return {"ready": False, "reason": "motion speed-ladder does not own the CAN control channel"}
        if not self.motor_power.read().logical_on:
            return {"ready": False, "reason": "motor_power_gpio17_is_off"}
        if self.motion_runtime.has_active_motion() or any(
            self.motion_runtime.has_reference(node_id) for node_id in AXES
        ):
            return {"ready": False, "reason": "planned_position_mode_or_motion_is_already_active"}
        if self.experiment_runtime.snapshot().get("state") in {"preflight", "calibrating", "running", "stopping"}:
            return {"ready": False, "reason": "sine_matrix_session_is_active"}
        imu = _read_imu_observer_status()
        if not imu.get("fresh") or not imu.get("gyro_data_fresh") or not imu.get("accel_data_fresh"):
            return {"ready": False, "reason": "imu_observer_is_not_fresh", "imu": imu}
        health = self.system_health_snapshot()
        if (
            health.get("age_seconds", math.inf) > 6.0
            or health.get("undervoltage_now") is not False
            or health.get("throttled_now") is not False
            or not isinstance(health.get("temperature_c"), (int, float))
            or health["temperature_c"] >= 75.0
        ):
            return {"ready": False, "reason": "system_health_interlock_not_clear", "health": health}
        # The ladder owns the control channel before preflight starts, so the
        # background telemetry guard is already set. Treat this one fresh
        # status sweep as an explicit owner read; ordinary telemetry must
        # still yield while the owner is active.
        status = self.motor_status(allow_experiment_preflight=True)
        axis_states = {int(axis["node_id"]): axis for axis in status.get("axes", [])}
        initially_disabled_axes = []
        for node_id in AXES:
            axis = axis_states.get(node_id, {})
            can_enabled = axis.get("can_enabled")
            if (
                axis.get("online") is not True
                or (can_enabled is not True and can_enabled is not False)
                or axis.get("collision") is True
                or axis.get("speed_rpm") != 0
            ):
                return {"ready": False, "reason": f"axis_{node_id}_is_not_idle_or_state_unknown", "axes": axis_states}
            if can_enabled is False:
                initially_disabled_axes.append(node_id)
        return {
            "ready": True,
            "motor_power_gpio17_enabled": True,
            "axes": axis_states,
            "initially_disabled_axes": initially_disabled_axes,
            "imu_state": imu.get("state"),
            "health": health,
            "update_rate_hz": self.motion_runtime.update_rate_hz,
            "gpio17_changed": False,
            "encoder_zero_changed": False,
        }

    def _motion_speed_ladder_monitor(self, session_id: str) -> dict[str, Any]:
        """Recheck environmental interlocks throughout every research group."""

        try:
            self._assert_experiment_owner(session_id)
        except SweepRuntimeError as exc:
            return {"ready": False, "reason": str(exc)}
        power_enabled = self.motor_power.read().logical_on
        if not power_enabled:
            return {"ready": False, "reason": "motor_power_gpio17_is_off"}
        imu = _read_imu_observer_status()
        if not imu.get("fresh") or not imu.get("gyro_data_fresh") or not imu.get("accel_data_fresh"):
            return {"ready": False, "reason": "imu_observer_is_not_fresh", "imu": imu}
        health = self.system_health_snapshot()
        age = health.get("age_seconds")
        temperature = health.get("temperature_c")
        if (
            not isinstance(age, (int, float))
            or isinstance(age, bool)
            or not math.isfinite(age)
            or age < 0
            or age > 6.0
            or health.get("undervoltage_now") is not False
            or health.get("throttled_now") is not False
            or not isinstance(temperature, (int, float))
            or isinstance(temperature, bool)
            or not math.isfinite(temperature)
            or temperature >= 75.0
        ):
            return {"ready": False, "reason": "system_health_interlock_not_clear", "health": health}
        return {
            "ready": True,
            "motor_power_gpio17_enabled": power_enabled,
            "imu_state": imu.get("state"),
            "imu_sample_age_seconds": imu.get("sample_age_seconds"),
            "health": health,
        }

    def _motion_speed_ladder_capture_reference(self, session_id: str, node_id: int) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        if self._experiment_motion_mode not in {"motion_speed_ladder", "motion_duration_study"}:
            raise SweepRuntimeError("motion speed-ladder no longer owns position control")
        return self.capture_position_reference(node_id)

    def _motion_speed_ladder_set_can_enabled(
        self,
        session_id: str,
        node_id: int,
        enabled: bool,
    ) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        if self._experiment_motion_mode not in {"motion_speed_ladder", "motion_duration_study"}:
            raise SweepRuntimeError("motion speed-ladder no longer owns position control")
        if not isinstance(enabled, bool):
            raise ValueError("CAN enable state must be a boolean")
        with self._motor_command_gate:
            return self.set_can_enable(node_id, enabled)

    def _motion_speed_ladder_set_velocity_caps(
        self,
        session_id: str,
        caps_by_axis: dict[int, float],
        command_policy_by_axis: dict[int, str] | None = None,
        command_scale_by_axis: dict[int, float] | None = None,
    ) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        if set(caps_by_axis) != set(AXES):
            raise ValueError("speed-ladder cap update must specify both axes")
        with self._motor_command_gate:
            current_axes = self.motion_runtime.snapshot().get("axes")
            if not isinstance(current_axes, dict):
                raise SweepRuntimeError("position-control axis state is unavailable for the speed ladder")
            axes = {}
            for node_id in AXES:
                axis_state = current_axes.get(str(node_id))
                if not isinstance(axis_state, dict):
                    raise SweepRuntimeError(f"position-control state for axis {node_id} is unavailable")
                subdivision = axis_state.get("motor_subdivision")
                if node_id == 2 and (
                    isinstance(subdivision, bool) or not isinstance(subdivision, int)
                ):
                    raise SweepRuntimeError("Tilt motor subdivision is unavailable for the speed ladder")
                policy = (command_policy_by_axis or {}).get(node_id, "conservative")
                if command_scale_by_axis is not None and node_id in command_scale_by_axis:
                    scale = command_scale_by_axis[node_id]
                    if (
                        isinstance(scale, bool)
                        or not isinstance(scale, (int, float))
                        or not math.isfinite(float(scale))
                        or float(scale) <= 0.0
                    ):
                        raise ValueError(f"axis {node_id} F5 speed scale must be finite and positive")
                else:
                    scale = motion_speed_ladder_f5_command_scale(
                        node_id,
                        caps_by_axis[node_id],
                        subdivision if isinstance(subdivision, int) else 1,
                        policy=policy,
                    )
                axes[str(node_id)] = self.motion_runtime.set_velocity_cap(
                    node_id,
                    caps_by_axis[node_id],
                    f5_speed_command_scale=float(scale),
                )
        return {"status": "ok", "axes": axes}

    def _motion_speed_ladder_set_update_rate(self, session_id: str, update_rate_hz: int) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        with self._motor_command_gate:
            with self._position_setpoint_gate:
                return {"status": "ok", **self.motion_runtime.set_update_rate(update_rate_hz)}

    def _motion_speed_ladder_move_target(
        self,
        session_id: str,
        node_id: int,
        target_degrees: float,
    ) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        return self.set_planned_position_target(node_id, target_degrees)

    def _motion_speed_ladder_move_waypoints(
        self,
        session_id: str,
        waypoints: list[dict[int, float]],
        requested_duration_seconds: float | None = None,
    ) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        try:
            return self.set_planned_waypoints(
                waypoints,
                experiment_session_id=session_id,
                requested_duration_seconds=requested_duration_seconds,
            )
        except ValueError as exc:
            if "fewer than 5 position updates per segment" in str(exc):
                return {"status": "blocked", "reason": str(exc)}
            raise

    def _motion_speed_ladder_stop_motion(self, session_id: str) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        snapshot = self.motion_runtime.snapshot()
        path = snapshot.get("coordinated_path") or {}
        axes = snapshot.get("axes", {})
        if path.get("state") in {"running", "stopping"} and any(
            axis.get("state") in {"moving", "stopping"}
            for axis in axes.values()
        ):
            return self.stop_planned_position(1)
        if path.get("state") == "awaiting_encoder_settle":
            captured_axes = [
                node_id
                for node_id in AXES
                if axes.get(str(node_id), {}).get("reference_captured") is True
            ]
            if captured_axes and all(
                axes.get(str(node_id), {}).get("state") in {"settled", "ready"}
                for node_id in captured_axes
            ):
                return {"status": "already_at_endpoint_awaiting_encoder_settle"}
            settling_stops = {
                str(node_id): self.stop_planned_position(node_id)
                for node_id in captured_axes
                if axes.get(str(node_id), {}).get("state") not in {"settled", "ready"}
            }
            if settling_stops:
                return {"status": "stopping", "axes": settling_stops}
        return {
            "axes": {
                str(node_id): self.stop_planned_position(node_id)
                for node_id in AXES
                if self.motion_runtime.has_active_motion(node_id)
            },
        }

    def _motion_speed_ladder_emergency_stop(self, session_id: str) -> dict[str, Any]:
        """Invalidate stale F5 targets, then verify F6 zero through the CAN owner."""

        self._assert_experiment_owner(session_id)
        with self._motor_command_gate:
            with self._position_setpoint_gate:
                self.motion_runtime.deactivate_all()
            results = {
                str(node_id): self.set_speed(node_id, 0, acceleration=0)
                for node_id in AXES
            }
        all_stopped = all(
            result.get("requested_speed_rpm") == 0
            and result.get("verification") == "verified"
            and isinstance(result.get("speed_readback_rpm"), int)
            and not isinstance(result.get("speed_readback_rpm"), bool)
            and result.get("speed_readback_rpm") == 0
            for result in results.values()
        )
        return {
            "all_axes_stopped": all_stopped,
            "axes": results,
            "gpio17_changed": False,
            "fallback": "immediate F6 zero command with 0x32 zero-RPM readback verification",
        }

    def _motion_speed_ladder_release_references(self, session_id: str) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        with self._motor_command_gate:
            results = {
                str(node_id): self.release_position_reference(node_id)
                for node_id in AXES
            }
        return {
            "released": all(
                result.get("motion", {}).get("released") is True
                for result in results.values()
            ),
            "axes": results,
        }

    def _experiment_relax_after_use(
        self,
        session_id: str,
        stop_result: dict[str, Any],
    ) -> dict[str, Any]:
        """Release Pan holding torque only after a confirmed stop; never cut GPIO17."""
        with self._motor_command_gate, self._experiment_lock:
            self._assert_experiment_owner(session_id)
            gpio_before = self.motor_power.read()
            if stop_result.get("confirmed") is not True:
                return {
                    "state": "skipped",
                    "reason": "stop_not_confirmed",
                    "can_enabled": None,
                    "gpio17_enabled": gpio_before.logical_on,
                    "gpio17_changed": False,
                    "physical_power_cut": False,
                }
            if not gpio_before.logical_on:
                result = {
                    "state": "unconfirmed",
                    "reason": "motor_power_was_already_off",
                    "can_enabled": None,
                    "gpio17_enabled": False,
                    "gpio17_changed": False,
                    "physical_power_cut": False,
                }
                self._record_event(
                    "pan_relax_after_experiment_unconfirmed",
                    source="experiment_runner",
                    reason="gpio17_not_on_before_relaxation",
                    details={"stop": stop_result, **result},
                    gpio=gpio_before,
                )
                return result

            can_result = self.set_can_enable(1, False)
            gpio_after = self.motor_power.read()
            relaxed = (
                can_result.get("status") == "ok"
                and can_result.get("enabled") is False
                and gpio_after.logical_on is True
            )
            result = {
                "state": "relaxed" if relaxed else "unconfirmed",
                "reason": "experiment_terminal_stop_verified",
                "can_enabled": can_result.get("enabled"),
                "can_result": can_result,
                "gpio17_enabled": gpio_after.logical_on,
                "gpio17_changed": False,
                "physical_power_cut": False,
                "stop_verification": {
                    "confirmed": stop_result.get("confirmed"),
                    "speed_readback_rpm": stop_result.get("speed_readback_rpm"),
                    "stable_delta_counts": stop_result.get("stable_delta_counts"),
                },
            }
            self._record_event(
                "pan_relaxed_after_experiment" if relaxed else "pan_relax_after_experiment_unconfirmed",
                source="experiment_runner",
                reason="experiment_terminal_stop_verified",
                details=result,
                gpio=gpio_after,
            )
            return result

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
            if getattr(self, "_stationary_encoder_capture_reserved", False):
                if not is_stop:
                    return HTTPStatus.CONFLICT, {
                        "status": "error",
                        "message": "stationary Encoder capture owns CAN polling; finish or cancel it before motor commands",
                    }
                self._invalidate_stationary_capture_for_emergency_stop()
            with self._experiment_lock:
                active_mode = self._experiment_motion_mode
            if active_mode in {"motion_speed_ladder", "motion_duration_study"} and is_stop:
                runtime = (
                    self.motion_duration_study_runtime
                    if active_mode == "motion_duration_study"
                    else self.motion_speed_ladder_runtime
                )
                result = runtime.cancel()
                return HTTPStatus.ACCEPTED, {
                    "status": "cancelling_experiment",
                    "experiment": result,
                }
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
            if getattr(self, "_stationary_encoder_capture_reserved", False):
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

    def _stationary_encoder_capture_preflight(self) -> dict[str, Any]:
        """Verify relaxed, stationary drives and disabled auto-return via the sole owner."""
        observed_at_utc = datetime.now(timezone.utc).isoformat()
        observed_started_ns = time.monotonic_ns()

        def result(
            ready: bool,
            reason: str | None = None,
            reason_code: PreflightFailureCode | None = None,
            **fields: Any,
        ) -> dict[str, Any]:
            return {
                "ready": ready,
                "reason": reason,
                "reason_code": None if reason_code is None else reason_code.value,
                "observation_started_at_utc": observed_at_utc,
                "observation_started_monotonic_ns": observed_started_ns,
                "observation_finished_monotonic_ns": time.monotonic_ns(),
                "motor_commands_sent": False,
                **fields,
            }

        if not self.motor_power.read().logical_on:
            return result(False, "motor_power_gpio17_is_off", PreflightFailureCode.MOTOR_POWER_OFF)
        if self.motion_runtime.has_active_motion() or any(
            self.motion_runtime.has_reference(node_id) for node_id in AXES
        ):
            return result(
                False,
                "planned_motion_or_reference_is_active",
                PreflightFailureCode.MOTION_ACTIVE,
            )
        if self._active_speed_nodes():
            return result(False, "speed_control_lease_is_active", PreflightFailureCode.SPEED_LEASE_ACTIVE)
        with self._experiment_lock:
            if self._experiment_session_id is not None:
                return result(False, "another_experiment_owns_can", PreflightFailureCode.EXPERIMENT_ACTIVE)
        if not self.io_lock.acquire(timeout=CAN_COMMAND_TIMEOUT):
            return result(False, "can_control_channel_busy", PreflightFailureCode.CAN_CHANNEL_BUSY)
        try:
            with self.bus_session() as bus:
                owner = self._can_owner
                if owner is None or not owner.running:
                    return result(False, "existing_can_owner_not_running", PreflightFailureCode.OWNER_NOT_RUNNING)
                axis_to_node = dict(owner.encoder_feedback.axis_to_node)
                probe = collect_stationary_preflight_probe(
                    bus,
                    owner.encoder_feedback,
                    axis_to_node,
                    status_timeout=CAN_STATUS_TIMEOUT,
                )
                if probe.failure_reason is not None:
                    failure_code = PreflightFailureCode(probe.failure_code)
                    return result(
                        False,
                        probe.failure_reason,
                        failure_code,
                        axes_to_node=axis_to_node,
                        axes=probe.axes,
                        auto_return=probe.auto_return,
                    )
                return result(
                    True,
                    axes_to_node=axis_to_node,
                    axes=probe.axes,
                    auto_return=probe.auto_return,
                    motor_power_gpio17_on=True,
                )
        finally:
            self.io_lock.release()

    def start_stationary_encoder_capture(
        self,
        poll_interval_ms: int | None = None,
        *,
        poll_interval_us: int | None = None,
    ) -> dict[str, Any]:
        if poll_interval_ms is not None and poll_interval_us is not None:
            raise ValueError("provide only one of poll_interval_ms or poll_interval_us")
        with self._motor_command_gate:
            if getattr(self, "_stationary_encoder_capture_reserved", False):
                raise RuntimeError("a stationary Encoder capture already owns CAN polling")
            self._stationary_encoder_capture_reserved = True
            try:
                if poll_interval_us is not None:
                    snapshot = self.stationary_encoder_capture.start(poll_interval_us=poll_interval_us)
                elif poll_interval_ms is not None:
                    snapshot = self.stationary_encoder_capture.start(poll_interval_ms=poll_interval_ms)
                else:
                    snapshot = self.stationary_encoder_capture.start()
                return snapshot.as_dict()
            except Exception:
                capture = self.stationary_encoder_capture.status().as_dict()
                if capture.get("evidence") is None:
                    self._stationary_encoder_capture_reserved = False
                raise

    def start_auto_return_encoder_capture(self, period_ms: int = 50) -> dict[str, Any]:
        with self._motor_command_gate:
            if getattr(self, "_stationary_encoder_capture_reserved", False):
                raise RuntimeError("a stationary Encoder capture already owns CAN feedback")
            self._stationary_encoder_capture_reserved = True
            try:
                return self.auto_return_encoder_capture.start(period_ms=period_ms).as_dict()
            except Exception:
                capture = self.auto_return_encoder_capture.status().as_dict()
                finalization = capture.get("finalization")
                if capture.get("evidence") is None or (
                    isinstance(finalization, dict)
                    and finalization.get("sealed") is True
                    and all(capture.get("disable_acknowledged", {}).values())
                ):
                    self._stationary_encoder_capture_reserved = False
                raise

    def finish_auto_return_encoder_capture(self, *, cancel: bool) -> dict[str, Any]:
        capture = (
            self.auto_return_encoder_capture.cancel()
            if cancel
            else self.auto_return_encoder_capture.finalize()
        ).as_dict()
        finalization = capture.get("finalization")
        if (
            isinstance(finalization, dict)
            and finalization.get("sealed") is True
            and all(capture.get("disable_acknowledged", {}).values())
        ):
            with self._motor_command_gate:
                self._stationary_encoder_capture_reserved = False
        return capture

    def finish_stationary_encoder_capture(
        self, *, cancel: bool, emergency_stop: bool = False
    ) -> dict[str, Any]:
        with self._motor_command_gate:
            capture_service = self.stationary_encoder_capture
            if emergency_stop:
                capture_service.request_cancel_for_control_stop()
        # Joining polling workers and sealing evidence can block on filesystem
        # work. Keep the reservation active, but never hold the motor-command
        # gate while waiting so emergency stop can enter and dispatch promptly.
        capture_result = capture_service.cancel() if cancel or emergency_stop else capture_service.finalize()
        result = capture_result.as_dict()
        if result.get("finalization", {}).get("sealed") is True:
            with self._motor_command_gate:
                self._stationary_encoder_capture_reserved = False
        return result

    def stationary_capture_experiment_conflict(self) -> dict[str, str] | None:
        """Reject experiment starts while either stationary capture owns feedback."""
        with self._motor_command_gate:
            if getattr(self, "_stationary_encoder_capture_reserved", False):
                return {
                    "status": "error",
                    "message": "stationary Encoder capture owns CAN polling; finish or cancel it before starting a motion experiment",
                }
        return None

    def _invalidate_stationary_capture_for_emergency_stop(
        self, *, source: str = "emergency_stop"
    ) -> None:
        """Stop capture polling now and finalize evidence after the control action."""
        request_error = None
        try:
            auto_service = getattr(self, "auto_return_encoder_capture", None)
            auto_capture = auto_service.status().as_dict() if auto_service is not None else {}
            if auto_service is not None and self._auto_return_capture_requires_finish(auto_capture):
                auto_service.request_cancel_for_control_stop()
            elif source == "service_shutdown":
                self.stationary_encoder_capture.request_cancel_for_shutdown()
            else:
                self.stationary_encoder_capture.request_cancel_for_control_stop()
        except Exception as error:
            request_error = f"{type(error).__name__}: {error}"
        with self._stationary_capture_finalize_lock:
            self._stationary_capture_invalidation_request_error = request_error
            self._stationary_capture_finalize_source = source
            worker = self._stationary_capture_finalize_thread
            if worker is not None and worker.is_alive():
                return
            self._stationary_capture_finalize_thread = threading.Thread(
                target=self._finalize_stationary_capture_after_emergency_stop,
                name="stationary-encoder-emergency-finalizer",
                daemon=False,
            )
            self._stationary_capture_finalize_thread.start()

    def _finalize_stationary_capture_after_emergency_stop(self) -> None:
        source = self._stationary_capture_finalize_source or "emergency_stop"
        try:
            auto_service = getattr(self, "auto_return_encoder_capture", None)
            auto_capture = auto_service.status().as_dict() if auto_service is not None else {}
            if auto_service is not None and self._auto_return_capture_requires_finish(auto_capture):
                capture = self.finish_auto_return_encoder_capture(cancel=True)
            else:
                capture = self.finish_stationary_encoder_capture(cancel=True)
            request_error = self._stationary_capture_invalidation_request_error
            if request_error is not None:
                self._record_event(
                    "stationary_capture_cancel_request_failed",
                    source=f"{source}_background_finalizer",
                    reason=request_error,
                    details={"capture": capture, "motor_stop_will_continue": True},
                )
        except Exception as error:
            try:
                self._record_event(
                    "stationary_capture_cancel_finalize_failed",
                    source=f"{source}_background_finalizer",
                    reason=f"{type(error).__name__}: {error}",
                    details={"capture": (
                        auto_service.status().as_dict()
                        if auto_service is not None
                        else self.stationary_encoder_capture.status().as_dict()
                    )},
                )
            except Exception:
                pass
        except Exception:
            pass

    @staticmethod
    def _auto_return_capture_requires_finish(capture: Mapping[str, Any]) -> bool:
        return capture.get("state") in {
            "configuring", "capturing", "finalizing", "finalization_pending"
        } or (
            capture.get("session_id") is not None
            and not all(capture.get("disable_acknowledged", {}).values())
        )

    def capture_position_reference(
        self,
        node_id: int,
        *,
        minimum_angle_deg: float | None = None,
        maximum_angle_deg: float | None = None,
    ) -> dict[str, Any]:
        """Capture 0x31 as a temporary reference without homing or zeroing."""

        _validate_axis(node_id)
        if not self.motor_power.read().logical_on:
            return {"status": "blocked", "node_id": node_id, "reason": "motor_power_gpio17_is_off"}
        with self._speed_generation_lock:
            can_enabled = self._can_enabled_cache.get(node_id)
        if can_enabled is not True:
            return {
                "status": "blocked",
                "node_id": node_id,
                "reason": "CAN enable must be confirmed before capturing a planned-position reference",
            }
        with self._control_command():
            if not self.io_lock.acquire(timeout=CAN_COMMAND_TIMEOUT):
                return {"status": "busy", "node_id": node_id, "reason": "CAN control channel is busy"}
            try:
                if not self.motor_power.read().logical_on:
                    return {"status": "blocked", "node_id": node_id, "reason": "motor_power_gpio17_is_off"}
                with self.bus_session() as bus:
                    enabled = bus.read_enable(node_id, timeout=CAN_STATUS_TIMEOUT)
                    if enabled is not True:
                        self._can_enabled_cache[node_id] = enabled
                        return {
                            "status": "blocked",
                            "node_id": node_id,
                            "can_enabled": enabled,
                            "reason": "CAN enable could not be confirmed",
                        }
                    coordinate = bus.read_encoder(node_id, timeout=CAN_STATUS_TIMEOUT)
                    speed = bus.read_speed(node_id, timeout=CAN_STATUS_TIMEOUT)
                    subdivision = bus.read_subdivision(node_id, timeout=CAN_STATUS_TIMEOUT)
                self._can_enabled_cache[node_id] = True
                with self._position_setpoint_gate:
                    result = self.motion_runtime.capture_reference(
                        node_id,
                        coordinate_counts=int(coordinate.axis),
                        speed_rpm=int(speed.rpm),
                        motor_subdivision=subdivision,
                        minimum_angle_deg=minimum_angle_deg,
                        maximum_angle_deg=maximum_angle_deg,
                    )
                result["measured_speed_rpm"] = int(speed.rpm)
                self._claim_speed(node_id)
                self._set_speed_lease(node_id, 0)
            finally:
                self.io_lock.release()
        self._record_event(
            "planned_position_reference_captured",
            source="operator_panel",
            reason="captured_current_encoder_coordinate_without_homing_or_zeroing",
            details={"node_id": node_id, **result},
        )
        return {"status": "ok", "motion": result}

    def read_motor_subdivision(self, node_id: int) -> dict[str, Any]:
        """Read subdivision through the monolithic CAN owner while the drive is relaxed."""

        _validate_axis(node_id)
        if not self.motor_power.read().logical_on:
            return {"status": "blocked", "node_id": node_id, "reason": "motor_power_gpio17_is_off"}
        with self._motor_command_gate:
            if getattr(self, "_stationary_encoder_capture_reserved", False):
                return {
                    "status": "blocked",
                    "node_id": node_id,
                    "reason": "stationary_encoder_capture_owns_can_polling",
                }
            with self._experiment_lock:
                if self._experiment_session_id is not None:
                    return {"status": "busy", "node_id": node_id, "reason": "experiment_owns_can"}
            if self.motion_runtime.has_active_motion() or self._active_speed_nodes():
                return {"status": "busy", "node_id": node_id, "reason": "motion_or_speed_lease_active"}
            if not self.io_lock.acquire(timeout=CAN_COMMAND_TIMEOUT):
                return {"status": "busy", "node_id": node_id, "reason": "can_control_channel_busy"}
            try:
                with self.bus_session() as bus:
                    enabled = bus.read_enable(node_id, timeout=CAN_STATUS_TIMEOUT)
                    speed = bus.read_speed(
                        node_id,
                        timeout=CAN_STATUS_TIMEOUT,
                        collect_window=0.0,
                    )
                    if enabled or speed.rpm != 0:
                        return {
                            "status": "blocked",
                            "node_id": node_id,
                            "can_enabled": enabled,
                            "speed_rpm": speed.rpm,
                            "reason": "driver_must_be_disabled_and_stopped_for_diagnostic",
                        }
                    subdivision = bus.read_subdivision(node_id, timeout=CAN_STATUS_TIMEOUT)
                return {
                    "status": "ok",
                    "node_id": node_id,
                    "motor_subdivision": subdivision,
                    "can_enabled": False,
                    "speed_rpm": 0,
                    "motion": self.motion_runtime.snapshot()["axes"][str(node_id)],
                }
            finally:
                self.io_lock.release()

    def set_planned_position_target(self, node_id: int, target_degrees: float) -> dict[str, Any]:
        _validate_axis(node_id)
        with self._motor_command_gate:
            if getattr(self, "_power_off_in_progress", False):
                return {"status": "blocked", "node_id": node_id,
                        "reason": "motor_power_off_transition_in_progress"}
            if not self.motor_power.read().logical_on:
                return {"status": "blocked", "node_id": node_id, "reason": "motor_power_gpio17_is_off"}
            with self._speed_generation_lock:
                can_enabled = self._can_enabled_cache.get(node_id)
            if can_enabled is not True:
                return {
                    "status": "blocked",
                    "node_id": node_id,
                    "reason": "CAN enable is not confirmed",
                }
            with self._position_setpoint_gate:
                result = self.motion_runtime.set_target(node_id, target_degrees)
            self._record_event(
                "planned_position_target_accepted",
                source="operator_panel",
                reason="jerk_limited_absolute_target_accepted",
                details={"node_id": node_id, **result},
            )
            return {"status": "accepted", "motion": result}

    def set_planned_waypoints(
        self,
        waypoints: list[dict[int, float]],
        *,
        experiment_session_id: str | None = None,
        requested_duration_seconds: float | None = None,
        require_active_retarget: bool = False,
    ) -> dict[str, Any]:
        """Start a synchronized, endpoint-stopped path through Pan/Tilt targets."""

        with self._motor_command_gate:
            if getattr(self, "_power_off_in_progress", False):
                return {"status": "blocked", "reason": "motor_power_off_transition_in_progress"}
            with self._experiment_lock:
                owner_matches = (
                    experiment_session_id is not None
                    and self._experiment_session_id == experiment_session_id
                    and self._experiment_motion_mode in {"motion_speed_ladder", "motion_duration_study"}
                )
                if requested_duration_seconds is not None and not owner_matches:
                    return {
                        "status": "blocked",
                        "reason": "requested duration is only available to the active research session",
                    }
                if self._experiment_session_id is not None and not owner_matches:
                    return {
                        "status": "blocked",
                        "reason": "a CAN experiment owns the control channel",
                    }
            if experiment_session_id is not None:
                self._assert_experiment_owner(experiment_session_id)
            if not self.motor_power.read().logical_on:
                return {"status": "blocked", "reason": "motor_power_gpio17_is_off"}
            with self._speed_generation_lock:
                can_enabled = dict(self._can_enabled_cache)
            if any(can_enabled.get(node_id) is not True for node_id in AXES):
                return {
                    "status": "blocked",
                    "reason": "CAN enable must be confirmed for both axes",
                }
            with self._position_setpoint_gate:
                if require_active_retarget:
                    if requested_duration_seconds is not None or len(waypoints) != 1:
                        raise ValueError(
                            "latest-wins requires one static Pan/Tilt target and no absolute duration"
                        )
                    result = self.motion_runtime.retarget_latest_pose(waypoints[0])
                else:
                    result = self.motion_runtime.set_waypoints(
                        waypoints,
                        requested_duration_seconds=requested_duration_seconds,
                        allow_retarget=experiment_session_id is None,
                    )
                if result.get("status") == "accepted":
                    self._t_ref_path_diagnostics = None
                if result.get("status") == "blocked":
                    return result
            for node_id in AXES:
                self._claim_speed(node_id)
                self._set_speed_lease(node_id, 0)
        self._record_event(
            "planned_waypoint_path_accepted",
            source="operator_panel",
            reason=(
                "coordinated_latest_wins_pose_retarget_accepted"
                if require_active_retarget
                else "coordinated_jerk_limited_path_accepted"
            ),
            details=result.get("path", {}),
        )
        self.request_status_refresh()
        return result

    def set_latest_planned_pose(self, waypoints: list[dict[int, float]]) -> dict[str, Any]:
        """Replace the active coupled pose target without applying a time scale."""

        if len(waypoints) != 1:
            raise ValueError("retarget_latest requires exactly one coupled Pan/Tilt pose")
        result = self.set_planned_waypoints(waypoints, require_active_retarget=True)
        if result.get("status") == "accepted":
            result = {
                **result,
                "control": {
                    "mode": "latest_wins_static_pose",
                    "time_policy": "shortest_feasible_under_configured_velocity_acceleration_and_jerk_limits",
                    "t_ref_applied": False,
                    "requested_duration_applied": False,
                },
            }
        return result

    def motion_path_status_snapshot(self) -> dict[str, Any]:
        """Return the public capability and active-path contract."""

        motion = self.motion_runtime.snapshot()
        coordinated_path = motion["coordinated_path"]
        time_scaling_path = getattr(self, "_t_ref_path_diagnostics", None)
        if (
            isinstance(time_scaling_path, dict)
            and time_scaling_path.get("state") == "already_at_target"
        ):
            coordinated_path = dict(time_scaling_path)
        elif isinstance(coordinated_path, dict) and isinstance(time_scaling_path, dict):
            coordinated_path = dict(coordinated_path)
            coordinated_path["time_scaling"] = dict(
                time_scaling_path.get("time_scaling", {})
            )
        return {
            "status": "ok",
            "capabilities": {
                "t_ref_path_scaling": True,
                "latest_pose_retarget": True,
                "t_ref_active_retargeting": False,
            },
            "path": coordinated_path,
            "motion": motion,
        }

    def set_planned_t_ref_path(
        self,
        waypoints: list[dict[int, float]],
        *,
        t_ref_seconds: float,
        update_rate_hz: int,
        experiment_session_id: str | None = None,
    ) -> dict[str, Any]:
        """Scale one coupled operator path from its captured-reference coordinates."""

        with self._motor_command_gate:
            if getattr(self, "_power_off_in_progress", False):
                return {"status": "blocked", "reason": "motor_power_off_transition_in_progress"}
            with self._experiment_lock:
                if self._experiment_session_id is not None and self._experiment_session_id != experiment_session_id:
                    return {
                        "status": "blocked",
                        "reason": "a CAN experiment owns the control channel",
                    }
            if not self.motor_power.read().logical_on:
                return {"status": "blocked", "reason": "motor_power_gpio17_is_off"}
            with self._speed_generation_lock:
                can_enabled = dict(self._can_enabled_cache)
            if any(can_enabled.get(node_id) is not True for node_id in AXES):
                return {
                    "status": "blocked",
                    "reason": "CAN enable must be confirmed for both axes",
                }
            with self._position_setpoint_gate:
                result = start_operator_t_ref_path(
                    self.motion_runtime,
                    waypoints,
                    t_ref_seconds=t_ref_seconds,
                    update_rate_hz=update_rate_hz,
                )
            if result.get("status") == "blocked":
                if "active targets cannot be retimed" in str(result.get("reason", "")):
                    result = {
                        **result,
                        "error": "active_t_ref_target_not_supported",
                        "message": (
                            "T_ref only scales a path started from idle. This request did not "
                            "replace the moving target. To replace it, send action=retarget_latest "
                            "with one Pan/Tilt pose; that action uses the shortest feasible profile "
                            "under the configured limits and does not apply T_ref."
                        ),
                        "available_action": "retarget_latest",
                    }
                return result
            path = result.get("path")
            if isinstance(path, dict):
                self._t_ref_path_diagnostics = dict(path)
            if result.get("status") == "already_at_target":
                self._record_event(
                    "planned_waypoint_path_already_at_target",
                    source="operator_panel",
                    reason="t_ref_scaled_coupled_path_has_no_motor_coordinate_motion",
                    details=path if isinstance(path, dict) else {},
                )
                self.request_status_refresh()
                return result
            for node_id in AXES:
                self._claim_speed(node_id)
                self._set_speed_lease(node_id, 0)

        self._record_event(
            "planned_waypoint_path_accepted",
            source="operator_panel",
            reason="captured_reference_t_ref_scaled_path_accepted",
            details=result.get("path", {}),
        )
        self.request_status_refresh()
        return result

    def set_planned_position_update_rate(self, update_rate_hz: int) -> dict[str, Any]:
        with self._motor_command_gate:
            with self._experiment_lock:
                if self._experiment_session_id is not None:
                    return {
                        "status": "blocked",
                        "reason": "a CAN experiment owns the control channel",
                    }
            try:
                with self._position_setpoint_gate:
                    result = self.motion_runtime.set_update_rate(update_rate_hz)
            except ValueError as exc:
                return {"status": "blocked", "reason": str(exc)}
        self._record_event(
            "planned_position_update_rate_changed",
            source="operator_panel",
            reason="idle_update_rate_selected_for_measurement",
            details=result,
        )
        self.request_status_refresh()
        return {"status": "ok", **result}

    def stop_planned_position(self, node_id: int) -> dict[str, Any]:
        _validate_axis(node_id)
        with self._position_setpoint_gate:
            result = self.motion_runtime.request_stop(node_id)
        self._record_event(
            "planned_position_stop_requested",
            source="operator_panel",
            reason="jerk_limited_stop_requested",
            details={"node_id": node_id, **result},
        )
        return {"status": "stopping", "motion": result}

    def release_position_reference(self, node_id: int) -> dict[str, Any]:
        _validate_axis(node_id)
        with self._position_setpoint_gate:
            result = self.motion_runtime.release_reference(node_id)
        self._record_event(
            "planned_position_reference_released",
            source="operator_panel",
            reason="returned_axis_to_speed_control_mode",
            details={"node_id": node_id, **result},
        )
        return {"status": "ok", "motion": result}

    def _assert_experiment_owner(self, session_id: str) -> None:
        with self._experiment_lock:
            if not session_id or self._experiment_session_id != session_id:
                raise SweepRuntimeError("experiment no longer owns the Pan control channel")

    def _experiment_monitor(self) -> dict[str, Any]:
        power = self.motor_power.read()
        imu = _read_imu_observer_status()
        health = self.system_health_snapshot()
        return {
            "motor_power_enabled": power.logical_on,
            "imu_state": imu.get("state"),
            "imu_sample_age_seconds": imu.get("sample_age_seconds"),
            "health_age_seconds": health.get("age_seconds"),
            "undervoltage_now": health.get("undervoltage_now"),
            "throttled_now": health.get("throttled_now"),
            "temperature_c": health.get("temperature_c"),
        }

    def _experiment_preflight(self) -> dict[str, Any]:
        state = self._experiment_monitor()
        if self.motion_runtime.has_reference(1) or self.motion_runtime.has_reference(2):
            return {
                **state,
                "pan_online": False,
                "pan_can_enabled": False,
                "error": "release planned-position mode on both axes before starting an experiment",
            }
        if state["motor_power_enabled"] is not True:
            return {**state, "pan_online": False, "pan_can_enabled": False}
        if not self.io_lock.acquire(timeout=CAN_COMMAND_TIMEOUT):
            return {**state, "pan_online": False, "pan_can_enabled": False, "error": "CAN control lock busy"}
        try:
            with self.bus_session() as bus:
                enabled = bus.read_enable(1, timeout=EXPERIMENT_CAN_READ_TIMEOUT)
                coordinate = bus.read_encoder(1, timeout=EXPERIMENT_CAN_READ_TIMEOUT)
                speed = bus.read_speed(1, timeout=EXPERIMENT_CAN_READ_TIMEOUT)
                self._can_enabled_cache[1] = enabled
                return {
                    **state,
                    "pan_online": True,
                    "pan_can_enabled": enabled,
                    "pan_speed_rpm": speed.rpm,
                    "pan_zero_relative_platform_degrees": (
                        coordinate.axis * 360.0
                        / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
                        / PAN_GEAR_REDUCTION_RATIO
                    ),
                    "pan_coordinate_counts": coordinate.axis,
                    "status_observed_at_utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                }
        except (GimbalCanError, OSError, TimeoutError) as exc:
            return {
                **state,
                "pan_online": False,
                "pan_can_enabled": False,
                "error": f"{type(exc).__name__}: {exc}",
            }
        finally:
            self.io_lock.release()

    def _experiment_read_encoder(self, session_id: str, include_raw: bool = True) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        if not self.motor_power.read().logical_on:
            raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
        if not self.io_lock.acquire(timeout=EXPERIMENT_IO_LOCK_TIMEOUT):
            raise TimeoutError("Pan encoder could not acquire the CAN channel within 20 ms")
        started_ns = time.monotonic_ns()
        try:
            self._assert_experiment_owner(session_id)
            if not self.motor_power.read().logical_on:
                raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
            with self.bus_session() as bus:
                coordinate = bus.read_encoder(1, timeout=EXPERIMENT_CAN_READ_TIMEOUT)
                coordinate_received_ns = time.monotonic_ns()
                speed = bus.read_speed(1, timeout=EXPERIMENT_CAN_READ_TIMEOUT)
                speed_received_ns = time.monotonic_ns()
                raw_observation = None
                if include_raw:
                    raw_observation = self._raw_encoder_observation(
                        bus,
                        1,
                        timeout=EXPERIMENT_CAN_READ_TIMEOUT,
                        request_next=True,
                    )
            observed_monotonic_ns = time.monotonic_ns()
            coordinate_counts = int(coordinate.axis)
            result = {
                "observed_at_utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                "observed_monotonic_ns": observed_monotonic_ns,
                "coordinate_received_monotonic_ns": coordinate_received_ns,
                "speed_received_monotonic_ns": speed_received_ns,
                "read_duration_ms": (observed_monotonic_ns - started_ns) / 1e6,
                "node_id": 1,
                "coordinate_counts": coordinate_counts,
                "coordinate_motor_degrees": coordinate_counts * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
                "zero_relative_platform_degrees": (
                    coordinate_counts * 360.0
                    / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
                    / PAN_GEAR_REDUCTION_RATIO
                ),
                "speed_rpm": int(speed.rpm),
            }
            if include_raw:
                if raw_observation is None:
                    result["raw_encoder_counts_0x35"] = None
                    result["raw_encoder_sample_available"] = False
                elif isinstance(raw_observation, dict):
                    result["raw_encoder_counts_0x35"] = int(raw_observation["raw_counts_0x35"])
                    result["raw_encoder_sample_available"] = True
                    result["raw_encoder_sample_sequence"] = int(raw_observation["sequence"])
                    result["raw_encoder_sample_source"] = raw_observation["source"]
                    result["raw_encoder_received_at_utc"] = raw_observation["received_at_utc"]
                    result["raw_encoder_received_monotonic_ns"] = int(
                        raw_observation["received_at_monotonic_seconds"] * 1_000_000_000
                    )
                    result["raw_encoder_age_seconds"] = raw_observation["age_seconds"]
                else:
                    # Fake-bus and compatibility callers without the composed
                    # RX owner retain their direct isolated read behavior.
                    result["raw_encoder_counts_0x35"] = int(raw_observation.axis)
                    result["raw_encoder_sample_available"] = True
                    result["raw_encoder_received_monotonic_ns"] = observed_monotonic_ns
                result["include_raw"] = True
            self._mark_can_success()
            return result
        finally:
            self.io_lock.release()

    def _experiment_send_speed(self, session_id: str, speed_rpm: int, acceleration: int) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int) or abs(speed_rpm) > MAX_SPEED_RPM:
            raise ValueError(f"experiment speed must be an integer within ±{MAX_SPEED_RPM} RPM")
        if isinstance(acceleration, bool) or not isinstance(acceleration, int) or not 1 <= acceleration <= 255:
            raise ValueError("experiment acceleration must be an integer from 1 to 255")
        if not self.motor_power.read().logical_on:
            raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
        with self._experiment_lock:
            self._experiment_motion_mode = "speed"
        if not self.io_lock.acquire(timeout=EXPERIMENT_IO_LOCK_TIMEOUT):
            raise TimeoutError("CAN control channel busy for more than 20 ms")
        started_ns = time.monotonic_ns()
        try:
            self._assert_experiment_owner(session_id)
            if not self.motor_power.read().logical_on:
                raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
            with self.bus_session() as bus:
                bus.send_speed(
                    1,
                    speed_rpm=abs(speed_rpm),
                    clockwise=speed_rpm < 0,
                    acceleration=acceleration,
                    write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                )
            self._mark_can_success()
            return {"write_done_monotonic_ns": time.monotonic_ns(), "write_duration_ms": (time.monotonic_ns() - started_ns) / 1e6}
        except (GimbalCanError, OSError, TimeoutError) as exc:
            self._mark_can_failure(f"{type(exc).__name__}: {exc}")
            raise
        finally:
            self.io_lock.release()

    def _experiment_send_position(
        self,
        session_id: str,
        coordinate_counts: int,
        speed_rpm: int,
        acceleration: int,
    ) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        if isinstance(coordinate_counts, bool) or not isinstance(coordinate_counts, int):
            raise ValueError("experiment position must be an integer encoder coordinate")
        if not -(1 << 23) < coordinate_counts < (1 << 23):
            raise ValueError("experiment position is outside the signed 24-bit F5 range")
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int) or not 0 <= speed_rpm <= MAX_SPEED_RPM:
            raise ValueError(f"F5 speed limit must be an integer from 0 to {MAX_SPEED_RPM} RPM")
        if isinstance(acceleration, bool) or not isinstance(acceleration, int) or not 1 <= acceleration <= 255:
            raise ValueError("F5 acceleration must be an integer from 1 to 255")
        if not self.motor_power.read().logical_on:
            raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
        with self._experiment_lock:
            self._experiment_motion_mode = "position"
        if not self.io_lock.acquire(timeout=EXPERIMENT_IO_LOCK_TIMEOUT):
            raise TimeoutError("CAN control channel busy for more than 20 ms")
        started_ns = time.monotonic_ns()
        try:
            self._assert_experiment_owner(session_id)
            if not self.motor_power.read().logical_on:
                raise SweepRuntimeError("GPIO17 motor power went off during the experiment")
            with self.bus_session() as bus:
                receipt = self._send_position_setpoint(
                    bus,
                    node_id=1,
                    target_counts=coordinate_counts,
                    speed_rpm=speed_rpm,
                    acceleration=acceleration,
                    write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                )
            self._mark_can_success()
            write_done_at = time.monotonic_ns() if receipt is None else receipt.write_completed_at_monotonic_ns
            write_duration_ms = (
                (write_done_at - started_ns) / 1e6
                if receipt is None
                else receipt.write_duration_ms
            )
            return {
                "write_done_monotonic_ns": write_done_at,
                "write_duration_ms": write_duration_ms,
            }
        except (GimbalCanError, OSError, TimeoutError) as exc:
            self._mark_can_failure(f"{type(exc).__name__}: {exc}")
            raise
        finally:
            self.io_lock.release()

    def _experiment_renew_lease(self, session_id: str, speed_rpm: int | None) -> None:
        self._assert_experiment_owner(session_id)
        now = time.monotonic()
        with self._speed_generation_lock:
            self._speed_last_command_at[1] = now
            self._speed_lease_speed[1] = int(speed_rpm or 0)
            self._speed_lease_until[1] = (
                now + EXPERIMENT_SPEED_LEASE_SECONDS if speed_rpm else 0.0
            )
            self._motion_sample_until[1] = 0.0

    def _experiment_imu_capture(
        self,
        action: str,
        run_id: str,
        session_id: str,
        metadata: dict[str, Any],
    ) -> dict[str, Any]:
        self._assert_experiment_owner(session_id)
        if action not in {"start", "stop"}:
            raise ValueError("IMU capture action must be start or stop")
        request_id = str(uuid.uuid4())
        request = {
            "request_id": request_id,
            "action": action,
            "run_id": run_id,
            "session_id": session_id,
            "metadata": metadata,
        }
        request_path = IMU_EXPERIMENT_CAPTURE_REQUEST_PATH
        request_path.parent.mkdir(parents=True, exist_ok=True)
        temporary = request_path.with_name(f".{request_path.name}.{request_id}.tmp")
        temporary.write_text(json.dumps(request, ensure_ascii=False, sort_keys=True) + "\n", encoding="utf-8")
        temporary.replace(request_path)
        expected_state = "capturing" if action == "start" else "complete"
        deadline = time.monotonic() + EXPERIMENT_CAPTURE_COMMAND_TIMEOUT
        while time.monotonic() < deadline:
            try:
                status = json.loads(IMU_EXPERIMENT_CAPTURE_STATUS_PATH.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                status = None
            if isinstance(status, dict) and status.get("request_id") == request_id:
                if status.get("state") == "error":
                    raise SweepRuntimeError(f"IMU observer rejected capture request: {status.get('error')}")
                if status.get("state") == expected_state and status.get("run_id") == run_id:
                    return status
            time.sleep(EXPERIMENT_CAPTURE_POLL_SECONDS)
        raise SweepRuntimeError(
            f"IMU observer did not acknowledge {action} capture for run {run_id} within {EXPERIMENT_CAPTURE_COMMAND_TIMEOUT}s"
        )

    @contextmanager
    def bus_session(self):
        """Keep one SLCAN session alive and recover it after transport errors.

        Opening the CANable for every HTTP request resets the adapter and
        makes a slider feel like a sequence of unrelated cold starts.  The
        Pi owns one serialized bus session instead; ``io_lock`` remains the
        single writer/reader gate. Callers acquire it before entering this
        context; reconciliation follows ``io_lock -> CAN owner -> feedback
        config lock -> RX transaction``.
        """

        if self._bus is None:
            bus = self.open_bus()
            bus.__enter__()
            owner = CanOwnerRuntime(bus)
            try:
                owner.start()
            except Exception:
                bus.close()
                raise
            self._bus = bus
            self._can_owner = owner
        owner = self._can_owner
        if owner is not None and self.motor_power.read().logical_on:
            # A new process cannot know whether the drive retained a prior
            # 0x01 setting. Reconcile through the sole owner before status can
            # request a 0x35 poll. A failed ACK retains the live RX owner so a
            # later API operation can retry.
            owner.reconcile_auto_return_disabled()
        try:
            yield self._bus
        except OSError:
            self._drop_bus()
            raise

    def _drop_bus(self) -> None:
        bus = self._bus
        if bus is not None:
            owner = self._can_owner
            if owner is not None:
                # Keep RX alive if auto-return cleanup cannot be confirmed;
                # closing SLCAN underneath its reader would make recovery ambiguous.
                try:
                    power_is_on = self.motor_power.read().logical_on
                except GpioError:
                    power_is_on = True
                if not power_is_on:
                    owner.encoder_feedback.mark_auto_return_unknown()
                    self._record_event(
                        "encoder_auto_return_state_unknown",
                        source="can_owner_shutdown",
                        reason="motor_power_gpio17_is_off_at_owner_close",
                        details={"auto_return_state": "unknown", "gpio17_enabled": False},
                    )
                owner.close(auto_return_disable_required=power_is_on)
            self._can_owner = None
            self._bus = None
            bus.close()
            with self._transport_lock:
                self._can_reopen_count += 1
                self._can_transport_state = "recovering"

    def _send_position_setpoint(
        self,
        bus: SlcanBus,
        *,
        node_id: int,
        target_counts: int,
        speed_rpm: int,
        acceleration: int,
        write_timeout: float,
    ) -> PositionWriteReceipt | None:
        """Route current position targets through the shared bounded TX port."""

        return send_position_setpoint(
            bus,
            getattr(self, "_can_owner", None),
            node_id=node_id,
            target_counts=target_counts,
            speed_rpm=speed_rpm,
            acceleration=acceleration,
            write_timeout=write_timeout,
        )

    def _write_position_setpoints(
        self,
        bus: SlcanBus,
        setpoints: list[Any],
        successfully_sent_nodes: set[int] | None = None,
        attempted_nodes: set[int] | None = None,
    ) -> set[int]:
        """Write a whole trajectory tick under one generation serialization gate."""

        sent_nodes = successfully_sent_nodes if successfully_sent_nodes is not None else set()
        traced_nodes = attempted_nodes if attempted_nodes is not None else set()
        with self._position_setpoint_gate:
            for setpoint in setpoints:
                if not self.motion_runtime.is_current(setpoint):
                    continue
                write_started = time.monotonic_ns()
                try:
                    receipt = self._send_position_setpoint(
                        bus,
                        node_id=setpoint.node_id,
                        target_counts=setpoint.target_coordinate_counts,
                        speed_rpm=setpoint.speed_limit_rpm,
                        acceleration=setpoint.acceleration,
                        write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                    )
                except Exception as exc:
                    attempt_completed = time.monotonic_ns()
                    self.motion_runtime.record_write_attempt(
                        setpoint,
                        attempt=PositionWriteAttempt(
                            attempt_started_monotonic_seconds=write_started / 1e9,
                            attempt_completed_monotonic_seconds=attempt_completed / 1e9,
                            status="write_error",
                            attempt_duration_ms=(attempt_completed - write_started) / 1e6,
                            timing_source="attempt_envelope",
                            error_type=type(exc).__name__,
                            error_message=str(exc)[:512],
                        ),
                    )
                    traced_nodes.add(setpoint.node_id)
                    raise
                attempt_completed = time.monotonic_ns()
                if receipt is None:
                    actual_write_started = None
                    actual_write_completed = None
                    write_duration_ms = None
                    timing_source = "attempt_envelope"
                else:
                    actual_write_started = receipt.write_started_at_monotonic_ns
                    actual_write_completed = receipt.write_completed_at_monotonic_ns
                    write_duration_ms = receipt.write_duration_ms
                    timing_source = "can_tx_receipt"
                self.motion_runtime.record_write_attempt(
                    setpoint,
                    attempt=PositionWriteAttempt(
                        attempt_started_monotonic_seconds=write_started / 1e9,
                        attempt_completed_monotonic_seconds=attempt_completed / 1e9,
                        status="success",
                        attempt_duration_ms=(attempt_completed - write_started) / 1e6,
                        write_started_monotonic_seconds=(
                            None
                            if actual_write_started is None
                            else actual_write_started / 1e9
                        ),
                        write_completed_monotonic_seconds=(
                            None
                            if actual_write_completed is None
                            else actual_write_completed / 1e9
                        ),
                        can_write_duration_ms=write_duration_ms,
                        timing_source=timing_source,
                    ),
                )
                traced_nodes.add(setpoint.node_id)
                sent_nodes.add(setpoint.node_id)
        return sent_nodes

    def _write_position_setpoint(self, bus: SlcanBus, setpoint: Any) -> bool:
        """Atomically validate, write, and acknowledge one hold F5."""

        return setpoint.node_id in self._write_position_setpoints(bus, [setpoint])

    def _raw_encoder_observation(
        self,
        bus: SlcanBus,
        node_id: int,
        *,
        timeout: float,
        request_next: bool,
    ) -> Any | None:
        """Return the received 0x35 sample and optionally request its successor."""

        # While a stationary capture owns polling, its dedicated producer is
        # the only caller allowed to request the next 0x35 frame. Keep reading
        # the owner's latest sample here so status/velocity snapshots remain
        # useful, but do not create a competing background poll stream.
        request_next = request_next and not getattr(
            self, "_stationary_encoder_capture_reserved", False
        )

        return read_raw_encoder_observation(
            bus,
            getattr(self, "_can_owner", None),
            node_id,
            timeout=timeout,
            request_next=request_next,
            poll_interval_seconds=ENCODER_FEEDBACK_POLL_INTERVAL_SECONDS,
            poll_write_timeout=min(timeout, EXPERIMENT_CAN_WRITE_TIMEOUT),
        )

    def _update_encoder_velocity(
        self,
        node_id: int,
        *,
        observed_at: float,
        raw_counts: int,
        sequence: int | None,
    ) -> dict[str, Any]:
        tracker = getattr(self, "_encoder_velocity_tracker", None)
        if sequence is not None and tracker is not None:
            return tracker.update_sample(
                node_id,
                sequence=sequence,
                observed_at=observed_at,
                raw_counts=raw_counts,
            )
        result = self._encoder_velocity_estimators[node_id].update(observed_at, raw_counts)
        return result

    def _encoder_feedback_payload(self) -> dict[str, Any]:
        owner = getattr(self, "_can_owner", None)
        if owner is None:
            return {
                "state": "not_started",
                "receive": None,
                "axes": {
                    str(node_id): {
                        "axis": node_id,
                        "node_id": node_id,
                        "sample_count": 0,
                        "latest_sequence": 0,
                        "latest_age_seconds": None,
                        "mean_period_seconds": None,
                        "minimum_period_seconds": None,
                        "maximum_period_seconds": None,
                        "measured_rate_hz": None,
                        "poll_requests": 0,
                        "poll_responses": 0,
                        "poll_timeouts": 0,
                        "late_poll_responses": 0,
                        "request_errors": 0,
                        "protocol_errors": 0,
                        "backpressure_events": 0,
                        "ring_overwrites": 0,
                        "auto_return_state": "unknown",
                        "auto_return_period_ms": None,
                        "auto_return_uncertain": True,
                        "auto_return_sample_count": 0,
                        "auto_return_latest_age_seconds": None,
                        "auto_return_mean_period_seconds": None,
                        "auto_return_measured_rate_hz": None,
                        "latest": None,
                        "motion_tick_latest": None,
                        "motion_tick_dropped": 0,
                    }
                    for node_id in AXES
                },
                "tx": None,
            }
        return owner.feedback_snapshot()

    def set_encoder_auto_return(
        self,
        node_id: int,
        period_ms: int,
    ) -> tuple[HTTPStatus, dict[str, Any]]:
        """Configure one axis's 0x35 stream through the existing CAN owner."""

        if isinstance(node_id, bool) or not isinstance(node_id, int):
            raise ValueError("node_id must be the integer 1 or 2")
        _validate_axis(node_id)
        if isinstance(period_ms, bool) or not isinstance(period_ms, int):
            raise ValueError("period_ms must be an integer from 0 to 65535; zero disables auto-return")
        if not 0 <= period_ms <= 0xFFFF:
            raise ValueError("period_ms must be an integer from 0 to 65535; zero disables auto-return")

        with self._motor_command_gate:
            if getattr(self, "_stationary_encoder_capture_reserved", False):
                return HTTPStatus.CONFLICT, {
                    "status": "blocked",
                    "node_id": node_id,
                    "reason": "stationary_encoder_capture_owns_can_polling",
                }
            with self._experiment_lock:
                if self._experiment_session_id is not None:
                    return HTTPStatus.CONFLICT, {
                        "status": "blocked",
                        "node_id": node_id,
                        "reason": "a CAN experiment owns the control channel",
                    }
            if self.motion_runtime.has_active_motion():
                return HTTPStatus.CONFLICT, {
                    "status": "blocked",
                    "node_id": node_id,
                    "reason": "planned_position_motion_is_active",
                }
            active_speed_nodes = self._active_speed_nodes()
            if active_speed_nodes:
                return HTTPStatus.CONFLICT, {
                    "status": "blocked",
                    "node_id": node_id,
                    "active_speed_nodes": sorted(active_speed_nodes),
                    "reason": "release_active_speed_leases_before_changing_encoder_feedback_mode",
                }
            if not self.motor_power.read().logical_on:
                return HTTPStatus.CONFLICT, {
                    "status": "blocked",
                    "node_id": node_id,
                    "reason": "motor_power_gpio17_is_off",
                }

            priority_was_set = self._control_priority.is_set()
            self._control_priority.set()
            io_lock_acquired = False
            try:
                if not self.io_lock.acquire(timeout=CAN_COMMAND_TIMEOUT):
                    return HTTPStatus.CONFLICT, {
                        "status": "busy",
                        "node_id": node_id,
                        "reason": "can_bus_is_busy",
                    }
                io_lock_acquired = True
                try:
                    if not self.motor_power.read().logical_on:
                        return HTTPStatus.CONFLICT, {
                            "status": "blocked",
                            "node_id": node_id,
                            "reason": "motor_power_gpio17_is_off",
                        }
                    with self.bus_session() as bus:
                        owner = self._can_owner
                        if owner is None or owner.bus is not bus or not owner.running:
                            return HTTPStatus.SERVICE_UNAVAILABLE, {
                                "status": "error",
                                "node_id": node_id,
                                "reason": "monolithic_can_owner_not_running",
                                "outcome_unknown": False,
                            }
                        try:
                            owner.encoder_feedback.configure_auto_return(
                                node_id,
                                period_ms=period_ms,
                            )
                        except GimbalCanError as error:
                            message = str(error)
                            if "rejected encoder auto-return" in message:
                                return HTTPStatus.CONFLICT, {
                                    "status": "rejected",
                                    "node_id": node_id,
                                    "period_ms": period_ms,
                                    "outcome_unknown": False,
                                    "message": message,
                                    "encoder_feedback": owner.feedback_snapshot(),
                                }
                            if "poll is in flight" in message:
                                return HTTPStatus.CONFLICT, {
                                    "status": "busy",
                                    "node_id": node_id,
                                    "period_ms": period_ms,
                                    "outcome_unknown": False,
                                    "message": message,
                                    "encoder_feedback": owner.feedback_snapshot(),
                                }
                            raise
                        feedback = owner.feedback_snapshot()
                except (CanProtocolError, CanTimeout, GimbalCanError, OSError) as error:
                    feedback = self._encoder_feedback_payload()
                    self._record_event(
                        "encoder_auto_return_configuration_unconfirmed",
                        source="api",
                        reason="auto_return_acknowledgement_or_transport_unconfirmed",
                        details={
                            "node_id": node_id,
                            "period_ms": period_ms,
                            "error": f"{type(error).__name__}: {error}",
                            "outcome_unknown": True,
                        },
                    )
                    return HTTPStatus.SERVICE_UNAVAILABLE, {
                        "status": "unknown",
                        "node_id": node_id,
                        "period_ms": period_ms,
                        "outcome_unknown": True,
                        "error": type(error).__name__,
                        "message": str(error),
                        "recovery": "read /api/status before retrying; reuse this Idempotency-Key to reconcile",
                        "encoder_feedback": feedback,
                    }
                finally:
                    if io_lock_acquired:
                        self.io_lock.release()
            finally:
                if not priority_was_set:
                    self._control_priority.clear()

            axis = feedback["axes"][str(node_id)]
            sample_count = axis["auto_return_sample_count"]
            measured_rate_hz = axis["auto_return_measured_rate_hz"]
            if period_ms == 0:
                measurement_state = "disabled"
            elif measured_rate_hz is not None:
                measurement_state = "measured"
            elif sample_count == 0:
                measurement_state = "waiting_for_first_auto_return_sample"
            else:
                measurement_state = "waiting_for_second_auto_return_sample"
            measurement = {
                "state": measurement_state,
                "sample_count": sample_count,
                "measured_rate_hz": measured_rate_hz,
                "mean_period_seconds": axis["auto_return_mean_period_seconds"],
                "latest_age_seconds": axis["auto_return_latest_age_seconds"],
                "latest": axis["latest"],
            }
            self._record_event(
                "encoder_auto_return_configured" if period_ms else "encoder_auto_return_disabled",
                source="api",
                reason="acknowledged_encoder_auto_return_configuration",
                details={
                    "node_id": node_id,
                    "period_ms": period_ms,
                    "rx_measurement": measurement,
                },
            )
            return HTTPStatus.OK, {
                "status": "ok",
                "node_id": node_id,
                "period_ms": period_ms,
                "enabled": period_ms > 0,
                "configuration_acknowledged": True,
                "rx_measurement": measurement,
                "encoder_feedback": feedback,
            }

    def _ingest_position_encoder_telemetry(
        self,
        owner: CanOwnerRuntime,
        active_axes: set[int],
        sequence_cursors: dict[int, int],
        *,
        stream_generation: int,
    ) -> None:
        """Append bounded new 0x35 observations for currently active axes."""

        for node_id in sorted(active_axes):
            samples = owner.encoder_feedback.samples(
                node_id,
                after_sequence=sequence_cursors[node_id],
                limit=32,
            )
            for sample in samples:
                if sample.sequence <= sequence_cursors[node_id]:
                    continue
                with self._position_setpoint_gate:
                    self.motion_runtime.record_motion_encoder_telemetry(
                        node_id,
                        sample,
                        stream_generation=stream_generation,
                    )
                sequence_cursors[node_id] = sample.sequence

    def _motion_control_loop(self) -> None:
        """Stream jerk-limited F5 targets from the Pi, never from the browser."""

        last_step_at: float | None = None
        next_deadline = time.monotonic()
        last_feedback_at = {node_id: 0.0 for node_id in AXES}
        last_encoder_capture_at = {node_id: 0.0 for node_id in AXES}
        last_encoder_owner: object = object()
        encoder_stream_generation = 0
        last_encoder_sample_sequence = {node_id: 0 for node_id in AXES}
        pending_speed_feedback: tuple[int, float] | None = None
        pending_encoder_feedback: tuple[int, float] | None = None
        last_motion_readback_kind: str | None = None
        while not self._motion_control_stop.is_set():
            period_seconds = self.motion_runtime.update_period_seconds
            owner = getattr(self, "_can_owner", None)
            if owner is not last_encoder_owner:
                last_encoder_owner = owner
                encoder_stream_generation += 1
                last_encoder_sample_sequence = {node_id: 0 for node_id in AXES}
            if not self.motion_runtime.has_active_motion():
                last_step_at = None
                pending_speed_feedback = None
                pending_encoder_feedback = None
                if owner is not None and owner.running:
                    # Do not backfill idle-time telemetry into a later motion
                    # trace; retain only the RX sequence as the next cursor.
                    for node_id in AXES:
                        sample = owner.encoder_feedback.latest(node_id)
                        if sample is not None:
                            last_encoder_sample_sequence[node_id] = max(
                                last_encoder_sample_sequence[node_id],
                                sample.sequence,
                            )
                self._motion_control_stop.wait(0.01)
                next_deadline = time.monotonic()
                continue

            now = time.monotonic()
            if now < next_deadline:
                remaining = next_deadline - now
                if remaining > POSITION_CONTROL_SPIN_WINDOW_SECONDS:
                    self._motion_control_stop.wait(
                        remaining - POSITION_CONTROL_SPIN_WINDOW_SECONDS
                    )
                else:
                    # Condition waits at sub-millisecond periods add scheduler
                    # jitter. Sleep most of the interval, then spin briefly so
                    # the sole CAN writer meets high-rate F5 deadlines without
                    # turning the entire control period into a busy loop.
                    while (
                        not self._motion_control_stop.is_set()
                        and time.monotonic() < next_deadline
                    ):
                        pass
                continue
            lateness = now - next_deadline
            if lateness >= period_seconds:
                missed = int(lateness / period_seconds)
                self.motion_runtime.note_missed_deadline(max(1, missed))
                next_deadline += missed * period_seconds

            self.motion_runtime.note_scheduled_tick()

            if self._control_priority.is_set():
                self.motion_runtime.note_busy_tick()
                next_deadline = time.monotonic() + period_seconds
                continue
            if not self.io_lock.acquire(blocking=False):
                self.motion_runtime.note_busy_tick()
                next_deadline = time.monotonic() + period_seconds
                continue

            setpoints = []
            successfully_sent_nodes: set[int] = set()
            attempted_nodes: set[int] = set()
            try:
                motor_power_on, motor_power_error = self._motion_motor_power_state()
                if motor_power_on is not True:
                    for node_id in AXES:
                        if self.motion_runtime.has_active_motion(node_id):
                            with self._position_setpoint_gate:
                                self.motion_runtime.fail(
                                    node_id,
                                    motor_power_error or "GPIO17 motor power became unavailable",
                                )
                    self._record_event(
                        "planned_position_fault",
                        source="position_controller",
                        reason=(
                            "motor_power_unavailable_during_motion"
                            if motor_power_on is False
                            else "motor_power_observation_unavailable_during_motion"
                        ),
                        details={"error": motor_power_error},
                    )
                    continue

                with self.bus_session() as bus:
                    now = time.monotonic()
                    dt = (
                        period_seconds
                        if last_step_at is None
                        else min(0.05, max(period_seconds, now - last_step_at))
                    )
                    # Capture the previously received telemetry before planning
                    # and issuing this tick's setpoints. It is recorded for
                    # analysis only and is not used as planner feedback.
                    owner = getattr(self, "_can_owner", None)
                    if owner is not last_encoder_owner:
                        last_encoder_owner = owner
                        encoder_stream_generation += 1
                        last_encoder_sample_sequence = {node_id: 0 for node_id in AXES}
                    owner_ready = owner is not None and owner.bus is bus and owner.running
                    axes_before_tick = set(self.motion_runtime.axes_in_trajectory())
                    axes_before_tick.update(self.motion_runtime.axes_awaiting_feedback())
                    if owner_ready:
                        owner.record_motion_tick_snapshot(
                            axes_before_tick,
                            observed_at_monotonic=now,
                        )
                        self._ingest_position_encoder_telemetry(
                            owner,
                            axes_before_tick,
                            last_encoder_sample_sequence,
                            stream_generation=encoder_stream_generation,
                        )

                    with self._position_setpoint_gate:
                        setpoints = self.motion_runtime.step(dt, now=now)
                    last_step_at = now
                    awaiting_feedback = self.motion_runtime.axes_awaiting_feedback()
                    feedback_axes = set(self.motion_runtime.axes_in_trajectory())
                    feedback_axes.update(awaiting_feedback)
                    owner = getattr(self, "_can_owner", None)
                    if owner is not last_encoder_owner:
                        last_encoder_owner = owner
                        encoder_stream_generation += 1
                        last_encoder_sample_sequence = {node_id: 0 for node_id in AXES}

                    self._write_position_setpoints(
                        bus,
                        setpoints,
                        successfully_sent_nodes,
                        attempted_nodes,
                    )

                    # Poll after the newest F5 writes. 0x35 requests have one
                    # in-flight slot per axis. Poll writes are low priority and
                    # receive only a fraction of the slack before the next F5.
                    # If the budget is exhausted, skip/coalesce the query.
                    if owner is not None and owner.bus is bus and owner.running and feedback_axes:
                        poll_budget_started_at = time.monotonic()
                        seconds_until_next_tick = max(
                            0.0,
                            next_deadline + period_seconds - poll_budget_started_at,
                        )
                        poll_write_budget = encoder_poll_write_budget_seconds(
                            motion_period_seconds=period_seconds,
                            seconds_until_next_tick=seconds_until_next_tick,
                            due_axis_count=len(feedback_axes),
                        )
                        if poll_write_budget > 0:
                            poll_batch_deadline = (
                                poll_budget_started_at + poll_write_budget * len(feedback_axes)
                            )
                            for node_id in sorted(feedback_axes):
                                axis_deadline = min(
                                    poll_batch_deadline,
                                    time.monotonic() + min(
                                        EXPERIMENT_CAN_WRITE_TIMEOUT,
                                        poll_write_budget,
                                    ),
                                )
                                try:
                                    owner.request_encoder_poll_if_due(
                                        node_id,
                                        interval_seconds=ENCODER_FEEDBACK_POLL_INTERVAL_SECONDS,
                                        write_timeout=min(
                                            EXPERIMENT_CAN_WRITE_TIMEOUT,
                                            poll_write_budget,
                                        ),
                                        deadline_monotonic=axis_deadline,
                                    )
                                except (GimbalCanError, OSError, TimeoutError, ValueError):
                                    # F5 remains authoritative; polling is best effort.
                                    continue

                    # Service the previous 0x32 request without waiting. The
                    # trajectory writer must never spend a 50 ms response
                    # timeout inside its 10 ms F5 update loop.
                    if pending_speed_feedback is not None:
                        node_id, requested_at = pending_speed_feedback
                        sampled_at = time.monotonic()
                        try:
                            speed = bus.poll_speed_readback(node_id)
                        except (GimbalCanError, OSError, TimeoutError, ValueError) as exc:
                            self._position_speed_feedback_at[node_id] = sampled_at
                            self.motion_runtime.record_speed_readback_error(
                                node_id,
                                error=f"{type(exc).__name__}: {exc}",
                                now=sampled_at,
                                request_started_at=requested_at,
                            )
                            pending_speed_feedback = None
                        else:
                            if speed is not None:
                                self._position_speed_feedback_at[node_id] = sampled_at
                                self.motion_runtime.record_speed_readback(
                                    node_id,
                                    speed_rpm=int(speed.rpm),
                                    now=sampled_at,
                                    request_started_at=requested_at,
                                )
                                pending_speed_feedback = None
                            elif sampled_at - requested_at >= POSITION_SPEED_FEEDBACK_TIMEOUT_SECONDS:
                                self._position_speed_feedback_at[node_id] = sampled_at
                                self.motion_runtime.record_speed_readback_error(
                                    node_id,
                                    error=(
                                        "CanTimeout: no speed response from CAN "
                                        f"ID 0x{node_id:03x} within "
                                        f"{POSITION_SPEED_FEEDBACK_TIMEOUT_SECONDS:g}s"
                                    ),
                                    now=sampled_at,
                                    request_started_at=requested_at,
                                )
                                pending_speed_feedback = None

                    elif pending_encoder_feedback is not None:
                        node_id, requested_at = pending_encoder_feedback
                        sampled_at = time.monotonic()
                        try:
                            encoder = bus.poll_encoder_readback(node_id)
                        except (GimbalCanError, OSError, TimeoutError, ValueError) as exc:
                            with self._position_setpoint_gate:
                                self.motion_runtime.record_motion_encoder_readback_error(
                                    node_id,
                                    error=f"{type(exc).__name__}: {exc}",
                                    now=sampled_at,
                                )
                            pending_encoder_feedback = None
                        else:
                            if encoder is not None:
                                with self._position_setpoint_gate:
                                    self.motion_runtime.record_motion_encoder_readback(
                                        node_id,
                                        coordinate_counts=int(encoder.axis),
                                        now=sampled_at,
                                    )
                                pending_encoder_feedback = None
                            elif sampled_at - requested_at >= POSITION_ENCODER_CAPTURE_TIMEOUT_SECONDS:
                                with self._position_setpoint_gate:
                                    self.motion_runtime.record_motion_encoder_readback_error(
                                        node_id,
                                        error=(
                                            "CanTimeout: no encoder response from CAN "
                                            f"ID 0x{node_id:03x} within "
                                            f"{POSITION_ENCODER_CAPTURE_TIMEOUT_SECONDS:g}s"
                                        ),
                                        now=sampled_at,
                                    )
                                pending_encoder_feedback = None

                    feedback_reads_allowed = (
                        not self.motion_runtime.has_trajectory_in_progress()
                        and pending_speed_feedback is None
                        and pending_encoder_feedback is None
                    )

                    for node_id in awaiting_feedback:
                        if not self.motion_runtime.has_active_motion(node_id):
                            continue
                        axis_snapshot = self.motion_runtime.snapshot()["axes"][str(node_id)]
                        feedback_due = now - last_feedback_at[node_id] >= POSITION_FEEDBACK_INTERVAL_SECONDS
                        keepalive_due = (
                            axis_snapshot["last_send_age_seconds"] is None
                            or axis_snapshot["last_send_age_seconds"] >= POSITION_KEEPALIVE_SECONDS
                        )
                        if keepalive_due:
                            hold = self.motion_runtime.hold_setpoint(node_id)
                            if hold is not None:
                                self._write_position_setpoint(bus, hold)
                        if feedback_due and feedback_reads_allowed:
                            owner = getattr(self, "_can_owner", None)
                            owner_id = str(
                                getattr(owner, "instance_id", self.runtime_identity["process_instance_id"])
                            )
                            coordinate, speed, readback_cycle = capture_motion_feedback_cycle(
                                self.motion_runtime,
                                bus,
                                node_id,
                                owner_instance_id=owner_id,
                                timeout_seconds=CAN_STATUS_TIMEOUT,
                                encoder_timeout_retries=POSITION_ENCODER_TIMEOUT_RETRIES,
                            )
                            if coordinate.request_attempts > 1:
                                self._record_event(
                                    "planned_position_encoder_feedback_retry_succeeded",
                                    source="position_controller",
                                    reason="first_encoder_feedback_request_had_no_reply",
                                    details={
                                        "node_id": node_id,
                                        "request_attempts": coordinate.request_attempts,
                                    },
                                )
                            last_feedback_at[node_id] = time.monotonic_ns() / 1_000_000_000
                            with self._position_setpoint_gate:
                                self.motion_runtime.update_feedback(
                                    node_id,
                                    coordinate_counts=coordinate.axis,
                                    speed_rpm=int(speed.rpm),
                                    now=last_feedback_at[node_id],
                                    readback_cycle=(
                                        readback_cycle
                                        if readback_cycle.status is MotionReadbackCycleStatus.COMPLETE
                                        else None
                                    ),
                                )

                    # Poll drive speed at 10 Hz per active axis, but do not
                    # wait in this loop for its reply. Other synchronous
                    # endpoint feedback starts only after this request resolves.
                    if pending_speed_feedback is None and pending_encoder_feedback is None:
                        feedback_now = time.monotonic()
                        due_axes = [
                            node_id
                            for node_id in self.motion_runtime.axes_in_trajectory()
                            if feedback_now - self._position_speed_feedback_at[node_id]
                            >= POSITION_SPEED_FEEDBACK_INTERVAL_SECONDS
                        ]
                        node_id = _next_due_position_speed_axis(
                            due_axes,
                            self._last_position_speed_feedback_axis,
                        )
                        with self._experiment_lock:
                            capture_encoder_trace = (
                                self._experiment_motion_mode in {"motion_speed_ladder", "motion_duration_study"}
                            )
                        encoder_axes = set(self.motion_runtime.axes_in_trajectory())
                        encoder_axes.update(self.motion_runtime.axes_awaiting_feedback())
                        due_encoder_axes = (
                            [
                                axis
                                for axis in encoder_axes
                                if feedback_now - last_encoder_capture_at[axis]
                                >= POSITION_ENCODER_CAPTURE_INTERVAL_SECONDS
                            ]
                            if capture_encoder_trace
                            else []
                        )
                        encoder_node_id = (
                            min(due_encoder_axes, key=lambda axis: last_encoder_capture_at[axis])
                            if due_encoder_axes
                            else None
                        )
                        select_encoder = (
                            encoder_node_id is not None
                            and (node_id is None or last_motion_readback_kind == "speed")
                        )
                        if select_encoder:
                            assert encoder_node_id is not None
                            requested_at = bus.start_encoder_readback(
                                encoder_node_id,
                                write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                            )
                            last_encoder_capture_at[encoder_node_id] = requested_at
                            pending_encoder_feedback = (encoder_node_id, requested_at)
                            last_motion_readback_kind = "encoder"
                        elif node_id is not None:
                            self._last_position_speed_feedback_axis = node_id
                            try:
                                requested_at = bus.start_speed_readback(
                                    node_id,
                                    write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                                )
                            except (GimbalCanError, OSError, TimeoutError, ValueError) as exc:
                                self._position_speed_feedback_at[node_id] = feedback_now
                                self.motion_runtime.record_speed_readback_error(
                                    node_id,
                                    error=f"{type(exc).__name__}: {exc}",
                                    now=feedback_now,
                                )
                            else:
                                self._position_speed_feedback_at[node_id] = requested_at
                                pending_speed_feedback = (node_id, requested_at)
                                last_motion_readback_kind = "speed"
            except (GimbalCanError, GpioError, OSError, TimeoutError, ValueError) as exc:
                error = f"{type(exc).__name__}: {exc}"
                failed_nodes = [point.node_id for point in setpoints]
                if not failed_nodes:
                    failed_nodes = self.motion_runtime.axes_awaiting_feedback()
                for node_id in set(failed_nodes) - successfully_sent_nodes - attempted_nodes:
                    with self._position_setpoint_gate:
                        self.motion_runtime.note_write_error(node_id)
                for node_id in set(failed_nodes):
                    with self._position_setpoint_gate:
                        self.motion_runtime.fail(node_id, error)
                    try:
                        with self.bus_session() as bus:
                            bus.send_speed(
                                node_id,
                                speed_rpm=0,
                                clockwise=False,
                                acceleration=SPEED_ACCELERATION,
                                write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                            )
                    except (GimbalCanError, OSError, TimeoutError, ValueError):
                        self._drop_bus()
                self._mark_can_failure(error)
                self._record_event(
                    "planned_position_fault",
                    source="position_controller",
                    reason="can_position_update_failed",
                    details={"nodes": sorted(set(failed_nodes)), "error": error},
                )
            finally:
                self.io_lock.release()

            next_deadline += period_seconds
            now = time.monotonic()
            if next_deadline <= now:
                skipped = int((now - next_deadline) / period_seconds) + 1
                self.motion_runtime.note_missed_deadline(skipped)
                next_deadline += skipped * period_seconds

    def _can_transport_payload(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._transport_lock:
            channel = getattr(self, "channel", None) or os.environ.get("GIMBAL_CAN_CHANNEL") or "auto"
            resolved_channel = None
            if channel != "auto":
                try:
                    resolved_channel = os.path.realpath(channel)
                except OSError:
                    resolved_channel = None
            return {
                "state": self._can_transport_state,
                "failure_streak": self._can_failure_streak,
                "last_success_age_seconds": (
                    None
                    if not self._can_last_success_at
                    else round(max(0.0, now - self._can_last_success_at), 3)
                ),
                "last_error": self._can_last_error,
                "reopen_count": self._can_reopen_count,
                "channel": channel,
                "resolved_channel": resolved_channel,
                "exclusive_claimed": bool(
                    getattr(self, "_bus", None)
                    and getattr(self._bus, "exclusive_claimed", False)
                ),
            }

    def _record_event(
        self,
        event: str,
        *,
        source: str,
        reason: str,
        details: dict[str, Any] | None = None,
        gpio: GpioState | None = None,
        power_transition: bool = False,
    ) -> dict[str, Any]:
        """Record a causal event in memory and in the systemd journal.

        The GPIO state is sampled after the operation whenever possible. This
        deliberately records the command's observed result, not merely the
        desired state, so a post-mortem can distinguish a requested cut from
        a failed GPIO operation.
        """

        if gpio is None:
            try:
                motor_power = getattr(self, "motor_power", None)
                if motor_power is not None:
                    gpio = motor_power.read()
            except GpioError as exc:
                details = {
                    **(details or {}),
                    "gpio_read_error": f"{type(exc).__name__}: {exc}",
                }
        with self._event_lock:
            self._event_sequence += 1
            record: dict[str, Any] = {
                "sequence": self._event_sequence,
                "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                "monotonic": round(time.monotonic(), 6),
                "event": event,
                "source": source,
                "reason": reason,
                "details": copy.deepcopy(details or {}),
            }
            if gpio is not None:
                record["gpio17"] = _gpio_payload(gpio)
            self._event_history.append(record)
            if power_transition:
                self._last_power_transition = copy.deepcopy(record)
        self._persist_event(record)
        print(f"[gimbal-event] {json.dumps(record, ensure_ascii=False, sort_keys=True)}", file=sys.stderr, flush=True)
        return record

    def _load_persistent_events(self) -> None:
        """Restore the post-mortem ring after an API restart."""

        try:
            raw = self._event_journal_path.read_bytes()
        except OSError:
            return
        if len(raw) > EVENT_JOURNAL_MAX_BYTES:
            raw = raw[-EVENT_JOURNAL_MAX_BYTES:]
        for line in raw.splitlines():
            try:
                record = json.loads(line.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if not isinstance(record, dict) or not isinstance(record.get("sequence"), int):
                continue
            self._event_history.append(record)
            self._event_sequence = max(self._event_sequence, record["sequence"])
            if record.get("event") in {
                "motor_power_on",
                "motor_power_off",
                "motor_power_cut",
                "motor_power_change_failed",
                "motor_power_cut_failed",
            }:
                self._last_power_transition = copy.deepcopy(record)

    def _persist_event(self, record: dict[str, Any]) -> None:
        journal_path = getattr(self, "_event_journal_path", None)
        if journal_path is None:
            return
        try:
            journal_path.parent.mkdir(parents=True, exist_ok=True)
            with journal_path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")
            if journal_path.stat().st_size <= EVENT_JOURNAL_MAX_BYTES:
                return
            records = journal_path.read_text(encoding="utf-8").splitlines()
            keep = records[-EVENT_HISTORY_LIMIT:]
            temporary = journal_path.with_suffix(".jsonl.tmp")
            temporary.write_text("\n".join(keep) + "\n", encoding="utf-8")
            temporary.replace(journal_path)
        except OSError as exc:
            # Event persistence must never break motion control. The systemd
            # journal and stderr still receive the record below.
            print(
                f"[gimbal-event] persistent journal unavailable: {type(exc).__name__}: {exc}",
                file=sys.stderr,
                flush=True,
            )

    def observability_snapshot(self) -> dict[str, Any]:
        with self._event_lock:
            return {
                "event_sequence": self._event_sequence,
                "last_power_transition": copy.deepcopy(self._last_power_transition),
                "recent_events": copy.deepcopy(list(self._event_history)[-EVENT_STATUS_LIMIT:]),
                "journal": "systemd journal + persistent JSONL + in-memory ring buffer",
                "journal_path": str(getattr(self, "_event_journal_path", "unconfigured")),
            }

    def events_snapshot(self, limit: int = EVENT_STATUS_LIMIT) -> dict[str, Any]:
        safe_limit = max(1, min(EVENT_HISTORY_LIMIT, int(limit)))
        with self._event_lock:
            return {
                "event_sequence": self._event_sequence,
                "events": copy.deepcopy(list(self._event_history)[-safe_limit:]),
            }

    def _mark_can_success(self) -> None:
        changed = False
        with self._transport_lock:
            changed = self._can_transport_state != "ready"
            self._can_transport_state = "ready"
            self._can_last_success_at = time.monotonic()
            self._can_last_error = None
            self._can_failure_streak = 0
        if changed:
            self._record_event(
                "can_transport_ready",
                source="transport",
                reason="axis_response_observed",
            )

    def _mark_can_failure(self, error: str) -> None:
        changed = False
        failure_streak = 0
        with self._transport_lock:
            changed = self._can_transport_state != "degraded"
            self._can_transport_state = "degraded"
            self._can_last_error = error
            self._can_failure_streak += 1
            failure_streak = self._can_failure_streak
        if changed:
            self._record_event(
                "can_transport_degraded",
                source="transport",
                reason="no_confirmed_axis_response",
                details={"error": error, "failure_streak": failure_streak},
            )

    def _mark_can_not_required(self) -> None:
        changed = False
        with self._transport_lock:
            changed = self._can_transport_state != "not_required"
            self._can_transport_state = "not_required"
            self._can_last_error = None
            self._can_failure_streak = 0
        if changed:
            self._record_event(
                "can_transport_not_required",
                source="transport",
                reason="motor_power_off",
            )

    def _refresh_can_enabled(self, node_id: int) -> bool | None:
        """Synchronously refresh one enable bit before rejecting motion.

        The background telemetry sweep is intentionally best-effort.  A
        single missed read must not be treated as proof that an enabled motor
        became unsafe.  Give the explicit motion command one authoritative
        readback chance before applying the command guard.
        """

        try:
            with self.io_lock:
                with self.bus_session() as bus:
                    readback = bus.read_enable(node_id, timeout=CAN_STATUS_TIMEOUT)
        except (GimbalCanError, OSError) as exc:
            self._mark_can_failure(f"{type(exc).__name__}: {exc}")
            return None
        with self._speed_generation_lock:
            self._can_enabled_cache[node_id] = readback
        with self._axis_status_lock:
            self._axis_retry_after[node_id] = 0.0
        self._mark_can_success()
        return readback

    def _recycle_bus_if_needed(self, payload: dict[str, Any]) -> None:
        axes = payload.get("axes", [])
        if not payload.get("motor_power", {}).get("enabled"):
            return
        if any(axis.get("online") for axis in axes):
            return
        if any(axis.get("collision") for axis in axes):
            return
        with self._transport_lock:
            should_recycle = self._can_failure_streak >= CAN_RECOVERY_FAILURES
        if not should_recycle:
            return
        # Fence recycling against workflow admission. The API acquires the
        # same command gate before publishing an experiment lease and retains
        # that lease until the operation has stopped and cleaned up. Holding
        # the gate through the drop makes owner pinning and this recovery path
        # mutually exclusive; an admitted workflow keeps its sole CAN owner.
        with self._motor_command_gate:
            with self._experiment_lock:
                workflow_session = self._experiment_session_id
                workflow_mode = self._experiment_motion_mode
            if workflow_session is not None:
                self._record_event(
                    "can_bus_recycle_deferred",
                    source="transport",
                    reason="workflow_owns_can_owner",
                    details={"session_id": workflow_session, "mode": workflow_mode},
                )
                return
            with self.io_lock:
                with self._experiment_lock:
                    if self._experiment_session_id is not None:
                        return
                self._drop_bus()
        with self._transport_lock:
            self._can_transport_state = "recovering"
            self._can_failure_streak = 0

    def _claim_speed(self, node_id: int) -> int:
        with self._speed_generation_lock:
            self._speed_generation[node_id] += 1
            return self._speed_generation[node_id]

    def _speed_is_current(self, node_id: int, generation: int) -> bool:
        with self._speed_generation_lock:
            return self._speed_generation[node_id] == generation

    def _set_speed_lease(self, node_id: int, speed_rpm: int) -> None:
        now = time.monotonic()
        with self._speed_generation_lock:
            self._speed_last_command_at[node_id] = now
            self._speed_lease_speed[node_id] = speed_rpm
            self._speed_lease_until[node_id] = (
                now + SPEED_LEASE_SECONDS if speed_rpm else 0.0
            )
            if speed_rpm:
                self._motion_sample_until[node_id] = (
                    now + SPEED_LEASE_SECONDS + MOTION_TRACE_STOP_TAIL_SECONDS
                )
        self._motion_trace_wakeup.set()

    def _clear_speed_leases(self, *, stop_trace: bool = False) -> None:
        with self._speed_generation_lock:
            for node_id in AXES:
                self._speed_lease_until[node_id] = 0.0
                self._speed_lease_speed[node_id] = 0
                self._speed_last_command_at[node_id] = 0.0
                if stop_trace:
                    self._motion_sample_until[node_id] = 0.0
        if stop_trace:
            self._motion_trace_wakeup.set()

    def _active_speed_nodes(self, now: float | None = None) -> list[int]:
        now = time.monotonic() if now is None else now
        with self._speed_generation_lock:
            return [
                node_id
                for node_id in AXES
                if self._speed_lease_until[node_id] > now
            ]

    def _speed_safety_payload(self, now: float | None = None) -> dict[str, Any]:
        now = time.monotonic() if now is None else now
        with self._speed_generation_lock:
            axes = {
                str(node_id): {
                    "active": self._speed_lease_until[node_id] > now,
                    "remaining_seconds": round(
                        max(0.0, self._speed_lease_until[node_id] - now), 3
                    ),
                    "last_command_age_seconds": (
                        None
                        if not self._speed_last_command_at[node_id]
                        else round(max(0.0, now - self._speed_last_command_at[node_id]), 3)
                    ),
                }
                for node_id in AXES
            }
        return {
            "speed_lease_seconds": SPEED_LEASE_SECONDS,
            "watchdog": "armed",
            "physical_power_cut_policy": "manual_only",
            "automatic_motor_power_cut": AUTOMATIC_MOTOR_POWER_CUT,
            "manual_power_cut_confirmation_required": True,
            "status_failure_streak": self._status_failure_streak,
            "axes": axes,
            "motion_health": self._motion_health_payload(now),
        }

    def _motion_health_payload(self, now: float | None = None) -> dict[str, Any]:
        now = time.monotonic() if now is None else now
        with self._motion_health_lock:
            return {
                str(node_id): {
                    "command_sequence": health.command_sequence,
                    "last_requested_speed_rpm": health.last_requested_speed_rpm,
                    "last_verified_speed_rpm": health.last_verified_speed_rpm,
                    "verification_state": health.verification_state,
                    "verification_failure_streak": health.verification_failure_streak,
                    "write_failure_streak": health.write_failure_streak,
                    "last_error": health.last_error,
                    "last_command_age_seconds": (
                        None
                        if not health.last_command_at
                        else round(max(0.0, now - health.last_command_at), 3)
                    ),
                    "last_verified_age_seconds": (
                        None
                        if not health.last_verified_at
                        else round(max(0.0, now - health.last_verified_at), 3)
                    ),
                    "last_command_latency_ms": health.last_command_latency_ms,
                    "command_timing": self._command_timing_summary(health),
                    "last_request_id": health.last_request_id,
                    "last_client": health.last_client,
                }
                for node_id, health in self._motion_health.items()
            }

    @staticmethod
    def _command_timing_summary(health: MotionHealth) -> dict[str, Any]:
        samples = list(health.command_timing_samples)
        return {
            "last_bus_lock_wait_ms": health.last_bus_lock_wait_ms,
            "last_can_write_ms": health.last_can_write_ms,
            "last_speed_readback_ms": health.last_speed_readback_ms,
            "recent_sample_count": len(samples),
            "recent_max_total_ms": max((sample["total_ms"] for sample in samples), default=None),
            "recent_max_bus_lock_wait_ms": max(
                (sample["bus_lock_wait_ms"] for sample in samples if sample["bus_lock_wait_ms"] is not None),
                default=None,
            ),
            "recent_slow_or_unverified_count": sum(
                not sample["verified"] or sample["total_ms"] >= 100.0 for sample in samples
            ),
        }

    def _record_command_timing(
        self,
        node_id: int,
        *,
        total_ms: float,
        bus_lock_wait_ms: float | None,
        can_write_ms: float | None,
        speed_readback_ms: float | None,
        verified: bool,
    ) -> dict[str, Any]:
        sample = {
            "total_ms": round(total_ms, 1),
            "bus_lock_wait_ms": None if bus_lock_wait_ms is None else round(bus_lock_wait_ms, 1),
            "can_write_ms": None if can_write_ms is None else round(can_write_ms, 1),
            "speed_readback_ms": None if speed_readback_ms is None else round(speed_readback_ms, 1),
            "verified": verified,
        }
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            health.last_command_latency_ms = sample["total_ms"]
            health.last_bus_lock_wait_ms = sample["bus_lock_wait_ms"]
            health.last_can_write_ms = sample["can_write_ms"]
            health.last_speed_readback_ms = sample["speed_readback_ms"]
            health.command_timing_samples.append(sample)
        if total_ms >= 100.0 or (bus_lock_wait_ms is not None and bus_lock_wait_ms >= 80.0):
            self._record_event(
                "speed_command_slow",
                source="control_timing",
                reason="speed_command_path_exceeded_100ms",
                details={"node_id": node_id, **sample},
            )
        return sample

    def _append_motion_trace(self, sample: dict[str, Any]) -> None:
        with self._motion_trace_lock:
            self._motion_trace_sequence += 1
            sample["trace_sequence"] = self._motion_trace_sequence
            sample["session_id"] = self._motion_trace_session_id
            if len(self._motion_trace) == self._motion_trace.maxlen:
                self._motion_trace_dropped += 1
            self._motion_trace.append(sample)

    def _record_speed_command_trace(
        self,
        node_id: int,
        speed_rpm: int,
        result: dict[str, Any],
        *,
        request_id: str | None,
        client: str | None,
        started_at: float,
        error: str | None = None,
    ) -> None:
        now = time.monotonic()
        timing = result.get("command_timing")
        sent_at = result.get("command_sent_monotonic")
        event_at = sent_at if isinstance(sent_at, (int, float)) else now
        self._append_motion_trace(
            {
                "kind": "command",
                "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                "monotonic": round(event_at, 6),
                "request_monotonic": round(started_at, 6),
                "command_sent_monotonic": sent_at,
                "response_monotonic": round(now, 6),
                "command_transmitted": sent_at is not None,
                "node_id": node_id,
                "target_rpm": speed_rpm,
                "target_platform_degrees_per_second": motor_rpm_to_platform_degrees_per_second(
                    node_id, speed_rpm
                ),
                "driver_rpm": result.get("speed_readback_rpm"),
                "driver_platform_degrees_per_second": motor_rpm_to_platform_degrees_per_second(
                    node_id, result.get("speed_readback_rpm")
                ),
                "command_sequence": result.get("command_sequence"),
                "request_id": request_id,
                "client": client,
                "status": result.get("status", "error" if error else "unknown"),
                "verification": result.get("verification"),
                "command_transport": result.get("command_transport"),
                "latency_ms": round((now - started_at) * 1000.0, 1),
                "command_timing": copy.deepcopy(timing) if isinstance(timing, dict) else None,
                "error": error or result.get("error"),
            }
        )

    def _motion_trace_targets(self, now: float) -> list[tuple[int, int, bool, float | None]]:
        targets: list[tuple[int, int, bool, float | None]] = []
        with self._motion_trace_lock:
            retry_after = dict(self._motion_trace_retry_after)
        with self._speed_generation_lock:
            for node_id in AXES:
                remaining = self._speed_lease_until[node_id] - now
                active = remaining > 0
                if (active or self._motion_sample_until[node_id] > now) and now >= retry_after[node_id]:
                    targets.append(
                        (
                            node_id,
                            self._speed_lease_speed[node_id] if active else 0,
                            active,
                            round(remaining, 3) if active else 0.0,
                        )
                    )
        return targets

    def _sample_motion_encoder(
        self,
        node_id: int,
        target_rpm: int,
        lease_active: bool,
        lease_remaining: float | None,
    ) -> None:
        started_at = time.monotonic()
        if (
            self._control_priority.is_set()
            or self.motion_runtime.has_active_motion()
            or not self.io_lock.acquire(blocking=False)
        ):
            with self._motion_trace_lock:
                self._motion_trace_metrics["busy_skips"] += 1
            self._append_motion_trace(
                {
                    "kind": "encoder",
                    "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                    "monotonic": round(started_at, 6),
                    "node_id": node_id,
                    "target_rpm": target_rpm,
                    "target_platform_degrees_per_second": motor_rpm_to_platform_degrees_per_second(
                        node_id, target_rpm
                    ),
                    "lease_active": lease_active,
                    "lease_remaining_seconds": lease_remaining,
                    "status": "skipped_control_busy",
                }
            )
            return

        raw_counts: int | None = None
        raw_received_at: float | None = None
        raw_sequence: int | None = None
        raw_source: str | None = None
        error: str | None = None
        try:
            if self._control_priority.is_set():
                status = "skipped_control_busy"
            else:
                with self.bus_session() as bus:
                    reading = self._raw_encoder_observation(
                        bus,
                        node_id,
                        timeout=CAN_STATUS_TIMEOUT,
                        request_next=True,
                    )
                if reading is None:
                    status = "sample_unavailable"
                elif isinstance(reading, dict):
                    raw_counts = int(reading["raw_counts_0x35"])
                    raw_received_at = reading["received_at_monotonic_seconds"]
                    raw_sequence = reading["sequence"]
                    raw_source = reading["source"]
                    status = "ok"
                else:
                    raw_counts = int(reading.axis)
                    raw_received_at = time.monotonic()
                    status = "ok"
        except (GimbalCanError, OSError) as exc:
            status = "read_error"
            error = f"{type(exc).__name__}: {exc}"
        finally:
            self.io_lock.release()

        observed_at = time.monotonic()
        elapsed_ms = round((observed_at - started_at) * 1000.0, 1)
        encoder_rpm: float | None = None
        delta_counts: int | None = None
        sample_gap_ms: float | None = None
        if raw_counts is not None:
            with self._motion_trace_lock:
                self._motion_trace_retry_after[node_id] = 0.0
            previous = self._motion_trace_previous.get(node_id)
            is_new_sample = previous is None or raw_sequence is None or previous[2] != raw_sequence
            sample_at = observed_at if raw_received_at is None else raw_received_at
            if is_new_sample:
                self._motion_trace_previous[node_id] = (sample_at, raw_counts, raw_sequence)
            else:
                status = "duplicate_sample"
            if previous is not None and is_new_sample:
                previous_at, previous_counts, _previous_sequence = previous
                span = sample_at - previous_at
                sample_gap_ms = round(span * 1000.0, 1)
                if 0 < span <= 1.0:
                    delta_counts = raw_counts - previous_counts
                    encoder_rpm = round(
                        delta_counts * 60.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION / span,
                        3,
                    )
            if is_new_sample:
                with self._motion_trace_lock:
                    self._motion_trace_metrics["encoder_samples"] += 1
        elif status == "read_error":
            with self._motion_trace_lock:
                self._motion_trace_metrics["read_errors"] += 1
                self._motion_trace_retry_after[node_id] = (
                    observed_at + MOTION_TRACE_READ_ERROR_BACKOFF_SECONDS
                )
        else:
            with self._motion_trace_lock:
                self._motion_trace_metrics["busy_skips"] += 1

        self._append_motion_trace(
            {
                "kind": "encoder",
                "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                "monotonic": round(observed_at, 6),
                "node_id": node_id,
                "target_rpm": target_rpm,
                "target_platform_degrees_per_second": motor_rpm_to_platform_degrees_per_second(
                    node_id, target_rpm
                ),
                "lease_active": lease_active,
                "lease_remaining_seconds": lease_remaining,
                "status": status,
                "encoder_counts": raw_counts,
                "encoder_sample_sequence": raw_sequence,
                "encoder_sample_source": raw_source,
                "encoder_received_monotonic": raw_received_at,
                "encoder_age_seconds": (
                    None if raw_received_at is None else max(0.0, observed_at - raw_received_at)
                ),
                "encoder_delta_counts": delta_counts,
                "encoder_rpm": encoder_rpm,
                "platform_degrees_per_second": motor_rpm_to_platform_degrees_per_second(
                    node_id, encoder_rpm
                ),
                "sample_gap_ms": sample_gap_ms,
                "read_ms": elapsed_ms,
                "error": error,
            }
        )

    def _motion_trace_loop(self) -> None:
        while not self._motion_trace_stop.is_set():
            self._motion_trace_wakeup.clear()
            with self._experiment_lock:
                experiment_active = self._experiment_session_id is not None
            if experiment_active or self.motion_runtime.has_active_motion():
                self._motion_trace_wakeup.wait(MOTION_TRACE_SAMPLE_INTERVAL)
                continue
            started_at = time.monotonic()
            targets = self._motion_trace_targets(started_at)
            if not targets:
                self._motion_trace_wakeup.wait(1.0)
                continue
            for node_id, target_rpm, lease_active, lease_remaining in targets:
                self._sample_motion_encoder(node_id, target_rpm, lease_active, lease_remaining)
            elapsed = time.monotonic() - started_at
            self._motion_trace_wakeup.wait(max(0.0, MOTION_TRACE_SAMPLE_INTERVAL - elapsed))

    def motion_trace_snapshot(self, *, limit: int = 512, node_id: int | None = None) -> dict[str, Any]:
        safe_limit = max(1, min(4096, int(limit)))
        if node_id is not None:
            _validate_axis(node_id)
        calibration = platform_scale_payload(node_id) if node_id is not None else {}
        with self._motion_trace_lock:
            samples = [
                copy.deepcopy(sample)
                for sample in self._motion_trace
                if node_id is None or sample.get("node_id") == node_id
            ][-safe_limit:]
            metrics = dict(self._motion_trace_metrics)
            dropped = self._motion_trace_dropped
            retained = len(self._motion_trace)
        return {
            **calibration,
            "samples": samples,
            "sample_interval_ms": round(MOTION_TRACE_SAMPLE_INTERVAL * 1000),
            "capacity": MOTION_TRACE_MAX_SAMPLES,
            "retained": retained,
            "dropped": dropped,
            "metrics": metrics,
            "session_id": self._motion_trace_session_id,
            "latest_sequence": self._motion_trace_sequence,
            "session_age_seconds": round(time.monotonic() - self._motion_trace_started_at, 1),
            "server_monotonic": round(time.monotonic(), 6),
            "server_timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "storage": "RAM only; sampled during motion and stop tail; no SD writes",
        }

    def _begin_speed_command(
        self,
        node_id: int,
        speed_rpm: int,
        *,
        request_id: str | None = None,
        client: str | None = None,
    ) -> tuple[int, float]:
        started_at = time.monotonic()
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            health.command_sequence += 1
            health.last_command_at = started_at
            health.last_requested_speed_rpm = speed_rpm
            health.verification_state = "sending"
            health.last_error = None
            health.last_request_id = request_id
            health.last_client = client
            return health.command_sequence, started_at

    def _record_speed_sent(
        self,
        node_id: int,
        *,
        command_sequence: int,
        started_at: float,
    ) -> float:
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            if health.command_sequence != command_sequence:
                return time.monotonic()
            now = time.monotonic()
            health.last_command_sent_at = now
            health.last_command_latency_ms = round((now - started_at) * 1000.0, 1)
            health.write_failure_streak = 0
            health.verification_state = "pending"
            return now

    def _record_speed_failure(
        self,
        node_id: int,
        *,
        command_sequence: int,
        error: str,
        phase: str,
        requested_speed_rpm: int,
        request_id: str | None = None,
        client: str | None = None,
    ) -> tuple[int, int]:
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            if phase == "command_write":
                health.write_failure_streak += 1
                streak = health.write_failure_streak
            else:
                health.verification_failure_streak += 1
                streak = health.verification_failure_streak
            health.verification_state = "unverified"
            health.last_error = error
            write_streak = health.write_failure_streak
            verify_streak = health.verification_failure_streak
        self._record_event(
            "speed_command_unverified",
            source="command_guard",
            reason=f"speed_{phase}_failed",
            details={
                "node_id": node_id,
                "command_sequence": command_sequence,
                "requested_speed_rpm": requested_speed_rpm,
                "failure_phase": phase,
                "failure_streak": streak,
                "write_failure_streak": write_streak,
                "verification_failure_streak": verify_streak,
                "error": error,
                "escalated_stop_threshold": SPEED_VERIFY_FAILURE_LIMIT,
                "request_id": request_id,
                "client": client,
            },
        )
        return write_streak, verify_streak

    def _record_speed_verified(
        self,
        node_id: int,
        *,
        command_sequence: int,
        requested_speed_rpm: int,
        readback_rpm: int,
        started_at: float,
        verification_attempts: int,
    ) -> None:
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            recovered = health.verification_state == "unverified"
            previous_failure_streak = health.verification_failure_streak
            health.last_verified_speed_rpm = readback_rpm
            health.last_verified_at = time.monotonic()
            health.verification_failure_streak = 0
            health.write_failure_streak = 0
            health.verification_state = "verified"
            health.last_error = None
            health.last_command_latency_ms = round(
                (health.last_verified_at - started_at) * 1000.0, 1
            )
        if recovered:
            self._record_event(
                "speed_command_recovered",
                source="transport",
                reason="speed_readback_restored",
                details={
                    "node_id": node_id,
                    "command_sequence": command_sequence,
                    "requested_speed_rpm": requested_speed_rpm,
                    "speed_readback_rpm": readback_rpm,
                    "verification_attempts": verification_attempts,
                    "previous_failure_streak": previous_failure_streak,
                },
            )

    def _motion_requires_escalated_stop(self, node_id: int) -> bool:
        now = time.monotonic()
        with self._motion_health_lock:
            health = self._motion_health[node_id]
            if health.write_failure_streak >= SPEED_VERIFY_FAILURE_LIMIT:
                return True
            if health.verification_failure_streak < SPEED_VERIFY_FAILURE_LIMIT:
                return False
            if not health.last_verified_at:
                return True
            return now - health.last_verified_at >= SPEED_VERIFY_STALE_SECONDS

    @staticmethod
    def _read_speed_with_retries(bus: SlcanBus, node_id: int) -> tuple[Any, int]:
        last_error: GimbalCanError | OSError | None = None
        for attempt in range(1, SPEED_VERIFY_ATTEMPTS + 1):
            try:
                return bus.read_speed(node_id, timeout=CAN_STATUS_TIMEOUT), attempt
            except (GimbalCanError, OSError) as exc:
                last_error = exc
        assert last_error is not None
        raise last_error

    @contextmanager
    def _control_command(self):
        """Give explicit motion commands priority over background telemetry."""

        self._control_priority.set()
        try:
            yield
        finally:
            self._control_priority.clear()

    def _motion_evidence_is_stale(self, node_ids: set[int]) -> bool:
        now = time.monotonic()
        with self._motion_health_lock:
            for node_id in node_ids:
                health = self._motion_health[node_id]
                if health.verification_failure_streak < SPEED_VERIFY_FAILURE_LIMIT:
                    return False
                if health.last_verified_at and now - health.last_verified_at < SPEED_VERIFY_STALE_SECONDS:
                    return False
        return bool(node_ids)

    def _stop_nodes_and_verify(self, node_ids: list[int]) -> tuple[bool, dict[str, Any]]:
        """Stop nodes with one-way F6 and verify zero through independent 0x32 reads.

        The reference ESP32 implementation deliberately does not wait for an
        F6 ACK: the response uses the same CAN ID and can collide with the
        next speed frame.  The old Pi watchdog used the ACK path for a stop,
        which turned a harmless missing ACK into a physical power cut.
        """

        last_error: str | None = None
        experiment_lock = getattr(self, "_experiment_lock", None)
        if experiment_lock is None:
            experiment_active = bool(getattr(self, "_experiment_session_id", None))
        else:
            with experiment_lock:
                experiment_active = bool(getattr(self, "_experiment_session_id", None))
        if experiment_lock is None:
            experiment_motion_mode = getattr(self, "_experiment_motion_mode", None)
        else:
            with experiment_lock:
                experiment_motion_mode = getattr(self, "_experiment_motion_mode", None)
        position_experiment_active = experiment_active and experiment_motion_mode == "position"
        stop_acceleration = F6_ACCELERATION if experiment_active and 1 in node_ids else SPEED_ACCELERATION
        for attempt in range(1, STOP_VERIFY_ATTEMPTS + 1):
            try:
                with self.io_lock:
                    with self.bus_session() as bus:
                        for node_id in node_ids:
                            if position_experiment_active and node_id == 1:
                                self._send_position_setpoint(
                                    bus,
                                    node_id=node_id,
                                    target_counts=0,
                                    speed_rpm=0,
                                    acceleration=F5_ACCELERATION,
                                    write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                                )
                            else:
                                bus.send_speed(
                                    node_id,
                                    speed_rpm=0,
                                    clockwise=False,
                                    acceleration=stop_acceleration,
                                )
                        readbacks = {
                            node_id: self._read_speed_with_retries(bus, node_id)[0]
                            for node_id in node_ids
                        }
                nonzero = {
                    node_id: reading.rpm
                    for node_id, reading in readbacks.items()
                    if reading.rpm != 0
                }
                if not nonzero:
                    for node_id in node_ids:
                        self._set_speed_lease(node_id, 0)
                        with self._motion_health_lock:
                            health = self._motion_health[node_id]
                            health.last_verified_speed_rpm = 0
                            health.last_verified_at = time.monotonic()
                            health.verification_failure_streak = 0
                            health.write_failure_streak = 0
                            health.verification_state = "stopped_verified"
                            health.last_error = None
                    self._mark_can_success()
                    return True, {"attempts": attempt, "readbacks_rpm": {str(k): v.rpm for k, v in readbacks.items()}}
                last_error = f"nonzero speed readback: {nonzero}"
            except (GimbalCanError, OSError) as exc:
                last_error = f"{type(exc).__name__}: {exc}"
            if attempt < STOP_VERIFY_ATTEMPTS:
                time.sleep(0.03)
        return False, {"attempts": STOP_VERIFY_ATTEMPTS, "error": last_error or "stop verification failed"}

    def _stop_and_hold_power(
        self,
        node_ids: list[int],
        *,
        source: str,
        reason: str,
        details: dict[str, Any],
    ) -> tuple[bool, dict[str, Any]]:
        """Serialize watchdog stop actions against operator mode handoffs."""

        with self._motor_command_gate:
            eligible = [
                node_id
                for node_id in node_ids
                if not self.motion_runtime.has_reference(node_id)
            ]
            if not eligible:
                return True, {
                    **details,
                    "skipped_nodes": list(node_ids),
                    "reason": "planned_position_controller_owns_the_axis",
                }
            return self._stop_and_hold_power_locked(
                eligible,
                source=source,
                reason=reason,
                details=details,
            )

    def _stop_and_hold_power_locked(
        self,
        node_ids: list[int],
        *,
        source: str,
        reason: str,
        details: dict[str, Any],
    ) -> tuple[bool, dict[str, Any]]:
        """Try a verified CAN stop and never change GPIO17 automatically.

        A failed CAN stop is intentionally left visible as an unresolved
        condition.  The operator may then choose the explicit manual GPIO17
        power cut.  Keeping this decision out of the watchdog/command paths is
        the central protection against another surprise motor power loss.
        """

        stopped, stop_details = self._stop_nodes_and_verify(node_ids)
        combined = {**details, "stop_recovery": stop_details}
        if stopped:
            self._record_event(
                "motion_safety_stop_confirmed",
                source=source,
                reason=f"{reason}_stop_verified",
                details=combined,
            )
            return True, combined
        self._clear_speed_leases()
        unresolved = {
            **combined,
            "physical_power_cut": "manual_only",
            "automatic_motor_power_cut": AUTOMATIC_MOTOR_POWER_CUT,
            "manual_action": "POST /api/power/motor with enabled=false and manual_confirmation=true",
        }
        self._record_event(
            "motion_safety_stop_unconfirmed",
            source=source,
            reason=f"{reason}_stop_unconfirmed_power_kept_on",
            details=unresolved,
        )
        return False, combined

    def _safety_loop(self) -> None:
        """Expire lost leases and try CAN stop without cutting GPIO17."""

        while not self._safety_stop.wait(SPEED_WATCHDOG_INTERVAL):
            now = time.monotonic()
            with self._speed_generation_lock:
                expired = [
                    node_id
                    for node_id in AXES
                    if self._speed_lease_until[node_id]
                    and self._speed_lease_until[node_id] <= now
                ]
            try:
                motor_power_on = self.motor_power.read().logical_on
            except GpioError as exc:
                self._clear_speed_leases()
                self._record_event(
                    "motor_power_observation_failed",
                    source="safety_watchdog",
                    reason="gpio_read_failed_power_unchanged",
                    details={"error": f"{type(exc).__name__}: {exc}"},
                )
                continue
            if not expired or not motor_power_on:
                continue
            self._record_event(
                "speed_lease_expired",
                source="safety_watchdog",
                reason="browser_or_api_heartbeat_missing",
                details={"expired_nodes": expired},
            )
            self._stop_and_hold_power(
                expired,
                source="safety_watchdog",
                reason="speed_lease_expired",
                details={"expired_nodes": expired},
            )

    def _observe_status_health(self, payload: dict[str, Any]) -> None:
        """Attempt CAN recovery after repeated silence; keep GPIO17 unchanged."""

        active_nodes = set(self._active_speed_nodes())
        if not payload.get("motor_power", {}).get("enabled") or not active_nodes:
            self._status_failure_streak = 0
            return
        offline_active = {
            int(axis["node_id"])
            for axis in payload.get("axes", [])
            if not axis.get("online") and int(axis["node_id"]) in active_nodes
        }
        if offline_active == active_nodes:
            self._status_failure_streak += 1
        else:
            self._status_failure_streak = 0
        if self._status_failure_streak >= STATUS_FAILSAFE_STREAK and self._motion_evidence_is_stale(active_nodes):
            self._stop_and_hold_power(
                sorted(active_nodes),
                source="safety_watchdog",
                reason="status_watchdog_all_axes_offline_and_motion_stale",
                details={
                    "active_nodes": sorted(active_nodes),
                    "failure_streak": self._status_failure_streak,
                },
            )
            self._status_failure_streak = 0
        elif self._status_failure_streak >= STATUS_FAILSAFE_STREAK:
            self._record_event(
                "status_watchdog_deferred",
                source="safety_watchdog",
                reason="status_missed_but_motion_readback_not_stale",
                details={
                    "active_nodes": sorted(active_nodes),
                    "failure_streak": self._status_failure_streak,
                },
            )
            self._status_failure_streak = 0

    def _update_can_transport_health(self, payload: dict[str, Any]) -> None:
        if not payload.get("motor_power", {}).get("enabled"):
            self._mark_can_not_required()
            return
        axes = payload.get("axes", [])
        if any(axis.get("online") for axis in axes):
            self._mark_can_success()
            return
        collisions = [axis.get("error") for axis in axes if axis.get("collision")]
        detail = collisions[0] if collisions else "no CAN axis responded"
        self._mark_can_failure(str(detail))

    def _safe_stop_on_start(self) -> None:
        """Never inherit a motion command across an API restart."""

        self._clear_speed_leases()
        if not self.motor_power.read().logical_on:
            return
        can_safe, stop_details = self._stop_nodes_and_verify(list(AXES))
        try:
            with self.io_lock:
                with self.bus_session() as bus:
                    for node_id in AXES:
                        try:
                            disable_statuses = bus.enable(
                                node_id,
                                enabled=False,
                                timeout=POWER_CUT_CAN_TIMEOUT,
                            )
                            can_safe = can_safe and bool(disable_statuses)
                        except GimbalCanError:
                            can_safe = False
        except (GimbalCanError, OSError):
            can_safe = False
        if not can_safe:
            self._clear_speed_leases()
            self._record_event(
                "startup_motion_state_unconfirmed",
                source="startup_guard",
                reason="api_restart_can_stop_not_confirmed_power_unchanged",
                details={
                    "stop_details": stop_details,
                    "physical_power_cut": "manual_only",
                    "automatic_motor_power_cut": AUTOMATIC_MOTOR_POWER_CUT,
                },
            )

    def _initial_status(self) -> dict[str, Any]:
        motor_power = self.motor_power.read()
        self._publish_motor_power_observation(motor_power)
        fan = _fan_payload()
        if motor_power.logical_on:
            axes = [_loading_axis(node_id, metadata) for node_id, metadata in AXES.items()]
        else:
            axes = [_power_off_axis(node_id, metadata) for node_id, metadata in AXES.items()]
        motor_power_payload = _gpio_payload(motor_power)
        return {
            "channel": self.channel or "auto",
            "max_speed_rpm": MAX_SPEED_RPM,
            "motor_power": motor_power_payload,
            "fan": fan,
            "axes": axes,
            "readiness": _readiness_payload(motor_power_payload, axes),
            "safety": self._speed_safety_payload(),
            "can_transport": self._can_transport_payload(),
            "encoder_feedback": self._encoder_feedback_payload(),
            "system_health": self.system_health_snapshot(),
            "imu": _read_imu_observer_status(),
            "status_refreshing": True,
        }

    def system_health_snapshot(self) -> dict[str, Any]:
        with self._health_lock:
            payload = copy.deepcopy(self._system_health_payload)
            payload["age_seconds"] = round(
                max(0.0, time.monotonic() - self._system_health_updated_at), 3
            )
            return payload

    def _health_loop(self) -> None:
        while not self._health_stop.wait(SYSTEM_HEALTH_REFRESH_INTERVAL):
            payload = _read_system_health()
            with self._health_lock:
                self._system_health_payload = payload
                self._system_health_updated_at = time.monotonic()

    def request_status_refresh(self) -> None:
        with self._status_lock:
            self._status_payload = self._initial_status()
            self._status_updated_at = time.monotonic()
        self._status_wakeup.set()

    def status_snapshot(self) -> dict[str, Any]:
        with self._status_lock:
            payload = copy.deepcopy(self._status_payload)
            age_seconds = (
                None
                if not self._status_updated_at
                else round(max(0.0, time.monotonic() - self._status_updated_at), 3)
            )
            payload["status_age_seconds"] = age_seconds
            payload["status_refreshing"] = _status_refreshing_snapshot(
                payload.get("status_refreshing"),
                age_seconds,
                self.motion_runtime.has_active_motion(),
            )
            payload["system_health"] = self.system_health_snapshot()
            payload["observability"] = self.observability_snapshot()
            payload["imu"] = _read_imu_observer_status()
            payload["experiment"] = self.experiment_runtime.snapshot()
            payload["motion_speed_ladder"] = self.motion_speed_ladder_runtime.snapshot()
            payload["motion_duration_study"] = self.motion_duration_study_runtime.snapshot()
            payload["motion_control"] = self.motion_runtime.snapshot()
            payload["encoder_feedback"] = self._encoder_feedback_payload()
            payload["runtime_release"] = copy.deepcopy(getattr(self, "runtime_identity", None))
            identity = payload["runtime_release"]
            payload["control_owner_instance_id"] = (
                identity.get("process_instance_id") if isinstance(identity, dict) else None
            )
            payload["control_owner_time_unix_ms"] = time.time_ns() // 1_000_000
            return payload

    def _status_loop(self) -> None:
        while not self._status_stop.is_set():
            self._status_wakeup.wait(timeout=STATUS_REFRESH_INTERVAL)
            self._status_wakeup.clear()
            if self._status_stop.is_set():
                return
            try:
                payload = self.motor_status()
            except StatusBusy:
                # Keep the last known-good snapshot. A slider/stop/enable
                # command must not wait behind a full telemetry sweep.
                continue
            except (GimbalCanError, GpioError, OSError) as exc:
                try:
                    motor_power_payload = _gpio_payload(self.motor_power.read())
                except GpioError as gpio_exc:
                    motor_power_payload = _gpio_error_payload(MOTOR_POWER_GPIO, gpio_exc)
                fan_payload = _fan_payload()
                payload = {
                    "channel": self.channel or "auto",
                    "max_speed_rpm": MAX_SPEED_RPM,
                    "motor_power": motor_power_payload,
                    "fan": fan_payload,
                    "axes": [_error_axis(node_id, metadata, exc) for node_id, metadata in AXES.items()],
                    "encoder_feedback": self._encoder_feedback_payload(),
                    "status_refreshing": False,
                }
                payload["readiness"] = _readiness_payload(payload["motor_power"], payload["axes"])
            self._update_can_transport_health(payload)
            self._recycle_bus_if_needed(payload)
            self._observe_status_health(payload)
            payload["safety"] = self._speed_safety_payload()
            payload["can_transport"] = self._can_transport_payload()
            payload["encoder_feedback"] = self._encoder_feedback_payload()
            payload["status_refreshing"] = False
            with self._status_lock:
                self._status_payload = payload
                self._status_updated_at = time.monotonic()

    def close(self) -> None:
        if self._shutdown_started_at is None:
            self._shutdown_started_at = time.monotonic()
        # Request capture cancellation and start archival finalization before
        # the other bounded shutdown work. Capture cleanup can take seconds,
        # but must overlap runtime closes and worker joins rather than add to
        # their stop budget.
        if getattr(self, "_stationary_encoder_capture_reserved", False):
            self._invalidate_stationary_capture_for_emergency_stop(source="service_shutdown")
        if not getattr(self, "_shutdown_workers_stopped", False):
            candidate_service = getattr(self, "phase1_candidate_service", None)
            study_service = getattr(self, "phase1_study_service", None)
            if study_service is not None:
                try:
                    study_stopped = study_service.close(
                        timeout_seconds=3 * API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS
                    )
                except Exception as exc:
                    study_stopped = False
                    self._record_event(
                        "phase1_study_shutdown_cancel_failed",
                        source="service_shutdown",
                        reason="study_cancel_or_join_failed",
                        details={"error": f"{type(exc).__name__}: {exc}"},
                    )
                if not study_stopped:
                    self._record_event(
                        "phase1_study_shutdown_worker_retained",
                        source="service_shutdown",
                        reason="study_worker_not_terminal_before_shutdown_deadline",
                        details={"worker_retained": True, "can_owner_close_deferred": True},
                    )
            if candidate_service is not None:
                try:
                    candidate_stopped = candidate_service.close(
                        timeout_seconds=3 * API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS
                    )
                except Exception as exc:
                    candidate_stopped = False
                    self._record_event(
                        "phase1_candidate_shutdown_cancel_failed",
                        source="service_shutdown",
                        reason="candidate_cancel_or_join_failed",
                        details={"error": f"{type(exc).__name__}: {exc}"},
                    )
                if not candidate_stopped:
                    self._record_event(
                        "phase1_candidate_shutdown_worker_retained",
                        source="service_shutdown",
                        reason="candidate_worker_not_terminal_before_shutdown_deadline",
                        details={"worker_retained": True, "can_owner_close_deferred": True},
                    )
            self.motion_speed_ladder_runtime.close(timeout=API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS)
            self.motion_duration_study_runtime.close(timeout=API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS)
            self.experiment_runtime.close(timeout=API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS)
            for node_id in AXES:
                if self.motion_runtime.has_active_motion(node_id):
                    with self._position_setpoint_gate:
                        self.motion_runtime.request_stop(node_id)
            settle_deadline = time.monotonic() + API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS
            while self.motion_runtime.has_active_motion() and time.monotonic() < settle_deadline:
                time.sleep(0.01)
            if self.motion_runtime.has_active_motion():
                self._record_event(
                    "planned_position_shutdown_stop_unconfirmed",
                    source="service_shutdown",
                    reason="planned_stop_did_not_reach_encoder_confirmed_settle_before_timeout",
                    details={
                        "timeout_seconds": API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS,
                        "motor_power_cut": False,
                    },
                )
            self._safety_stop.set()
            self._motor_power_stop.set()
            self._motion_control_stop.set()
            self._motion_trace_stop.set()
            self._motion_trace_wakeup.set()
            self._status_stop.set()
            self._health_stop.set()
            self._status_wakeup.set()
            (
                safety_join_timeout,
                motor_power_join_timeout,
                motion_control_join_timeout,
                motion_trace_join_timeout,
                status_join_timeout,
                health_join_timeout,
            ) = API_SHUTDOWN_WORKER_JOIN_TIMEOUTS_SECONDS
            self._safety_thread.join(timeout=safety_join_timeout)
            self._motor_power_thread.join(timeout=motor_power_join_timeout)
            self._motion_control_thread.join(timeout=motion_control_join_timeout)
            self._motion_trace_thread.join(timeout=motion_trace_join_timeout)
            self._status_thread.join(timeout=status_join_timeout)
            self._health_thread.join(timeout=health_join_timeout)
            self._shutdown_workers_stopped = True
        self._request_orderly_can_owner_close()

    def _stationary_capture_workers_running(self) -> bool:
        services = (
            getattr(self, "stationary_encoder_capture", None),
            getattr(self, "auto_return_encoder_capture", None),
        )
        for service in services:
            if service is None:
                continue
            try:
                capture = service.status().as_dict()
            except Exception:
                return True
            evidence = capture.get("evidence")
            if isinstance(evidence, dict) and (
                evidence.get("workers_running") is True
                or evidence.get("poll_worker_running") is True
            ):
                return True
        return False

    def _phase1_candidate_worker_running(self) -> bool:
        service = getattr(self, "phase1_candidate_service", None)
        if service is None:
            return False
        try:
            snapshot = service.snapshot().get("experiment")
        except Exception:
            return True
        return isinstance(snapshot, dict) and snapshot.get("worker_running") is True

    def _phase1_study_worker_running(self) -> bool:
        service = getattr(self, "phase1_study_service", None)
        if service is None:
            return False
        try:
            close_blocked = getattr(service, "owner_close_blocked", None)
            if callable(close_blocked):
                return bool(close_blocked())
            snapshot = service.snapshot().get("experiment")
        except Exception:
            return True
        return isinstance(snapshot, dict) and snapshot.get("worker_running") is True

    def _request_orderly_can_owner_close(self) -> None:
        deferred = False
        with self._can_owner_close_lock:
            self._can_owner_close_requested = True
            if self._can_owner_close_complete or self._can_owner_close_attempted:
                return
            if (self._stationary_capture_workers_running() or self._phase1_candidate_worker_running()
                    or self._phase1_study_worker_running()):
                deferred = True
                worker = self._can_owner_close_reaper
                if worker is None or not worker.is_alive():
                    self._can_owner_close_reaper = threading.Thread(
                        target=self._reap_can_owner_after_capture,
                        name="stationary-capture-can-owner-reaper",
                        daemon=False,
                    )
                    self._can_owner_close_reaper.start()
        if deferred:
            try:
                self._record_event(
                    "stationary_capture_shutdown_owner_close_deferred",
                    source="service_shutdown",
                    reason="CAN owner retained until active capture and candidate workers terminate",
                    details={"owner_retained": True, "candidate_worker_active": self._phase1_candidate_worker_running()},
                )
            except Exception:
                pass
            return
        self._reap_can_owner_after_capture(raise_cleanup_errors=True)

    def _reap_can_owner_after_capture(self, *, raise_cleanup_errors: bool = False) -> None:
        shutdown_started_at = self._shutdown_started_at or time.monotonic()
        deadline = shutdown_started_at + API_STATIONARY_CAPTURE_REAPER_TIMEOUT_SECONDS
        while True:
            if (self._stationary_capture_workers_running() or self._phase1_candidate_worker_running()
                    or self._phase1_study_worker_running()):
                if time.monotonic() >= deadline:
                    with self._can_owner_close_lock:
                        if self._can_owner_close_attempted or self._can_owner_close_complete:
                            return
                        self._can_owner_close_attempted = True
                    try:
                        self._record_event(
                            "stationary_capture_shutdown_owner_close_timed_out",
                            source="service_shutdown_reaper",
                            reason=(
                                "capture workers remained active for the 75-second reaper budget; "
                                "CAN owner was left open until the service stop timeout"
                            ),
                            details={"owner_retained": True},
                        )
                    except Exception:
                        pass
                    if raise_cleanup_errors:
                        raise TimeoutError(
                            "stationary capture workers remained active; CAN owner retained"
                        )
                    return
                time.sleep(0.025)
                continue

            with self._can_owner_close_lock:
                if self._can_owner_close_complete or self._can_owner_close_attempted:
                    return
                if not self._can_owner_close_requested:
                    return
                if not self._shutdown_workers_stopped:
                    return
                if self._stationary_capture_workers_running():
                    continue
                self._can_owner_close_attempted = True
            retry_deadline: float | None = None
            while True:
                try:
                    with self.io_lock:
                        if self._stationary_capture_workers_running():
                            with self._can_owner_close_lock:
                                self._can_owner_close_attempted = False
                            break
                        if not self._shutdown_workers_stopped:
                            with self._can_owner_close_lock:
                                self._can_owner_close_attempted = False
                            break
                        self._drop_bus()
                except AutoReturnCleanupError as error:
                    if raise_cleanup_errors:
                        with self._can_owner_close_lock:
                            self._can_owner_close_attempted = False
                        raise
                    now = time.monotonic()
                    if retry_deadline is None:
                        retry_deadline = min(
                            deadline,
                            now + API_SHUTDOWN_AUTO_RETURN_RETRY_SECONDS,
                        )
                    remaining = retry_deadline - now
                    if remaining < 1.1:
                        try:
                            self._record_event(
                                "stationary_capture_shutdown_owner_close_failed",
                                source="service_shutdown_reaper",
                                reason=f"{type(error).__name__}: {error}",
                                details={"owner_retained": True, "retry_deadline": retry_deadline},
                            )
                        except Exception:
                            pass
                        return
                    time.sleep(min(
                        API_SHUTDOWN_AUTO_RETURN_RETRY_INTERVAL_SECONDS,
                        remaining - 1.1,
                    ))
                    continue
                except Exception as error:
                    try:
                        self._record_event(
                            "stationary_capture_shutdown_owner_close_failed",
                            source="service_shutdown_reaper",
                            reason=f"{type(error).__name__}: {error}",
                            details={"owner_retained": True},
                        )
                    except Exception:
                        pass
                    if raise_cleanup_errors:
                        raise
                    return
                else:
                    with self._can_owner_close_lock:
                        self._can_owner_close_complete = True
                    return
            if time.monotonic() >= deadline:
                return
            continue

    def motor_status(self, *, allow_experiment_preflight: bool = False) -> dict[str, Any]:
        axes: list[dict[str, Any]] = []
        motor_power = self.motor_power.read()
        fan = _fan_payload()
        if not motor_power.logical_on:
            tracker = getattr(self, "_encoder_velocity_tracker", None)
            for node_id, estimator in self._encoder_velocity_estimators.items():
                if tracker is None:
                    estimator.reset()
                else:
                    tracker.reset(node_id)
            with self._speed_generation_lock:
                for node_id in AXES:
                    self._can_enabled_cache[node_id] = None
            with self._axis_status_lock:
                self._axis_status_cache.clear()
                for node_id in AXES:
                    self._axis_retry_after[node_id] = 0.0
            motor_power_payload = _gpio_payload(motor_power)
            axes = [_power_off_axis(node_id, metadata) for node_id, metadata in AXES.items()]
            return {
                "channel": self.channel or "auto",
                "max_speed_rpm": MAX_SPEED_RPM,
                "motor_power": motor_power_payload,
                "fan": fan,
                "axes": axes,
                "readiness": _readiness_payload(motor_power_payload, axes),
                "safety": self._speed_safety_payload(),
                "can_transport": self._can_transport_payload(),
                "encoder_feedback": self._encoder_feedback_payload(),
            }
        if allow_experiment_preflight and not (
            self._experiment_session_id is not None
            and self._experiment_motion_mode in {"motion_speed_ladder", "motion_duration_study"}
            and not self.motion_runtime.has_active_motion()
        ):
            raise RuntimeError("fresh preflight status is only allowed to the idle motion speed-ladder owner")
        control_owner_preflight = allow_experiment_preflight
        if (
            (self._control_priority.is_set() and not control_owner_preflight)
            or self.motion_runtime.has_active_motion()
            or not self.io_lock.acquire(
                timeout=CAN_COMMAND_TIMEOUT if control_owner_preflight else STATUS_LOCK_WAIT
            )
        ):
            raise StatusBusy("CAN bus is reserved for an explicit control command")
        try:
            with self.bus_session() as bus:
                def read_status_value(reader, *args, **kwargs):
                    # Do not let a best-effort telemetry sweep monopolize the
                    # serialized SLCAN bus after motion control has arrived.
                    # Each individual CAN transaction remains bounded by its
                    # own timeout; yield between transactions and keep the
                    # last complete status snapshot until the next sweep.
                    if self._control_priority.is_set() and not control_owner_preflight:
                        raise StatusBusy("CAN bus yielded to an explicit control command")
                    return reader(*args, **kwargs)

                active_nodes = set(self._active_speed_nodes())
                for node_id, metadata in AXES.items():
                    calibration = platform_scale_payload(node_id)
                    now = time.monotonic()
                    with self._axis_status_lock:
                        retry_after = self._axis_retry_after[node_id]
                        cached_axis = copy.deepcopy(self._axis_status_cache.get(node_id))
                    if (
                        not control_owner_preflight
                        and node_id not in active_nodes
                        and retry_after > now
                        and cached_axis is not None
                    ):
                        axes.append(cached_axis)
                        continue
                    is_offline_probe = (
                        not control_owner_preflight
                        and node_id not in active_nodes
                        and retry_after > 0.0
                    )
                    try:
                        can_enabled = read_status_value(
                            bus.read_enable,
                            node_id,
                            timeout=OFFLINE_AXIS_PROBE_TIMEOUT if is_offline_probe else CAN_STATUS_TIMEOUT,
                        )
                        self._can_enabled_cache[node_id] = can_enabled
                        # 0x30: absolute single-turn encoder + MCU turn carry.
                        absolute = read_status_value(
                            bus.read_multi_turn_encoder, node_id, timeout=CAN_STATUS_TIMEOUT
                        )
                        # 0x31: coordinate value affected by 0x92 zeroing.
                        coordinate = read_status_value(
                            bus.read_encoder, node_id, timeout=CAN_STATUS_TIMEOUT
                        )
                        # 0x35 is reserved to the RX subscriber while the owner
                        # session is active. Consume its newest received sample,
                        # then request the next without waiting for a reply.
                        raw = self._raw_encoder_observation(
                            bus,
                            node_id,
                            timeout=CAN_STATUS_TIMEOUT,
                            request_next=(
                                control_owner_preflight or not self._control_priority.is_set()
                            ),
                        )
                        if raw is None:
                            raw_counts = None
                            raw_motor_degrees = None
                            raw_received_at = None
                            raw_sequence = None
                            tracker = getattr(self, "_encoder_velocity_tracker", None)
                            encoder_velocity = (
                                tracker.latest_result(node_id)
                                if tracker is not None
                                else {
                                    "state": "warming",
                                    "sample_count": 0,
                                    "window_seconds": 0.0,
                                    "delta_counts": None,
                                    "rpm": None,
                                    "degrees_per_second": None,
                                }
                            )
                        elif isinstance(raw, dict):
                            raw_counts = int(raw["raw_counts_0x35"])
                            raw_motor_degrees = raw_counts * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
                            raw_received_at = raw["received_at_monotonic_seconds"]
                            raw_sequence = raw["sequence"]
                            encoder_velocity = self._update_encoder_velocity(
                                node_id,
                                observed_at=raw_received_at,
                                raw_counts=raw_counts,
                                sequence=raw_sequence,
                            )
                        else:
                            raw_counts = int(raw.axis)
                            raw_motor_degrees = raw.motor_degrees
                            raw_received_at = time.monotonic()
                            raw_sequence = None
                            encoder_velocity = self._update_encoder_velocity(
                                node_id,
                                observed_at=raw_received_at,
                                raw_counts=raw_counts,
                                sequence=None,
                            )
                        speed = read_status_value(
                            bus.read_speed, node_id, timeout=CAN_STATUS_TIMEOUT
                        )
                        try:
                            error = read_status_value(
                                bus.read_angle_error, node_id, timeout=CAN_STATUS_TIMEOUT
                            )
                        except GimbalCanError as exc:
                            error = None
                            error_message = f"{type(exc).__name__}: {exc}"
                        else:
                            error_message = None
                        axis_payload = {
                                "node_id": node_id,
                                "name": metadata["name"],
                                **calibration,
                                "online": True,
                                "can_enabled": can_enabled,
                                "speed_rpm": speed.rpm,
                                "angular_velocity_degrees_per_second": speed.rpm * 6.0,
                                "platform_angular_velocity_degrees_per_second": (
                                    motor_rpm_to_platform_degrees_per_second(node_id, speed.rpm)
                                ),
                                "encoder_absolute_value": absolute.value,
                                "encoder_absolute_max": DEFAULT_ENCODER_COUNTS_PER_REVOLUTION - 1,
                                "encoder_turn_carry": absolute.carry,
                                "encoder_cumulative_counts": absolute.cumulative_counts,
                                "encoder_cumulative_degrees": absolute.cumulative_degrees,
                                "platform_angle_degrees": (
                                    motor_degrees_to_platform_degrees(
                                        node_id, absolute.cumulative_degrees
                                    )
                                ),
                                "raw_encoder_counts": raw_counts,
                                "raw_encoder_degrees": raw_motor_degrees,
                                "raw_encoder_sequence": raw_sequence,
                                "raw_encoder_received_monotonic_seconds": raw_received_at,
                                "raw_encoder_age_seconds": (
                                    None
                                    if raw_received_at is None
                                    else max(0.0, time.monotonic() - raw_received_at)
                                ),
                                "encoder_velocity_state": encoder_velocity["state"],
                                "encoder_velocity_sample_count": encoder_velocity["sample_count"],
                                "encoder_velocity_window_seconds": encoder_velocity["window_seconds"],
                                "encoder_velocity_delta_counts": encoder_velocity["delta_counts"],
                                "encoder_velocity_rpm": encoder_velocity["rpm"],
                                "encoder_angular_velocity_degrees_per_second": encoder_velocity[
                                    "degrees_per_second"
                                ],
                                "encoder_platform_angular_velocity_degrees_per_second": (
                                    motor_rpm_to_platform_degrees_per_second(
                                        node_id, encoder_velocity["rpm"]
                                    )
                                ),
                                "zero_relative_counts": coordinate.axis,
                                "zero_relative_degrees": coordinate.motor_degrees,
                                "platform_zero_relative_degrees": (
                                    motor_degrees_to_platform_degrees(
                                        node_id, coordinate.motor_degrees
                                    )
                                ),
                                "angle_error_degrees": error,
                                "angle_error_message": error_message,
                                "collision": False,
                            }
                        axes.append(axis_payload)
                        with self._axis_status_lock:
                            self._axis_status_cache[node_id] = copy.deepcopy(axis_payload)
                            self._axis_retry_after[node_id] = 0.0
                    except GimbalCanError as exc:
                        tracker = getattr(self, "_encoder_velocity_tracker", None)
                        if tracker is None:
                            self._encoder_velocity_estimators[node_id].reset()
                        else:
                            tracker.reset(node_id)
                        self._can_enabled_cache[node_id] = None
                        axis_payload = {
                                "node_id": node_id,
                                "name": metadata["name"],
                                **calibration,
                                "online": False,
                                "can_enabled": None,
                                "speed_rpm": None,
                                "angular_velocity_degrees_per_second": None,
                                "platform_angular_velocity_degrees_per_second": None,
                                "encoder_absolute_value": None,
                                "encoder_turn_carry": None,
                                "encoder_cumulative_counts": None,
                                "encoder_cumulative_degrees": None,
                                "platform_angle_degrees": None,
                                "raw_encoder_counts": None,
                                "raw_encoder_degrees": None,
                                "encoder_velocity_state": "unavailable",
                                "encoder_velocity_sample_count": 0,
                                "encoder_velocity_window_seconds": None,
                                "encoder_velocity_delta_counts": None,
                                "encoder_velocity_rpm": None,
                                "encoder_angular_velocity_degrees_per_second": None,
                                "encoder_platform_angular_velocity_degrees_per_second": None,
                                "zero_relative_counts": None,
                                "zero_relative_degrees": None,
                                "platform_zero_relative_degrees": None,
                                "angle_error_degrees": None,
                                "collision": type(exc).__name__ == "CanCollision",
                                "error": f"{type(exc).__name__}: {exc}",
                            }
                        axes.append(axis_payload)
                        with self._axis_status_lock:
                            self._axis_status_cache[node_id] = copy.deepcopy(axis_payload)
                            self._axis_retry_after[node_id] = time.monotonic() + OFFLINE_AXIS_RETRY_INTERVAL
            motor_power_payload = _gpio_payload(motor_power)
            return {
                "channel": self.channel or "auto",
                "max_speed_rpm": MAX_SPEED_RPM,
                "motor_power": motor_power_payload,
                "fan": fan,
                "axes": axes,
                "readiness": _readiness_payload(motor_power_payload, axes),
                "safety": self._speed_safety_payload(),
                "can_transport": self._can_transport_payload(),
                "encoder_feedback": self._encoder_feedback_payload(),
            }
        finally:
            self.io_lock.release()

    def set_speed(
        self,
        node_id: int,
        speed_rpm: int,
        *,
        request_id: str | None = None,
        client: str | None = None,
        acceleration: int = SPEED_ACCELERATION,
    ) -> dict[str, Any]:
        started_at = time.monotonic()
        try:
            with self._control_command():
                result = self._set_speed(
                    node_id,
                    speed_rpm,
                    request_id=request_id,
                    client=client,
                    acceleration=acceleration,
                )
        except (GimbalCanError, GpioError, OSError, ValueError) as exc:
            self._record_speed_command_trace(
                node_id,
                speed_rpm,
                {"status": "error"},
                request_id=request_id,
                client=client,
                started_at=started_at,
                error=f"{type(exc).__name__}: {exc}",
            )
            raise
        self._record_speed_command_trace(
            node_id,
            speed_rpm,
            result,
            request_id=request_id,
            client=client,
            started_at=started_at,
        )
        return result

    def _set_speed(
        self,
        node_id: int,
        speed_rpm: int,
        *,
        request_id: str | None = None,
        client: str | None = None,
        acceleration: int = SPEED_ACCELERATION,
    ) -> dict[str, Any]:
        _validate_axis(node_id)
        motion_runtime = getattr(self, "motion_runtime", None)
        if motion_runtime is not None and motion_runtime.has_reference(node_id):
            raise ValueError("release planned-position mode before issuing a speed command")
        if not -MAX_SPEED_RPM <= speed_rpm <= MAX_SPEED_RPM:
            raise ValueError(f"speed_rpm must be between {-MAX_SPEED_RPM} and {MAX_SPEED_RPM}")
        if isinstance(acceleration, bool) or not isinstance(acceleration, int) or not 0 <= acceleration <= 255:
            raise ValueError("acceleration must be an integer from 0 to 255")
        motor_power = self.motor_power.read()
        if not motor_power.logical_on:
            self._clear_speed_leases()
            return {
                "status": "blocked",
                "node_id": node_id,
                "requested_speed_rpm": speed_rpm,
                "reason": "motor_power_gpio17_is_off",
            }
        generation = self._claim_speed(node_id)
        with self._speed_generation_lock:
            can_enabled = self._can_enabled_cache[node_id]
        if can_enabled is None and speed_rpm != 0:
            can_enabled = self._refresh_can_enabled(node_id)
        if can_enabled is False and speed_rpm == 0:
            self._set_speed_lease(node_id, 0)
            return {
                "status": "ok",
                "node_id": node_id,
                "requested_speed_rpm": 0,
                "meaning": "CAN motor already relaxed",
            }
        if can_enabled is not True and speed_rpm != 0:
            if can_enabled is None:
                self._record_event(
                    "speed_command_blocked",
                    source="command_guard",
                    reason="can_status_unknown_after_sync_readback",
                    details={"node_id": node_id, "requested_speed_rpm": speed_rpm},
                )
                return {
                    "status": "can_status_unknown",
                    "node_id": node_id,
                    "requested_speed_rpm": speed_rpm,
                    "reason": "can_status_not_confirmed",
                    "recovery": "retry_after_can_transport_recovers",
                }
            return {
                "status": "blocked",
                "node_id": node_id,
                "requested_speed_rpm": speed_rpm,
                "reason": "can_motor_is_disabled",
            }
        clockwise = speed_rpm < 0
        magnitude = abs(speed_rpm)
        command_sequence, started_at = self._begin_speed_command(
            node_id,
            speed_rpm,
            request_id=request_id,
            client=client,
        )
        speed_readback: Any | None = None
        verification_attempts = 0
        command_error: str | None = None
        verification_error: str | None = None
        bus_lock_wait_ms: float | None = None
        can_write_ms: float | None = None
        speed_readback_ms: float | None = None
        command_sent_monotonic: float | None = None
        with self.io_lock:
            lock_acquired_at = time.monotonic()
            bus_lock_wait_ms = (lock_acquired_at - started_at) * 1000.0
            try:
                with self.bus_session() as bus:
                    if not self._speed_is_current(node_id, generation):
                        return {
                            "status": "superseded",
                            "node_id": node_id,
                            "requested_speed_rpm": speed_rpm,
                            "reason": "a newer speed command is pending",
                        }
                    write_started_at = time.monotonic()
                    try:
                        bus.send_speed(
                            node_id,
                            speed_rpm=magnitude,
                            clockwise=clockwise,
                            acceleration=acceleration,
                        )
                    finally:
                        can_write_ms = (time.monotonic() - write_started_at) * 1000.0
                    command_sent_monotonic = self._record_speed_sent(
                        node_id,
                        command_sequence=command_sequence,
                        started_at=started_at,
                    )
                    # A successful local write is enough to renew the browser
                    # lease.  Readback is evidence, not a prerequisite for
                    # keeping a command stream alive during one lost frame.
                    self._set_speed_lease(node_id, speed_rpm)
                    readback_started_at = time.monotonic()
                    try:
                        speed_readback, verification_attempts = self._read_speed_with_retries(
                            bus, node_id
                        )
                    except (GimbalCanError, OSError) as exc:
                        verification_error = f"{type(exc).__name__}: {exc}"
                    finally:
                        speed_readback_ms = (time.monotonic() - readback_started_at) * 1000.0
            except (GimbalCanError, OSError) as exc:
                command_error = f"{type(exc).__name__}: {exc}"

        command_timing = self._record_command_timing(
            node_id,
            total_ms=(time.monotonic() - started_at) * 1000.0,
            bus_lock_wait_ms=bus_lock_wait_ms,
            can_write_ms=can_write_ms,
            speed_readback_ms=speed_readback_ms,
            verified=command_error is None and verification_error is None,
        )

        if command_error is not None:
            self._mark_can_failure(command_error)
            write_streak, verify_streak = self._record_speed_failure(
                node_id,
                command_sequence=command_sequence,
                error=command_error,
                phase="command_write",
                requested_speed_rpm=speed_rpm,
                request_id=request_id,
                client=client,
            )
            if self._motion_requires_escalated_stop(node_id):
                stopped, stop_details = self._stop_and_hold_power(
                    [node_id],
                    source="command_guard",
                    reason="speed_command_transport_lost",
                    details={
                        "node_id": node_id,
                        "command_sequence": command_sequence,
                        "requested_speed_rpm": speed_rpm,
                        "write_failure_streak": write_streak,
                        "verification_failure_streak": verify_streak,
                        "error": command_error,
                        "request_id": request_id,
                        "client": client,
                    },
                )
                return {
                    "status": "speed_transport_stopped" if stopped else "speed_transport_stop_unconfirmed",
                    "node_id": node_id,
                    "requested_speed_rpm": speed_rpm,
                    "command_sequence": command_sequence,
                    "error": command_error,
                    "command_timing": command_timing,
                    "command_sent_monotonic": command_sent_monotonic,
                    "stop_recovery": stop_details,
                    "recovery": "verified_zero_motor_power_kept_on" if stopped else "can_stop_unconfirmed; motor_power_kept_on; manual_power_cut_available",
                }
            return {
                "status": "speed_transport_degraded",
                "node_id": node_id,
                "requested_speed_rpm": speed_rpm,
                "command_sequence": command_sequence,
                "error": command_error,
                "command_timing": command_timing,
                "command_sent_monotonic": command_sent_monotonic,
                "verification": "unverified",
                "failure_streak": write_streak,
                "recovery": "retry_latest_command; motor_power_kept_on",
            }

        if verification_error is not None:
            self._mark_can_failure(verification_error)
            write_streak, verify_streak = self._record_speed_failure(
                node_id,
                command_sequence=command_sequence,
                error=verification_error,
                phase="readback",
                requested_speed_rpm=speed_rpm,
                request_id=request_id,
                client=client,
            )
            if self._motion_requires_escalated_stop(node_id):
                stopped, stop_details = self._stop_and_hold_power(
                    [node_id],
                    source="command_guard",
                    reason="speed_verification_lost",
                    details={
                        "node_id": node_id,
                        "command_sequence": command_sequence,
                        "requested_speed_rpm": speed_rpm,
                        "write_failure_streak": write_streak,
                        "verification_failure_streak": verify_streak,
                        "error": verification_error,
                        "last_verified_age_seconds": SPEED_VERIFY_STALE_SECONDS,
                        "request_id": request_id,
                        "client": client,
                    },
                )
                return {
                    "status": "speed_verification_stopped" if stopped else "speed_verification_stop_unconfirmed",
                    "node_id": node_id,
                    "requested_speed_rpm": speed_rpm,
                    "command_sequence": command_sequence,
                    "error": verification_error,
                    "command_timing": command_timing,
                    "command_sent_monotonic": command_sent_monotonic,
                    "request_id": request_id,
                    "client": client,
                    "verification": "unverified",
                    "stop_recovery": stop_details,
                    "recovery": "verified_zero_motor_power_kept_on" if stopped else "can_stop_unconfirmed; motor_power_kept_on; manual_power_cut_available",
                }
            return {
                "status": "degraded",
                "node_id": node_id,
                "requested_speed_rpm": speed_rpm,
                "command_sequence": command_sequence,
                "command_transport": "one_way_f6_sent",
                "command_timing": command_timing,
                "command_sent_monotonic": command_sent_monotonic,
                "lease_generation": generation if speed_rpm else None,
                "verification": "unverified",
                "verification_failure_streak": verify_streak,
                "error": verification_error,
                "recovery": "command_transmitted; retrying_readback; motor_power_kept_on",
            }

        self._record_speed_verified(
            node_id,
            command_sequence=command_sequence,
            requested_speed_rpm=speed_rpm,
            readback_rpm=speed_readback.rpm,
            started_at=started_at,
            verification_attempts=verification_attempts,
        )
        self._mark_can_success()
        return {
            "status": "ok",
            "node_id": node_id,
            "requested_speed_rpm": speed_rpm,
            "command_sequence": command_sequence,
            "requested_angular_velocity_degrees_per_second": speed_rpm * 6.0,
            "requested_platform_angular_velocity_degrees_per_second": (
                motor_rpm_to_platform_degrees_per_second(node_id, speed_rpm)
            ),
            "command_transport": "one_way_f6_verified_by_0x32_readback",
            "command_timing": command_timing,
            "command_sent_monotonic": command_sent_monotonic,
            "verification": "verified",
            "verification_attempts": verification_attempts,
            "speed_readback_rpm": speed_readback.rpm,
            "speed_lease_seconds": SPEED_LEASE_SECONDS if speed_rpm else 0,
            "lease_generation": generation if speed_rpm else None,
            "request_id": request_id,
        }

    def renew_speed_lease(
        self,
        node_id: int,
        speed_rpm: int,
        lease_generation: int,
    ) -> dict[str, Any]:
        """Renew a live browser lease without sending another CAN command.

        A lease heartbeat is accepted only for the exact latest, still-active
        speed command.  It never resurrects an expired command or lets a stale
        browser renew a newer target.
        """

        _validate_axis(node_id)
        if not 0 < abs(speed_rpm) <= MAX_SPEED_RPM:
            raise ValueError("lease heartbeat requires a nonzero in-range speed")
        if lease_generation < 1:
            raise ValueError("lease_generation must be positive")
        if not self.motor_power.read().logical_on:
            self._clear_speed_leases()
            return {
                "status": "blocked",
                "node_id": node_id,
                "reason": "motor_power_gpio17_is_off",
            }

        now = time.monotonic()
        with self._speed_generation_lock:
            if self._speed_generation[node_id] != lease_generation:
                return {
                    "status": "stale",
                    "node_id": node_id,
                    "reason": "a_newer_speed_command_exists",
                }
            if self._speed_lease_speed[node_id] != speed_rpm:
                return {
                    "status": "stale",
                    "node_id": node_id,
                    "reason": "speed_target_changed",
                }
            if self._speed_lease_until[node_id] <= now:
                return {
                    "status": "expired",
                    "node_id": node_id,
                    "reason": "speed_lease_expired",
                }
            self._speed_lease_until[node_id] = now + SPEED_LEASE_SECONDS
            self._speed_heartbeat_at[node_id] = now
            self._motion_sample_until[node_id] = (
                now + SPEED_LEASE_SECONDS + MOTION_TRACE_STOP_TAIL_SECONDS
            )
            remaining = self._speed_lease_until[node_id] - now
        self._motion_trace_wakeup.set()

        return {
            "status": "renewed",
            "node_id": node_id,
            "speed_rpm": speed_rpm,
            "lease_generation": lease_generation,
            "remaining_seconds": round(remaining, 3),
            "can_command_sent": False,
        }

    def stop(self, node_id: int) -> dict[str, Any]:
        return self.set_speed(node_id, 0)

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

    def set_can_enable(self, node_id: int, enabled: bool) -> dict[str, Any]:
        _validate_axis(node_id)
        motion_runtime = getattr(self, "motion_runtime", None)
        if motion_runtime is not None and motion_runtime.has_reference(node_id):
            return {
                "status": "blocked",
                "node_id": node_id,
                "enabled": enabled,
                "reason": "release planned-position mode before changing CAN enable state",
            }
        if not self.motor_power.read().logical_on:
            self._clear_speed_leases()
            return {
                "status": "blocked",
                "node_id": node_id,
                "enabled": enabled,
                "reason": "motor_power_gpio17_is_off",
            }
        self._claim_speed(node_id)
        if not enabled:
            self._set_speed_lease(node_id, 0)
        stop_readback: Any | None = None
        with self.io_lock:
            with self.bus_session() as bus:
                try:
                    if not enabled:
                        bus.send_speed(
                            node_id,
                            speed_rpm=0,
                            clockwise=False,
                            acceleration=SPEED_ACCELERATION,
                        )
                        stop_readback, _ = self._read_speed_with_retries(bus, node_id)
                        if abs(int(stop_readback.rpm)) > 1:
                            self._record_event(
                                "can_disable_blocked_motion",
                                source="command_guard",
                                reason="can_release_requires_verified_near_zero_speed",
                                details={
                                    "node_id": node_id,
                                    "stop_readback_rpm": int(stop_readback.rpm),
                                    "motor_power_cut": False,
                                },
                            )
                            return {
                                "status": "blocked",
                                "node_id": node_id,
                                "enabled": self._can_enabled_cache.get(node_id),
                                "stop_readback_rpm": int(stop_readback.rpm),
                                "reason": "motor_is_still_moving",
                                "recovery": "keep_can_enabled_and_retry_after_verified_stop",
                            }
                    ack_statuses = bus.enable(node_id, enabled=enabled, timeout=CAN_COMMAND_TIMEOUT)
                    readback = bus.read_enable(node_id, timeout=CAN_STATUS_TIMEOUT)
                except (GimbalCanError, OSError) as exc:
                    self._mark_can_failure(f"{type(exc).__name__}: {exc}")
                    if not enabled:
                        self._record_event(
                            "can_disable_outcome_unknown",
                            source="command_guard",
                            reason="can_disable_failed_power_kept_on",
                            details={
                                "node_id": node_id,
                                "error": f"{type(exc).__name__}: {exc}",
                                "physical_power_cut": "manual_only",
                            },
                        )
                    return {
                        "status": "can_enable_outcome_unknown",
                        "node_id": node_id,
                        "enabled": enabled,
                        "error": f"{type(exc).__name__}: {exc}",
                        "recovery": "retry_can_disable_or_manual_power_cut" if not enabled else "read_status_before_any_retry",
                    }
                if not ack_statuses:
                    self._mark_can_failure("CAN enable command received no acknowledgement")
                    if not enabled:
                        self._record_event(
                            "can_disable_outcome_unknown",
                            source="command_guard",
                            reason="can_disable_no_acknowledgement_power_kept_on",
                            details={
                                "node_id": node_id,
                                "physical_power_cut": "manual_only",
                            },
                        )
                    return {
                        "status": "can_enable_outcome_unknown",
                        "node_id": node_id,
                        "enabled": enabled,
                        "error": "CAN enable command received no acknowledgement",
                        "recovery": "retry_can_disable_or_manual_power_cut" if not enabled else "read_status_before_any_retry",
                    }
        self._can_enabled_cache[node_id] = readback
        self._mark_can_success()
        return {
            "status": "ok",
            "node_id": node_id,
            "enabled": readback,
            "ack_statuses": ack_statuses,
            "stop_readback_rpm": None if stop_readback is None else stop_readback.rpm,
        }

    def set_motor_power(
        self,
        enabled: bool,
        *,
        manual_confirmation: bool = False,
    ) -> dict[str, Any]:
        """Coordinate study teardown without holding its required CAN gate."""
        with self._motor_command_gate:
            if getattr(self, "_stationary_encoder_capture_reserved", False):
                return {
                    "status": "capture_owns_can",
                    "enabled": self.motor_power.read().logical_on,
                    "reason": "finish or cancel the stationary Encoder capture before changing GPIO17",
                }
            if getattr(self, "_power_off_in_progress", False):
                return {
                    "status": "power_off_in_progress",
                    "enabled": self.motor_power.read().logical_on,
                    "reason": "motor power transition is being coordinated",
                }
            if enabled or not manual_confirmation:
                return self._set_motor_power_unlocked(
                    enabled, manual_confirmation=manual_confirmation,
                )
            self._power_off_in_progress = True

        study_service = getattr(self, "phase1_study_service", None)
        preparation = None
        try:
            # This wait must happen outside _motor_command_gate: cancel/cleanup
            # must acquire that gate to stop and disable the drives.
            if study_service is not None:
                preparation = study_service.prepare_power_off(timeout_seconds=35.0)
            try:
                with self._motor_command_gate:
                    result = self._set_motor_power_unlocked(
                        False, manual_confirmation=manual_confirmation,
                    )
            except Exception:
                if preparation is not None and study_service is not None:
                    session_id = preparation.get("session_id")
                    try:
                        power_is_off = not self.motor_power.read().logical_on
                    except Exception:
                        power_is_off = False
                    if isinstance(session_id, str) and power_is_off:
                        study_service.confirm_power_cut(session_id, timeout_seconds=5.0)
                raise
            if preparation is not None and study_service is not None:
                session_id = preparation.get("session_id")
                if isinstance(session_id, str) and not self.motor_power.read().logical_on:
                    result["phase1_study_power_cut_resolution"] = study_service.confirm_power_cut(
                        session_id,
                        timeout_seconds=5.0,
                        pre_cut_can_results=result.get("can_before_manual_power_cut"),
                    )
                if preparation.get("cancel_error") is not None:
                    result["phase1_study_cancel_error"] = preparation["cancel_error"]
            return result
        finally:
            with self._motor_command_gate:
                self._power_off_in_progress = False

    def _set_motor_power_unlocked(
        self,
        enabled: bool,
        *,
        manual_confirmation: bool = False,
    ) -> dict[str, Any]:
        """Control LR7843 power; physical OFF is an explicit manual action.

        Automatic recovery never calls this method with ``enabled=False``.
        The confirmation keyword is a second server-side guard against an
        accidental client, stale UI, or background task cutting GPIO17.
        """

        if not enabled and not manual_confirmation:
            gpio = self.motor_power.read()
            self._record_event(
                "motor_power_off_rejected",
                source="api",
                reason="manual_confirmation_required_power_unchanged",
                details={
                    "requested_enabled": False,
                    "physical_power_cut": "manual_only",
                    "confirmation_field": MANUAL_POWER_CUT_CONFIRMATION_FIELD,
                },
                gpio=gpio,
            )
            return {
                "status": "manual_confirmation_required",
                "enabled": gpio.logical_on,
                "gpio": _gpio_payload(gpio),
                "reason": "physical motor power cut requires explicit manual confirmation",
            }

        if not enabled:
            experiment_runtime = getattr(self, "experiment_runtime", None)
            if experiment_runtime is not None:
                experiment_runtime.cancel()
            speed_ladder_runtime = getattr(self, "motion_speed_ladder_runtime", None)
            if speed_ladder_runtime is not None:
                speed_ladder_runtime.cancel()
            duration_study_runtime = getattr(self, "motion_duration_study_runtime", None)
            if duration_study_runtime is not None:
                duration_study_runtime.cancel()
            motion_runtime = getattr(self, "motion_runtime", None)
            if motion_runtime is not None:
                with self._position_setpoint_gate:
                    motion_runtime.deactivate_all()
            self._clear_speed_leases(stop_trace=True)
            for node_id in AXES:
                self._claim_speed(node_id)
        can_results: list[dict[str, Any]] = []
        encoder_auto_return_disable: dict[str, Any] | None = None
        if not enabled:
            if self.io_lock.acquire(timeout=POWER_CUT_IO_LOCK_TIMEOUT):
                try:
                    can_results, encoder_auto_return_disable = self._best_effort_power_cut_can_cleanup()
                    return self._complete_motor_power_transition(
                        enabled,
                        manual_confirmation=manual_confirmation,
                        can_results=can_results,
                        encoder_auto_return_disable=encoder_auto_return_disable,
                    )
                finally:
                    self.io_lock.release()
            else:
                can_results = [
                    {
                        "node_id": node_id,
                        "status": "can_io_lock_timeout_hardware_cut_continues",
                        "stop_command": "not_sent",
                        "stop_readback_rpm": None,
                        "disable_ack_statuses": None,
                    }
                    for node_id in AXES
                ]
                encoder_auto_return_disable = {
                    "state": "unknown",
                    "error": "CAN I/O lock was unavailable before the bounded power-cut deadline",
                }
        if enabled:
            with self.io_lock:
                return self._complete_motor_power_transition(
                    enabled,
                    manual_confirmation=manual_confirmation,
                    can_results=can_results,
                    encoder_auto_return_disable=encoder_auto_return_disable,
                )
        return self._complete_motor_power_transition(
            enabled,
            manual_confirmation=manual_confirmation,
            can_results=can_results,
            encoder_auto_return_disable=encoder_auto_return_disable,
        )

    def _complete_motor_power_transition(
        self,
        enabled: bool,
        *,
        manual_confirmation: bool,
        can_results: list[dict[str, Any]],
        encoder_auto_return_disable: dict[str, Any] | None,
    ) -> dict[str, Any]:
        power_on_reconciliation: dict[str, Any] | None = None
        try:
            gpio = self.motor_power.set(enabled)
        except GpioError as exc:
            self._record_event(
                "motor_power_change_failed",
                source="api",
                reason="explicit_motor_power_command",
                details={"enabled": enabled, "error": f"{type(exc).__name__}: {exc}"},
                power_transition=True,
            )
            raise
        self._publish_motor_power_observation(gpio)
        self._record_event(
            "motor_power_on" if enabled else "motor_power_off",
            source="api",
            reason="explicit_motor_power_command" if enabled else "explicit_manual_power_cut",
            details={
                "requested_enabled": enabled,
                "manual_confirmation": manual_confirmation,
                "automatic_motor_power_cut": AUTOMATIC_MOTOR_POWER_CUT,
                "encoder_auto_return_state": (
                    "unknown" if not gpio.logical_on else "reconcile_pending"
                ),
                "encoder_auto_return_disable": encoder_auto_return_disable,
            },
            gpio=gpio,
            power_transition=True,
        )
        if enabled:
            self._clear_speed_leases()
            with self._speed_generation_lock:
                for node_id in AXES:
                    self._can_enabled_cache[node_id] = None
        if gpio.logical_on:
            try:
                # If no owner exists this starts the existing sole owner;
                # bus_session reconciles unknown axes before yielding it.
                with self.bus_session():
                    pass
                power_on_reconciliation = {"state": "disabled_acknowledged"}
            except (GimbalCanError, GpioError, OSError) as exc:
                power_on_reconciliation = {
                    "state": "unknown",
                    "error": f"{type(exc).__name__}: {exc}",
                }
                self._record_event(
                    "encoder_auto_return_reconcile_unconfirmed",
                    source="motor_power_on",
                    reason="polling_remains_inhibited_until_disable_ack",
                    details=power_on_reconciliation,
                )
        return {
            "status": (
                "ok"
                if not gpio.logical_on or power_on_reconciliation is None
                or power_on_reconciliation["state"] == "disabled_acknowledged"
                else "power_on_encoder_state_unknown"
            ),
            "enabled": gpio.logical_on,
            "gpio": _gpio_payload(gpio),
            "can_before_manual_power_cut": can_results,
            "encoder_auto_return_disable": encoder_auto_return_disable,
            "encoder_auto_return_reconciliation": power_on_reconciliation,
            "meaning": "LR7843 GPIO17 motor supply" if enabled else "LR7843 GPIO17 motor supply manually cut",
        }

    def _best_effort_power_cut_can_cleanup(self) -> tuple[list[dict[str, Any]], dict[str, Any] | None]:
        """Try CAN stop/disable while bounded by the power-off I/O lock wait.

        GPIO17 is still cut when the CAN owner is unavailable; the caller owns
        and performs that physical isolation after this best-effort attempt.
        """
        can_results: list[dict[str, Any]] = []
        encoder_auto_return_disable: dict[str, Any] | None = None
        try:
            with self.bus_session() as bus:
                owner = self._can_owner
                if owner is not None and owner.bus is bus and owner.running:
                    try:
                        owner.reconcile_auto_return_disabled(force=True)
                        encoder_auto_return_disable = {
                            "state": "disabled_acknowledged",
                            "axes": [1, 2],
                        }
                    except (GimbalCanError, OSError) as exc:
                        encoder_auto_return_disable = {
                            "state": "unknown",
                            "error": f"{type(exc).__name__}: {exc}",
                        }
                for node_id in AXES:
                    try:
                        bus.send_speed(
                            node_id,
                            speed_rpm=0,
                            clockwise=False,
                            acceleration=SPEED_ACCELERATION,
                        )
                        stop_readback, stop_attempts = self._read_speed_with_retries(bus, node_id)
                        disable_statuses = bus.enable(
                            node_id,
                            enabled=False,
                            timeout=POWER_CUT_CAN_TIMEOUT,
                        )
                        self._can_enabled_cache[node_id] = False if disable_statuses else None
                        result = {
                            "node_id": node_id,
                            "stop_command": "one_way_f6",
                            "stop_readback_rpm": stop_readback.rpm,
                            "stop_verification_attempts": stop_attempts,
                            "disable_ack_statuses": disable_statuses,
                        }
                        if stop_readback.rpm != 0 or not disable_statuses:
                            result["status"] = "can_ack_unavailable_hardware_cut_continues"
                        can_results.append(result)
                    except (GimbalCanError, OSError) as exc:
                        can_results.append(
                            {
                                "node_id": node_id,
                                "status": "can_relax_outcome_unknown",
                                "error": f"{type(exc).__name__}: {exc}",
                                "stop_command": "unknown",
                                "stop_readback_rpm": None,
                                "disable_ack_statuses": None,
                            }
                        )
        except (GimbalCanError, OSError) as exc:
            can_results.append({"status": "can_bus_unavailable", "error": str(exc)})
            encoder_auto_return_disable = {
                "state": "unknown",
                "error": f"{type(exc).__name__}: {exc}",
            }
        return can_results, encoder_auto_return_disable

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


def _validate_axis(node_id: int) -> None:
    if node_id not in AXES:
        raise ValueError("node_id must be 1 or 2")


def _parse_motion_waypoints(raw_waypoints: object) -> list[dict[int, float]]:
    if not isinstance(raw_waypoints, list) or not 1 <= len(raw_waypoints) <= 64:
        raise ValueError("waypoints must be an array containing 1 to 64 targets")
    waypoints: list[dict[int, float]] = []
    for index, waypoint in enumerate(raw_waypoints):
        if not isinstance(waypoint, dict) or set(waypoint) != {"pan_degrees", "tilt_degrees"}:
            raise ValueError(
                f"waypoint {index + 1} must contain exactly pan_degrees and tilt_degrees"
            )
        pan = waypoint["pan_degrees"]
        tilt = waypoint["tilt_degrees"]
        if (
            isinstance(pan, bool)
            or not isinstance(pan, (int, float))
            or isinstance(tilt, bool)
            or not isinstance(tilt, (int, float))
        ):
            raise ValueError(f"waypoint {index + 1} coordinates must be finite numbers")
        try:
            pan_degrees = float(pan)
            tilt_degrees = float(tilt)
        except OverflowError as exc:
            raise ValueError(f"waypoint {index + 1} coordinates must be finite numbers") from exc
        if not math.isfinite(pan_degrees) or not math.isfinite(tilt_degrees):
            raise ValueError(f"waypoint {index + 1} coordinates must be finite numbers")
        waypoints.append({1: pan_degrees, 2: tilt_degrees})
    return waypoints


def _parse_t_ref_seconds(raw_value: object) -> float:
    if isinstance(raw_value, bool) or not isinstance(raw_value, (int, float)):
        raise ValueError("t_ref_seconds must be a finite positive number")
    try:
        value = float(raw_value)
    except OverflowError as exc:
        raise ValueError("t_ref_seconds must be a finite positive number") from exc
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError("t_ref_seconds must be a finite positive number")
    return value


CameraStatusCache = gimbal_camera_host.CameraStatusCache
_CAMERA_STATUS_CACHE = gimbal_camera_host.CAMERA_STATUS_CACHE


def camera_status() -> dict[str, Any]:
    return gimbal_camera_host.camera_status(status_cache=_CAMERA_STATUS_CACHE)


def set_camera_power(enabled: bool) -> dict[str, Any]:
    return gimbal_camera_host.set_camera_power(enabled, status_cache=_CAMERA_STATUS_CACHE)


def _gpio_payload(state: GpioState) -> dict[str, Any]:
    return {
        "pin": state.pin,
        "physical_level": state.physical_level,
        "enabled": state.logical_on,
        "raw": state.raw,
    }


def _readiness_payload(motor_power: dict[str, Any], axes: list[dict[str, Any]]) -> dict[str, Any]:
    online_nodes = [int(axis["node_id"]) for axis in axes if axis.get("online")]
    offline_nodes = [int(axis["node_id"]) for axis in axes if not axis.get("online")]
    power_on = bool(motor_power.get("enabled"))
    all_online = power_on and len(online_nodes) == len(AXES)
    if not power_on:
        state = "off"
        reason = "motor_power_gpio17_is_off"
    elif all_online:
        state = "ready"
        reason = "all_configured_axes_online"
    elif online_nodes:
        state = "partial"
        reason = "waiting_for_remaining_axes"
    else:
        state = "starting"
        reason = "waiting_for_servo42d_boot_and_can_response"
    if not power_on:
        power_evidence = {
            "state": "off",
            "gpio17_high": False,
            "can_response_seen": False,
            "meaning": "GPIO17 is low; motor supply was explicitly cut",
        }
    elif online_nodes:
        power_evidence = {
            "state": "can_confirmed",
            "gpio17_high": True,
            "can_response_seen": True,
            "meaning": "GPIO17 is high and at least one SERVO42D answers; this confirms the control path, not a voltage measurement",
        }
    else:
        power_evidence = {
            "state": "gpio_high_can_silent",
            "gpio17_high": True,
            "can_response_seen": False,
            "meaning": "GPIO17 is high, but no SERVO42D answers; measure LR7843 +/LOAD and CAN wiring",
        }
    return {
        "state": state,
        "ready_for_motion": all_online,
        "online_nodes": online_nodes,
        "offline_nodes": offline_nodes,
        "reason": reason,
        "power_evidence": power_evidence,
    }


def _fan_payload() -> dict[str, Any]:
    """Identify the cooling controller without inventing its live state."""

    return {
        "pin": 26,
        "physical_level": None,
        "enabled": None,
        "mode": "external_controller",
        "software_controlled": None,
        "control_owner": "pan-tilt-gimbal-fan-api",
        "status_path": "/api/fan/status",
    }


def _gpio_error_payload(pin: int, error: Exception) -> dict[str, Any]:
    return {
        "pin": pin,
        "physical_level": None,
        "enabled": False,
        "raw": f"GPIO read failed: {type(error).__name__}: {error}",
    }


def _power_off_axis(node_id: int, metadata: dict[str, Any]) -> dict[str, Any]:
    return {
        "node_id": node_id,
        "name": metadata["name"],
        **platform_scale_payload(node_id),
        "online": False,
        "can_enabled": None,
        "speed_rpm": 0,
        "angular_velocity_degrees_per_second": 0.0,
        "platform_angular_velocity_degrees_per_second": (
            motor_rpm_to_platform_degrees_per_second(node_id, 0)
        ),
        "encoder_absolute_value": None,
        "encoder_turn_carry": None,
        "encoder_cumulative_counts": None,
        "encoder_cumulative_degrees": None,
        "platform_angle_degrees": None,
        "raw_encoder_counts": None,
        "raw_encoder_degrees": None,
        "encoder_velocity_state": "unavailable",
        "encoder_velocity_sample_count": 0,
        "encoder_velocity_window_seconds": None,
        "encoder_velocity_delta_counts": None,
        "encoder_velocity_rpm": None,
        "encoder_angular_velocity_degrees_per_second": None,
        "encoder_platform_angular_velocity_degrees_per_second": None,
        "zero_relative_counts": None,
        "zero_relative_degrees": None,
        "platform_zero_relative_degrees": None,
        "angle_error_degrees": None,
        "collision": False,
        "error": "motor power GPIO17 is off",
    }


def _loading_axis(node_id: int, metadata: dict[str, Any]) -> dict[str, Any]:
    return {
        "node_id": node_id,
        "name": metadata["name"],
        **platform_scale_payload(node_id),
        "online": False,
        "can_enabled": None,
        "speed_rpm": None,
        "angular_velocity_degrees_per_second": None,
        "platform_angular_velocity_degrees_per_second": None,
        "encoder_absolute_value": None,
        "encoder_turn_carry": None,
        "encoder_cumulative_counts": None,
        "encoder_cumulative_degrees": None,
        "platform_angle_degrees": None,
        "raw_encoder_counts": None,
        "raw_encoder_degrees": None,
        "encoder_velocity_state": "warming",
        "encoder_velocity_sample_count": 0,
        "encoder_velocity_window_seconds": None,
        "encoder_velocity_delta_counts": None,
        "encoder_velocity_rpm": None,
        "encoder_angular_velocity_degrees_per_second": None,
        "encoder_platform_angular_velocity_degrees_per_second": None,
        "zero_relative_counts": None,
        "zero_relative_degrees": None,
        "platform_zero_relative_degrees": None,
        "angle_error_degrees": None,
        "collision": False,
        "error": "status refresh in progress",
    }


def _error_axis(node_id: int, metadata: dict[str, Any], error: Exception) -> dict[str, Any]:
    axis = _loading_axis(node_id, metadata)
    axis["error"] = f"status refresh failed: {type(error).__name__}: {error}"
    return axis


class Handler(BaseHTTPRequestHandler):
    server_version = "SERVO42DGimbal/0.2"

    @property
    def state(self) -> ApiState:
        return self.server.state  # type: ignore[attr-defined]

    def do_GET(self) -> None:  # noqa: N802
        self._active_request_id = f"req-{time.time_ns():x}"
        path = urlparse(self.path).path
        try:
            if path == "/api/health":
                snapshot = self.state.status_snapshot()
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
                        "motion_speed_ladder": snapshot.get("motion_speed_ladder"),
                        "status_age_seconds": snapshot.get("status_age_seconds"),
                    },
                )
                return
            if path == "/api/status":
                gimbal = self.state.status_snapshot()
                gimbal["camera"] = camera_status()
                gimbal["recording"] = {"enabled": False, "state": "錄影功能已移除"}
                self._json(HTTPStatus.OK, {"status": "ok", "gimbal": gimbal})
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
            if path in {
                "/api/experiment/motion-duration-study",
                "/api/experiment/motion-duration-study/status",
            }:
                self._json(
                    HTTPStatus.OK,
                    {"status": "ok", "experiment": self.state.motion_duration_study_runtime.snapshot()},
                )
                return
            if path == "/api/experiment/motion-duration-study/manifest":
                query = parse_qs(urlparse(self.path).query, keep_blank_values=True)
                try:
                    manifest = self.state.motion_duration_study_runtime.read_manifest(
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
                    artifact_path = self.state.motion_duration_study_runtime.artifact_path(session_id, artifact)
                except FileNotFoundError as exc:
                    self._json(HTTPStatus.NOT_FOUND, {"status": "error", "message": str(exc)})
                    return
                self._file(artifact_path)
                return
            if path in {
                "/api/experiment/motion-speed-ladder",
                "/api/experiment/motion-speed-ladder/status",
            }:
                self._json(
                    HTTPStatus.OK,
                    {"status": "ok", "experiment": self.state.motion_speed_ladder_runtime.snapshot()},
                )
                return
            if path == "/api/experiment/motion-speed-ladder/manifest":
                query = parse_qs(urlparse(self.path).query, keep_blank_values=True)
                raw_session_id = query.get("session_id", [None])[0]
                try:
                    manifest = self.state.motion_speed_ladder_runtime.read_manifest(raw_session_id)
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
                    artifact_path = self.state.motion_speed_ladder_runtime.artifact_path(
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

    def do_POST(self) -> None:  # noqa: N802
        self._active_request_id = f"req-{time.time_ns():x}"
        path = urlparse(self.path).path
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
                    if getattr(self.state, "_stationary_encoder_capture_reserved", False):
                        self._json(HTTPStatus.CONFLICT, {
                            "status": "error",
                            "message": "stationary Encoder capture owns CAN polling",
                        })
                        return
                if set(payload) != {"node_id", "period_ms"}:
                    raise ValueError("payload must contain exactly node_id and period_ms")
                status, result = self.state.set_encoder_auto_return(
                    payload["node_id"],
                    payload["period_ms"],
                )
                self._json(status, result)
                return
            if path == "/api/experiment/motion-duration-study":
                action = payload.get("action")
                with self.state._motor_command_gate:
                    if action == "start":
                        conflict = self.state.stationary_capture_experiment_conflict()
                        if conflict is not None:
                            self._json(HTTPStatus.CONFLICT, conflict)
                            return
                        raw_waypoints = payload.get("waypoints")
                        if not isinstance(raw_waypoints, list):
                            raise ValueError("waypoints must be a list")
                        route = []
                        for index, point in enumerate(raw_waypoints):
                            if not isinstance(point, dict) or set(point) != {"pan_degrees", "tilt_degrees"}:
                                raise ValueError(f"waypoint {index + 1} must contain pan_degrees and tilt_degrees")
                            route.append({1: point["pan_degrees"], 2: point["tilt_degrees"]})
                        rate_candidates = payload.get("update_rate_candidates_hz")
                        duration_start = payload.get("duration_start_seconds")
                        max_duration_candidates = payload.get("max_duration_candidates")
                        reuse_rate_source = payload.get("reuse_update_rate_from_session_id")
                        try:
                            start_options = {}
                            if rate_candidates is not None:
                                start_options["update_rate_candidates_hz"] = rate_candidates
                            if duration_start is not None:
                                start_options["duration_start_seconds"] = duration_start
                            if max_duration_candidates is not None:
                                start_options["max_duration_candidates"] = max_duration_candidates
                            if reuse_rate_source is not None:
                                start_options["reuse_update_rate_from_session_id"] = reuse_rate_source
                            result = self.state.motion_duration_study_runtime.start(
                                route, **start_options
                            )
                        except (SweepRuntimeError, RuntimeError) as exc:
                            self._json(HTTPStatus.CONFLICT, {"status": "error", "error": type(exc).__name__, "message": str(exc)})
                            return
                        status = HTTPStatus.ACCEPTED
                    elif action == "cancel":
                        result = self.state.motion_duration_study_runtime.cancel()
                        if result.get("state") != "cancelling":
                            self._json(HTTPStatus.CONFLICT, {
                                "status": "conflict",
                                "error": "session_not_cancellable",
                                "message": "the motion duration study is no longer cancellable",
                                "experiment": result,
                            })
                            return
                        status = HTTPStatus.ACCEPTED
                    else:
                        raise ValueError("action must be 'start' or 'cancel'")
                self._json(status, {"status": "accepted", "experiment": result})
                return
            if path == "/api/experiment/motion-speed-ladder":
                action = payload.get("action")
                with self.state._motor_command_gate:
                    if action == "start":
                        conflict = self.state.stationary_capture_experiment_conflict()
                        if conflict is not None:
                            self._json(HTTPStatus.CONFLICT, conflict)
                            return
                        try:
                            qualification_session_id = payload.get("qualification_session_id")
                            if qualification_session_id is not None and not isinstance(qualification_session_id, str):
                                raise ValueError("qualification_session_id must be a session UUID string")
                            resume_session_id = payload.get("resume_session_id")
                            if resume_session_id is not None and not isinstance(resume_session_id, str):
                                raise ValueError("resume_session_id must be a session UUID string")
                            screening = payload.get("screening")
                            start_options: dict[str, Any] = {
                                "qualification_session_id": qualification_session_id,
                                "resume_session_id": resume_session_id,
                            }
                            if screening is not None:
                                start_options["screening"] = screening
                            result = self.state.motion_speed_ladder_runtime.start(
                                payload.get("seed"),
                                **start_options,
                            )
                        except SweepRuntimeError as exc:
                            self._json(
                                HTTPStatus.CONFLICT,
                                {"status": "error", "error": type(exc).__name__, "message": str(exc)},
                            )
                            return
                        status = HTTPStatus.ACCEPTED
                    elif action == "cancel":
                        result = self.state.motion_speed_ladder_runtime.cancel()
                        if result.get("state") != "cancelling":
                            self._json(
                                HTTPStatus.CONFLICT,
                                {
                                    "status": "conflict",
                                    "error": "session_not_cancellable",
                                    "message": "the motion speed-ladder session is no longer cancellable",
                                    "experiment": result,
                                },
                            )
                            return
                        status = HTTPStatus.ACCEPTED
                    else:
                        raise ValueError("action must be 'start' or 'cancel'")
                self._json(status, {"status": "accepted", "experiment": result})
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
                "/api/motor/speed/heartbeat",
                "/api/motor/stop",
                "/api/motor/zero",
                "/api/motor/enable",
            }:
                node_id = int(payload.get("node_id"))
                speed_rpm = int(payload.get("speed_rpm")) if path == "/api/motor/speed" else None

                def command() -> dict[str, Any]:
                    if path == "/api/motor/speed":
                        return self.state.set_speed(
                            node_id,
                            int(payload.get("speed_rpm")),
                            request_id=self._active_request_id,
                            client=client,
                        )
                    if path == "/api/motor/speed/heartbeat":
                        return self.state.renew_speed_lease(
                            node_id,
                            int(payload.get("speed_rpm")),
                            int(payload.get("lease_generation")),
                        )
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
                    def action() -> dict[str, Any]:
                        return self.state.set_planned_position_target(node_id, float(target_value))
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
                    update_rate_hz = payload.get("update_rate_hz")
                    if isinstance(update_rate_hz, bool) or not isinstance(update_rate_hz, int):
                        raise ValueError("update_rate_hz must be an integer")

                    def command() -> dict[str, Any]:
                        return self.state.set_planned_t_ref_path(
                            waypoints,
                            t_ref_seconds=t_ref_seconds,
                            update_rate_hz=update_rate_hz,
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

                    def command() -> dict[str, Any]:
                        return self.state.set_latest_planned_pose(waypoints)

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
