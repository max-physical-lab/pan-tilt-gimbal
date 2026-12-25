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
from control_runtime.position_command_writer import PositionCommandWriter  # noqa: E402
from control_runtime.can_bus_session import CanBusSessionPorts, CanBusSessionService  # noqa: E402
from control_runtime.speed_lease_registry import SpeedLeaseRegistry  # noqa: E402
from gimbalctl.motion.speed_units import (  # noqa: E402
    F6SpeedCommand,
    motor_rpm_to_platform_rad_s,
    platform_rad_s_to_f6,
)
from gimbalctl.hardware.gpio import GpioError, GpioState, PinctrlLine  # noqa: E402
from gimbalctl.motion.runtime import PlannedMotionRuntime  # noqa: E402
from gimbalctl.motion.value_types import CommandRefused, MotionJob  # noqa: E402
from gimbalctl.service.release_identity import runtime_release_identity  # noqa: E402
from gimbal_camera_host import CAMERA_STATUS_CACHE, set_camera_power  # noqa: E402
from control_runtime.control_event_journal import DEFAULT_LIST_LENGTH, ControlEventJournal, JobJournal  # noqa: E402

from control_runtime.state_can_transport import ApiStateCanTransportMixin  # noqa: E402
from control_runtime.state_constants import (  # noqa: E402
    API_SHUTDOWN_AUTO_RETURN_RETRY_INTERVAL_SECONDS,
    API_SHUTDOWN_AUTO_RETURN_RETRY_SECONDS,
    API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS,
    API_SHUTDOWN_WORKER_JOIN_TIMEOUTS_SECONDS,
    AXES,
    CAN_STATUS_TIMEOUT,
    EVENT_STATUS_LIMIT,
    MANUAL_POWER_CUT_CONFIRMATION_FIELD,
    MAX_SPEED_RPM,
    MOTOR_POWER_GPIO,
    SPEED_ACCELERATION,
    SPEED_LEASE_SECONDS,
)
from control_runtime.state_diagnostics import _read_system_health  # noqa: E402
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
)
from control_runtime.state_motion_loop import ApiStateMotionLoopMixin  # noqa: E402
from control_runtime.state_motor_status import ApiStateMotorStatusMixin  # noqa: E402
from control_runtime.state_position_reference import ApiStatePositionReferenceMixin  # noqa: E402
from control_runtime.state_power import ApiStatePowerMixin  # noqa: E402
from control_runtime.state_shutdown import ApiStateShutdownMixin  # noqa: E402
from control_runtime.state_speed_commands import ApiStateSpeedCommandsMixin  # noqa: E402
from control_runtime.state_speed_safety import ApiStateSpeedSafetyMixin  # noqa: E402
from control_runtime.state_status_health import ApiStateStatusHealthMixin  # noqa: E402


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
    API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS
    + sum(API_SHUTDOWN_WORKER_JOIN_TIMEOUTS_SECONDS)
    + API_SHUTDOWN_FIRST_AUTO_RETURN_DISABLE_TIMEOUT_SECONDS
    + API_SHUTDOWN_AUTO_RETURN_RETRY_SECONDS
    + API_SHUTDOWN_RETRY_IN_FLIGHT_OVERRUN_SECONDS
)
EVENT_HISTORY_LIMIT = 256
EVENT_JOURNAL_PATH = ROOT / "var" / "gimbal-events.jsonl"
EVENT_JOURNAL_MAX_BYTES = 4 * 1024 * 1024


class ApiState(
    ApiStateSpeedCommandsMixin,
    ApiStateSpeedSafetyMixin,
    ApiStateMotionLoopMixin,
    ApiStatePositionReferenceMixin,
    ApiStatePowerMixin,
    ApiStateCanTransportMixin,
    ApiStateF5StreamMixin,
    ApiStateStatusHealthMixin,
    ApiStateShutdownMixin,
    ApiStateMotorStatusMixin,
):
    def __init__(self, *, channel: str | None = None) -> None:
        self.runtime_identity = runtime_release_identity()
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
        self.job_journal = JobJournal(
            event_journal_path.with_name("jobs.jsonl"), self.runtime_identity["process_instance_id"]
        )
        self.motion_runtime.on_job_end(self.job_journal.ended)
        self._restore_last_power_transition()
        self._status_lock = threading.Lock()
        self._status_wakeup = threading.Event()
        self._status_stop = threading.Event()
        self._status_updated_at = 0.0
        self._shutdown_workers_stopped = False
        self._status_failure_streak = 0
        self._health_lock = threading.Lock()
        self._health_stop = threading.Event()
        self._system_health_payload = _read_system_health()
        self._system_health_updated_at = time.monotonic()
        self._motor_command_gate = threading.RLock()
        # Linearize generation changes with each complete trajectory F5 tick.
        # Callers hold this only around runtime mutations; the motion writer
        # acquires the CAN channel before entering this gate.
        self._position_setpoint_gate = threading.RLock()
        # Plans paced F5 frames ahead; only the motion control thread uses it.
        self._f5_stream = PacedF5Stream(self.motion_runtime, self._position_setpoint_gate)
        self.position_control_service = self._build_position_control_service()
        self._status_response_cache = StatusResponseCache(
            self._build_status_response, ttl_seconds=STATUS_RESPONSE_TTL_SECONDS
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
        self._safe_stop_on_start()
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
        """Atomically arbitrate a manual CAN command against planned-position mode."""

        with self._motor_command_gate:
            if self.motion_runtime.has_reference(node_id):
                if path == "/api/motor/stop" or (path == "/api/motor/speed" and speed_rpm == 0):
                    return HTTPStatus.ACCEPTED, self.stop_planned_position(node_id)
                return HTTPStatus.CONFLICT, {
                    "status": "error",
                    "message": "axis is in planned-position mode; release its position reference before using speed, zero, or CAN-enable controls",
                    "motion": self.motion_runtime.snapshot()["axes"][str(node_id)],
                }
            return HTTPStatus.OK, command()

    def dispatch_motion_command(
        self,
        path: str,
        node_id: int,
        command: Callable[[], dict[str, Any]],
    ) -> tuple[HTTPStatus, dict[str, Any]]:
        """Serialize planned-mode state changes against manual commands."""

        _validate_axis(node_id)
        with self._motor_command_gate:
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
            if path == "/api/jobs":
                count = parse_qs(urlparse(self.path).query).get("n", [DEFAULT_LIST_LENGTH])[0]
                self._json(HTTPStatus.OK, {"status": "ok", **self.state.job_journal.recent(int(count))})
                return
            if path.startswith("/api/jobs/"):
                record = self.state.job_journal.record(path.removeprefix("/api/jobs/"))
                self._json(HTTPStatus.NOT_FOUND if record["status"] == "not_found" else HTTPStatus.OK, record)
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
        gate = self.state._mutation_idempotency
        try:
            decision = gate.begin(idempotency_key, path, payload)
        except (TypeError, ValueError) as error:
            self._json(HTTPStatus.BAD_REQUEST, {"status": "error", "error": type(error).__name__, "message": str(error)})
            return
        if decision.response is not None:
            self._json(HTTPStatus(decision.response["http_status"]), decision.response["body"])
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
            if path == "/api/motor/encoder-auto-return":
                if not {"node_id", "period_ms"} <= set(payload) <= {"node_id", "period_ms", "allow_unsafe_period"}:
                    raise ValueError("payload must contain node_id and period_ms, and may add allow_unsafe_period")
                status, result = self.state.set_encoder_auto_return(
                    payload["node_id"],
                    payload["period_ms"],
                    payload.get("allow_unsafe_period", False),
                )
                self._json(status, result)
                return
            if path in {
                "/api/motor/speed",
                "/api/motor/speed/claim",
                "/api/motor/speed/heartbeat",
                "/api/motor/stop",
                "/api/motor/zero",
                "/api/motor/enable",
            }:
                node_id = int(payload.get("node_id"))
                speed_rpm = None
                if path in {"/api/motor/speed", "/api/motor/speed/heartbeat"}:
                    if "angular_velocity_rad_s" in payload:
                        if "speed_rpm" in payload:
                            raise ValueError("send angular_velocity_rad_s or speed_rpm, not both")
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
                        return self.state.set_platform_angular_velocity_rad_s(
                            node_id,
                            canonical_rate,
                            request_id=self._active_request_id,
                            client=client,
                            f6_command=f6_command,
                            start_by=start_by,
                            operator_claim=payload.get("operator_claim"),
                        )
                    if path == "/api/motor/speed/claim":
                        return self.state.claim_speed_operator(node_id, replaces=payload["replaces"], start_by=start_by)
                    if path == "/api/motor/speed/heartbeat":
                        return self.state.renew_platform_speed_lease_rad_s(
                            node_id,
                            canonical_rate,
                            int(payload.get("lease_generation")),
                            f6_command=f6_command,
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
                elif path == "/api/motion/position/stop":
                    def action() -> dict[str, Any]:
                        return self.state.stop_planned_position(node_id)
                else:
                    def action() -> dict[str, Any]:
                        return self.state.release_position_reference(node_id)
                status, result = self.state.dispatch_motion_command(path, node_id, action)
                self._json(status, result)
                return
            elif path == "/api/motion/position/path":
                action_name = payload.get("action")
                if action_name == "start":
                    waypoints = _parse_motion_waypoints(payload.get("waypoints"))
                    t_ref_seconds = _parse_t_ref_seconds(payload.get("t_ref_seconds"))
                    update_rate_hz, encoder_poll_hz = _parse_path_rates(payload)
                    asked = {
                        "t_ref_seconds": t_ref_seconds, "update_rate_hz": update_rate_hz, "encoder_poll_hz": encoder_poll_hz,
                    }
                    start_by = request_deadline(self._active_request_id, payload)

                    def command(job: MotionJob) -> dict[str, Any]:
                        return self.state.set_planned_t_ref_path(waypoints, **asked, job=job, start_by=start_by)

                elif action_name == "retarget_latest":
                    if "t_ref_seconds" in payload:
                        raise ValueError(
                            "retarget_latest does not apply t_ref_seconds; use action=start "
                            "when both axes are idle, or omit T_ref to replace the active target"
                        )
                    if "update_rate_hz" in payload:
                        raise ValueError("retarget_latest keeps the update rate of the path it replaces")
                    waypoints = _parse_motion_waypoints(payload.get("waypoints"))
                    if len(waypoints) != 1:
                        raise ValueError(
                            "retarget_latest requires exactly one coupled Pan/Tilt pose"
                        )
                    replaces = payload.get("replaces")
                    if not isinstance(replaces, str) or not replaces:
                        raise ValueError(
                            "retarget_latest requires replaces: the job id of the running path, "
                            "given as path.path_id by GET /api/motion/position/path/status"
                        )
                    asked = {"replaces": replaces}
                    start_by = request_deadline(self._active_request_id, payload)

                    def command(job: MotionJob) -> dict[str, Any]:
                        return self.state.set_latest_planned_pose(waypoints, replaces=replaces, job=job, start_by=start_by)

                elif action_name == "cancel":
                    if set(payload) != {"action"}:
                        raise ValueError("cancel accepts only the action field")
                    self._json(*self.state.dispatch_motion_command(path, 1, lambda: self.state.stop_planned_position(1)))
                    return
                else:
                    raise ValueError(
                        "action must be 'start', 'retarget_latest', or 'cancel'"
                    )
                self._json(*self.state.position_control_service.run_job(
                    waypoints,
                    lambda job: self.state.dispatch_motion_command(path, 1, lambda: command(job)),
                    by={"role": "operator_panel", "client": client},
                    action=action_name,
                    **asked,
                ))
                return
            elif path == "/api/power/motor":
                enabled = self._required_bool(payload, "enabled")
                manual_confirmation = (
                    self._required_bool(payload, MANUAL_POWER_CUT_CONFIRMATION_FIELD)
                    if not enabled
                    else False
                )
                result = self.state.set_motor_power(enabled, manual_confirmation=manual_confirmation)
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
        except (KeyError, TypeError, ValueError, GimbalCanError, GpioError, OSError) as exc:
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
    """Retry acknowledged 0x01 disable while the CAN owner still has RX."""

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
    CAMERA_STATUS_CACHE.start()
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
            CAMERA_STATUS_CACHE.close()
            signal.signal(signal.SIGTERM, previous_sigterm_handler)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
