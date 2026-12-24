#!/usr/bin/env python3
"""HTTP-compatible facade that has no CAN-device access."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from http import HTTPStatus
from http.server import ThreadingHTTPServer
import json
import os
import sys
import time
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse
import uuid


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

from gimbalctl.service.control_rpc import (  # noqa: E402
    ControlRpcError,
    ControlRpcNotSent,
    ControlRpcOutcomeUnknown,
    ControlRpcTimeout,
    UnixJsonRpcClient,
    validate_idempotency_key,
)
from gimbalctl.service.mutation_idempotency import request_wait_seconds  # noqa: E402
from gimbalctl.service.release_identity import runtime_release_identity  # noqa: E402
import gimbal_control_api as api  # noqa: E402
import gimbal_camera_host  # noqa: E402
from control_runtime import state_constants  # noqa: E402
from control_runtime import state_helpers  # noqa: E402


@dataclass(frozen=True)
class HttpReply:
    status: HTTPStatus
    body: dict[str, Any]


class MissingIdempotencyKey(ValueError):
    """A mutating HTTP request must carry an operator-visible stable ID."""


class GimbalFacade:
    """Preserve established routes and payloads while proxying CAN to one owner."""

    def __init__(self, rpc_client: Any, runtime_identity: dict[str, Any], camera_controller=None) -> None:
        self.rpc_client = rpc_client
        self.runtime_identity = dict(runtime_identity)
        self.camera_controller = camera_controller or gimbal_camera_host.set_camera_power

    def _call(self, operation: str, payload: dict[str, Any], request_id: str) -> HttpReply:
        try:
            # Wait as long as the sender does; without a stated wait the client's own default applies.
            response = self.rpc_client.call(
                operation, payload, request_id=request_id, timeout=payload.get("wait_seconds")
            )
        except ControlRpcNotSent as error:
            return HttpReply(
                HTTPStatus.SERVICE_UNAVAILABLE,
                {
                    "status": "error",
                    "error": type(error).__name__,
                    "message": str(error),
                    "request_id": error.request_id or request_id,
                    "not_sent": True,
                    "outcome_unknown": False,
                },
            )
        except ControlRpcOutcomeUnknown as error:
            return HttpReply(
                HTTPStatus.GATEWAY_TIMEOUT if isinstance(error, ControlRpcTimeout) else HTTPStatus.BAD_GATEWAY,
                {
                    "status": "error",
                    "error": type(error).__name__,
                    "message": str(error),
                    "request_id": error.request_id or request_id,
                    "not_sent": False,
                    "outcome_unknown": True,
                    "recovery": "read /api/status before retrying; reuse this Idempotency-Key to reconcile",
                },
            )
        except ControlRpcError as error:
            return HttpReply(
                HTTPStatus.BAD_GATEWAY,
                {
                    "status": "error",
                    "error": type(error).__name__,
                    "message": str(error),
                    "request_id": error.request_id or request_id,
                    "not_sent": False,
                    "outcome_unknown": True,
                    "recovery": "read /api/status before retrying; reuse this Idempotency-Key to reconcile",
                },
            )
        try:
            status = HTTPStatus(response["http_status"])
        except (KeyError, ValueError, TypeError):
            return HttpReply(
                HTTPStatus.BAD_GATEWAY,
                {"status": "error", "message": "control core returned an invalid HTTP status"},
            )
        body = response.get("body")
        if not isinstance(body, dict):
            return HttpReply(HTTPStatus.BAD_GATEWAY, {"status": "error", "message": "invalid control core response"})
        return HttpReply(status, body)

    @staticmethod
    def _error(status: HTTPStatus, error: Exception | str) -> HttpReply:
        if isinstance(error, Exception):
            return HttpReply(
                status,
                {"status": "error", "error": type(error).__name__, "message": str(error)},
            )
        return HttpReply(status, {"status": "error", "message": error})

    def get(self, path: str, query: dict[str, list[str]], request_id: str) -> HttpReply:
        if path == "/api/health":
            response = self._call("health.snapshot", {}, request_id)
            if response.status != HTTPStatus.OK:
                return response
            snapshot = response.body
            return HttpReply(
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
        if path == "/api/status":
            response = self._call("health.snapshot", {}, request_id)
            if response.status != HTTPStatus.OK:
                return response
            gimbal = dict(response.body)
            gimbal["camera"] = gimbal_camera_host.camera_status()
            gimbal["recording"] = {"enabled": False, "state": "錄影功能已移除"}
            return HttpReply(HTTPStatus.OK, {"status": "ok", "gimbal": gimbal})
        if path in {"/api/experiment/sine-matrix", "/api/experiment/sine-matrix/status"}:
            response = self._call("experiment.snapshot", {}, request_id)
            return response
        if path == "/api/motion-trace":
            try:
                raw_limit = query.get("limit", ["512"])[0]
                payload: dict[str, Any] = {"limit": int(raw_limit)}
                if (axis := query.get("axis", [None])[0]) is not None:
                    payload["axis"] = int(axis)
            except (TypeError, ValueError) as error:
                return self._error(HTTPStatus.BAD_REQUEST, error)
            return self._call("motion_trace.snapshot", payload, request_id)
        if path == "/api/motion/position/path/status":
            return self._call("motion_path.snapshot", {}, request_id)
        if path == "/api/motion/limits":
            return self._call("motion_limits.snapshot", {}, request_id)
        if path == "/api/motion/position/preview":
            try:
                preview = {name: float(query[name][0]) for name in ("pan", "tilt", "t_ref", "rate")}
                preview["points"] = float(query.get("points", ["400"])[0])
            except (KeyError, IndexError, TypeError, ValueError):
                return self._error(HTTPStatus.BAD_REQUEST, ValueError("pan, tilt, t_ref and rate must be numbers"))
            return self._call("motion_preview.snapshot", preview, request_id)
        if path == "/api/events":
            try:
                limit = int(query.get("limit", [str(state_constants.EVENT_STATUS_LIMIT)])[0])
            except (TypeError, ValueError) as error:
                return self._error(HTTPStatus.BAD_REQUEST, error)
            return self._call("events.snapshot", {"limit": limit}, request_id)
        if path == "/api/diagnostics/release":
            response = self._call("release.snapshot", {}, request_id)
            if response.status != HTTPStatus.OK:
                return response
            return HttpReply(
                HTTPStatus.OK,
                {
                    "status": "ok",
                    "facade": self.runtime_identity,
                    "control_core": response.body.get("release"),
                },
            )
        return HttpReply(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})

    def post(self, path: str, payload: dict[str, Any], request_id: str, client: str | None) -> HttpReply:
        try:
            if path == "/api/experiment/sine-matrix":
                action = payload.get("action")
                if action == "start":
                    seed = payload.get("seed", time.time_ns() % (2**31))
                    if isinstance(seed, bool):
                        raise ValueError("seed must be an integer")
                    operation = "experiment.start"
                    control_payload = {"seed": int(seed)}
                elif action == "cancel":
                    operation = "experiment.cancel"
                    control_payload = {}
                else:
                    raise ValueError("action must be 'start' or 'cancel'")
                return self._call(operation, control_payload, request_id)

            if path == "/api/motor/speed":
                control_payload = {"node_id": int(payload.get("node_id")), "client": client}
                if "angular_velocity_rad_s" in payload:
                    if "speed_rpm" in payload:
                        raise ValueError("send angular_velocity_rad_s or legacy speed_rpm, not both")
                    control_payload["angular_velocity_rad_s"] = payload["angular_velocity_rad_s"]
                else:
                    legacy_rpm = int(payload.get("speed_rpm"))
                    control_payload["angular_velocity_rad_s"] = (
                        api.motor_rpm_to_platform_rad_s(
                            control_payload["node_id"], legacy_rpm
                        )
                    )
                if control_payload["angular_velocity_rad_s"] != 0:
                    control_payload["wait_seconds"] = request_wait_seconds(payload)
                    control_payload["operator_claim"] = payload.get("operator_claim")
                operation = "motor.speed"
            elif path == "/api/motor/speed/claim":
                control_payload = {
                    "node_id": int(payload.get("node_id")),
                    "replaces": payload["replaces"],
                    "wait_seconds": request_wait_seconds(payload),
                }
                operation = "motor.speed_claim"
            elif path == "/api/motor/speed/heartbeat":
                control_payload = {
                    "node_id": int(payload.get("node_id")),
                    "lease_generation": int(payload.get("lease_generation")),
                    "client": client,
                }
                if "angular_velocity_rad_s" in payload:
                    if "speed_rpm" in payload:
                        raise ValueError("send angular_velocity_rad_s or legacy speed_rpm, not both")
                    control_payload["angular_velocity_rad_s"] = payload["angular_velocity_rad_s"]
                else:
                    legacy_rpm = int(payload.get("speed_rpm"))
                    control_payload["angular_velocity_rad_s"] = (
                        api.motor_rpm_to_platform_rad_s(
                            control_payload["node_id"], legacy_rpm
                        )
                    )
                operation = "motor.speed_heartbeat"
            elif path == "/api/motor/stop":
                control_payload = {"node_id": int(payload.get("node_id"))}
                operation = "motor.stop"
            elif path == "/api/motor/zero":
                control_payload = {"node_id": int(payload.get("node_id"))}
                operation = "motor.zero"
            elif path == "/api/motor/enable":
                control_payload = {
                    "node_id": int(payload.get("node_id")),
                    "enabled": self._required_bool(payload, "enabled"),
                }
                operation = "motor.enable"
            elif path == "/api/motion/position/reference":
                control_payload = {"node_id": int(payload.get("node_id"))}
                for key in ("minimum_angle_deg", "maximum_angle_deg"):
                    if payload.get(key) is not None:
                        control_payload[key] = self._required_number(payload, key)
                operation = "motion.reference"
            elif path == "/api/motion/position/path":
                action = payload.get("action")
                control_payload: dict[str, Any]
                if action == "start":
                    if "requested_duration_seconds" in payload:
                        raise ValueError(
                            "requested_duration_seconds is research-only; use t_ref_seconds"
                        )
                    if "experiment_session_id" in payload:
                        raise ValueError(
                            "experiment_session_id is not accepted by the operator path API"
                        )
                    waypoints = state_helpers._parse_motion_waypoints(payload.get("waypoints"))
                    update_rate_hz, encoder_poll_hz = state_helpers._parse_path_rates(payload)
                    control_payload = {
                        "action": "start",
                        "waypoints": [
                            {"pan_degrees": point[1], "tilt_degrees": point[2]}
                            for point in waypoints
                        ],
                        "t_ref_seconds": state_helpers._parse_t_ref_seconds(payload.get("t_ref_seconds")),
                        "update_rate_hz": update_rate_hz,
                        "wait_seconds": request_wait_seconds(payload),
                    }
                    if encoder_poll_hz is not None:
                        control_payload["encoder_poll_hz"] = encoder_poll_hz
                elif action == "retarget_latest":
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
                    waypoints = state_helpers._parse_motion_waypoints(payload.get("waypoints"))
                    if len(waypoints) != 1:
                        raise ValueError(
                            "retarget_latest requires exactly one coupled Pan/Tilt pose"
                        )
                    control_payload = {
                        "action": "retarget_latest",
                        "waypoints": [
                            {"pan_degrees": waypoints[0][1], "tilt_degrees": waypoints[0][2]}
                        ],
                        "wait_seconds": request_wait_seconds(payload),
                    }
                elif action == "cancel":
                    if set(payload) != {"action"}:
                        raise ValueError("cancel accepts only the action field")
                    control_payload = {"action": "cancel"}
                else:
                    raise ValueError(
                        "action must be 'start', 'retarget_latest', or 'cancel'"
                    )
                operation = "motion.path"
            elif path == "/api/motion/position/target":
                control_payload = {
                    "node_id": int(payload.get("node_id")),
                    "target_degrees": self._required_number(payload, "target_degrees"),
                    "wait_seconds": request_wait_seconds(payload),
                }
                operation = "motion.target"
            elif path == "/api/motion/position/stop":
                control_payload = {"node_id": int(payload.get("node_id"))}
                operation = "motion.stop"
            elif path == "/api/motion/position/release":
                control_payload = {"node_id": int(payload.get("node_id"))}
                operation = "motion.release"
            elif path == "/api/motion/limits":
                control_payload = {"node_id": int(payload.get("node_id"))}
                for key in ("max_velocity_dps", "max_acceleration_dps2", "max_jerk_dps3", "f5_speed_command_scale"):
                    if payload.get(key) is not None:
                        control_payload[key] = self._required_number(payload, key)
                if len(control_payload) == 1:
                    raise ValueError("send at least one limit to change")
                operation = "motion.limits"
            elif path == "/api/power/motor":
                enabled = self._required_bool(payload, "enabled")
                control_payload = {"enabled": enabled}
                if not enabled:
                    control_payload[state_constants.MANUAL_POWER_CUT_CONFIRMATION_FIELD] = self._required_bool(
                        payload, state_constants.MANUAL_POWER_CUT_CONFIRMATION_FIELD
                    )
                operation = "motor.power"
            elif path == "/api/power/fan":
                return HttpReply(
                    HTTPStatus.OK,
                    {
                        "status": "blocked",
                        "enabled": None,
                        "fan": state_helpers._fan_payload(),
                        "reason": "fan_control_is_owned_by_gimbal_fan_api",
                        "meaning": "use the separate Pi board-cooling fan API",
                    },
                )
            elif path == "/api/camera/power":
                enabled = self._required_bool(payload, "enabled")
                return HttpReply(HTTPStatus.OK, self.camera_controller(enabled))
            else:
                return HttpReply(HTTPStatus.NOT_FOUND, {"status": "error", "message": "not found"})
        except (KeyError, TypeError, ValueError, gimbal_camera_host.GpioError) as error:
            return self._error(HTTPStatus.BAD_REQUEST, error)
        return self._call(operation, control_payload, request_id)

    @staticmethod
    def _required_bool(payload: dict[str, Any], key: str) -> bool:
        return api.Handler._required_bool(payload, key)

    @staticmethod
    def _required_number(payload: dict[str, Any], key: str) -> float:
        value = payload.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{key} must be a number")
        return float(value)


class Handler(api.Handler):
    @property
    def facade(self) -> GimbalFacade:
        return self.server.facade  # type: ignore[attr-defined]

    def do_GET(self) -> None:  # noqa: N802
        self._active_request_id = f"req-{time.time_ns():x}-{uuid.uuid4().hex[:8]}"
        parsed = urlparse(self.path)
        reply = self.facade.get(parsed.path, parse_qs(parsed.query), self._active_request_id)
        self._json(reply.status, reply.body)

    def do_POST(self) -> None:  # noqa: N802
        self._active_request_id = f"req-{time.time_ns():x}-{uuid.uuid4().hex[:8]}"
        try:
            self._active_request_id = self._resolve_idempotency_key(self.headers)
            payload = self._read_json()
        except (KeyError, TypeError, ValueError, UnicodeDecodeError) as error:
            status = HTTPStatus.PRECONDITION_REQUIRED if isinstance(error, MissingIdempotencyKey) else HTTPStatus.BAD_REQUEST
            self._json(
                status,
                {"status": "error", "error": type(error).__name__, "message": str(error)},
            )
            return
        parsed = urlparse(self.path)
        client = self.client_address[0] if self.client_address else None
        reply = self.facade.post(parsed.path, payload, self._active_request_id, client)
        self._json(reply.status, reply.body)

    @staticmethod
    def _resolve_idempotency_key(headers: Any) -> str:
        values = headers.get_all("Idempotency-Key", [])
        if not values:
            raise MissingIdempotencyKey("mutating requests require an Idempotency-Key header")
        if len(values) != 1:
            raise ValueError("provide exactly one Idempotency-Key header")
        return validate_idempotency_key(values[0])


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--socket", type=Path, default=Path(os.environ.get("GIMBAL_CONTROL_RPC_SOCKET", str("/run/pan-tilt-gimbal-control/control.sock"))))
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    package_files = sorted((ROOT / "src" / "gimbalctl").glob("*.py"))
    runtime_identity = runtime_release_identity(
        Path(__file__),
        component="gimbal-api-facade",
        artifact_paths=[Path(api.__file__), Path(gimbal_camera_host.__file__), *package_files],
    )
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.facade = GimbalFacade(UnixJsonRpcClient(args.socket), runtime_identity)  # type: ignore[attr-defined]
    print(
        f"Pan-Tilt Gimbal API facade listening on http://{args.host}:{args.port} "
        f"runtime={json.dumps(runtime_identity, sort_keys=True, separators=(',', ':'))}",
        flush=True,
    )
    try:
        gimbal_camera_host.CAMERA_STATUS_CACHE.start()
        server.serve_forever()
    except KeyboardInterrupt:
        return 0
    finally:
        server.server_close()
        gimbal_camera_host.CAMERA_STATUS_CACHE.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
