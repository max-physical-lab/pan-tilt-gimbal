#!/usr/bin/env python3
"""Single-owner CAN control process for the Pan-Tilt Gimbal."""

from __future__ import annotations

import argparse
from http import HTTPStatus
import json
import os
from pathlib import Path
import signal
import stat
import sys
import threading
import time
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

from gimbalctl.service.control_rpc import RpcReply, UnixJsonRpcServer  # noqa: E402
from gimbalctl.motion.value_types import CommandRefused  # noqa: E402
from gimbalctl.service.mutation_idempotency import request_deadline  # noqa: E402
from gimbalctl.service.release_identity import runtime_release_identity  # noqa: E402
import gimbal_control_api as api  # noqa: E402
from control_runtime import state_constants  # noqa: E402
from control_runtime import state_helpers  # noqa: E402


HANDOFF_TOKEN = b"preflighted-one-time-control-owner-handoff-v1\n"
RPC_SOCKET_DEFAULT = Path("/run/pan-tilt-gimbal-control/control.sock")


def _required_int(payload: dict[str, Any], key: str) -> int:
    value = payload.get(key)
    if isinstance(value, bool):
        raise ValueError(f"{key} must be an integer")
    try:
        result = int(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{key} must be an integer") from error
    return result


def _required_bool(payload: dict[str, Any], key: str) -> bool:
    value = payload.get(key)
    if not isinstance(value, bool):
        raise ValueError(f"{key} must be a JSON boolean")
    return value


def _required_number(payload: dict[str, Any], key: str) -> float:
    value = payload.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{key} must be a number")
    return float(value)


def _read_systemd_credential(credential_path: Path | None, label: str) -> bytes | None:
    if credential_path is None:
        return None
    try:
        path_info = os.lstat(credential_path)
    except FileNotFoundError:
        return None
    if not stat.S_ISREG(path_info.st_mode) or path_info.st_mode & 0o222:
        raise RuntimeError(f"{label} credential must be a read-only regular file")
    parent_info = os.stat(credential_path.parent)
    if not stat.S_ISDIR(parent_info.st_mode) or parent_info.st_mode & 0o022:
        raise RuntimeError(f"{label} credential directory must not be group/world writable")

    flags = os.O_RDONLY | os.O_CLOEXEC | getattr(os, "O_NOFOLLOW", 0)
    try:
        descriptor = os.open(credential_path, flags)
    except OSError as error:
        raise RuntimeError(f"cannot safely open {label} credential: {error}") from error
    try:
        info = os.fstat(descriptor)
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_mode & 0o222
            or info.st_dev != path_info.st_dev
            or info.st_ino != path_info.st_ino
            or info.st_size > 256
        ):
            raise RuntimeError(f"{label} credential changed or has unsafe metadata")
        credential = os.read(descriptor, 257)
        return credential
    finally:
        os.close(descriptor)


def consume_control_handoff(
    credential_path: Path | None,
    required_path: Path | None = None,
) -> bool:
    """Validate a restart-persistent, one-time no-actuation handoff mode.

    The separate required credential prevents a missing token during systemd
    restart from silently falling back to ordinary safe-start commands.
    """
    required_value = _read_systemd_credential(required_path, "handoff requirement")
    handoff_value = _read_systemd_credential(credential_path, "control handoff")
    if required_value in (None, b"disabled\n"):
        if handoff_value not in (None, b"disabled\n"):
            raise RuntimeError("control handoff token exists without an enabled handoff requirement")
        return False
    if required_value != b"enabled\n":
        raise RuntimeError("handoff requirement credential contents are invalid")
    if handoff_value != HANDOFF_TOKEN:
        raise RuntimeError("required control handoff token is missing or invalid")
    return True


class ControlOperations:
    """Translate the RPC allowlist into the existing, safety-gated control methods."""

    def __init__(self, state: Any, runtime_identity: dict[str, Any]) -> None:
        self.state = state
        self.runtime_identity = dict(runtime_identity)

    def __call__(self, operation: str, payload: dict[str, Any], request_id: str) -> RpcReply:
        try:
            status, body = self._dispatch(operation, payload, request_id)
            return RpcReply(int(status), body)
        except CommandRefused as error:
            return RpcReply(int(HTTPStatus.CONFLICT), error.body())
        except (KeyError, TypeError, ValueError, api.GimbalCanError, api.GpioError, OSError, api.SweepRuntimeError) as error:
            return RpcReply(
                int(HTTPStatus.BAD_REQUEST),
                {"status": "error", "error": type(error).__name__, "message": str(error)},
            )

    def _dispatch(
        self,
        operation: str,
        payload: dict[str, Any],
        request_id: str,
    ) -> tuple[HTTPStatus, dict[str, Any]]:
        state = self.state
        if operation == "health.snapshot":
            return HTTPStatus.OK, {
                **state.status_snapshot(),
                "control_owner_instance_id": self.runtime_identity.get("process_instance_id"),
                "control_owner_time_unix_ms": time.time_ns() // 1_000_000,
            }
        if operation == "health.refresh":
            state.request_status_refresh()
            return HTTPStatus.OK, state.status_snapshot()
        if operation == "events.snapshot":
            limit = _required_int(payload, "limit") if "limit" in payload else state_constants.EVENT_STATUS_LIMIT
            return HTTPStatus.OK, {"status": "ok", **state.events_snapshot(limit)}
        if operation == "motion_trace.snapshot":
            limit = _required_int(payload, "limit") if "limit" in payload else 512
            node_id = _required_int(payload, "axis") if payload.get("axis") is not None else None
            return HTTPStatus.OK, {"status": "ok", **state.motion_trace_snapshot(limit=limit, node_id=node_id)}
        if operation == "motion_path.snapshot":
            return HTTPStatus.OK, state.motion_path_status_snapshot()
        if operation == "motion_limits.snapshot":
            return HTTPStatus.OK, state.motion_limits_snapshot()
        if operation == "motion_preview.snapshot":
            waypoints = state_helpers._parse_motion_waypoints(
                [{"pan_degrees": payload["pan"], "tilt_degrees": payload["tilt"]}]
            )
            return HTTPStatus.OK, state.preview_t_ref_path(
                waypoints,
                t_ref_seconds=state_helpers._parse_t_ref_seconds(payload["t_ref"]),
                update_rate_hz=int(payload["rate"]),
                points=int(payload["points"]),
            )
        if operation == "motion.path":
            action_name = payload.get("action")
            if action_name == "start":
                if "requested_duration_seconds" in payload:
                    raise ValueError(
                        "requested_duration_seconds is research-only; use t_ref_seconds"
                    )
                if "experiment_session_id" in payload:
                    raise ValueError(
                        "experiment_session_id is not accepted by the operator path API"
                    )
                waypoints = state_helpers._parse_motion_waypoints(payload.get("waypoints"))
                t_ref_seconds = state_helpers._parse_t_ref_seconds(payload.get("t_ref_seconds"))
                update_rate_hz, encoder_poll_hz = state_helpers._parse_path_rates(payload)
                start_by = request_deadline(request_id, payload)

                def action() -> dict[str, Any]:
                    return state.set_planned_t_ref_path(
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
                if "requested_duration_seconds" in payload or "update_rate_hz" in payload:
                    raise ValueError(
                        "retarget_latest does not accept duration or update-rate fields"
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
                start_by = request_deadline(request_id, payload)

                def action() -> dict[str, Any]:
                    return state.set_latest_planned_pose(waypoints, start_by=start_by)

            elif action_name == "cancel":
                if set(payload) != {"action"}:
                    raise ValueError("cancel accepts only the action field")

                def action() -> dict[str, Any]:
                    return state.stop_planned_position(1)

            else:
                raise ValueError(
                    "action must be 'start', 'retarget_latest', or 'cancel'"
                )
            status, result = state.dispatch_motion_command(
                "/api/motion/position/path",
                1,
                action,
            )
            return status, result
        if operation == "experiment.snapshot":
            return HTTPStatus.OK, {"status": "ok", "experiment": state.experiment_runtime.snapshot()}
        if operation == "release.snapshot":
            return HTTPStatus.OK, {"status": "ok", "release": self.runtime_identity}
        if operation == "experiment.start":
            seed = _required_int(payload, "seed") if "seed" in payload else None
            with state._motor_command_gate:
                result = state.experiment_runtime.start(seed)
            state.request_status_refresh()
            return HTTPStatus.OK, result
        if operation == "experiment.cancel":
            with state._motor_command_gate:
                result = state.experiment_runtime.cancel()
            state.request_status_refresh()
            return HTTPStatus.OK, result

        if operation == "motor.speed":
            node_id = _required_int(payload, "node_id")
            client = payload.get("client")
            client_name = client[:128] if isinstance(client, str) else None
            if "angular_velocity_rad_s" in payload:
                if "speed_rpm" in payload:
                    raise ValueError("send angular_velocity_rad_s or legacy speed_rpm, not both")
                requested_rate = _required_number(payload, "angular_velocity_rad_s")
                command = api.platform_rad_s_to_f6(node_id, requested_rate)
                speed_rpm = command.motor_rpm
                start_by = request_deadline(request_id, payload) if speed_rpm != 0 else None

                def command_speed() -> dict[str, Any]:
                    return state.set_platform_angular_velocity_rad_s(
                        node_id,
                        requested_rate,
                        request_id=request_id,
                        client=client_name,
                        f6_command=command,
                        start_by=start_by,
                        operator_claim=payload.get("operator_claim"),
                    )
            else:
                speed_rpm = _required_int(payload, "speed_rpm")
                start_by = request_deadline(request_id, payload) if speed_rpm != 0 else None

                def command_speed() -> dict[str, Any]:
                    return state.set_speed(
                        node_id, speed_rpm, request_id=request_id, client=client_name, start_by=start_by,
                        operator_claim=payload.get("operator_claim"),
                    )

            status, result = state.dispatch_motor_command(
                "/api/motor/speed", node_id, command_speed, speed_rpm=speed_rpm
            )
            return status, result
        if operation == "motor.speed_claim":
            node_id = _required_int(payload, "node_id")
            replaces = payload["replaces"]
            start_by = request_deadline(request_id, payload)
            return state.dispatch_motor_command(
                "/api/motor/speed/claim",
                node_id,
                lambda: state.claim_speed_operator(node_id, replaces=replaces, start_by=start_by),
            )
        if operation == "motor.speed_heartbeat":
            node_id = _required_int(payload, "node_id")
            generation = _required_int(payload, "lease_generation")
            if "angular_velocity_rad_s" in payload:
                if "speed_rpm" in payload:
                    raise ValueError("send angular_velocity_rad_s or legacy speed_rpm, not both")
                requested_rate = _required_number(payload, "angular_velocity_rad_s")
                command = api.platform_rad_s_to_f6(node_id, requested_rate)
                speed_rpm = command.motor_rpm

                def heartbeat() -> dict[str, Any]:
                    return state.renew_platform_speed_lease_rad_s(
                        node_id, requested_rate, generation, f6_command=command
                    )
            else:
                speed_rpm = _required_int(payload, "speed_rpm")

                def heartbeat() -> dict[str, Any]:
                    return state.renew_speed_lease(node_id, speed_rpm, generation)

            status, result = state.dispatch_motor_command(
                "/api/motor/speed/heartbeat", node_id, heartbeat
            )
            return status, result
        if operation in {"motor.stop", "motor.zero", "motor.enable"}:
            node_id = _required_int(payload, "node_id")
            if operation == "motor.stop":
                path = "/api/motor/stop"

                def action() -> dict[str, Any]:
                    return state.stop(node_id)

            elif operation == "motor.zero":
                path = "/api/motor/zero"

                def action() -> dict[str, Any]:
                    return state.zero(node_id)

            else:
                path = "/api/motor/enable"
                enabled = _required_bool(payload, "enabled")

                def action() -> dict[str, Any]:
                    return state.set_can_enable(node_id, enabled)

            status, result = state.dispatch_motor_command(path, node_id, action)
            if status not in {HTTPStatus.CONFLICT, HTTPStatus.ACCEPTED}:
                state.request_status_refresh()
            return status, result
        if operation == "motion.limits":
            node_id = _required_int(payload, "node_id")
            limits = {key: value for key, value in payload.items() if key != "node_id"}
            status, result = state.dispatch_motion_command(
                "/api/motion/limits", node_id, lambda: state.set_motion_limits(node_id, limits)
            )
            return status, result
        if operation in {"motion.reference", "motion.target", "motion.stop", "motion.release"}:
            node_id = _required_int(payload, "node_id")
            if operation == "motion.reference":
                path = "/api/motion/position/reference"
                minimum = (
                    _required_number(payload, "minimum_angle_deg")
                    if payload.get("minimum_angle_deg") is not None
                    else None
                )
                maximum = (
                    _required_number(payload, "maximum_angle_deg")
                    if payload.get("maximum_angle_deg") is not None
                    else None
                )

                def action() -> dict[str, Any]:
                    return state.capture_position_reference(
                        node_id,
                        minimum_angle_deg=minimum,
                        maximum_angle_deg=maximum,
                    )

            elif operation == "motion.target":
                path = "/api/motion/position/target"
                target = _required_number(payload, "target_degrees")
                start_by = request_deadline(request_id, payload)

                def action() -> dict[str, Any]:
                    return state.set_planned_position_target(node_id, target, start_by=start_by)

            elif operation == "motion.stop":
                path = "/api/motion/position/stop"

                def action() -> dict[str, Any]:
                    return state.stop_planned_position(node_id)

            else:
                path = "/api/motion/position/release"

                def action() -> dict[str, Any]:
                    return state.release_position_reference(node_id)

            status, result = state.dispatch_motion_command(path, node_id, action)
            return status, result
        if operation == "motor.power":
            enabled = _required_bool(payload, "enabled")
            confirmed = _required_bool(payload, state_constants.MANUAL_POWER_CUT_CONFIRMATION_FIELD) if not enabled else False
            result = state.set_motor_power(enabled, manual_confirmation=confirmed)
            state.request_status_refresh()
            return HTTPStatus.OK, result
        raise ValueError(f"unsupported control operation: {operation}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--channel", default=os.environ.get("GIMBAL_CAN_CHANNEL"))
    parser.add_argument("--socket", type=Path, default=Path(os.environ.get("GIMBAL_CONTROL_RPC_SOCKET", str(RPC_SOCKET_DEFAULT))))
    credential_directory = os.environ.get("CREDENTIALS_DIRECTORY")
    default_credential = Path(credential_directory) / "control-owner-handoff" if credential_directory else None
    default_required_credential = (
        Path(credential_directory) / "control-owner-handoff-required"
        if credential_directory
        else None
    )
    parser.add_argument("--handoff-credential", type=Path, default=default_credential)
    parser.add_argument("--handoff-required-credential", type=Path, default=default_required_credential)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    package_files = sorted((ROOT / "src" / "gimbalctl").glob("*.py"))
    runtime_identity = runtime_release_identity(
        Path(__file__),
        component="gimbal-control-core",
        artifact_paths=[Path(api.__file__), *package_files, Path(__file__).with_name("gimbal_control_start_guard.py")],
    )
    handoff = consume_control_handoff(args.handoff_credential, args.handoff_required_credential)
    state = api.ApiState(channel=args.channel, safe_start=not handoff)
    operations = ControlOperations(state, runtime_identity)
    server = UnixJsonRpcServer(args.socket, operations, runtime_identity=runtime_identity)
    stop_requested = threading.Event()

    def request_shutdown(_signum: int, _frame: object) -> None:
        if not stop_requested.is_set():
            stop_requested.set()
            threading.Thread(target=server.shutdown, name="control-rpc-shutdown", daemon=True).start()

    signal.signal(signal.SIGTERM, request_shutdown)
    signal.signal(signal.SIGINT, request_shutdown)
    print(
        "Pan-Tilt Gimbal control core listening on "
        f"{args.socket} handoff={handoff} runtime={json.dumps(runtime_identity, sort_keys=True, separators=(',', ':'))}",
        flush=True,
    )
    try:
        server.serve_forever()
    finally:
        state.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
