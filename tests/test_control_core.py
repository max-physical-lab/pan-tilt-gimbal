from __future__ import annotations

import importlib.util
from http import HTTPStatus
from pathlib import Path
import sys

from gimbalctl.control_rpc import MUTATING_OPERATIONS, RpcReply


CORE_PATH = Path(__file__).parents[1] / "tools" / "gimbal_control_core.py"
SPEC = importlib.util.spec_from_file_location("gimbal_control_core_test", CORE_PATH)
assert SPEC is not None and SPEC.loader is not None
core = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = core
SPEC.loader.exec_module(core)


class FakeState:
    def __init__(self):
        self.calls = []
        self._motor_command_gate = __import__("threading").RLock()
        self.experiment_runtime = self

    def dispatch_motor_command(self, path, node_id, command, *, speed_rpm=None):
        self.calls.append(("dispatch", path, node_id, speed_rpm))
        return HTTPStatus.OK, command()

    def dispatch_motion_command(self, path, node_id, command):
        self.calls.append(("motion_dispatch", path, node_id))
        return HTTPStatus.OK, command()

    def capture_position_reference(self, node_id, **kwargs):
        self.calls.append(("motion_reference", node_id, kwargs))
        return {"status": "ok"}

    def set_planned_position_target(self, node_id, target_degrees):
        self.calls.append(("motion_target", node_id, target_degrees))
        return {"status": "accepted"}

    def stop_planned_position(self, node_id):
        self.calls.append(("motion_stop", node_id))
        return {"status": "stopping"}

    def release_position_reference(self, node_id):
        self.calls.append(("motion_release", node_id))
        return {"status": "ok"}

    def set_speed(self, node_id, speed_rpm, *, request_id=None, client=None):
        self.calls.append(("speed", node_id, speed_rpm, request_id, client))
        return {"status": "ok", "requested_speed_rpm": speed_rpm}

    def renew_speed_lease(self, node_id, speed_rpm, generation):
        self.calls.append(("heartbeat", node_id, speed_rpm, generation))
        return {"status": "renewed"}

    def stop(self, node_id):
        self.calls.append(("stop", node_id))
        return {"status": "stopped"}

    def zero(self, node_id):
        self.calls.append(("zero", node_id))
        return {"status": "ok"}

    def set_can_enable(self, node_id, enabled):
        self.calls.append(("enable", node_id, enabled))
        return {"status": "ok", "enabled": enabled}

    def set_motor_power(self, enabled, *, manual_confirmation=False):
        self.calls.append(("power", enabled, manual_confirmation))
        return {"status": "ok", "enabled": enabled}

    def status_snapshot(self):
        self.calls.append(("status",))
        return {"status": "snapshot"}

    def request_status_refresh(self):
        self.calls.append(("refresh",))

    def events_snapshot(self, limit):
        return {"events": [], "limit": limit}

    def motion_trace_snapshot(self, *, limit, node_id):
        return {"samples": [], "limit": limit, "node_id": node_id}

    def snapshot(self):
        return {"state": "idle"}

    def start(self, seed):
        self.calls.append(("experiment_start", seed))
        return {"status": "started"}

    def cancel(self):
        self.calls.append(("experiment_cancel",))
        return {"status": "cancelled"}


def test_motor_power_operation_does_not_require_an_axis_id() -> None:
    state = FakeState()
    operations = core.ControlOperations(state, {"release_id": "release-1"})

    response = operations("motor.power", {"enabled": True}, "power-req-001")

    assert response == RpcReply(200, {"status": "ok", "enabled": True})
    assert state.calls == [("power", True, False), ("refresh",)]


def test_health_snapshot_exposes_the_control_owner_epoch() -> None:
    state = FakeState()
    operations = core.ControlOperations(state, {"process_instance_id": "a" * 32})

    response = operations("health.snapshot", {}, "health-owner-01")

    assert response.http_status == HTTPStatus.OK
    assert response.body["control_owner_instance_id"] == "a" * 32
    assert state.calls == [("status",)]


def test_speed_uses_existing_experiment_arbitration_and_request_attribution() -> None:
    state = FakeState()
    operations = core.ControlOperations(state, {})

    response = operations(
        "motor.speed",
        {"node_id": 2, "speed_rpm": -90, "client": "127.0.0.1"},
        "speed-req-123",
    )

    assert response.http_status == HTTPStatus.OK
    assert state.calls == [
        ("dispatch", "/api/motor/speed", 2, -90),
        ("speed", 2, -90, "speed-req-123", "127.0.0.1"),
    ]


def test_speed_heartbeat_obeys_experiment_owner_arbitration() -> None:
    state = FakeState()
    operations = core.ControlOperations(state, {})

    response = operations(
        "motor.speed_heartbeat",
        {"node_id": 1, "speed_rpm": 100, "lease_generation": 3},
        "heartbeat-req-001",
    )

    assert response.http_status == HTTPStatus.OK
    assert state.calls == [
        ("dispatch", "/api/motor/speed/heartbeat", 1, None),
        ("heartbeat", 1, 100, 3),
    ]


def test_position_reference_uses_the_mutating_motion_allowlist() -> None:
    state = FakeState()
    operations = core.ControlOperations(state, {})

    response = operations(
        "motion.reference",
        {"node_id": 2, "minimum_angle_deg": -45, "maximum_angle_deg": 90},
        "position-ref-001",
    )

    assert "motion.reference" in MUTATING_OPERATIONS
    assert response.http_status == HTTPStatus.OK
    assert state.calls == [
        ("motion_dispatch", "/api/motion/position/reference", 2),
        ("motion_reference", 2, {"minimum_angle_deg": -45.0, "maximum_angle_deg": 90.0}),
    ]


def test_power_cut_requires_server_side_manual_confirmation() -> None:
    state = FakeState()
    operations = core.ControlOperations(state, {})

    response = operations(
        "motor.power",
        {"enabled": False, core.api.MANUAL_POWER_CUT_CONFIRMATION_FIELD: True},
        "power-req-002",
    )

    assert response.http_status == HTTPStatus.OK
    assert state.calls == [("power", False, True), ("refresh",)]


def test_handoff_uses_read_only_systemd_credential_not_service_writable_marker(tmp_path) -> None:
    credential = tmp_path / "control-owner-handoff"
    required = tmp_path / "control-owner-handoff-required"
    assert core.consume_control_handoff(None, None) is False
    assert core.consume_control_handoff(credential, required) is False

    credential.write_bytes(b"disabled\n")
    credential.chmod(0o400)
    required.write_bytes(b"disabled\n")
    required.chmod(0o400)
    assert core.consume_control_handoff(credential, required) is False

    credential.chmod(0o600)
    credential.write_bytes(core.HANDOFF_TOKEN)
    credential.chmod(0o400)
    required.chmod(0o600)
    required.write_bytes(b"enabled\n")
    required.chmod(0o400)
    assert core.consume_control_handoff(credential, required) is True
    assert credential.exists() is True  # the protected source persists through core restart.

    required.unlink()
    try:
        core.consume_control_handoff(credential, required)
    except RuntimeError as error:
        assert "without an enabled handoff requirement" in str(error)
    else:
        raise AssertionError("handoff token without persistent requirement was accepted")
    required.write_bytes(b"enabled\n")
    required.chmod(0o400)

    credential.chmod(0o600)
    try:
        core.consume_control_handoff(credential, required)
    except RuntimeError as error:
        assert "read-only regular file" in str(error)
    else:
        raise AssertionError("writable handoff credential was accepted")

    credential.write_bytes(b"invalid")
    credential.chmod(0o400)
    try:
        core.consume_control_handoff(credential, required)
    except RuntimeError as error:
        assert "missing or invalid" in str(error)
    else:
        raise AssertionError("invalid handoff credential was accepted")

    credential.unlink()
    target = tmp_path / "credential-target"
    target.write_bytes(core.HANDOFF_TOKEN)
    target.chmod(0o400)
    credential.symlink_to(target)
    try:
        core.consume_control_handoff(credential, required)
    except RuntimeError as error:
        assert "read-only regular file" in str(error)
    else:
        raise AssertionError("symlinked handoff credential was accepted")

    credential.unlink()
    writable_parent = tmp_path / "writable-credentials"
    writable_parent.mkdir()
    writable_parent.chmod(0o777)
    unsafe_credential = writable_parent / "control-owner-handoff"
    unsafe_credential.write_bytes(core.HANDOFF_TOKEN)
    unsafe_credential.chmod(0o400)
    try:
        unsafe_required = writable_parent / "required"
        unsafe_required.write_bytes(b"enabled\n")
        unsafe_required.chmod(0o400)
        core.consume_control_handoff(unsafe_credential, unsafe_required)
    except RuntimeError as error:
        assert "directory must not be group/world writable" in str(error)
    else:
        raise AssertionError("credential in a writable directory was accepted")
