from __future__ import annotations

from collections.abc import Mapping
from typing import Any

import pytest

from tools.control_runtime import position_control_service as module
from tools.control_runtime.speed_lease_registry import SpeedLeaseRegistry


class RecordingLock:
    def __init__(self, name: str, events: list[str]) -> None:
        self.name = name
        self.events = events

    def __enter__(self) -> RecordingLock:
        self.events.append(f"{self.name}:enter")
        return self

    def __exit__(self, *_args: object) -> None:
        self.events.append(f"{self.name}:exit")


class FakeMotionRuntime:
    def __init__(self, events: list[str]) -> None:
        self.events = events
        self.target_result: dict[str, Any] = {"status": "ready", "target_degrees": 10.0}
        self.path_result: dict[str, Any] = {"status": "accepted", "path": {"waypoints": []}}

    def set_target(self, node_id: int, target_degrees: float, *, start_by: float | None = None) -> dict[str, Any]:
        self.events.append(f"runtime:set_target:{node_id}:{target_degrees}")
        return dict(self.target_result)

    def set_waypoints(self, waypoints, *, requested_duration_seconds=None, allow_retarget=True, requested_by=None, start_by=None):
        self.events.append("runtime:set_waypoints")
        return dict(self.path_result)

    def retarget_latest_pose(self, pose: Mapping[int, float], *, requested_by: str | None = None, start_by: float | None = None) -> dict[str, Any]:
        self.events.append("runtime:retarget_latest_pose")
        return {"status": "accepted", "path": {"waypoints": [dict(pose)]}}

    def snapshot(self) -> dict[str, Any]:
        return {"coordinated_path": {"state": "idle"}, "axes": {}}

    def set_update_rate(self, update_rate_hz: int) -> dict[str, Any]:
        return {"requested_update_rate_hz": update_rate_hz}

    def request_stop(self, node_id: int, *, requested_by: str | None = None) -> dict[str, Any]:
        self.events.append(f"runtime:stop:{node_id}")
        return {"node_id": node_id, "state": "stopping"}

    def release_reference(self, node_id: int, *, requested_by: str | None = None) -> dict[str, Any]:
        self.events.append(f"runtime:release:{node_id}")
        return {"node_id": node_id, "state": "speed_control"}


def make_service(*, power_on: bool = True, enabled: dict[int, bool | None] | None = None):
    events: list[str] = []
    runtime = FakeMotionRuntime(events)
    state: dict[str, Any] = {
        "power_on": power_on,
        "power_off": False,
        "enabled": enabled or {1: True, 2: True},
        "experiment": (None, None),
        "diagnostics": None,
    }
    lease_registry = SpeedLeaseRegistry((1, 2), lease_seconds=1.5)

    def record_event(name: str, **_kwargs: Any) -> None:
        events.append(f"event:{name}")

    service = module.PositionControlService(
        module.PositionControlServicePorts(
            motion_runtime=runtime,
            motor_command_gate=RecordingLock("motor", events),
            position_setpoint_gate=RecordingLock("position", events),
            experiment_gate=RecordingLock("experiment", events),
            power_is_on=lambda: state["power_on"],
            power_off_in_progress=lambda: state["power_off"],
            can_enabled_snapshot=lambda: dict(state["enabled"]),
            experiment_owner=lambda: state["experiment"],
            speed_lease_registry=lease_registry,
            record_event=record_event,
            record_path_ends=lambda: events.append("path_ends"),
            request_status_refresh=lambda: events.append("refresh"),
            get_t_ref_diagnostics=lambda: state["diagnostics"],
            set_t_ref_diagnostics=lambda value: state.__setitem__("diagnostics", value),
            refresh_settled_feedback=lambda: events.append("refresh_settled"),
            axes=(1, 2),
            set_slot_polling=lambda every: events.append(f"slot_polling:{every}"),
        )
    )
    state["speed_lease_registry"] = lease_registry
    return service, runtime, state, events


def test_single_axis_target_admission_blocks_without_effects_then_records_success() -> None:
    service, runtime, state, events = make_service(power_on=False)
    blocked = service.set_planned_position_target(1, 12.0)
    assert blocked == {
        "status": "blocked",
        "node_id": 1,
        "reason": "motor_power_gpio17_is_off",
    }
    assert not any(item.startswith("runtime:") or item.startswith("event:") for item in events)

    state["power_on"] = True
    state["power_off"] = True
    assert service.set_planned_position_target(1, 12.0) == {
        "status": "blocked",
        "node_id": 1,
        "reason": "motor_power_off_transition_in_progress",
    }
    state["power_off"] = False
    state["enabled"][1] = None
    assert service.set_planned_position_target(1, 12.0)["status"] == "blocked"
    state["enabled"][1] = True
    accepted = service.set_planned_position_target(1, 12.0)
    assert accepted == {"status": "accepted", "motion": runtime.target_result}
    assert events[-4:] == [
        "runtime:set_target:1:12.0",
        "position:exit",
        "event:planned_position_target_accepted",
        "motor:exit",
    ]


def test_waypoint_and_latest_pose_admission_preserve_experiment_and_lease_policy() -> None:
    service, _runtime, state, events = make_service()
    state["experiment"] = ("session", "sine_sweep")
    assert service.set_planned_waypoints([{1: 10.0, 2: 20.0}]) == {
        "status": "blocked",
        "reason": "a CAN experiment owns the control channel",
    }
    state["experiment"] = (None, None)
    state["enabled"][2] = False
    assert service.set_planned_waypoints([{1: 10.0, 2: 20.0}])["status"] == "blocked"
    state["enabled"][2] = True
    accepted = service.set_latest_planned_pose([{1: 10.0, 2: 20.0}])
    assert accepted["status"] == "accepted"
    assert accepted["control"]["mode"] == "latest_wins_static_pose"
    # The start row is written under the motor gate, so a waiting power-off cannot write the path's end row first.
    assert events[-4:] == ["path_ends", "event:planned_waypoint_path_accepted", "motor:exit", "refresh"]
    assert [state["speed_lease_registry"].snapshot(axis).generation for axis in (1, 2)] == [1, 1]
    assert all(state["speed_lease_registry"].snapshot(axis).expires_at == 0 for axis in (1, 2))
    with pytest.raises(ValueError, match="exactly one"):
        service.set_latest_planned_pose([{}, {}])


def test_t_ref_path_translation_and_diagnostics(monkeypatch: pytest.MonkeyPatch) -> None:
    service, _runtime, state, events = make_service()

    def blocked(*_args: Any, **_kwargs: Any) -> dict[str, Any]:
        return {"status": "blocked", "reason": "active targets cannot be retimed"}

    monkeypatch.setattr(module, "start_operator_t_ref_path", blocked)
    result = service.set_planned_t_ref_path(
        [{1: 10.0, 2: 20.0}], t_ref_seconds=2.0, update_rate_hz=200
    )
    assert result["error"] == "active_t_ref_target_not_supported"
    assert result["available_action"] == "retarget_latest"
    assert "did not replace the moving target" in result["message"]
    assert state["diagnostics"] is None

    def accepted(*_args: Any, **_kwargs: Any) -> dict[str, Any]:
        return {"status": "accepted", "path": {"time_scaling": {"t_ref": 2.0}}}

    monkeypatch.setattr(module, "start_operator_t_ref_path", accepted)
    result = service.set_planned_t_ref_path(
        [{1: 10.0, 2: 20.0}], t_ref_seconds=2.0, update_rate_hz=200
    )
    assert result["status"] == "accepted"
    assert state["diagnostics"] == result["path"]
    # The start row is written under the motor gate, so a waiting power-off cannot write the path's end row first.
    assert events[-4:] == ["path_ends", "event:planned_waypoint_path_accepted", "motor:exit", "refresh"]


def test_stop_and_reference_release_use_position_gate_and_journal_after_mutation() -> None:
    service, _runtime, _state, events = make_service()
    assert service.stop_planned_position(1) == {
        "status": "stopping",
        "motion": {"node_id": 1, "state": "stopping"},
    }
    assert events[-4:] == [
        "position:enter",
        "runtime:stop:1",
        "position:exit",
        "event:planned_position_stop_requested",
    ]
    assert service.release_position_reference(2) == {
        "status": "ok",
        "motion": {"node_id": 2, "state": "speed_control"},
    }
    assert events[-4:] == [
        "position:enter",
        "runtime:release:2",
        "position:exit",
        "event:planned_position_reference_released",
    ]


def test_update_rate_validation_returns_existing_blocked_contract() -> None:
    service, runtime, _state, events = make_service()

    def reject(_update_rate_hz: int) -> dict[str, Any]:
        raise ValueError("update rate must be supported")

    runtime.set_update_rate = reject  # type: ignore[method-assign]
    assert service.set_planned_position_update_rate(1) == {
        "status": "blocked",
        "reason": "update rate must be supported",
    }
    assert "event:planned_position_update_rate_changed" not in events
    assert "refresh" not in events


def test_path_status_preserves_t_ref_diagnostics_and_already_at_target_shape() -> None:
    service, _runtime, state, _events = make_service()
    state["diagnostics"] = {
        "state": "already_at_target",
        "time_scaling": {"requested_t_ref_seconds": 2.5},
    }
    snapshot = service.motion_path_status_snapshot()
    assert snapshot == {
        "status": "ok",
        "capabilities": {
            "t_ref_path_scaling": True,
            "latest_pose_retarget": True,
            "t_ref_active_retargeting": False,
        },
        "path": state["diagnostics"],
        "motion": {"coordinated_path": {"state": "idle"}, "axes": {}},
    }


def test_t_ref_path_arms_slot_polling_inside_the_setpoint_gate_and_only_for_an_accepted_path(monkeypatch: pytest.MonkeyPatch) -> None:
    service, _runtime, _state, events = make_service()
    results = {"status": "accepted"}

    monkeypatch.setattr(module, "start_operator_t_ref_path", lambda *_a, **_k: {**results, "path": {}})
    path = {"t_ref_seconds": 2.0, "update_rate_hz": 200}
    accepted = service.set_planned_t_ref_path([{1: 10.0, 2: 20.0}], **path, encoder_poll_hz=50)
    assert accepted["encoder_poll_hz"] == 50  # echoed: a client can tell a runtime that took the field from one that ignored it
    assert events[events.index("slot_polling:4") - 1] == "position:enter"  # 200 Hz / 50 Hz = every 4th slot
    assert events[events.index("slot_polling:4") + 1] == "position:exit"

    assert service.set_planned_t_ref_path([{1: 10.0, 2: 20.0}], **path)["encoder_poll_hz"] is None
    assert events.count("slot_polling:None") == 1  # a path without polling clears the previous path's

    events.clear()
    for status in ("blocked", "already_at_target"):
        results["status"] = status
        service.set_planned_t_ref_path([{1: 10.0, 2: 20.0}], **path, encoder_poll_hz=100)
    assert not any(event.startswith("slot_polling") for event in events)  # no trajectory, nothing to poll


def test_t_ref_path_refuses_an_encoder_poll_rate_that_does_not_fit_the_grid_before_any_effect() -> None:
    service, _runtime, _state, events = make_service()
    for bad in (25, 150, 400, True, 100.0):
        with pytest.raises(ValueError, match="encoder_poll_hz"):
            service.set_planned_t_ref_path([{1: 10.0, 2: 20.0}], t_ref_seconds=2.0, update_rate_hz=200, encoder_poll_hz=bad)  # type: ignore[arg-type]
    assert events == []
