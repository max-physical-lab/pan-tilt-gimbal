from __future__ import annotations

from collections.abc import Mapping
from typing import Any

import pytest

from tools.control_runtime import position_control_service as module
from tools.control_runtime.speed_lease_registry import SpeedLeaseRegistry
from gimbalctl.motion.value_types import MotionJob

JOB = MotionJob("job", {"role": "test"})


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
        self.path_result: dict[str, Any] = {"status": "accepted", "path": {"waypoints": []}}

    def set_waypoints(self, waypoints, *, requested_duration_seconds=None, job=None, start_by=None):
        self.events.append("runtime:set_waypoints")
        return dict(self.path_result)

    def retarget_latest_pose(self, pose: Mapping[int, float], *, replaces: str, job: MotionJob | None = None, start_by: float | None = None) -> dict[str, Any]:
        self.events.append("runtime:retarget_latest_pose")
        return {"status": "accepted", "path": {"waypoints": [dict(pose)]}}

    def snapshot(self) -> dict[str, Any]:
        return {"coordinated_path": {"state": "running", "path_id": "a"}, "axes": {}}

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
        "enabled": enabled or {1: True, 2: True},
    }
    lease_registry = SpeedLeaseRegistry((1, 2), lease_seconds=1.5)

    def record_event(name: str, **_kwargs: Any) -> None:
        events.append(f"event:{name}")

    service = module.PositionControlService(
        module.PositionControlServicePorts(
            motion_runtime=runtime,
            motor_command_gate=RecordingLock("motor", events),
            position_setpoint_gate=RecordingLock("position", events),
            power_is_on=lambda: state["power_on"],
            can_enabled_snapshot=lambda: dict(state["enabled"]),
            speed_lease_registry=lease_registry,
            record_event=record_event,
            jobs=None,  # only run_job() writes to it
            request_status_refresh=lambda: events.append("refresh"),
            refresh_settled_feedback=lambda: events.append("refresh_settled"),
            axes=(1, 2),
            set_slot_polling=lambda every: events.append(f"slot_polling:{every}"),
        )
    )
    state["speed_lease_registry"] = lease_registry
    return service, runtime, state, events


def test_waypoint_and_latest_pose_admission_preserve_enable_and_lease_policy() -> None:
    service, _runtime, state, events = make_service(power_on=False)
    assert service.set_planned_waypoints([{1: 10.0, 2: 20.0}], job=JOB)["reason"] == "motor_power_gpio17_is_off"
    state["power_on"] = True
    state["enabled"][2] = False
    assert service.set_planned_waypoints([{1: 10.0, 2: 20.0}], job=JOB)["status"] == "blocked"
    state["enabled"][2] = True
    accepted = service.set_latest_planned_pose([{1: 10.0, 2: 20.0}], replaces="a", job=JOB)
    assert accepted["status"] == "accepted"
    assert accepted["control"]["mode"] == "latest_wins_static_pose"
    assert events[-3:] == ["position:exit", "motor:exit", "refresh"]
    assert [state["speed_lease_registry"].snapshot(axis).generation for axis in (1, 2)] == [1, 1]
    assert all(state["speed_lease_registry"].snapshot(axis).expires_at == 0 for axis in (1, 2))
    with pytest.raises(ValueError, match="exactly one"):
        service.set_latest_planned_pose([{}, {}], replaces="a", job=JOB)


def test_t_ref_path_translation_and_diagnostics(monkeypatch: pytest.MonkeyPatch) -> None:
    service, _runtime, state, events = make_service()

    def blocked(*_args: Any, **_kwargs: Any) -> dict[str, Any]:
        return {"status": "blocked", "reason": "active targets cannot be retimed"}

    monkeypatch.setattr(module, "start_operator_t_ref_path", blocked)
    result = service.set_planned_t_ref_path(
        [{1: 10.0, 2: 20.0}], t_ref_seconds=2.0, update_rate_hz=200, job=JOB
    )
    assert result["error"] == "active_t_ref_target_not_supported"
    assert (result["available_action"], result["replaces"]) == ("retarget_latest", "a")
    assert "did not replace the moving target" in result["message"]

    def accepted(*_args: Any, **_kwargs: Any) -> dict[str, Any]:
        return {"status": "accepted", "path": {"time_scaling": {"t_ref": 2.0}}}

    monkeypatch.setattr(module, "start_operator_t_ref_path", accepted)
    result = service.set_planned_t_ref_path(
        [{1: 10.0, 2: 20.0}], t_ref_seconds=2.0, update_rate_hz=200, job=JOB
    )
    assert result["status"] == "accepted"
    assert events[-3:] == ["position:exit", "motor:exit", "refresh"]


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


def test_t_ref_path_arms_slot_polling_inside_the_setpoint_gate_and_only_for_an_accepted_path(monkeypatch: pytest.MonkeyPatch) -> None:
    service, _runtime, _state, events = make_service()
    results = {"status": "accepted"}

    monkeypatch.setattr(module, "start_operator_t_ref_path", lambda *_a, **_k: {**results, "path": {}})
    path = {"t_ref_seconds": 2.0, "update_rate_hz": 200}
    accepted = service.set_planned_t_ref_path([{1: 10.0, 2: 20.0}], **path, encoder_poll_hz=50, job=JOB)
    assert accepted["encoder_poll_hz"] == 50  # echoed: a client can tell a runtime that took the field from one that ignored it
    assert events[events.index("slot_polling:4") - 1] == "position:enter"  # 200 Hz / 50 Hz = every 4th slot
    assert events[events.index("slot_polling:4") + 1] == "position:exit"

    assert service.set_planned_t_ref_path([{1: 10.0, 2: 20.0}], **path, job=JOB)["encoder_poll_hz"] is None
    assert events.count("slot_polling:None") == 1  # a path without polling clears the previous path's

    events.clear()
    for status in ("blocked", "already_at_target"):
        results["status"] = status
        service.set_planned_t_ref_path([{1: 10.0, 2: 20.0}], **path, encoder_poll_hz=100, job=JOB)
    assert not any(event.startswith("slot_polling") for event in events)  # no trajectory, nothing to poll


def test_t_ref_path_refuses_an_encoder_poll_rate_that_does_not_fit_the_grid_before_any_effect() -> None:
    service, _runtime, _state, events = make_service()
    for bad in (25, 150, 400, True, 100.0):
        with pytest.raises(ValueError, match="encoder_poll_hz"):
            service.set_planned_t_ref_path([{1: 10.0, 2: 20.0}], t_ref_seconds=2.0, update_rate_hz=200, encoder_poll_hz=bad, job=JOB)  # type: ignore[arg-type]
    assert events == []
