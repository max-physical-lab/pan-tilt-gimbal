"""What the event file says about planned paths and position references, on simulated drives."""

from __future__ import annotations

from http import HTTPStatus
from typing import Any

from control.motion_api_support import _capture_both_position_references, bare_api
from gimbal_control_api import ApiState


def _recording_api() -> tuple[ApiState, list[dict[str, Any]]]:
    api = bare_api()
    events: list[dict[str, Any]] = []
    api._record_event = lambda event, **fields: events.append({"event": event, **fields})
    api.position_control_service = api._build_position_control_service()
    _capture_both_position_references(api)
    return api, events


def _release(api: ApiState, node_id: int) -> tuple[HTTPStatus, dict[str, Any]]:
    return api.dispatch_motion_command(
        "/api/motion/position/release", node_id, lambda: api.release_position_reference(node_id)
    )


def test_a_refused_release_is_recorded_as_refused_and_a_real_one_as_released() -> None:
    api, events = _recording_api()
    api.set_planned_waypoints([{1: 10.0, 2: 5.0}])
    events.clear()

    status, _ = _release(api, 1)
    assert status == HTTPStatus.CONFLICT and api.motion_runtime.has_reference(1)
    (refused,) = events
    assert (refused["event"], refused["reason"]) == ("planned_position_release_refused", "axis_not_settled")
    assert (refused["details"]["node_id"], refused["details"]["released"], refused["details"]["state"]) == (1, False, "moving")

    api.motion_runtime.deactivate_all()
    _capture_both_position_references(api)
    events.clear()
    status, _ = _release(api, 1)
    assert status == HTTPStatus.OK and not api.motion_runtime.has_reference(1)
    (released,) = events
    assert (released["event"], released["reason"]) == ("planned_position_reference_released", "returned_axis_to_speed_control_mode")
    assert released["details"]["released"] is True
