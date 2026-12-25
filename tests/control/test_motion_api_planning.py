"""Tests for motion planning, trajectory generation, and operator t_ref endpoints."""

from __future__ import annotations

import json
import math
from http import HTTPStatus
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest
from control.motion_api_support import (
    _capture_both_position_references,
    _independent_normalized_curve_length,
    _mutation_headers,
    _planner_from_motion_snapshot,
    _serve_api,
    bare_api,
)
from waiting import LONGER_THAN_A_STOP, join


def test_api_starts_path_under_one_owner_and_clears_both_speed_leases() -> None:
    api = bare_api()
    for node_id in (1, 2):
        api.motion_runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-60,
            maximum_angle_deg=60,
            now=0.0,
        )

    result = api.set_planned_waypoints([{1: 10.0, 2: 20.0}])
    assert result["status"] == "accepted"
    assert [api.speed_lease_registry.snapshot(axis).generation for axis in (1, 2)] == [1, 1]
    assert all(api.speed_lease_registry.snapshot(axis).expires_at == 0 for axis in (1, 2))
    assert api.motion_runtime.has_active_motion()


def test_api_refuses_new_waypoint_path_while_another_experiment_owns_can() -> None:
    api = bare_api()
    api._experiment_session_id = "active-session"
    result = api.set_planned_waypoints([{1: 10.0, 2: 20.0}])
    assert result == {"status": "blocked", "reason": "a CAN experiment owns the control channel"}
    assert not api.motion_runtime.has_active_motion()


def test_api_selects_update_rate_without_changing_f6_speed_path() -> None:
    api = bare_api()
    result = api.set_planned_position_update_rate(200)
    assert result["status"] == "ok"
    assert result["requested_update_rate_hz"] == 200
    assert result["applies_to"] == "planned-position F5 update loop only"


def test_operator_t_ref_path_is_one_coupled_request_and_reports_scale_diagnostics() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    waypoints = [{1: 10.0, 2: 20.0}]
    shape_planner = _planner_from_motion_snapshot(api.motion_runtime.snapshot(), waypoints)
    expected_length = _independent_normalized_curve_length(shape_planner)
    expected_duration = 0.2 * expected_length / math.pi
    original_set_waypoints = api.motion_runtime.set_waypoints
    calls: list[tuple[list[dict[int, float]], float | None]] = []

    def record_set_waypoints(destinations, *, requested_duration_seconds=None, now=None, start_by=None):
        calls.append((destinations, requested_duration_seconds))
        return original_set_waypoints(
            destinations,
            requested_duration_seconds=requested_duration_seconds,
            now=now,
            start_by=start_by,
        )

    api.motion_runtime.set_waypoints = record_set_waypoints
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "start",
                    "wait_seconds": 2,
                    "waypoints": [{"pan_degrees": 10, "tilt_degrees": 20}],
                    "t_ref_seconds": 0.2,
                    "update_rate_hz": 500,
                    "encoder_poll_hz": 100,
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
            result = json.load(response)
            assert response.status == 200

        assert len(calls) == 1
        assert calls[0][0] == [{1: 10.0, 2: 20.0}]
        assert calls[0][1] == pytest.approx(expected_duration)
        assert result["path"]["duration_seconds"] == pytest.approx(expected_duration)
        assert result["encoder_poll_hz"] == 100
        elapsed = 0.0
        for progress in (0.13, 0.37, 0.64, 0.91):
            next_elapsed = expected_duration * progress
            api.motion_runtime.step(next_elapsed - elapsed, now=next_elapsed)
            actual_snapshot = api.motion_runtime.snapshot(now=next_elapsed)
            actual_axes = actual_snapshot["axes"]
            expected_sample = shape_planner.sample_normalized(progress)
            for axis in (1, 2):
                assert actual_axes[str(axis)]["planned_position_degrees"] == pytest.approx(
                    expected_sample[axis][0]
                )
            elapsed = next_elapsed
        assert api.motion_runtime.snapshot()["requested_update_rate_hz"] == 500
        assert [api.speed_lease_registry.snapshot(axis).generation for axis in (1, 2)] == [1, 1]
        assert api.motion_runtime.has_active_motion()
        assert result["path"]["state"] == "running"
        assert result["path"]["time_scaling"]["requested_duration_seconds"] == pytest.approx(
            expected_duration
        )
        assert result["path"]["time_scaling"]["planner_minimum_duration_seconds_from_configured_limits"] == pytest.approx(
            result["path"]["minimum_duration_seconds_from_configured_limits"]
        )
        assert result["path"]["time_scaling"]["requested_duration_below_planner_minimum"] is True

        with urlopen(f"{base_url}/api/motion/position/path/status", timeout=LONGER_THAN_A_STOP) as response:
            status = json.load(response)
        assert status["capabilities"]["t_ref_path_scaling"] is True
        assert status["capabilities"]["latest_pose_retarget"] is True
        assert status["capabilities"]["t_ref_active_retargeting"] is False
        assert status["path"]["time_scaling"]["metric"] == "normalized_coordinated_planner_curve_length_radians"
        assert status["path"]["time_scaling"]["path_length_radians"] == pytest.approx(
            expected_length, rel=1e-8
        )
        assert status["path"]["time_scaling"]["duration_is_requested_scale_not_an_achieved_or_safe_time"] is True
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_operator_active_t_ref_start_returns_409_with_latest_action_contract() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    server, thread, base_url = _serve_api(api)
    try:
        first_request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "start",
                    "wait_seconds": 2,
                    "waypoints": [{"pan_degrees": 15, "tilt_degrees": 20}],
                    "t_ref_seconds": 1.0,
                    "update_rate_hz": 200,
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(first_request, timeout=LONGER_THAN_A_STOP) as response:
            assert response.status == 200
        assert api.motion_runtime.has_active_motion()

        replacement_request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "start",
                    "wait_seconds": 2,
                    "waypoints": [{"pan_degrees": -15, "tilt_degrees": 5}],
                    "t_ref_seconds": 1.0,
                    "update_rate_hz": 200,
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(replacement_request, timeout=LONGER_THAN_A_STOP)
        payload = json.loads(error.value.read())
        assert error.value.code == 409
        assert payload["error"] == "active_t_ref_target_not_supported"
        assert payload["available_action"] == "retarget_latest"
        assert "did not replace the moving target" in payload["message"]
        assert api.motion_runtime.snapshot()["axes"]["1"]["target_degrees"] == pytest.approx(15)
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_operator_latest_pose_action_replaces_active_coupled_target_without_t_ref() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    initial = api.set_planned_waypoints([{1: 15.0, 2: 20.0}])
    assert initial["status"] == "accepted"
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "retarget_latest",
                    "wait_seconds": 2,
                    "waypoints": [{"pan_degrees": -15, "tilt_degrees": 5}],
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
            payload = json.load(response)
            assert response.status == 200
        assert payload["status"] == "accepted"
        assert payload["path"]["supersedes_active_path"] is True
        assert payload["control"] == {
            "mode": "latest_wins_static_pose",
            "time_policy": "shortest_feasible_under_configured_velocity_acceleration_and_jerk_limits",
            "t_ref_applied": False,
            "requested_duration_applied": False,
        }
        assert payload["path"]["waypoints"] == [{"1": -15.0, "2": 5.0}]
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_operator_latest_pose_action_rejects_t_ref_instead_of_ignoring_it() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "retarget_latest",
                    "wait_seconds": 2,
                    "waypoints": [{"pan_degrees": 10, "tilt_degrees": 20}],
                    "t_ref_seconds": 0.5,
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=LONGER_THAN_A_STOP)
        payload = json.loads(error.value.read())
        assert error.value.code == 400
        assert "does not apply t_ref_seconds" in payload["message"]
        assert not api.motion_runtime.has_active_motion()
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_operator_path_cancel_rejects_additional_fields_without_cancelling() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    started = api.set_planned_t_ref_path(
        [{1: 10.0, 2: 15.0}],
        t_ref_seconds=2.0,
        update_rate_hz=200,
    )
    assert started["status"] == "accepted"
    active_path = api.motion_runtime.snapshot()["coordinated_path"]
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps({"action": "cancel", "t_ref_seconds": 1.0}).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=LONGER_THAN_A_STOP)
        payload = json.loads(error.value.read())
        assert error.value.code == HTTPStatus.BAD_REQUEST
        assert "cancel accepts only the action field" in payload["message"]
        assert api.motion_runtime.snapshot()["coordinated_path"] == active_path
        assert api.motion_runtime.has_active_motion()
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({}, "t_ref_seconds"),
        ({"t_ref_seconds": 0}, "t_ref_seconds"),
        ({"t_ref_seconds": True}, "t_ref_seconds"),
        ({"t_ref_seconds": 1, "update_rate_hz": 501}, "update_rate_hz"),
        ({"t_ref_seconds": 1, "update_rate_hz": True}, "update_rate_hz"),
        ({"t_ref_seconds": 1, "encoder_poll_hz": 150}, "encoder_poll_hz"),
        (
            {
                "t_ref_seconds": 1,
                "update_rate_hz": 500,
                "requested_duration_seconds": 1,
            },
            "research-only",
        ),
    ],
)
def test_operator_path_endpoint_rejects_invalid_scale_rate_and_research_duration(
    overrides: dict[str, object],
    message: str,
) -> None:
    api = bare_api()
    _capture_both_position_references(api)
    server, thread, base_url = _serve_api(api)
    try:
        payload = {
            "action": "start",
            "wait_seconds": 2,
            "waypoints": [{"pan_degrees": 5, "tilt_degrees": 5}],
            "update_rate_hz": 500,
            **overrides,
        }
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(payload).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=LONGER_THAN_A_STOP)
        assert error.value.code == 400
        assert message in json.loads(error.value.read())["message"]
        assert not api.motion_runtime.has_active_motion()
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_operator_path_is_blocked_during_experiment_without_moving_axes() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api._experiment_session_id = "research-session"
    server, thread, base_url = _serve_api(api)
    try:
        request = Request(
            f"{base_url}/api/motion/position/path",
            data=json.dumps(
                {
                    "action": "start",
                    "wait_seconds": 2,
                    "waypoints": [{"pan_degrees": 5, "tilt_degrees": 5}],
                    "t_ref_seconds": 1,
                    "update_rate_hz": 500,
                }
            ).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as error:
            urlopen(request, timeout=LONGER_THAN_A_STOP)
        assert error.value.code == 409
        assert "experiment owns" in json.loads(error.value.read())["message"]
        assert not api.motion_runtime.has_active_motion()
        assert api.speed_claims == []
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_operator_t_ref_path_handles_no_motion_without_zero_duration_planner() -> None:
    api = bare_api()
    _capture_both_position_references(api)

    result = api.set_planned_t_ref_path(
        [{1: 0.0, 2: 0.0}],
        t_ref_seconds=1.0,
        update_rate_hz=200,
    )

    assert result["status"] == "already_at_target"
    assert result["path"]["duration_seconds"] == 0.0
    assert result["path"]["time_scaling"]["path_length_radians"] == 0.0
    assert not api.motion_runtime.has_active_motion()
    assert api.motion_runtime.snapshot()["requested_update_rate_hz"] == 200
    assert api.speed_claims == []

    server, thread, base_url = _serve_api(api)
    try:
        with urlopen(f"{base_url}/api/motion/position/path/status", timeout=LONGER_THAN_A_STOP) as response:
            status = json.load(response)
        assert status["capabilities"]["t_ref_path_scaling"] is True
        assert status["path"]["state"] == "already_at_target"
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_operator_t_ref_path_rejects_zero_sphere_length_motor_motion_without_fallback() -> None:
    api = bare_api()

    class PoleRuntime:
        def __init__(self) -> None:
            self.waypoint_calls = 0

        @staticmethod
        def snapshot() -> dict[str, object]:
            return {
                "requested_update_rate_hz": 100,
                "axes": {
                    "1": {
                        "reference_captured": True,
                        "state": "ready",
                        "position_range_degrees": {"minimum": -1000, "maximum": 1000},
                        "max_velocity_degrees_per_second": 15.0,
                        "max_acceleration_degrees_per_second_squared": 20.0,
                        "max_jerk_degrees_per_second_cubed": 80.0,
                    },
                    "2": {
                        "reference_captured": True,
                        "state": "settled",
                        "planned_position_degrees": 90.0,
                        "feedback_age_seconds": 0.1,
                        "position_range_degrees": {"minimum": -360, "maximum": 360},
                        "max_velocity_degrees_per_second": 15.0,
                        "max_acceleration_degrees_per_second_squared": 20.0,
                        "max_jerk_degrees_per_second_cubed": 80.0,
                    },
                },
            }

        def set_update_rate(self, rate: int) -> dict[str, int]:
            return {"requested_update_rate_hz": rate}

        def set_waypoints(self, *args, **kwargs) -> None:
            self.waypoint_calls += 1
            raise AssertionError("degenerate spherical paths must never reach the planner")

    runtime = PoleRuntime()
    api.motion_runtime = runtime
    api.position_control_service = api._build_position_control_service()

    result = api.set_planned_t_ref_path(
        [{1: 360.0, 2: 90.0}],
        t_ref_seconds=1.0,
        update_rate_hz=500,
    )

    assert result["status"] == "blocked"
    assert result["reason"] == "unit_sphere_metric_cannot_parameterize_zero_length_planner_curve"
    assert result["time_scaling"]["path_length_radians"] == 0.0
    assert runtime.waypoint_calls == 0


def test_operator_t_ref_duration_preserves_tilt_winding() -> None:
    api = bare_api()
    _capture_both_position_references(api)

    result = api.set_planned_t_ref_path(
        [{1: 0.0, 2: 360.0}],
        t_ref_seconds=0.5,
        update_rate_hz=500,
    )

    assert result["status"] == "accepted"
    scaling = result["path"]["time_scaling"]
    assert scaling["path_length_radians"] == pytest.approx(2.0 * math.pi)
    assert scaling["requested_duration_seconds"] == pytest.approx(1.0)
    assert result["path"]["waypoints"] == [{1: 0.0, 2: 360.0}]


def test_operator_t_ref_uses_fresh_settled_software_pose_as_path_origin() -> None:
    api = bare_api()

    class SettledRuntime:
        calls: list[tuple[list[dict[int, float]], float | None]] = []

        @staticmethod
        def snapshot() -> dict[str, object]:
            return {
                "requested_update_rate_hz": 100,
                "axes": {
                    "1": {
                        "reference_captured": True,
                        "state": "settled",
                        "planned_position_degrees": 40.0,
                        "feedback_age_seconds": 0.1,
                        "position_range_degrees": {"minimum": -360, "maximum": 360},
                        "max_velocity_degrees_per_second": 15.0,
                        "max_acceleration_degrees_per_second_squared": 20.0,
                        "max_jerk_degrees_per_second_cubed": 80.0,
                    },
                    "2": {
                        "reference_captured": True,
                        "state": "settled",
                        "planned_position_degrees": 30.0,
                        "feedback_age_seconds": 0.2,
                        "position_range_degrees": {"minimum": -360, "maximum": 360},
                        "max_velocity_degrees_per_second": 15.0,
                        "max_acceleration_degrees_per_second_squared": 20.0,
                        "max_jerk_degrees_per_second_cubed": 80.0,
                    },
                },
            }

        @staticmethod
        def take_path_ends() -> list[object]:
            return []

        @staticmethod
        def set_update_rate(rate: int) -> dict[str, int]:
            return {"requested_update_rate_hz": rate}

        def set_waypoints(
            self,
            destinations: list[dict[int, float]],
            *,
            requested_duration_seconds: float,
            start_by: float | None = None,
        ) -> dict[str, object]:
            self.calls.append((destinations, requested_duration_seconds))
            return {
                "status": "accepted",
                "path": {"minimum_duration_seconds_from_configured_limits": 3.0},
                "motion": {},
            }

    runtime = SettledRuntime()
    api.motion_runtime = runtime
    api.position_control_service = api._build_position_control_service()

    result = api.set_planned_t_ref_path(
        [{1: 50.0, 2: 40.0}],
        t_ref_seconds=2.0,
        update_rate_hz=500,
    )

    expected_length = _independent_normalized_curve_length(
        _planner_from_motion_snapshot(
            runtime.snapshot(), [{1: 50.0, 2: 40.0}]
        )
    )
    assert len(runtime.calls) == 1
    assert runtime.calls[0][0] == [{1: 50.0, 2: 40.0}]
    assert runtime.calls[0][1] == pytest.approx(2.0 * expected_length / math.pi)
    assert result["path"]["time_scaling"]["requested_duration_below_planner_minimum"] is True


def test_operator_t_ref_path_rejects_stale_settled_encoder_feedback() -> None:
    api = bare_api()

    class StaleRuntime:
        update_rate_calls = 0
        waypoint_calls = 0

        @staticmethod
        def snapshot() -> dict[str, object]:
            return {
                "requested_update_rate_hz": 100,
                "axes": {
                    "1": {
                        "reference_captured": True,
                        "state": "settled",
                        "planned_position_degrees": 10.0,
                        "feedback_age_seconds": 2.0,
                    },
                    "2": {"reference_captured": True, "state": "ready"},
                },
            }

        def set_update_rate(self, rate: int) -> dict[str, int]:
            self.update_rate_calls += 1
            return {"requested_update_rate_hz": rate}

        def set_waypoints(self, *args, **kwargs) -> None:
            self.waypoint_calls += 1
            raise AssertionError("stale feedback must block before path planning")

    runtime = StaleRuntime()
    api.motion_runtime = runtime
    api._refresh_settled_axis_feedback = lambda: None  # the fresh read failed or is unavailable
    api.position_control_service = api._build_position_control_service()

    result = api.set_planned_t_ref_path(
        [{1: 11.0, 2: 1.0}],
        t_ref_seconds=1.0,
        update_rate_hz=500,
    )

    assert result["status"] == "blocked"
    assert "encoder feedback is stale" in result["reason"]
    assert runtime.update_rate_calls == 0
    assert runtime.waypoint_calls == 0


def test_operator_t_ref_adapter_explicitly_rejects_retiming_an_active_target() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    started = api.set_planned_t_ref_path(
        [{1: 20.0, 2: 15.0}],
        t_ref_seconds=2.0,
        update_rate_hz=500,
    )
    assert started["status"] == "accepted"
    api.motion_runtime.step(0.01, now=0.01)
    active_path = api.motion_runtime.snapshot(now=0.01)["coordinated_path"]

    blocked = api.set_planned_t_ref_path(
        [{1: -10.0, 2: 5.0}],
        t_ref_seconds=1.0,
        update_rate_hz=200,
    )

    assert blocked["status"] == "blocked"
    assert "active targets cannot be retimed" in blocked["reason"]
    assert api.motion_runtime.snapshot(now=0.01)["coordinated_path"] == active_path
    assert api.motion_runtime.snapshot()["requested_update_rate_hz"] == 500
