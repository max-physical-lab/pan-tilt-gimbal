from __future__ import annotations

from gimbalctl.motion_runtime import PlannedMotionRuntime
from gimbalctl.position_controller import PositionController


PATH_STATE_NAMES = {
    "_waypoint_planner",
    "_coordinated_path_axes",
    "_coordinated_path_moving_axes",
    "_waypoint_elapsed_seconds",
    "_waypoint_summary",
    "_waypoint_terminal_state",
}


def test_runtime_and_controller_have_single_axis_and_path_state_owners() -> None:
    runtime = PlannedMotionRuntime()
    controller = runtime._position_controller

    assert isinstance(controller, PositionController)
    assert runtime._lock is not getattr(controller, "_lock", None)
    assert runtime._axes is not getattr(controller, "_axes", None)
    assert PATH_STATE_NAMES <= vars(controller).keys()
    assert not PATH_STATE_NAMES & vars(runtime).keys()

    replacement_summary = {"state": "owned-by-controller"}
    runtime._waypoint_summary = replacement_summary
    assert controller._waypoint_summary is replacement_summary
    assert "_waypoint_summary" not in vars(runtime)


def test_motion_entrypoints_update_controller_owned_path_and_shared_axis_states() -> None:
    runtime = PlannedMotionRuntime()
    controller = runtime._position_controller

    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-30.0,
            maximum_angle_deg=30.0,
            now=0.0,
        )

    runtime.set_velocity_cap(1, 30.0)
    assert runtime._axes[1].limits.max_velocity_dps == 30.0

    accepted = runtime.set_waypoints([{1: 5.0, 2: 10.0}], now=0.1)
    assert accepted["status"] == "accepted"
    assert controller._coordinated_path_axes == (1, 2)
    assert runtime._waypoint_planner is controller._waypoint_planner

    runtime.step(0.01, now=0.11)
    assert controller._waypoint_elapsed_seconds == 0.01
    assert runtime.snapshot(now=0.11)["coordinated_path"]["state"] == "running"
