from __future__ import annotations

import pytest

from gimbalctl.motion.runtime import PlannedMotionRuntime


def test_motion_runtime_public_snapshot_reports_coordinated_path_lifecycle() -> None:
    runtime = PlannedMotionRuntime()
    assert runtime.snapshot(now=0.0)["coordinated_path"] is None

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
    before_path = runtime.snapshot(now=0.0)
    assert before_path["axes"]["1"]["max_velocity_degrees_per_second"] == 30.0
    assert before_path["axes"]["2"]["max_velocity_degrees_per_second"] == 15.0

    accepted = runtime.set_waypoints([{1: 5.0, 2: 10.0}], now=0.1)
    assert accepted["status"] == "accepted"
    assert accepted["path"]["waypoint_count"] == 1
    assert accepted["motion"]["coordinated_path"]["state"] == "running"

    runtime.step(0.01, now=0.11)
    path = runtime.snapshot(now=0.11)["coordinated_path"]
    assert path["state"] == "running"
    assert path["elapsed_seconds"] == pytest.approx(0.01)
    assert path["waypoints"] == [{1: 5.0, 2: 10.0}]
