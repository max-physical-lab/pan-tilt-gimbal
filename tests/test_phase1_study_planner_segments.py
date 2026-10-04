from __future__ import annotations

from gimbalctl.operator_motion_path import planner_segment_duration_fractions


def test_study_sample_resolution_uses_actual_planner_segment_time_fractions() -> None:
    snapshot = {
        "axes": {
            str(axis): {
                "max_velocity_degrees_per_second": 100.0 if axis == 1 else 20.0,
                "max_acceleration_degrees_per_second_squared": 100.0,
                "max_jerk_degrees_per_second_cubed": 1000.0,
                "position_range_degrees": {"minimum": -1000.0, "maximum": 1000.0},
            }
            for axis in (1, 2)
        }
    }
    waypoints = [{1: 10, 2: 1}, {1: 10, 2: 31}, {1: 0, 2: 0}]

    fractions = planner_segment_duration_fractions(snapshot, waypoints)

    assert len(fractions) == 3
    assert sum(fractions) == 1.0
    assert fractions[1] > fractions[0] * 2
