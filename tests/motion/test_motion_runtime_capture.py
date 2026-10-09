"""Tests for position capture, coordinate conversion, and admission logic."""

from __future__ import annotations

import pytest
from gimbalctl.motion.runtime import PlannedMotionRuntime
from motion.motion_runtime_support import _force_axis_f5_coordinate_out_of_range


def test_capture_uses_axis_specific_scales_and_bounded_relative_limits() -> None:
    runtime = PlannedMotionRuntime()

    pan = runtime.capture_reference(
        1,
        coordinate_counts=100_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=45,
        now=1.0,
    )
    tilt = runtime.capture_reference(
        2,
        coordinate_counts=200_000,
        speed_rpm=0,
        minimum_angle_deg=-180,
        maximum_angle_deg=360,
        now=1.0,
    )

    assert pan["mode"] == "planned_position"
    assert pan["position_range_degrees"] == {"minimum": -30.0, "maximum": 45.0}
    assert pan["gear_reduction_ratio_motor_rev_per_platform_rev"] == 6.0
    assert tilt["position_range_degrees"] == {"minimum": -180.0, "maximum": 360.0}
    assert tilt["gear_reduction_ratio_motor_rev_per_platform_rev"] == 4.0


def test_tilt_without_requested_limits_uses_full_signed_f5_range() -> None:
    runtime = PlannedMotionRuntime()
    captured_counts = 125_000

    tilt = runtime.capture_reference(
        2,
        coordinate_counts=captured_counts,
        speed_rpm=0,
        now=1.0,
    )

    limits = tilt["position_range_degrees"]
    assert limits["minimum"] < -40_000
    assert limits["maximum"] > 40_000
    assert tilt["gear_reduction_ratio_motor_rev_per_platform_rev"] == 4.0
    assert -(1 << 23) < runtime._axes[2].profile.target_coordinate(captured_counts, limits["minimum"]) < (1 << 23)
    assert -(1 << 23) < runtime._axes[2].profile.target_coordinate(captured_counts, limits["maximum"]) < (1 << 23)


def test_capture_rejects_ranges_outside_envelope_or_f5_coordinate() -> None:
    runtime = PlannedMotionRuntime()
    # Pan has no angle envelope any more (same model as Tilt): a full-turn range is accepted.
    runtime.capture_reference(
        1, coordinate_counts=0, speed_rpm=0, minimum_angle_deg=-720, maximum_angle_deg=720, now=1.0
    )

    with pytest.raises(ValueError, match="signed 24-bit F5"):
        runtime.capture_reference(
            2,
            coordinate_counts=(1 << 23) - 100,
            speed_rpm=0,
            minimum_angle_deg=-1,
            maximum_angle_deg=1,
            now=1.0,
        )


def test_profile_coordinate_adapter_preserves_signed_48_bit_encoder_reference() -> None:
    runtime = PlannedMotionRuntime()
    profile = runtime._axes[1].profile
    reference_counts = (1 << 47) - 1

    assert profile.target_coordinate(reference_counts, 0.0) == reference_counts
    assert profile.coordinate_degrees(reference_counts - 1, reference_counts) == pytest.approx(
        -1 / profile.position_counts_per_platform_degree
    )
    assert not profile.coordinate_is_representable(reference_counts)


def test_waypoint_coordinate_admission_preserves_error_and_does_not_start_path(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    runtime = PlannedMotionRuntime()
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-30,
            maximum_angle_deg=30,
            now=0.0,
        )
    generations = {node_id: runtime._axes[node_id].generation for node_id in (1, 2)}
    _force_axis_f5_coordinate_out_of_range(monkeypatch, node_id=1)

    with pytest.raises(
        ValueError,
        match="waypoint for axis 1 exceeds the signed 24-bit F5 coordinate range",
    ):
        runtime.set_waypoints([{1: 5.0, 2: 5.0}], now=0.0)

    assert runtime.snapshot(now=0.0)["coordinated_path"] is None
    assert {node_id: runtime._axes[node_id].generation for node_id in (1, 2)} == generations


def test_latest_wins_coordinate_admission_preserves_error_and_active_path(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    runtime = PlannedMotionRuntime()
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-30,
            maximum_angle_deg=30,
            now=0.0,
        )
    runtime.set_waypoints([{1: 10.0, 2: 10.0}], now=0.0)
    active_path = runtime.snapshot(now=0.0)["coordinated_path"]
    generations = {node_id: runtime._axes[node_id].generation for node_id in (1, 2)}
    _force_axis_f5_coordinate_out_of_range(monkeypatch, node_id=1)

    with pytest.raises(
        ValueError,
        match="latest-wins target for axis 1 exceeds the signed 24-bit F5 coordinate range",
    ):
        runtime.set_waypoints([{1: 15.0, 2: 12.0}], now=0.1)

    assert runtime.snapshot(now=0.1)["coordinated_path"] == active_path
    assert {node_id: runtime._axes[node_id].generation for node_id in (1, 2)} == generations


@pytest.mark.parametrize("coordinated", [False, True])
def test_f5_coordinate_tick_fault_preserves_error_and_generation(
    monkeypatch: pytest.MonkeyPatch,
    coordinated: bool,
) -> None:
    runtime = PlannedMotionRuntime()
    axis_ids = (1, 2) if coordinated else (1,)
    for node_id in axis_ids:
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-30,
            maximum_angle_deg=30,
            now=0.0,
        )
    if coordinated:
        runtime.set_waypoints([{1: 10.0, 2: 10.0}], now=0.0)
    else:
        runtime.set_target(1, 10.0, now=0.0)
    generation = runtime._axes[1].generation
    _force_axis_f5_coordinate_out_of_range(monkeypatch, node_id=1)

    setpoints = runtime.step(0.01, now=0.01)

    assert all(setpoint.node_id != 1 for setpoint in setpoints)
    assert runtime._axes[1].state == "fault"
    assert runtime._axes[1].generation == generation + 1
    assert runtime._axes[1].write_error == "F5 target exceeds the signed 24-bit coordinate range"
