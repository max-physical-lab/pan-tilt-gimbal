"""Shared test helpers and assertion utilities for motion runtime tests."""

from __future__ import annotations

from uuid import uuid4

import pytest
from gimbalctl.can.frames import CanFrame
from gimbalctl.encoder.feedback_models import EncoderSample
from gimbalctl.motion.runtime import PlannedMotionRuntime
from gimbalctl.motion.runtime_model import MotionAxisProfile
from gimbalctl.motion.value_types import MotionJob


def _raw_encoder_sample(
    *,
    sequence: int,
    raw_counts: int,
    received_at: float,
    source: str,
) -> EncoderSample:
    return EncoderSample(
        axis=1,
        node_id=1,
        sequence=sequence,
        raw_counts=raw_counts,
        received_at_utc=received_at,
        received_at_monotonic=received_at,
        source=source,
        request_sequence=None,
        period_seconds=None,
        raw_frame=CanFrame(1, bytes(8)),
    )


def _force_axis_f5_coordinate_out_of_range(
    monkeypatch: pytest.MonkeyPatch,
    node_id: int,
) -> None:
    original = MotionAxisProfile.target_coordinate

    def target_coordinate(
        profile: MotionAxisProfile,
        reference_counts: int,
        position_deg: float,
    ) -> int:
        if profile.node_id == node_id:
            return 1 << 23
        return original(profile, reference_counts, position_deg)

    monkeypatch.setattr(MotionAxisProfile, "target_coordinate", target_coordinate)


def _planned_kinematics(snapshot: dict[str, object]) -> dict[int, tuple[float, ...]]:
    axes = snapshot["axes"]
    assert isinstance(axes, dict)
    fields = (
        "planned_position_degrees",
        "planned_velocity_degrees_per_second",
        "planned_acceleration_degrees_per_second_squared",
        "planned_jerk_degrees_per_second_cubed",
    )
    return {
        node_id: tuple(axes[str(node_id)][field] for field in fields)
        for node_id in (1, 2)
    }


def _assert_retarget_preserves_current_kinematics(
    before: dict[str, object], after: dict[str, object]
) -> None:
    assert _planned_kinematics(after) == _planned_kinematics(before)


def _referenced_runtime() -> PlannedMotionRuntime:
    runtime = PlannedMotionRuntime()
    for node_id in (1, 2):
        runtime.capture_reference(
            node_id,
            coordinate_counts=0,
            speed_rpm=0,
            minimum_angle_deg=-90 if node_id == 1 else None,
            maximum_angle_deg=90 if node_id == 1 else None,
            now=0.0,
        )
    return runtime


def _run_to_endpoint(runtime: PlannedMotionRuntime, *, now: float) -> tuple[dict[int, int], float]:
    """Step until both axes wait for their settle feedback; returns the last commanded coordinates and the time."""

    commanded = {node_id: 0 for node_id in (1, 2)}
    for _ in range(20_000):
        now += runtime.update_period_seconds
        for setpoint in runtime.step(runtime.update_period_seconds, now=now):
            commanded[setpoint.node_id] = setpoint.target_coordinate_counts
        if all(runtime.state_for_axis(node_id) == "settling" for node_id in (1, 2)):
            return commanded, now
    raise AssertionError("the path never reached its endpoint")


def _confirm_settled(runtime: PlannedMotionRuntime, coordinates: dict[int, int], *, now: float) -> float:
    """Feed the still 0x31 readbacks that close a path at ``coordinates``."""

    for _ in range(4):
        now += 0.1
        for node_id, counts in coordinates.items():
            runtime.update_feedback(node_id, coordinate_counts=counts, speed_rpm=0, now=now)
    return now


def _retarget(runtime: PlannedMotionRuntime, destination: dict[int, float], *, now: float) -> dict:
    running = runtime.snapshot(now=now)["coordinated_path"]["path_id"]
    return runtime.retarget_latest_pose(destination, replaces=running, now=now, job=MotionJob(uuid4().hex, {}))
