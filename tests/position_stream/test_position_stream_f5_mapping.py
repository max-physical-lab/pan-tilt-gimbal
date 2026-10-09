from __future__ import annotations

from dataclasses import replace

import pytest

from gimbalctl.motion.axis_profiles import MotionAxisProfile
from gimbalctl.motion.value_types import AxisLimits
from gimbalctl.position_stream.coordinator import (
    PositionStreamCoordinator,
    PositionStreamDecisionKind,
)
from gimbalctl.position_stream.f5_mapping import (
    PositionStreamAxisSnapshot,
    PositionStreamF5MappingError,
    PositionStreamF5MappingFailure,
    map_position_stream_decision_to_f5,
)
from gimbalctl.position_stream.intent import PositionStreamIntent, PositionStreamQuality


def make_profile(axis: int, *, minimum: float | None = -90.0, maximum: float | None = 90.0):
    return MotionAxisProfile(
        node_id=axis,
        name="Pan" if axis == 1 else "Tilt",
        gear_reduction_ratio=6.0 if axis == 1 else 4.0,
        limits=AxisLimits(
            max_velocity_dps=15.0,
            max_acceleration_dps2=20.0,
            max_jerk_dps3=80.0,
            minimum_angle_deg=minimum,
            maximum_angle_deg=maximum,
        ),
    )


def snapshots(
    *,
    pan_reference_id: str = "home",
    pan_reference_epoch: int = 3,
    pan_reference_counts: int = 0,
    tilt_reference_id: str = "home",
    tilt_reference_epoch: int = 3,
    tilt_reference_counts: int = 0,
    pan_profile: MotionAxisProfile | None = None,
    tilt_profile: MotionAxisProfile | None = None,
) -> tuple[PositionStreamAxisSnapshot, PositionStreamAxisSnapshot]:
    return (
        PositionStreamAxisSnapshot(
            axis_id=1,
            reference_id=pan_reference_id,
            reference_epoch=pan_reference_epoch,
            reference_coordinate_counts=pan_reference_counts,
            profile=pan_profile or make_profile(1),
        ),
        PositionStreamAxisSnapshot(
            axis_id=2,
            reference_id=tilt_reference_id,
            reference_epoch=tilt_reference_epoch,
            reference_coordinate_counts=tilt_reference_counts,
            profile=tilt_profile or make_profile(2),
        ),
    )


def active_decision(
    *, pan: float = 12.5, tilt: float = -7.25, quality: PositionStreamQuality = PositionStreamQuality.VALID
):
    coordinator = PositionStreamCoordinator(
        source_priorities={"manual": 10},
        reference_id="home",
        reference_epoch=3,
        filter_time_constant_seconds=0.2,
    )
    intent = PositionStreamIntent(
        pan_angle_deg=pan,
        tilt_angle_deg=tilt,
        reference_id="home",
        reference_epoch=3,
        source_id="manual",
        sequence=4,
        sampled_at_monotonic_seconds=10.0,
        ttl_seconds=0.5,
        quality_status=quality,
    )
    coordinator.submit(intent, now_monotonic_seconds=10.0)
    decision = coordinator.evaluate(now_monotonic_seconds=10.1)
    assert decision.kind is PositionStreamDecisionKind.ACTIVE
    return decision


def map_decision(decision, pan_snapshot=None, tilt_snapshot=None, *, now: float = 10.1):
    pan, tilt = snapshots() if pan_snapshot is None or tilt_snapshot is None else (pan_snapshot, tilt_snapshot)
    return map_position_stream_decision_to_f5(
        decision,
        pan=pan,
        tilt=tilt,
        now_monotonic_seconds=now,
    )


def test_active_dual_axis_decision_maps_atomically_and_preserves_degraded_quality() -> None:
    decision = active_decision(quality=PositionStreamQuality.DEGRADED)
    pan, tilt = snapshots(pan_reference_counts=100_000, tilt_reference_counts=-200_000)

    targets = map_decision(decision, pan, tilt)

    assert targets.pan_coordinate_counts == pan.profile.target_coordinate(100_000, 12.5)
    assert targets.tilt_coordinate_counts == tilt.profile.target_coordinate(-200_000, -7.25)
    assert targets.source_id == "manual"
    assert targets.sequence == 4
    assert targets.reference_id == "home"
    assert targets.reference_epoch == 3
    assert targets.quality_status is PositionStreamQuality.DEGRADED


@pytest.mark.parametrize(
    ("decision", "now", "failure"),
    [
        (None, 10.1, PositionStreamF5MappingFailure.NON_ACTIVE_DECISION),
        ("stale", 10.500001, PositionStreamF5MappingFailure.STALE_SAMPLE),
    ],
)
def test_mapping_rejects_non_active_and_stale_samples(decision, now, failure) -> None:
    if decision == "stale":
        decision = active_decision()
    else:
        decision = PositionStreamCoordinator(
            source_priorities={"manual": 1},
            reference_id="home",
            reference_epoch=3,
            filter_time_constant_seconds=0.2,
        ).evaluate(now_monotonic_seconds=10.1)

    with pytest.raises(PositionStreamF5MappingError) as raised:
        map_decision(decision, now=now)
    assert raised.value.failure is failure


def test_mapping_rejects_missing_or_inconsistent_active_sample() -> None:
    active = active_decision()
    with pytest.raises(PositionStreamF5MappingError) as missing:
        map_decision(replace(active, filtered_sample=None))
    assert missing.value.failure is PositionStreamF5MappingFailure.MISSING_FILTERED_SAMPLE

    with pytest.raises(PositionStreamF5MappingError) as inconsistent:
        map_decision(replace(active, sequence=active.sequence + 1))
    assert inconsistent.value.failure is PositionStreamF5MappingFailure.INCONSISTENT_DECISION


@pytest.mark.parametrize(
    "pan,tilt",
    [
        ("other-home", "home"),
        ("home", "other-home"),
    ],
)
def test_mapping_rejects_either_axis_reference_identity_mismatch(pan, tilt) -> None:
    pan_snapshot, tilt_snapshot = snapshots(pan_reference_id=pan, tilt_reference_id=tilt)

    with pytest.raises(PositionStreamF5MappingError) as raised:
        map_decision(active_decision(), pan_snapshot, tilt_snapshot)
    assert raised.value.failure is PositionStreamF5MappingFailure.REFERENCE_MISMATCH


def test_mapping_rejects_reference_epoch_and_axis_profile_mismatch() -> None:
    pan_snapshot, tilt_snapshot = snapshots(tilt_reference_epoch=4)
    with pytest.raises(PositionStreamF5MappingError) as epoch:
        map_decision(active_decision(), pan_snapshot, tilt_snapshot)
    assert epoch.value.failure is PositionStreamF5MappingFailure.REFERENCE_MISMATCH

    pan_snapshot, tilt_snapshot = snapshots(tilt_profile=make_profile(1))
    with pytest.raises(PositionStreamF5MappingError) as axis:
        map_decision(active_decision(), pan_snapshot, tilt_snapshot)
    assert axis.value.failure is PositionStreamF5MappingFailure.AXIS_MISMATCH


@pytest.mark.parametrize(
    "profile",
    [
        make_profile(1, minimum=None, maximum=None),
        make_profile(1, minimum=-5.0, maximum=5.0),
    ],
)
def test_mapping_requires_configured_soft_limits_and_rejects_out_of_range_angle(profile) -> None:
    pan_snapshot, tilt_snapshot = snapshots(pan_profile=profile)

    with pytest.raises(PositionStreamF5MappingError) as raised:
        map_decision(active_decision(pan=12.5), pan_snapshot, tilt_snapshot)
    expected = (
        PositionStreamF5MappingFailure.SOFT_LIMITS_UNCONFIGURED
        if profile.limits.minimum_angle_deg is None
        else PositionStreamF5MappingFailure.SOFT_LIMIT_VIOLATION
    )
    assert raised.value.failure is expected


def test_mapping_rejects_f5_unrepresentable_coordinate_without_clipping() -> None:
    pan_snapshot, tilt_snapshot = snapshots(pan_reference_counts=(1 << 23) - 1)

    with pytest.raises(PositionStreamF5MappingError) as raised:
        map_decision(active_decision(pan=1.0, tilt=0.0), pan_snapshot, tilt_snapshot)
    assert raised.value.failure is PositionStreamF5MappingFailure.F5_COORDINATE_UNREPRESENTABLE


def test_axis_snapshot_validates_reference_coordinate_and_profile_type() -> None:
    with pytest.raises(ValueError, match="signed 48-bit"):
        PositionStreamAxisSnapshot(1, "home", 3, 1 << 47, make_profile(1))
    with pytest.raises(ValueError, match="MotionAxisProfile"):
        PositionStreamAxisSnapshot(1, "home", 3, 0, object())  # type: ignore[arg-type]
