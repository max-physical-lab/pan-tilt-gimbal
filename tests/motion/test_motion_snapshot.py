from __future__ import annotations

from typing import get_type_hints

from gimbalctl.motion.runtime import PlannedMotionRuntime
from gimbalctl.motion.snapshot import (
    MotionAxisSnapshotV1,
    MotionDistributionV1,
    MotionPositionRangeV1,
    MotionStatusSnapshotV1,
)


def test_runtime_snapshot_annotations_name_versioned_typed_contract() -> None:
    assert get_type_hints(PlannedMotionRuntime.snapshot)["return"] is MotionStatusSnapshotV1
    assert get_type_hints(PlannedMotionRuntime._snapshot_axis)["return"] is MotionAxisSnapshotV1


def test_snapshot_mappings_cover_every_required_typed_field_and_keep_order() -> None:
    runtime = PlannedMotionRuntime()
    snapshot = runtime.snapshot(now=1.0)

    assert type(snapshot) is dict
    assert tuple(snapshot) == tuple(MotionStatusSnapshotV1.__annotations__)
    assert frozenset(snapshot) == MotionStatusSnapshotV1.__required_keys__
    assert type(snapshot["axes"]) is dict

    for axis in snapshot["axes"].values():
        assert type(axis) is dict
        assert tuple(axis) == tuple(MotionAxisSnapshotV1.__annotations__)
        assert frozenset(axis) == MotionAxisSnapshotV1.__required_keys__
        assert tuple(axis["position_range_degrees"]) == tuple(
            MotionPositionRangeV1.__annotations__
        )
        assert frozenset(axis["position_range_degrees"]) == MotionPositionRangeV1.__required_keys__
        for distribution_key in ("update_interval_ms", "can_write_duration_ms"):
            distribution = axis[distribution_key]
            if distribution is not None:
                assert tuple(distribution) == tuple(MotionDistributionV1.__annotations__)
                assert frozenset(distribution) == MotionDistributionV1.__required_keys__


def test_snapshot_contract_marks_coordinated_path_as_dynamic_json_mapping() -> None:
    hints = get_type_hints(MotionStatusSnapshotV1)
    axis_hints = get_type_hints(MotionAxisSnapshotV1)

    assert hints["coordinated_path"] == dict[str, object] | None
    assert hints["axes"] == dict[str, MotionAxisSnapshotV1]
    assert axis_hints["position_range_degrees"] is MotionPositionRangeV1
