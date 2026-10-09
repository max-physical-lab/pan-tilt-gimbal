"""Pure conversion of a fresh dual-axis stream decision to F5 targets.

This is an offline domain boundary. Callers must supply the exact reference
snapshots and configured axis profiles they have already established. The
module validates both axes as one operation and never clips, sends CAN, reads
a clock, or chooses a policy for degraded input quality.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum

from gimbalctl.motion.axis_profiles import MotionAxisProfile
from gimbalctl.motion.position_coordinates import is_f5_coordinate_representable
from gimbalctl.position_stream.coordinator import (
    PositionStreamDecision,
    PositionStreamDecisionKind,
)
from gimbalctl.position_stream.intent import PositionStreamQuality


class PositionStreamF5MappingFailure(StrEnum):
    """Why a stream decision cannot become a pair of F5 coordinates."""

    NON_ACTIVE_DECISION = "non_active_decision"
    MISSING_FILTERED_SAMPLE = "missing_filtered_sample"
    STALE_SAMPLE = "stale_sample"
    INCONSISTENT_DECISION = "inconsistent_decision"
    REFERENCE_MISMATCH = "reference_mismatch"
    AXIS_MISMATCH = "axis_mismatch"
    SOFT_LIMITS_UNCONFIGURED = "soft_limits_unconfigured"
    SOFT_LIMIT_VIOLATION = "soft_limit_violation"
    F5_COORDINATE_UNREPRESENTABLE = "f5_coordinate_unrepresentable"


class PositionStreamF5MappingError(ValueError):
    """A typed refusal; no partial dual-axis mapping is returned."""

    def __init__(self, failure: PositionStreamF5MappingFailure, detail: str) -> None:
        super().__init__(detail)
        self.failure = failure


@dataclass(frozen=True, slots=True)
class PositionStreamAxisSnapshot:
    """One axis' captured 0x31 reference identity and immutable profile."""

    axis_id: int
    reference_id: str
    reference_epoch: int
    reference_coordinate_counts: int
    profile: MotionAxisProfile

    def __post_init__(self) -> None:
        if isinstance(self.axis_id, bool) or self.axis_id not in (1, 2):
            raise ValueError("axis_id must be Pan (1) or Tilt (2)")
        if not isinstance(self.reference_id, str) or not 1 <= len(self.reference_id) <= 64:
            raise ValueError("reference_id must contain 1..64 characters")
        if (
            isinstance(self.reference_epoch, bool)
            or not isinstance(self.reference_epoch, int)
            or self.reference_epoch < 0
        ):
            raise ValueError("reference_epoch must be a non-negative integer")
        if (
            isinstance(self.reference_coordinate_counts, bool)
            or not isinstance(self.reference_coordinate_counts, int)
            or not -(1 << 47) <= self.reference_coordinate_counts < (1 << 47)
        ):
            raise ValueError("reference_coordinate_counts must fit signed 48-bit 0x31")
        if not isinstance(self.profile, MotionAxisProfile):
            raise ValueError("profile must be a MotionAxisProfile snapshot")


@dataclass(frozen=True, slots=True)
class PositionStreamF5Targets:
    """Atomic Pan/Tilt coordinates plus source quality and provenance."""

    pan_coordinate_counts: int
    tilt_coordinate_counts: int
    source_id: str
    sequence: int
    reference_id: str
    reference_epoch: int
    quality_status: PositionStreamQuality


def map_position_stream_decision_to_f5(
    decision: PositionStreamDecision,
    *,
    pan: PositionStreamAxisSnapshot,
    tilt: PositionStreamAxisSnapshot,
    now_monotonic_seconds: float,
) -> PositionStreamF5Targets:
    """Validate one ACTIVE filtered decision and map both axes or reject both.

    Freshness uses the caller's monotonic clock value and the original input
    TTL. Soft limits are the profile's configured per-axis angle limits. F5
    coordinates use the existing conversion/representability contract.
    ``DEGRADED`` quality is carried through unchanged; callers own any policy
    about whether to act on it.
    """

    if not isinstance(decision, PositionStreamDecision):
        raise TypeError("decision must be a PositionStreamDecision")
    if (
        isinstance(now_monotonic_seconds, bool)
        or not isinstance(now_monotonic_seconds, (int, float))
        or not math.isfinite(float(now_monotonic_seconds))
    ):
        raise ValueError("now_monotonic_seconds must be finite")
    if decision.kind is not PositionStreamDecisionKind.ACTIVE:
        _fail(PositionStreamF5MappingFailure.NON_ACTIVE_DECISION, "decision must be ACTIVE")
    sample = decision.filtered_sample
    if sample is None:
        _fail(
            PositionStreamF5MappingFailure.MISSING_FILTERED_SAMPLE,
            "ACTIVE decision must contain a filtered sample",
        )

    intent = sample.intent
    now = float(now_monotonic_seconds)
    input_age = sample.input_age_seconds
    if (
        isinstance(input_age, bool)
        or not isinstance(input_age, (int, float))
        or not math.isfinite(float(input_age))
        or input_age < 0
        or input_age > intent.ttl_seconds
        or not intent.is_fresh(now_monotonic_seconds=now)
    ):
        _fail(PositionStreamF5MappingFailure.STALE_SAMPLE, "filtered stream sample is stale")
    if (
        decision.source_id != intent.source_id
        or decision.sequence != intent.sequence
        or decision.sampled_at_monotonic_seconds != intent.sampled_at_monotonic_seconds
        or sample.quality_status is not intent.quality_status
    ):
        _fail(
            PositionStreamF5MappingFailure.INCONSISTENT_DECISION,
            "decision provenance does not match its filtered sample",
        )

    if not isinstance(pan, PositionStreamAxisSnapshot) or not isinstance(
        tilt, PositionStreamAxisSnapshot
    ):
        raise TypeError("pan and tilt must be PositionStreamAxisSnapshot values")
    if pan.axis_id != 1 or pan.profile.node_id != 1 or tilt.axis_id != 2 or tilt.profile.node_id != 2:
        _fail(PositionStreamF5MappingFailure.AXIS_MISMATCH, "axis snapshots must be Pan (1), Tilt (2)")
    expected_reference = (intent.reference_id, intent.reference_epoch)
    if (pan.reference_id, pan.reference_epoch) != expected_reference or (
        tilt.reference_id,
        tilt.reference_epoch,
    ) != expected_reference:
        _fail(
            PositionStreamF5MappingFailure.REFERENCE_MISMATCH,
            "axis reference snapshots do not match the stream reference",
        )

    angles = ((pan, sample.pan_angle_deg), (tilt, sample.tilt_angle_deg))
    for snapshot, angle in angles:
        limits = snapshot.profile.limits
        if limits.minimum_angle_deg is None or limits.maximum_angle_deg is None:
            _fail(
                PositionStreamF5MappingFailure.SOFT_LIMITS_UNCONFIGURED,
                f"axis {snapshot.axis_id} has no configured soft angle limits",
            )
        try:
            limits.validate_angle(angle)
        except ValueError as error:
            _fail(
                PositionStreamF5MappingFailure.SOFT_LIMIT_VIOLATION,
                f"axis {snapshot.axis_id}: {error}",
            )

    coordinates = tuple(
        snapshot.profile.target_coordinate(snapshot.reference_coordinate_counts, angle)
        for snapshot, angle in angles
    )
    if not all(is_f5_coordinate_representable(counts) for counts in coordinates):
        _fail(
            PositionStreamF5MappingFailure.F5_COORDINATE_UNREPRESENTABLE,
            "one or both F5 coordinates are outside the representable field",
        )

    return PositionStreamF5Targets(
        pan_coordinate_counts=coordinates[0],
        tilt_coordinate_counts=coordinates[1],
        source_id=intent.source_id,
        sequence=intent.sequence,
        reference_id=intent.reference_id,
        reference_epoch=intent.reference_epoch,
        quality_status=sample.quality_status,
    )


def _fail(failure: PositionStreamF5MappingFailure, detail: str) -> None:
    raise PositionStreamF5MappingError(failure, detail)
