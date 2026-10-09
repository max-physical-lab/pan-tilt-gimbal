"""Immutable, source-timed 0x31/0x32 samples from one motion read cycle."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum


class MotionReadbackCycleStatus(StrEnum):
    COMPLETE = "complete"
    PARTIAL = "partial"
    FAILED = "failed"


@dataclass(frozen=True, slots=True)
class MotionFeedbackCycle:
    """One per-axis owner read cycle with independently timestamped replies.

    The encoder and speed replies are correlated because the same monolithic
    owner issued both requests under its serialized CAN control transaction.
    Receive timestamps originate at the dispatcher, not at a later snapshot.
    A partial/failed record retains whichever response was actually observed.
    """

    node_id: int
    read_cycle_id: int
    owner_instance_id: str
    status: MotionReadbackCycleStatus
    cycle_started_monotonic_ns: int
    encoder_request_started_monotonic_ns: int | None
    encoder_received_monotonic_ns: int | None
    coordinate_counts: int | None
    speed_request_started_monotonic_ns: int | None
    speed_received_monotonic_ns: int | None
    speed_rpm: int | None
    error: str | None = None

    def __post_init__(self) -> None:
        if isinstance(self.node_id, bool) or self.node_id not in {1, 2}:
            raise ValueError("node_id must identify Pan (1) or Tilt (2)")
        if isinstance(self.read_cycle_id, bool) or not isinstance(self.read_cycle_id, int) or self.read_cycle_id < 1:
            raise ValueError("read_cycle_id must be a positive integer")
        if not isinstance(self.owner_instance_id, str) or not self.owner_instance_id:
            raise ValueError("owner_instance_id must be non-empty")
        if not isinstance(self.status, MotionReadbackCycleStatus):
            raise ValueError("status must be MotionReadbackCycleStatus")
        _timestamp("cycle_started_monotonic_ns", self.cycle_started_monotonic_ns)
        for name in (
            "encoder_request_started_monotonic_ns",
            "encoder_received_monotonic_ns",
            "speed_request_started_monotonic_ns",
            "speed_received_monotonic_ns",
        ):
            value = getattr(self, name)
            if value is not None:
                _timestamp(name, value)
        if self.coordinate_counts is not None and (
            isinstance(self.coordinate_counts, bool) or not isinstance(self.coordinate_counts, int)
        ):
            raise ValueError("coordinate_counts must be an integer or None")
        if self.speed_rpm is not None and (
            isinstance(self.speed_rpm, bool) or not isinstance(self.speed_rpm, int)
        ):
            raise ValueError("speed_rpm must be an integer or None")
        if self.status is MotionReadbackCycleStatus.COMPLETE:
            required = (
                self.encoder_request_started_monotonic_ns,
                self.encoder_received_monotonic_ns,
                self.coordinate_counts,
                self.speed_request_started_monotonic_ns,
                self.speed_received_monotonic_ns,
                self.speed_rpm,
            )
            if any(value is None for value in required) or self.error is not None:
                raise ValueError("complete cycles require both successful replies and no error")
        elif not isinstance(self.error, str) or not self.error.strip():
            raise ValueError("partial and failed cycles require an error description")
        for request, received in (
            (self.encoder_request_started_monotonic_ns, self.encoder_received_monotonic_ns),
            (self.speed_request_started_monotonic_ns, self.speed_received_monotonic_ns),
        ):
            if request is not None and received is not None and request > received:
                raise ValueError("a readback response cannot precede its request")

    @property
    def encoder_sample_age_seconds(self) -> float | None:
        if self.encoder_received_monotonic_ns is None:
            return None
        observed_ns = max(
            self.encoder_received_monotonic_ns,
            self.speed_received_monotonic_ns or self.encoder_received_monotonic_ns,
        )
        return (observed_ns - self.encoder_received_monotonic_ns) / 1_000_000_000

    def as_dict(self) -> dict[str, int | str | float | bool | None]:
        age = self.encoder_sample_age_seconds
        return {
            "node_id": self.node_id,
            "read_cycle_id": self.read_cycle_id,
            "owner_instance_id": self.owner_instance_id,
            "status": self.status.value,
            "cycle_started_monotonic_ns": self.cycle_started_monotonic_ns,
            "encoder_request_started_monotonic_ns": self.encoder_request_started_monotonic_ns,
            "encoder_received_monotonic_ns": self.encoder_received_monotonic_ns,
            "coordinate_counts": self.coordinate_counts,
            "speed_request_started_monotonic_ns": self.speed_request_started_monotonic_ns,
            "speed_received_monotonic_ns": self.speed_received_monotonic_ns,
            "speed_rpm": self.speed_rpm,
            "sample_age_seconds": age,
            "is_fresh": self.status is MotionReadbackCycleStatus.COMPLETE and age is not None and age <= 0.5,
            "error": self.error,
        }


def _timestamp(name: str, value: int) -> None:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"{name} must be a non-negative monotonic nanosecond integer")
