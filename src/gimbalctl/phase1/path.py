"""Immutable operator path and preflight evidence for Phase 1 studies.

This module is source-neutral: it describes the repeatable route and checks
whether captured-reference targets fit the existing F5 coordinate field. It
does not own a controller, CAN transport, or motion policy.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import math
from typing import Literal, Mapping

from gimbalctl.motion.axis_profiles import MotionAxisProfile


TORQUE_RELEASE_CANARY_CONFIRMATION = "TORQUE_RELEASE_CANARY_OK"
MAX_SESSION_WAYPOINTS = 12
PAN_ABSOLUTE_LIMIT_DEGREES = 60.0


@dataclass(frozen=True, slots=True)
class TorqueReleaseCanaryAcknowledgement:
    """Operator declaration that the supervised torque-release canary passed."""

    confirmation: Literal["TORQUE_RELEASE_CANARY_OK"]
    acknowledged_at_utc: str

    def __post_init__(self) -> None:
        if self.confirmation != TORQUE_RELEASE_CANARY_CONFIRMATION:
            raise ValueError(
                f"confirmation must be exactly {TORQUE_RELEASE_CANARY_CONFIRMATION}"
            )
        if not isinstance(self.acknowledged_at_utc, str):
            raise ValueError("acknowledged_at_utc must be a timezone-aware ISO timestamp")
        try:
            timestamp = datetime.fromisoformat(self.acknowledged_at_utc.replace("Z", "+00:00"))
        except ValueError as error:
            raise ValueError(
                "acknowledged_at_utc must be a timezone-aware ISO timestamp"
            ) from error
        if timestamp.tzinfo is None or timestamp.utcoffset() is None:
            raise ValueError("acknowledged_at_utc must be a timezone-aware ISO timestamp")
        if timestamp.utcoffset() != timezone.utc.utcoffset(timestamp):
            raise ValueError("acknowledged_at_utc must use UTC")


@dataclass(frozen=True, slots=True)
class PanTiltWaypoint:
    """A target in degrees relative to this session's captured 0x31 reference."""

    pan_degrees: float
    tilt_degrees: float

    def __post_init__(self) -> None:
        for name, value in (("pan_degrees", self.pan_degrees), ("tilt_degrees", self.tilt_degrees)):
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be a finite number")
            if not math.isfinite(float(value)):
                raise ValueError(f"{name} must be a finite number")
        if abs(float(self.pan_degrees)) > PAN_ABSOLUTE_LIMIT_DEGREES:
            raise ValueError("Pan waypoint must be within ±60 degrees of the captured reference")


@dataclass(frozen=True, slots=True)
class CapturedEncoderReference:
    """Actual signed 48-bit 0x31 coordinates returned by a trial's fresh capture."""

    pan_coordinate_counts: int
    tilt_coordinate_counts: int
    captured_at_monotonic_seconds: float
    captured_at_utc: str

    def __post_init__(self) -> None:
        for name, value in (
            ("pan_coordinate_counts", self.pan_coordinate_counts),
            ("tilt_coordinate_counts", self.tilt_coordinate_counts),
        ):
            if isinstance(value, bool) or not isinstance(value, int):
                raise ValueError(f"{name} must be an integer 0x31 coordinate")
            if not -(1 << 47) <= value < (1 << 47):
                raise ValueError(f"{name} must fit the signed 48-bit 0x31 coordinate")
        if (
            isinstance(self.captured_at_monotonic_seconds, bool)
            or not isinstance(self.captured_at_monotonic_seconds, (int, float))
            or not math.isfinite(float(self.captured_at_monotonic_seconds))
            or self.captured_at_monotonic_seconds < 0
        ):
            raise ValueError("captured_at_monotonic_seconds must be finite monotonic time")
        if not isinstance(self.captured_at_utc, str):
            raise ValueError("captured_at_utc must be a timezone-aware ISO timestamp")
        try:
            timestamp = datetime.fromisoformat(self.captured_at_utc.replace("Z", "+00:00"))
        except ValueError as error:
            raise ValueError("captured_at_utc must be a timezone-aware ISO timestamp") from error
        if timestamp.tzinfo is None or timestamp.utcoffset() is None:
            raise ValueError("captured_at_utc must be a timezone-aware ISO timestamp")
        if timestamp.utcoffset() != timezone.utc.utcoffset(timestamp):
            raise ValueError("captured_at_utc must use UTC")

    def coordinate_for_axis(self, axis: int) -> int:
        if axis == 1:
            return self.pan_coordinate_counts
        if axis == 2:
            return self.tilt_coordinate_counts
        raise ValueError("axis must be Pan (1) or Tilt (2)")


@dataclass(frozen=True, slots=True)
class Phase1StudyPath:
    """Session-fixed path plus its required operator safety acknowledgement."""

    waypoints: tuple[PanTiltWaypoint, ...]
    torque_release_canary: TorqueReleaseCanaryAcknowledgement

    def __post_init__(self) -> None:
        if not isinstance(self.waypoints, tuple):
            raise ValueError("waypoints must be an immutable tuple")
        if not 1 <= len(self.waypoints) <= MAX_SESSION_WAYPOINTS:
            raise ValueError("a Phase 1 path must contain 1 to 12 waypoints")
        if any(not isinstance(point, PanTiltWaypoint) for point in self.waypoints):
            raise ValueError("waypoints must contain PanTiltWaypoint values")
        if not isinstance(self.torque_release_canary, TorqueReleaseCanaryAcknowledgement):
            raise ValueError("a torque-release canary acknowledgement is required")
        route = self.round_trip_waypoints
        if any(
            abs(current.pan_degrees - previous.pan_degrees) <= 1e-12
            and abs(current.tilt_degrees - previous.tilt_degrees) <= 1e-12
            for previous, current in zip(route, route[1:])
        ):
            raise ValueError("round-trip path contains duplicate consecutive waypoints")

    @property
    def round_trip_waypoints(self) -> tuple[PanTiltWaypoint, ...]:
        """Reference → forward route → retrace prior points → reference.

        The farthest waypoint is the reversal point, so it is not repeated as
        a zero-distance segment. The existing planner rejects duplicate
        consecutive points.
        """

        reference = PanTiltWaypoint(0.0, 0.0)
        return (reference, *self.waypoints, *reversed(self.waypoints[:-1]), reference)

    def validate_f5_targets(
        self,
        reference: CapturedEncoderReference,
        profiles_by_axis: Mapping[int, MotionAxisProfile],
    ) -> tuple[tuple[int, int], ...]:
        """Return each waypoint's F5 counts or reject an unrepresentable target.

        Pan's ±60° mechanical study envelope is validated at path creation.
        Tilt has no artificial degree window: every target is checked against
        the captured 0x31 reference and the configured signed-24-bit F5 field.
        """

        if not isinstance(reference, CapturedEncoderReference):
            raise TypeError("reference must be an actual CapturedEncoderReference")
        if not isinstance(profiles_by_axis, Mapping):
            raise TypeError("profiles_by_axis must map Pan and Tilt axis IDs to MotionAxisProfile values")
        if set(profiles_by_axis) != {1, 2}:
            raise ValueError("F5 validation requires profiles for Pan (1) and Tilt (2)")
        for axis in (1, 2):
            profile = profiles_by_axis[axis]
            if not isinstance(profile, MotionAxisProfile):
                raise TypeError(f"profile for axis {axis} must be a MotionAxisProfile")
            if profile.node_id != axis:
                raise ValueError(
                    f"profile for axis {axis} must have matching node_id; got {profile.node_id}"
                )
        coordinates: list[tuple[int, int]] = []
        for waypoint in self.round_trip_waypoints:
            pair: list[int] = []
            for axis, degrees in ((1, waypoint.pan_degrees), (2, waypoint.tilt_degrees)):
                profile = profiles_by_axis[axis]
                coordinate = profile.target_coordinate(reference.coordinate_for_axis(axis), degrees)
                if not profile.coordinate_is_representable(coordinate):
                    raise ValueError(
                        f"axis {axis} waypoint {degrees:g} degrees exceeds signed-24-bit F5 coordinates"
                    )
                pair.append(coordinate)
            coordinates.append((pair[0], pair[1]))
        return tuple(coordinates)
