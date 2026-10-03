"""Pure spherical geometry for pan/tilt line-of-sight paths.

Coordinates use pan as azimuth around the vertical axis and tilt as elevation
above the horizontal plane. In the zero-pose frame, pan=0 points along +X,
pan=+90 degrees points along +Y, and tilt=+90 degrees points along +Z. Input
angles are degrees; path lengths and angular distances are radians.

The geometry describes viewing direction on the unit sphere. It deliberately
does not model motor turns, axis limits, camera roll, or the mechanical route
chosen by a planner. Each waypoint pair is connected by its shortest great-
circle arc, so this distance is a path-scale measure rather than a complete
two-axis actuator trajectory. Callers must translate calibrated hardware
angles into this mathematical coordinate convention before using the module.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from numbers import Real


@dataclass(frozen=True, slots=True)
class PanTiltPointing:
    """A unit-sphere line-of-sight direction in pan/tilt coordinates.

    ``tilt_degrees`` is interpreted as spherical elevation. Finite values
    outside the conventional -90..+90 degree range are accepted and mapped to
    their equivalent viewing direction; this does not imply an equivalent
    motor-axis path or motor winding.
    """

    pan_degrees: float
    tilt_degrees: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "pan_degrees", _finite_real("pan_degrees", self.pan_degrees))
        object.__setattr__(self, "tilt_degrees", _finite_real("tilt_degrees", self.tilt_degrees))


def great_circle_distance_radians(start: PanTiltPointing, end: PanTiltPointing) -> float:
    """Return the shortest angular distance between two viewing directions.

    The result is in radians on a unit sphere, independent of any physical
    radius. Pan wraps naturally, and pan has no effect at either pole.
    """

    if not isinstance(start, PanTiltPointing) or not isinstance(end, PanTiltPointing):
        raise ValueError("start and end must be PanTiltPointing values")

    start_vector = _unit_vector(start)
    end_vector = _unit_vector(end)
    cross = (
        start_vector[1] * end_vector[2] - start_vector[2] * end_vector[1],
        start_vector[2] * end_vector[0] - start_vector[0] * end_vector[2],
        start_vector[0] * end_vector[1] - start_vector[1] * end_vector[0],
    )
    cross_magnitude = math.sqrt(math.fsum(component * component for component in cross))
    dot = math.fsum(a * b for a, b in zip(start_vector, end_vector, strict=True))
    return math.atan2(cross_magnitude, dot)


def pointing_path_length_radians(points: Sequence[PanTiltPointing]) -> float:
    """Sum shortest great-circle segment lengths for a waypoint path.

    At least one waypoint is required. A single-point path has zero length.
    This sums segment distances; it does not smooth or infer a curve between
    waypoints.
    """

    if not isinstance(points, Sequence) or not points:
        raise ValueError("points must be a non-empty sequence of PanTiltPointing values")
    if any(not isinstance(point, PanTiltPointing) for point in points):
        raise ValueError("every path point must be a PanTiltPointing value")
    return math.fsum(
        great_circle_distance_radians(start, end)
        for start, end in zip(points, points[1:])
    )


def path_duration_from_reference(
    path_length_radians: float,
    *,
    reference_time_seconds: float,
) -> float:
    """Scale a path duration from the time assigned to a pi-radian path.

    ``T_ref`` is ``reference_time_seconds``: the duration for pi radians on
    the unit sphere under the same normalized planning profile. The returned
    duration is ``T_ref * path_length_radians / pi``. Zero-distance paths take
    zero seconds; ``T_ref`` itself must be finite and positive.
    """

    distance = _finite_real("path_length_radians", path_length_radians)
    reference = _finite_real("reference_time_seconds", reference_time_seconds)
    if distance < 0:
        raise ValueError("path_length_radians must be non-negative")
    if reference <= 0:
        raise ValueError("reference_time_seconds must be positive")

    duration = reference * (distance / math.pi)
    if not math.isfinite(duration):
        raise ValueError("scaled path duration is not finite")
    if distance > 0 and duration == 0.0:
        raise ValueError("scaled path duration is below representable precision")
    return duration


def _finite_real(name: str, value: object) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(f"{name} must be a finite real number")
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} must be a finite real number") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite real number")
    return result


def _unit_vector(point: PanTiltPointing) -> tuple[float, float, float]:
    pan_degrees, tilt_degrees = _canonical_spherical_angles(point)
    if tilt_degrees == 90.0:
        return 0.0, 0.0, 1.0
    if tilt_degrees == -90.0:
        return 0.0, 0.0, -1.0

    pan_radians = math.radians(pan_degrees)
    tilt_radians = math.radians(tilt_degrees)
    horizontal = math.cos(tilt_radians)
    return (
        horizontal * math.cos(pan_radians),
        horizontal * math.sin(pan_radians),
        math.sin(tilt_radians),
    )


def _canonical_spherical_angles(point: PanTiltPointing) -> tuple[float, float]:
    """Normalize equivalent spherical representations for stable distances."""

    pan = math.remainder(point.pan_degrees, 360.0)
    tilt = math.remainder(point.tilt_degrees, 360.0)
    if tilt > 90.0:
        tilt = 180.0 - tilt
        pan = math.remainder(pan + 180.0, 360.0)
    elif tilt < -90.0:
        tilt = -180.0 - tilt
        pan = math.remainder(pan + 180.0, 360.0)
    if abs(tilt) == 90.0:
        pan = 0.0
    return pan, tilt
