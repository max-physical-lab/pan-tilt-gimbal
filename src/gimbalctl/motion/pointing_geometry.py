"""Pure spherical geometry for nominal captured-reference pan/tilt paths.

Coordinates use pan as azimuth around the vertical axis and tilt as elevation
above the horizontal plane. In the zero-pose frame, pan=0 points along +X,
pan=+90 degrees points along +Y, and tilt=+90 degrees points along +Z. Input
angles are nominal captured-reference axis coordinates in degrees; path
lengths and angular distances are radians. This model is not a calibrated
world-frame line of sight.

The great-circle helpers describe viewing direction on the unit sphere and do
not model motor turns or the mechanical route chosen by a planner. The
Pan/Tilt-coordinate helper instead preserves unwrapped actuator deltas and
measures the spherical arc of linear interpolation in those coordinates. The
normalized-curve helper integrates a supplied planner trajectory, so its
length follows the actual normalized curve instead of the waypoint polyline.
These are nominal metrics: none models camera roll or calibrated world-frame
optics, and the geometry helpers do not enforce axis limits.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from numbers import Real

from gimbalctl.motion.coordinated_planner import CoordinatedWaypointPlanner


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


def pan_tilt_coordinate_path_length_radians(
    points: Sequence[PanTiltPointing],
) -> float:
    """Measure the spherical arc of an unwrapped Pan/Tilt coordinate route.

    Each adjacent waypoint pair is connected by linear interpolation of its
    raw Pan and Tilt coordinates. Pan and Tilt deltas are not wrapped or
    canonicalized, so full turns and multi-turn Tilt travel are preserved.
    The returned value is the resulting arc length on a nominal unit sphere,
    not the shortest great-circle distance between endpoints.

    Multi-waypoint input is measured as the sum of these piecewise linear
    coordinate segments. This is a path-scale metric for the nominal
    captured-reference coordinate model; it is not the exact length of a
    planner curve that continuously blends waypoints. Use
    :func:`normalized_pan_tilt_curve_length_radians` when a planner sampler is
    available. A single waypoint has zero length.
    """

    if not isinstance(points, Sequence) or not points:
        raise ValueError("points must be a non-empty sequence of PanTiltPointing values")
    if any(not isinstance(point, PanTiltPointing) for point in points):
        raise ValueError("every path point must be a PanTiltPointing value")

    segment_lengths = (
        _pan_tilt_coordinate_segment_length_radians(start, end)
        for start, end in zip(points, points[1:])
    )
    try:
        length = math.fsum(segment_lengths)
    except OverflowError as exc:
        raise ValueError("coordinate path length is not finite") from exc
    if not math.isfinite(length):
        raise ValueError("coordinate path length is not finite")
    return length


def normalized_pan_tilt_curve_length_radians(
    planner: CoordinatedWaypointPlanner,
    *,
    pan_axis: int,
    tilt_axis: int,
) -> float:
    """Integrate the spherical length of a coordinated planner's Pan/Tilt curve.

    Only :class:`CoordinatedWaypointPlanner` is accepted. Its normalized
    sampler represents the planner's piecewise seventh-order polynomial, with
    exact first derivatives and explicit knot boundaries. An arbitrary
    callable is deliberately not accepted: a high-frequency callback can
    alias the quadrature grid and falsely appear converged. The metric
    preserves actuator winding through the derivatives; it is still nominal
    unit-sphere line-of-sight length, not a world-calibrated camera pose or
    mechanical travel metric.

    Composite Simpson integration refines each knot interval until successive
    estimates converge. A coarse coordinate-variation pass chooses a minimum
    resolution so multi-turn paths do not alias at the initial Simpson grid.
    """

    if type(planner) is not CoordinatedWaypointPlanner:
        raise ValueError("planner must be a CoordinatedWaypointPlanner normalized curve")
    if (
        isinstance(pan_axis, bool)
        or not isinstance(pan_axis, int)
        or isinstance(tilt_axis, bool)
        or not isinstance(tilt_axis, int)
        or pan_axis == tilt_axis
    ):
        raise ValueError("pan_axis and tilt_axis must be distinct integer axis identifiers")
    sample_normalized = planner.sample_normalized
    segment_boundaries = planner.normalized_segment_boundaries
    if not isinstance(segment_boundaries, Sequence) or len(segment_boundaries) < 2:
        raise ValueError("planner knots must include normalized start and end")
    boundaries = tuple(
        _finite_real(f"segment_boundaries[{index}]", value)
        for index, value in enumerate(segment_boundaries)
    )
    if boundaries[0] != 0.0 or boundaries[-1] != 1.0:
        raise ValueError("planner knots must start at 0 and end at 1")
    if any(right <= left for left, right in zip(boundaries, boundaries[1:])):
        raise ValueError("planner knots must be strictly increasing")

    def coordinates(progress: float) -> tuple[float, float, float, float]:
        try:
            sample = sample_normalized(progress)
        except (ArithmeticError, OverflowError) as exc:
            raise ValueError("normalized curve sample is not finite") from exc
        if not isinstance(sample, Mapping):
            raise ValueError("normalized curve sample must map axis identifiers to derivatives")
        try:
            pan = sample[pan_axis]
            tilt = sample[tilt_axis]
        except KeyError as exc:
            raise ValueError("normalized curve sample omitted Pan or Tilt") from exc
        if (
            not isinstance(pan, Sequence)
            or isinstance(pan, (str, bytes))
            or len(pan) < 2
            or not isinstance(tilt, Sequence)
            or isinstance(tilt, (str, bytes))
            or len(tilt) < 2
        ):
            raise ValueError("each normalized axis sample needs position and first derivative")
        pan_position = _finite_real("normalized Pan position", pan[0])
        pan_rate = _finite_real("normalized Pan derivative", pan[1])
        tilt_position = _finite_real("normalized Tilt position", tilt[0])
        tilt_rate = _finite_real("normalized Tilt derivative", tilt[1])
        return pan_position, tilt_position, pan_rate, tilt_rate

    sample_cache: dict[float, tuple[float, float, float, float]] = {}

    def coordinate_sample(progress: float) -> tuple[float, float, float, float]:
        if progress not in sample_cache:
            sample_cache[progress] = coordinates(progress)
        return sample_cache[progress]

    def spherical_speed(progress: float) -> float:
        _, tilt_position, pan_rate, tilt_rate = coordinate_sample(progress)
        try:
            pan_rate_rad = math.radians(pan_rate)
            tilt_rate_rad = math.radians(tilt_rate)
            speed = math.hypot(
                tilt_rate_rad,
                _absolute_cosine_of_elevation_degrees(tilt_position) * pan_rate_rad,
            )
        except (OverflowError, ValueError) as exc:
            raise ValueError("normalized curve speed is outside the supported numeric range") from exc
        if not math.isfinite(speed):
            raise ValueError("normalized curve speed is not finite")
        return speed

    segment_lengths: list[float] = []
    scout_intervals = 32
    maximum_coordinate_step = math.pi / 32.0
    maximum_intervals = 131_072
    for left, right in zip(boundaries, boundaries[1:]):
        scout_progresses = tuple(
            left + (right - left) * index / scout_intervals
            for index in range(scout_intervals + 1)
        )
        scout_coordinates = tuple(coordinate_sample(progress) for progress in scout_progresses)
        try:
            pan_variation = math.fsum(
                abs(math.radians(second[0] - first[0]))
                for first, second in zip(scout_coordinates, scout_coordinates[1:])
            )
            tilt_variation = math.fsum(
                abs(math.radians(second[1] - first[1]))
                for first, second in zip(scout_coordinates, scout_coordinates[1:])
            )
        except OverflowError as exc:
            raise ValueError("normalized curve variation is outside the supported numeric range") from exc
        variation = max(pan_variation, tilt_variation)
        if not math.isfinite(variation):
            raise ValueError("normalized curve variation is not finite")
        initial_intervals = max(
            scout_intervals,
            math.ceil(variation / maximum_coordinate_step),
        )
        if initial_intervals % 2:
            initial_intervals += 1
        if initial_intervals > maximum_intervals:
            raise ValueError("normalized curve is too long to integrate at supported precision")

        def simpson(intervals: int) -> float:
            step = (right - left) / intervals
            values = [spherical_speed(left + step * index) for index in range(intervals + 1)]
            try:
                weighted = math.fsum(
                    (1.0 if index in (0, intervals) else 4.0 if index % 2 else 2.0) * value
                    for index, value in enumerate(values)
                )
                result = weighted * step / 3.0
            except OverflowError as exc:
                raise ValueError("normalized curve length is outside the supported numeric range") from exc
            if not math.isfinite(result):
                raise ValueError("normalized curve length is not finite")
            return result

        previous = simpson(initial_intervals)
        intervals = initial_intervals * 2
        while intervals <= maximum_intervals:
            current = simpson(intervals)
            if abs(current - previous) <= max(1e-12, abs(current) * 1e-10):
                segment_lengths.append(current)
                break
            previous = current
            intervals *= 2
        else:
            raise ValueError("normalized curve length did not converge at supported precision")

    try:
        length = math.fsum(segment_lengths)
    except OverflowError as exc:
        raise ValueError("normalized curve length is outside the supported numeric range") from exc
    if not math.isfinite(length):
        raise ValueError("normalized curve length is not finite")
    return length


def _absolute_cosine_of_elevation_degrees(tilt_degrees: float) -> float:
    """Return |cos(tilt)| while making exact spherical poles exactly zero."""

    phase_degrees = math.remainder(tilt_degrees, 180.0)
    if abs(phase_degrees) == 90.0:
        return 0.0
    return math.cos(math.radians(phase_degrees))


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


def _pan_tilt_coordinate_segment_length_radians(
    start: PanTiltPointing,
    end: PanTiltPointing,
) -> float:
    pan_delta_degrees = end.pan_degrees - start.pan_degrees
    tilt_delta_degrees = end.tilt_degrees - start.tilt_degrees
    if not math.isfinite(pan_delta_degrees) or not math.isfinite(tilt_delta_degrees):
        raise ValueError("coordinate deltas must be finite")

    pan_delta_radians = math.radians(pan_delta_degrees)
    tilt_delta_radians = math.radians(tilt_delta_degrees)
    if not math.isfinite(pan_delta_radians) or not math.isfinite(tilt_delta_radians):
        raise ValueError("coordinate deltas must be finite")

    start_tilt_phase_degrees = math.remainder(start.tilt_degrees, 180.0)
    nearest_pole_degrees = 90.0 if start_tilt_phase_degrees >= 0.0 else -90.0
    start_pole_offset_radians = math.radians(start_tilt_phase_degrees - nearest_pole_degrees)
    if tilt_delta_degrees == 0.0:
        return abs(pan_delta_radians * math.sin(start_pole_offset_radians))

    absolute_tilt_delta_degrees = abs(tilt_delta_degrees)
    full_periods = math.floor(absolute_tilt_delta_degrees / 180.0)
    tilt_direction = math.copysign(1.0, tilt_delta_degrees)

    if full_periods == 0:
        def speed_at_fraction(fraction: float) -> float:
            cosine_magnitude = abs(
                math.sin(start_pole_offset_radians + tilt_delta_radians * fraction)
            )
            return math.hypot(tilt_delta_radians, pan_delta_radians * cosine_magnitude)

        return _adaptive_simpson(speed_at_fraction, 0.0, 1.0)

    pan_per_tilt_radian = abs(pan_delta_degrees / tilt_delta_degrees)
    one_period = _adaptive_simpson(
        lambda angle: math.hypot(1.0, pan_per_tilt_radian * math.cos(angle)),
        0.0,
        math.pi,
    )
    length_parts = [float(full_periods) * one_period]

    remainder_degrees = math.fmod(absolute_tilt_delta_degrees, 180.0)
    if remainder_degrees != 0.0:
        remainder_radians = math.radians(remainder_degrees)

        def remainder_speed(angle_progress: float) -> float:
            cosine_magnitude = abs(
                math.sin(start_pole_offset_radians + tilt_direction * angle_progress)
            )
            return math.hypot(1.0, pan_per_tilt_radian * cosine_magnitude)

        length_parts.append(_adaptive_simpson(remainder_speed, 0.0, remainder_radians))

    try:
        length = math.fsum(length_parts)
    except OverflowError as exc:
        raise ValueError("coordinate segment length is not finite") from exc
    if not math.isfinite(length):
        raise ValueError("coordinate segment length is not finite")
    return length


def _adaptive_simpson(
    function: Callable[[float], float],
    start: float,
    end: float,
    *,
    relative_tolerance: float = 1e-10,
    absolute_tolerance: float = 1e-12,
) -> float:
    """Integrate a smooth scalar function deterministically on a short interval."""

    # Keep this private and narrowly scoped: all callers integrate the smooth
    # spherical metric over at most one half-turn of Tilt.
    if start == end:
        return 0.0

    midpoint = (start + end) / 2.0
    start_value = function(start)
    midpoint_value = function(midpoint)
    end_value = function(end)
    whole = (end - start) * (start_value + 4.0 * midpoint_value + end_value) / 6.0
    if not math.isfinite(whole):
        raise ValueError("coordinate path integral is not finite")

    stack = [
        (start, end, start_value, midpoint_value, end_value, whole, 0, absolute_tolerance)
    ]
    accepted: list[float] = []
    while stack:
        left, right, f_left, f_mid, f_right, estimate, depth, tolerance = stack.pop()
        mid = (left + right) / 2.0
        left_mid = (left + mid) / 2.0
        right_mid = (mid + right) / 2.0
        f_left_mid = function(left_mid)
        f_right_mid = function(right_mid)
        left_estimate = (mid - left) * (f_left + 4.0 * f_left_mid + f_mid) / 6.0
        right_estimate = (right - mid) * (f_mid + 4.0 * f_right_mid + f_right) / 6.0
        refined = left_estimate + right_estimate
        error = abs(refined - estimate)
        allowed_error = max(tolerance, relative_tolerance * abs(refined))

        if error <= 15.0 * allowed_error:
            accepted.append(refined + (refined - estimate) / 15.0)
        elif depth >= 30:
            raise ValueError("coordinate path integral did not converge")
        else:
            half_tolerance = tolerance / 2.0
            next_depth = depth + 1
            stack.append(
                (
                    mid,
                    right,
                    f_mid,
                    f_right_mid,
                    f_right,
                    right_estimate,
                    next_depth,
                    half_tolerance,
                )
            )
            stack.append(
                (
                    left,
                    mid,
                    f_left,
                    f_left_mid,
                    f_mid,
                    left_estimate,
                    next_depth,
                    half_tolerance,
                )
            )

    try:
        result = math.fsum(accepted)
    except OverflowError as exc:
        raise ValueError("coordinate path integral is not finite") from exc
    if not math.isfinite(result):
        raise ValueError("coordinate path integral is not finite")
    return result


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
