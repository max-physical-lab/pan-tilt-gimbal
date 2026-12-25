"""How far a planned pan/tilt path moves the line of sight, and how long T_ref makes it take.

Pan is azimuth around the vertical axis and tilt is elevation above the
horizontal plane, both in degrees from the captured reference. Lengths are
radians on the unit sphere along the planner's own curve, so full turns count.
This is a nominal metric: it models neither camera roll nor calibrated
world-frame optics, and it enforces no axis limits.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from numbers import Real

from gimbalctl.motion.coordinated_planner import CoordinatedWaypointPlanner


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
