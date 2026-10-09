"""Pure shared-time planning through coordinated multi-axis waypoints."""

from __future__ import annotations

import math
from bisect import bisect_right
from collections.abc import Mapping, Sequence

from gimbalctl.motion.value_types import AxisLimits
from gimbalctl.motion.trajectory_polynomial import polynomial_derivative as _polynomial_derivative
from gimbalctl.motion.trajectory_polynomial import polynomial_from_boundary as _polynomial_from_boundary



class CoordinatedWaypointPlanner:
    """Time-scale an interpolating two-axis path through exact waypoints.

    Each axis uses a seventh-order polynomial between route points. Shared
    waypoint derivatives make position, velocity, acceleration, and jerk
    continuous across segments. A single time scale is then chosen from the
    most restrictive axis velocity, acceleration, or jerk limit. This keeps
    both axes on one clock while preserving their independent limits.

    This is a fixed-path time-scaling planner: it minimizes duration for the
    selected polynomial path shape; it does not optimize an acceleration
    variance objective or claim that the selected geometric path is globally
    time-optimal.
    """

    MAX_DESTINATIONS = 64
    PROFILE_SAMPLES_PER_SEGMENT = 1000
    TIME_SCALE_MARGIN = 1.002

    def __init__(
        self,
        limits_by_axis: Mapping[int, AxisLimits],
        start_position_by_axis: Mapping[int, float],
        destinations: Sequence[Mapping[int, float]],
        *,
        requested_duration_seconds: float | None = None,
    ) -> None:
        if not limits_by_axis:
            raise ValueError("at least one axis limit is required")
        self.axes = tuple(sorted(limits_by_axis))
        if set(start_position_by_axis) != set(self.axes):
            raise ValueError("start positions must be provided for every planned axis")
        if not isinstance(destinations, Sequence) or isinstance(destinations, (str, bytes)):
            raise ValueError("destinations must be a sequence of waypoint maps")
        if not 1 <= len(destinations) <= self.MAX_DESTINATIONS:
            raise ValueError(f"destination count must be between 1 and {self.MAX_DESTINATIONS}")

        self.limits_by_axis = dict(limits_by_axis)
        points: list[dict[int, float]] = []
        start: dict[int, float] = {}
        for axis in self.axes:
            value = self._finite_position(start_position_by_axis[axis], f"start axis {axis}")
            self.limits_by_axis[axis].validate_angle(value)
            start[axis] = value
        points.append(start)

        for index, destination in enumerate(destinations):
            if not isinstance(destination, Mapping) or set(destination) != set(self.axes):
                raise ValueError(f"waypoint {index + 1} must contain exactly the planned axes")
            point = {}
            for axis in self.axes:
                value = self._finite_position(destination[axis], f"waypoint {index + 1} axis {axis}")
                self.limits_by_axis[axis].validate_angle(value)
                point[axis] = value
            if all(abs(point[axis] - points[-1][axis]) <= 1e-12 for axis in self.axes):
                raise ValueError(f"waypoint {index + 1} duplicates the previous position")
            points.append(point)
        self.points = tuple(points)

        base_durations = []
        for first, second in zip(self.points, self.points[1:]):
            duration = max(
                abs(second[axis] - first[axis])
                / self.limits_by_axis[axis].max_velocity_dps
                for axis in self.axes
            )
            if not math.isfinite(duration):
                raise ValueError("waypoint distance is too large to plan")
            base_durations.append(max(0.05, duration))
        self._base_durations = tuple(base_durations)
        base_total_duration = sum(self._base_durations)
        if not math.isfinite(base_total_duration) or base_total_duration <= 0.0:
            raise ValueError("waypoint path duration is outside the supported numeric range")
        self._base_total_duration = base_total_duration
        self._base_knot_velocities = {
            axis: self._waypoint_velocities(axis) for axis in self.axes
        }
        self._coefficients: dict[int, tuple[tuple[float, ...], ...]] = {}
        for axis in self.axes:
            axis_coefficients = []
            for index, duration in enumerate(self._base_durations):
                axis_coefficients.append(
                    _polynomial_from_boundary(
                        (
                            self.points[index][axis],
                            self._base_knot_velocities[axis][index] * duration,
                            0.0,
                            0.0,
                        ),
                        (
                            self.points[index + 1][axis],
                            self._base_knot_velocities[axis][index + 1] * duration,
                            0.0,
                            0.0,
                        ),
                        1.0,
                    )
                )
            self._coefficients[axis] = tuple(axis_coefficients)

        base_peaks = self._measure_peaks()
        required_scale = 1.0
        for axis in self.axes:
            limits = self.limits_by_axis[axis]
            peak_velocity, peak_acceleration, peak_jerk = base_peaks[axis]
            required_scale = max(
                required_scale,
                peak_velocity / limits.max_velocity_dps,
                math.sqrt(peak_acceleration / limits.max_acceleration_dps2),
                (peak_jerk / limits.max_jerk_dps3) ** (1.0 / 3.0),
            )
        self.minimum_duration_seconds = (
            base_total_duration * required_scale * self.TIME_SCALE_MARGIN
        )
        if not math.isfinite(self.minimum_duration_seconds):
            raise ValueError("waypoint path minimum duration is outside the supported numeric range")
        if requested_duration_seconds is None:
            self.duration_policy = "limits"
            self.time_scale = required_scale * self.TIME_SCALE_MARGIN
        else:
            if (
                isinstance(requested_duration_seconds, bool)
                or not isinstance(requested_duration_seconds, (int, float))
            ):
                raise ValueError("requested_duration_seconds must be finite and positive")
            try:
                requested_duration_seconds = float(requested_duration_seconds)
            except OverflowError as exc:
                raise ValueError(
                    "requested_duration_seconds must be finite and positive"
                ) from exc
            if not math.isfinite(requested_duration_seconds) or requested_duration_seconds <= 0.0:
                raise ValueError("requested_duration_seconds must be finite and positive")
            self.duration_policy = "requested"
            self.time_scale = requested_duration_seconds / base_total_duration
        if not math.isfinite(self.time_scale) or self.time_scale <= 0.0:
            raise ValueError("requested duration is outside the supported numeric range")
        self.segment_durations = tuple(
            duration * self.time_scale for duration in self._base_durations
        )
        if any(not math.isfinite(duration) or duration <= 0.0 for duration in self.segment_durations):
            raise ValueError("requested duration is outside the supported numeric range")
        self._cumulative_times = []
        total = 0.0
        for duration in self.segment_durations:
            total += duration
            self._cumulative_times.append(total)
        self.duration_seconds = total
        if not math.isfinite(self.duration_seconds) or self.duration_seconds <= 0.0:
            raise ValueError("planned duration is outside the supported numeric range")
        try:
            self.planned_peaks = self._measure_peaks(scale=self.time_scale)
        except (OverflowError, ZeroDivisionError) as exc:
            raise ValueError("requested duration is outside the supported numeric range") from exc
        if any(
            not math.isfinite(value)
            for peaks in self.planned_peaks.values()
            for value in peaks
        ):
            raise ValueError("requested duration produces non-finite motion derivatives")
        self.full_stop_waypoint_indices = tuple(
            index
            for index in range(1, len(self.points) - 1)
            if all(
                abs(self._base_knot_velocities[axis][index]) <= 1e-9
                for axis in self.axes
            )
        )
        self.axis_stop_waypoint_indices = {
            axis: tuple(
                index
                for index in range(1, len(self.points) - 1)
                if abs(self._base_knot_velocities[axis][index]) <= 1e-9
            )
            for axis in self.axes
        }
        self._validate_path_envelope()

    @staticmethod
    def _finite_position(value: float, name: str) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a number")
        try:
            result = float(value)
        except OverflowError as exc:
            raise ValueError(f"{name} must be finite") from exc
        if not math.isfinite(result):
            raise ValueError(f"{name} must be finite")
        return result

    def _waypoint_velocities(self, axis: int) -> tuple[float, ...]:
        velocities = [0.0] * len(self.points)
        for index in range(1, len(self.points) - 1):
            before_duration = self._base_durations[index - 1]
            after_duration = self._base_durations[index]
            before = (
                self.points[index][axis] - self.points[index - 1][axis]
            ) / before_duration
            after = (
                self.points[index + 1][axis] - self.points[index][axis]
            ) / after_duration
            if abs(before) <= 1e-12 or abs(after) <= 1e-12 or before * after < 0:
                # Stop this axis at a waypoint if it reverses or has no motion
                # on either adjacent leg; assigning a tangent there would
                # pull it away from the requested path and make it turn back.
                velocities[index] = 0.0
            else:
                weight_before = 2.0 * after_duration + before_duration
                weight_after = after_duration + 2.0 * before_duration
                velocities[index] = (weight_before + weight_after) / (
                    weight_before / before + weight_after / after
                )
        return tuple(velocities)

    def _measure_peaks(
        self, *, scale: float = 1.0
    ) -> dict[int, tuple[float, float, float]]:
        peaks = {axis: [0.0, 0.0, 0.0] for axis in self.axes}
        sample_count = self.PROFILE_SAMPLES_PER_SEGMENT
        for segment_index, base_duration in enumerate(self._base_durations):
            duration = base_duration * scale
            for axis in self.axes:
                coefficients = self._coefficients[axis][segment_index]
                for sample_index in range(sample_count + 1):
                    normalized_time = sample_index / sample_count
                    for derivative in range(1, 4):
                        value = abs(
                            _polynomial_derivative(coefficients, normalized_time, derivative)
                            / duration**derivative
                        )
                        peaks[axis][derivative - 1] = max(
                            peaks[axis][derivative - 1], value
                        )
        return {axis: tuple(values) for axis, values in peaks.items()}

    def _validate_path_envelope(self) -> None:
        for segment_index, duration in enumerate(self.segment_durations):
            coefficients_by_axis = {
                axis: self._coefficients[axis][segment_index]
                for axis in self.axes
            }
            for sample_index in range(self.PROFILE_SAMPLES_PER_SEGMENT + 1):
                normalized_time = sample_index / self.PROFILE_SAMPLES_PER_SEGMENT
                for axis in self.axes:
                    position = _polynomial_derivative(
                        coefficients_by_axis[axis], normalized_time, 0
                    )
                    self.limits_by_axis[axis].validate_angle(position)

    def sample(self, elapsed_seconds: float) -> dict[int, tuple[float, float, float, float]]:
        """Return (position, velocity, acceleration, jerk) for every axis."""

        if not math.isfinite(elapsed_seconds):
            raise ValueError("elapsed time must be finite")
        if elapsed_seconds <= 0.0:
            return {
                axis: (self.points[0][axis], 0.0, 0.0, 0.0)
                for axis in self.axes
            }
        if elapsed_seconds >= self.duration_seconds:
            return {
                axis: (self.points[-1][axis], 0.0, 0.0, 0.0)
                for axis in self.axes
            }

        segment_index = bisect_right(self._cumulative_times, elapsed_seconds)
        segment_start = (
            0.0 if segment_index == 0 else self._cumulative_times[segment_index - 1]
        )
        duration = self.segment_durations[segment_index]
        normalized_time = (elapsed_seconds - segment_start) / duration
        return {
            axis: tuple(
                _polynomial_derivative(
                    self._coefficients[axis][segment_index],
                    normalized_time,
                    derivative,
                )
                / duration**derivative
                for derivative in range(4)
            )
            for axis in self.axes
        }

    @property
    def normalized_segment_boundaries(self) -> tuple[float, ...]:
        """Return planner knot times normalized to the fixed path's duration.

        The boundaries depend on waypoint geometry and configured velocity
        limits, not the requested global duration. This lets path metrics
        integrate each polynomial segment without crossing a knot.
        """

        cumulative: list[float] = [0.0]
        elapsed = 0.0
        for duration in self._base_durations:
            elapsed += duration
            cumulative.append(elapsed / self._base_total_duration)
        cumulative[-1] = 1.0
        if any(right <= left for left, right in zip(cumulative, cumulative[1:])):
            raise ValueError("normalized segment boundary is below representable precision")
        return tuple(cumulative)

    def sample_normalized(
        self, progress: float
    ) -> dict[int, tuple[float, float, float, float]]:
        """Sample the same fixed path on normalized time ``progress`` in [0, 1].

        Returned derivatives are with respect to normalized time, so velocity,
        acceleration, and jerk are multiplied by duration to powers 1, 2,
        and 3 respectively. Positions are invariant when only the requested
        global duration changes.
        """

        if isinstance(progress, bool) or not isinstance(progress, (int, float)):
            raise ValueError("normalized progress must be finite and between 0 and 1")
        try:
            progress = float(progress)
        except OverflowError as exc:
            raise ValueError("normalized progress must be finite and between 0 and 1") from exc
        if not math.isfinite(progress) or not 0.0 <= progress <= 1.0:
            raise ValueError("normalized progress must be finite and between 0 and 1")
        try:
            duration = self.duration_seconds
            scale_factors = (1.0, duration, duration**2, duration**3)
            elapsed = progress * duration
        except OverflowError as exc:
            raise ValueError("normalized sample is outside the supported numeric range") from exc
        if not all(math.isfinite(value) for value in (*scale_factors, elapsed)):
            raise ValueError("normalized sample is outside the supported numeric range")
        normalized = {
            axis: tuple(
                value * scale_factors[derivative]
                for derivative, value in enumerate(kinematics)
            )
            for axis, kinematics in self.sample(elapsed).items()
        }
        if any(
            not math.isfinite(value)
            for kinematics in normalized.values()
            for value in kinematics
        ):
            raise ValueError("normalized sample is outside the supported numeric range")
        return normalized

    def snapshot(self) -> dict[str, object]:
        return {
            "duration_seconds": self.duration_seconds,
            "duration_policy": self.duration_policy,
            "minimum_duration_seconds_from_configured_limits": self.minimum_duration_seconds,
            "time_scale": self.time_scale,
            "waypoint_count": len(self.points) - 1,
            "waypoints": [dict(point) for point in self.points[1:]],
            "segment_durations_seconds": list(self.segment_durations),
            "segment_duration_fractions": [
                duration / self.duration_seconds for duration in self.segment_durations
            ],
            "planned_peaks_by_axis": {
                str(axis): {
                    "velocity_degrees_per_second": peaks[0],
                    "acceleration_degrees_per_second_squared": peaks[1],
                    "jerk_degrees_per_second_cubed": peaks[2],
                    "velocity_cap_degrees_per_second": self.limits_by_axis[axis].max_velocity_dps,
                    "velocity_cap_reached": peaks[0] >= 0.9 * self.limits_by_axis[axis].max_velocity_dps,
                }
                for axis, peaks in self.planned_peaks.items()
            },
            "full_stop_waypoint_indices": list(self.full_stop_waypoint_indices),
            "axis_stop_waypoint_indices": {
                str(axis): list(indices)
                for axis, indices in self.axis_stop_waypoint_indices.items()
            },
            "endpoints_stopped": True,
        }
