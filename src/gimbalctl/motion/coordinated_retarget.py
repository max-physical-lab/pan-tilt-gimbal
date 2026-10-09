"""Pure shared-clock replanning from a moving Pan/Tilt kinematic state."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

from gimbalctl.motion.value_types import AxisLimits
from gimbalctl.motion.trajectory_polynomial import polynomial_derivative, polynomial_from_boundary


@dataclass(frozen=True, slots=True)
class KinematicState:
    position_deg: float
    velocity_dps: float
    acceleration_dps2: float
    jerk_dps3: float

    def as_tuple(self) -> tuple[float, float, float, float]:
        return (
            self.position_deg,
            self.velocity_dps,
            self.acceleration_dps2,
            self.jerk_dps3,
        )


class CoordinatedRetargetPlanner:
    """Find a shared-duration septic trajectory to one coupled static pose.

    The initial position, velocity, acceleration, and jerk are exact boundary
    conditions. The endpoint is stationary. A duration is accepted only when
    both axes satisfy their configured dynamic and soft-position limits over
    a dense deterministic sample grid.
    """

    MIN_DURATION_SECONDS = 0.05  # Five updates at the slowest supported 100 Hz tick.
    DURATION_GROWTH = 1.08
    MAX_SEARCH_DURATION_SECONDS = 3600.0
    MAX_SEARCH_DURATION_MULTIPLIER = 1024.0

    def __init__(
        self,
        limits_by_axis: Mapping[int, AxisLimits],
        start_by_axis: Mapping[int, KinematicState | Sequence[float]],
        destination_by_axis: Mapping[int, float],
    ) -> None:
        if not limits_by_axis:
            raise ValueError("at least one axis limit is required")
        self.axes = tuple(sorted(limits_by_axis))
        if set(start_by_axis) != set(self.axes) or set(destination_by_axis) != set(self.axes):
            raise ValueError("retarget state and destination must contain every planned axis")
        self.limits_by_axis = dict(limits_by_axis)
        self.start_by_axis = {
            axis: self._kinematic_state(start_by_axis[axis], axis)
            for axis in self.axes
        }
        self.destination_by_axis = {
            axis: self._finite_number(destination_by_axis[axis], f"axis {axis} destination")
            for axis in self.axes
        }
        self.points = (
            {axis: self.start_by_axis[axis].position_deg for axis in self.axes},
            dict(self.destination_by_axis),
        )
        for axis in self.axes:
            limits = self.limits_by_axis[axis]
            start = self.start_by_axis[axis]
            limits.validate_angle(start.position_deg)
            limits.validate_angle(self.destination_by_axis[axis])
            if abs(start.velocity_dps) > limits.max_velocity_dps:
                raise ValueError(f"axis {axis} initial velocity exceeds its configured limit")
            if abs(start.acceleration_dps2) > limits.max_acceleration_dps2:
                raise ValueError(f"axis {axis} initial acceleration exceeds its configured limit")
            if abs(start.jerk_dps3) > limits.max_jerk_dps3:
                raise ValueError(f"axis {axis} initial jerk exceeds its configured limit")

        self.duration_seconds, self._coefficients = self._find_feasible_duration()
        self.planned_peaks = self._measure_peaks()

    @staticmethod
    def _finite_number(value: object, name: str) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a finite number")
        try:
            result = float(value)
        except OverflowError as exc:
            raise ValueError(f"{name} must be finite") from exc
        if not math.isfinite(result):
            raise ValueError(f"{name} must be finite")
        return result

    @classmethod
    def _kinematic_state(
        cls, value: KinematicState | Sequence[float], axis: int
    ) -> KinematicState:
        if isinstance(value, KinematicState):
            raw = value.as_tuple()
        elif isinstance(value, Sequence) and not isinstance(value, (str, bytes)) and len(value) == 4:
            raw = tuple(value)
        else:
            raise ValueError(f"axis {axis} initial state must contain position, velocity, acceleration, and jerk")
        return KinematicState(
            *(cls._finite_number(item, f"axis {axis} initial state") for item in raw)
        )

    def _coefficients_for(self, duration: float) -> dict[int, tuple[float, ...]]:
        return {
            axis: polynomial_from_boundary(
                self.start_by_axis[axis].as_tuple(),
                (self.destination_by_axis[axis], 0.0, 0.0, 0.0),
                duration,
            )
            for axis in self.axes
        }

    def _find_feasible_duration(self) -> tuple[float, dict[int, tuple[float, ...]]]:
        previous_infeasible = 0.0
        duration_floor = self.MIN_DURATION_SECONDS
        for axis in self.axes:
            limits = self.limits_by_axis[axis]
            start = self.start_by_axis[axis]
            destination = self.destination_by_axis[axis]
            duration_floor = max(
                duration_floor,
                abs(destination - start.position_deg) / limits.max_velocity_dps,
                abs(start.velocity_dps) / limits.max_acceleration_dps2,
                math.sqrt(abs(start.acceleration_dps2) / limits.max_jerk_dps3),
            )
        duration = duration_floor
        search_limit = max(
            self.MAX_SEARCH_DURATION_SECONDS,
            duration_floor * self.MAX_SEARCH_DURATION_MULTIPLIER,
        )
        feasible_coefficients: dict[int, tuple[float, ...]] | None = None
        while duration <= search_limit and math.isfinite(duration):
            coefficients = self._coefficients_for(duration)
            if self._fits(coefficients, duration):
                feasible_coefficients = coefficients
                break
            previous_infeasible = duration
            duration *= self.DURATION_GROWTH
        if feasible_coefficients is None:
            raise ValueError("could not find a shared-time retarget within configured limits")

        # Refine the first feasible interval. Feasibility is checked again at
        # every step, so an envelope or derivative violation is never hidden
        # by the duration search.
        lower = previous_infeasible
        upper = duration
        for _ in range(18):
            candidate = (lower + upper) / 2.0
            coefficients = self._coefficients_for(candidate)
            if self._fits(coefficients, candidate):
                upper = candidate
                feasible_coefficients = coefficients
            else:
                lower = candidate
        return upper, feasible_coefficients

    def _fits(self, coefficients_by_axis: Mapping[int, tuple[float, ...]], duration: float) -> bool:
        for axis in self.axes:
            limits = self.limits_by_axis[axis]
            coefficients = coefficients_by_axis[axis]
            position_points = [0.0, 1.0, *_unit_interval_roots(_differentiate(coefficients))]
            positions = [polynomial_derivative(coefficients, point, 0) for point in position_points]
            if not all(math.isfinite(position) for position in positions):
                return False
            if limits.minimum_angle_deg is not None:
                assert limits.maximum_angle_deg is not None
                if any(
                    not limits.minimum_angle_deg - 1e-8
                    <= position
                    <= limits.maximum_angle_deg + 1e-8
                    for position in positions
                ):
                    return False
            for order, limit in (
                (1, limits.max_velocity_dps),
                (2, limits.max_acceleration_dps2),
                (3, limits.max_jerk_dps3),
            ):
                critical_points = [
                    0.0,
                    1.0,
                    *_unit_interval_roots(_differentiate_n(coefficients, order + 1)),
                ]
                peak = max(
                    abs(
                        polynomial_derivative(coefficients, point, order)
                        / duration**order
                    )
                    for point in critical_points
                )
                if not math.isfinite(peak) or peak > limit * 1.0000001:
                    return False
        return True

    def _measure_peaks(self) -> dict[int, tuple[float, float, float]]:
        peaks = {axis: [0.0, 0.0, 0.0] for axis in self.axes}
        for axis in self.axes:
            coefficients = self._coefficients[axis]
            for derivative in range(1, 4):
                critical_points = [
                    0.0,
                    1.0,
                    *_unit_interval_roots(_differentiate_n(coefficients, derivative + 1)),
                ]
                peaks[axis][derivative - 1] = max(
                    abs(
                        polynomial_derivative(coefficients, point, derivative)
                        / self.duration_seconds**derivative
                    )
                    for point in critical_points
                )
        return {axis: tuple(values) for axis, values in peaks.items()}

    def sample(self, elapsed_seconds: float) -> dict[int, tuple[float, float, float, float]]:
        if not math.isfinite(elapsed_seconds):
            raise ValueError("elapsed time must be finite")
        if elapsed_seconds <= 0.0:
            return {axis: state.as_tuple() for axis, state in self.start_by_axis.items()}
        if elapsed_seconds >= self.duration_seconds:
            return {
                axis: (self.destination_by_axis[axis], 0.0, 0.0, 0.0)
                for axis in self.axes
            }
        normalized_time = elapsed_seconds / self.duration_seconds
        return {
            axis: tuple(
                polynomial_derivative(self._coefficients[axis], normalized_time, derivative)
                / self.duration_seconds**derivative
                for derivative in range(4)
            )
            for axis in self.axes
        }

    def snapshot(self) -> dict[str, object]:
        return {
            "duration_seconds": self.duration_seconds,
            "duration_policy": "shortest_feasible_shared_time_from_current_state",
            "waypoint_count": 1,
            "waypoints": [dict(self.destination_by_axis)],
            "planned_peaks_by_axis": {
                str(axis): {
                    "velocity_degrees_per_second": peaks[0],
                    "acceleration_degrees_per_second_squared": peaks[1],
                    "jerk_degrees_per_second_cubed": peaks[2],
                    "velocity_cap_degrees_per_second": self.limits_by_axis[axis].max_velocity_dps,
                    "velocity_cap_reached": peaks[0]
                    >= 0.9 * self.limits_by_axis[axis].max_velocity_dps,
                }
                for axis, peaks in self.planned_peaks.items()
            },
            "endpoints_stopped": True,
            "retargeted_from_active_state": True,
        }


def _differentiate(coefficients: Sequence[float]) -> tuple[float, ...]:
    return tuple(power * coefficient for power, coefficient in enumerate(coefficients) if power)


def _differentiate_n(coefficients: Sequence[float], order: int) -> tuple[float, ...]:
    result = tuple(coefficients)
    for _ in range(order):
        if len(result) <= 1:
            return (0.0,)
        result = _differentiate(result)
    return result


def _unit_interval_roots(coefficients: Sequence[float]) -> tuple[float, ...]:
    """Isolate every real root of a low-degree polynomial in [0, 1]."""

    values = tuple(float(value) for value in coefficients)
    scale = max((abs(value) for value in values), default=0.0)
    if scale == 0.0:
        return ()
    while len(values) > 1 and abs(values[-1]) <= scale * 1e-15:
        values = values[:-1]
    degree = len(values) - 1
    if degree == 0:
        return ()
    if degree == 1:
        root = -values[0] / values[1]
        return (min(1.0, max(0.0, root)),) if -1e-14 <= root <= 1.0 + 1e-14 else ()

    critical = (0.0, *_unit_interval_roots(_differentiate(values)), 1.0)
    tolerance = max(scale * 1e-13, 1e-300)
    roots: list[float] = []
    for point in critical:
        if abs(_evaluate(values, point)) <= tolerance:
            roots.append(point)
    for left, right in zip(critical, critical[1:]):
        left_value = _evaluate(values, left)
        right_value = _evaluate(values, right)
        if (
            abs(left_value) <= tolerance
            or abs(right_value) <= tolerance
            or left_value * right_value > 0.0
        ):
            continue
        lo, hi = left, right
        lo_value = left_value
        for _ in range(80):
            midpoint = (lo + hi) / 2.0
            middle_value = _evaluate(values, midpoint)
            if middle_value == 0.0:
                lo = hi = midpoint
                break
            if lo_value * middle_value <= 0.0:
                hi = midpoint
            else:
                lo = midpoint
                lo_value = middle_value
        roots.append((lo + hi) / 2.0)
    roots.sort()
    unique: list[float] = []
    for root in roots:
        clamped = min(1.0, max(0.0, root))
        if not unique or abs(clamped - unique[-1]) > 1e-10:
            unique.append(clamped)
    return tuple(unique)


def _evaluate(coefficients: Sequence[float], value: float) -> float:
    result = 0.0
    for coefficient in reversed(coefficients):
        result = result * value + coefficient
    return result
