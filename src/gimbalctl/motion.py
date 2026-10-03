"""Transport-independent gimbal motion intents and smooth reference planning.

No CAN, GPIO, camera, or Pi hardware is touched here. Every mode produces the
same platform-space state ``(angle, angular rate, acceleration, jerk)``. This
deterministic core can be simulated and tested before an actuator adapter is
allowed to consume its references.
"""

from __future__ import annotations

import math
from bisect import bisect_right
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from enum import StrEnum


class MotionMode(StrEnum):
    ANGLE = "angle"
    CRUISE = "cruise"
    TRACK = "track"
    STOP = "stop"


@dataclass(frozen=True)
class AxisLimits:
    """Server-owned per-axis motion limits, never supplied by a client."""

    max_velocity_dps: float
    max_acceleration_dps2: float
    max_jerk_dps3: float
    minimum_angle_deg: float | None = None
    maximum_angle_deg: float | None = None

    def __post_init__(self) -> None:
        for name in ("max_velocity_dps", "max_acceleration_dps2", "max_jerk_dps3"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if (self.minimum_angle_deg is None) != (self.maximum_angle_deg is None):
            raise ValueError("soft angle limits must be configured as a pair")
        if self.minimum_angle_deg is not None:
            assert self.maximum_angle_deg is not None
            if not math.isfinite(self.minimum_angle_deg) or not math.isfinite(self.maximum_angle_deg):
                raise ValueError("soft angle limits must be finite")
            if self.minimum_angle_deg >= self.maximum_angle_deg:
                raise ValueError("minimum angle must be less than maximum angle")

    def validate_angle(self, angle_deg: float) -> None:
        if not math.isfinite(angle_deg):
            raise ValueError("angle target must be finite")
        if self.minimum_angle_deg is not None:
            assert self.maximum_angle_deg is not None
            if not self.minimum_angle_deg <= angle_deg <= self.maximum_angle_deg:
                raise ValueError("angle target is outside the configured soft limits")


@dataclass(frozen=True)
class MotionIntent:
    """One latest-wins command in platform degrees and degrees/second.

    ``valid_for_seconds`` begins at Pi receipt time. ANGLE is an accepted
    one-shot target; CRUISE and TRACK are leases and transition to a smooth
    stop when their updates expire. Sequence numbers are monotonic per axis
    across sources, so a delayed command cannot overwrite a newer mode.
    """

    axis: int
    sequence: int
    source: str
    mode: MotionMode
    target: float
    valid_for_seconds: float

    def __post_init__(self) -> None:
        if not isinstance(self.mode, MotionMode):
            raise ValueError("mode must be a MotionMode")
        if self.axis not in (1, 2):
            raise ValueError("axis must be 1 or 2")
        if self.sequence < 1:
            raise ValueError("sequence must be positive")
        if not self.source or len(self.source) > 64:
            raise ValueError("source must contain 1..64 characters")
        if not math.isfinite(self.target):
            raise ValueError("intent target must be finite")
        if not math.isfinite(self.valid_for_seconds) or not 0.05 <= self.valid_for_seconds <= 10:
            raise ValueError("valid_for_seconds must be between 0.05 and 10")
        if self.mode is MotionMode.STOP and self.target != 0:
            raise ValueError("stop intent target must be zero")


class IntentMailbox:
    """Per-axis ordered command ingress; networking never becomes the clock."""

    def __init__(self) -> None:
        self._latest_sequence: dict[int, int] = {}
        self._latest: dict[int, tuple[MotionIntent, float]] = {}

    def submit(self, intent: MotionIntent, *, received_at: float) -> bool:
        if not math.isfinite(received_at):
            raise ValueError("received_at must be finite monotonic time")
        if intent.sequence <= self._latest_sequence.get(intent.axis, 0):
            return False
        self._latest_sequence[intent.axis] = intent.sequence
        self._latest[intent.axis] = (intent, received_at)
        return True

    def latest(self, axis: int) -> tuple[MotionIntent, float] | None:
        if axis not in (1, 2):
            raise ValueError("axis must be 1 or 2")
        return self._latest.get(axis)


@dataclass(frozen=True)
class MotionReference:
    """A planned reference sample, not a claim about measured hardware state."""

    position_deg: float
    velocity_dps: float
    acceleration_dps2: float
    jerk_dps3: float
    active_mode: MotionMode
    target: float
    intent_sequence: int | None
    intent_age_seconds: float | None
    stale_transition: bool
    trajectory_duration_seconds: float
    trajectory_remaining_seconds: float


@dataclass
class _Segment:
    coefficients: tuple[float, ...]
    duration: float
    state_kind: str
    elapsed: float = 0.0

    def sample(self, elapsed: float) -> tuple[float, float, float, float]:
        t = min(self.duration, max(0.0, elapsed))
        normalized_time = t / self.duration
        values = tuple(
            _polynomial_derivative(self.coefficients, normalized_time, derivative)
            / self.duration**derivative
            for derivative in range(4)
        )
        return values


@dataclass(frozen=True)
class _JerkPhase:
    duration: float
    jerk_dps3: float


@dataclass
class _SCurveSegment:
    """Symmetric rest-to-rest profile with bounded, piecewise-constant jerk."""

    start_position_deg: float
    target_position_deg: float
    phases: tuple[_JerkPhase, ...]
    duration: float
    state_kind: str = "position"
    elapsed: float = 0.0

    def sample(self, elapsed: float) -> tuple[float, float, float, float]:
        if self.duration <= 0.0 or elapsed >= self.duration:
            # Summing phase durations can differ from the total by a few ULPs.
            # Clamp the exact endpoint so the terminal jerk cannot remain at
            # the last phase value and prevent encoder-feedback settling.
            return self.target_position_deg, 0.0, 0.0, 0.0
        t = min(self.duration, max(0.0, elapsed))
        position = self.start_position_deg
        velocity = 0.0
        acceleration = 0.0
        phase_start = 0.0
        for phase in self.phases:
            phase_end = phase_start + phase.duration
            if t < phase_end:
                dt = max(0.0, t - phase_start)
                position += (
                    velocity * dt
                    + 0.5 * acceleration * dt**2
                    + phase.jerk_dps3 * dt**3 / 6.0
                )
                velocity += acceleration * dt + 0.5 * phase.jerk_dps3 * dt**2
                acceleration += phase.jerk_dps3 * dt
                return position, velocity, acceleration, phase.jerk_dps3

            dt = phase.duration
            position += (
                velocity * dt
                + 0.5 * acceleration * dt**2
                + phase.jerk_dps3 * dt**3 / 6.0
            )
            velocity += acceleration * dt + 0.5 * phase.jerk_dps3 * dt**2
            acceleration += phase.jerk_dps3 * dt
            phase_start = phase_end

        return self.target_position_deg, 0.0, 0.0, 0.0


class JerkLimitedAxisPlanner:
    """Online bounded-dynamics trajectory generator for angle, cruise, and tracking.

    Rest-to-rest angle moves use a symmetric seven-phase S-curve with bounded
    jerk. Its position, velocity, and acceleration stay continuous at phase
    boundaries; jerk changes between bounded phase values. Replans from a
    nonzero state and continuously refreshed tracking targets use a seventh-
    order polynomial, matching angle/rate/acceleration/jerk at the replan
    boundary. Cruise uses a fifth-order velocity profile with acceleration and
    jerk continuity, then integrates that rate into the same position reference.
    New targets replan from the current reference state; old targets are
    replaced, never queued.

    This is the reference generator only. It intentionally does not claim
    closed-loop accuracy: the Pi actuator adapter must align fresh encoder/IMU
    measurements with each reference before sending any motor command.
    """

    def __init__(
        self,
        limits: AxisLimits,
        *,
        initial_position_deg: float,
        initial_velocity_dps: float = 0.0,
        initial_acceleration_dps2: float = 0.0,
        initial_jerk_dps3: float = 0.0,
    ) -> None:
        initial = (
            initial_position_deg,
            initial_velocity_dps,
            initial_acceleration_dps2,
            initial_jerk_dps3,
        )
        if not all(math.isfinite(value) for value in initial):
            raise ValueError("initial motion state must be finite")
        limits.validate_angle(initial_position_deg)
        if abs(initial_velocity_dps) > limits.max_velocity_dps:
            raise ValueError("initial velocity exceeds the configured axis limit")
        if abs(initial_acceleration_dps2) > limits.max_acceleration_dps2:
            raise ValueError("initial acceleration exceeds the configured axis limit")
        if abs(initial_jerk_dps3) > limits.max_jerk_dps3:
            raise ValueError("initial jerk exceeds the configured axis limit")

        self.limits = limits
        self.position_deg = initial_position_deg
        self.velocity_dps = initial_velocity_dps
        self.acceleration_dps2 = initial_acceleration_dps2
        self.jerk_dps3 = initial_jerk_dps3
        self._mode = MotionMode.STOP
        self._target = 0.0
        self._intent_sequence: int | None = None
        self._intent_received_at: float | None = None
        self._expires_at: float | None = None
        self._segment: _Segment | None = None
        self._profile_summary: dict[str, float | bool] | None = None

    def apply(self, intent: MotionIntent, *, received_at: float) -> None:
        if not math.isfinite(received_at):
            raise ValueError("received_at must be finite monotonic time")
        if intent.mode in (MotionMode.ANGLE, MotionMode.TRACK):
            self.limits.validate_angle(intent.target)
            segment = self._plan_position(
                intent.target,
                allow_rest_to_rest_s_curve=intent.mode is MotionMode.ANGLE,
            )
        elif intent.mode is MotionMode.CRUISE:
            if abs(intent.target) > self.limits.max_velocity_dps:
                raise ValueError("cruise target exceeds the configured axis speed limit")
            segment = self._plan_velocity(intent.target)
        else:
            segment = self._plan_velocity(0.0)

        self._mode = intent.mode
        self._target = intent.target
        self._intent_sequence = intent.sequence
        self._intent_received_at = received_at
        self._expires_at = (
            received_at + intent.valid_for_seconds
            if intent.mode in (MotionMode.CRUISE, MotionMode.TRACK)
            else None
        )
        self._segment = segment
        self._profile_summary = self._measure_profile(segment)

    def profile_summary(self) -> dict[str, float | bool] | None:
        """Return planned peaks for the active/latest segment, separate from telemetry."""

        return None if self._profile_summary is None else dict(self._profile_summary)

    def _measure_profile(
        self, segment: _Segment | _SCurveSegment
    ) -> dict[str, float | bool]:
        peaks = [0.0, 0.0, 0.0]
        if segment.duration > 0.0:
            for sample_index in range(1001):
                sample = segment.sample(segment.duration * sample_index / 1000)
                if isinstance(segment, _SCurveSegment):
                    values = (abs(sample[1]), abs(sample[2]), abs(sample[3]))
                elif segment.state_kind == "velocity":
                    # Velocity segments store the velocity profile in sample[0];
                    # its derivatives are acceleration and jerk.
                    values = (abs(sample[0]), abs(sample[1]), abs(sample[2]))
                else:
                    values = (abs(sample[1]), abs(sample[2]), abs(sample[3]))
                peaks = [max(previous, value) for previous, value in zip(peaks, values)]
        return {
            "duration_seconds": segment.duration,
            "peak_velocity_dps": peaks[0],
            "peak_acceleration_dps2": peaks[1],
            "peak_jerk_dps3": peaks[2],
            "velocity_cap_dps": self.limits.max_velocity_dps,
            "velocity_cap_reached": peaks[0] >= 0.9 * self.limits.max_velocity_dps,
        }

    def step(self, dt_seconds: float, *, now: float) -> MotionReference:
        if not math.isfinite(dt_seconds) or dt_seconds <= 0:
            raise ValueError("dt_seconds must be finite and positive")
        if not math.isfinite(now):
            raise ValueError("now must be finite monotonic time")
        dt = min(dt_seconds, 0.05)
        stale_transition_now = False

        if self._expires_at is not None and now >= self._expires_at:
            stop_segment = self._plan_velocity(0.0)
            self._mode = MotionMode.STOP
            self._target = 0.0
            self._expires_at = None
            self._segment = stop_segment
            stale_transition_now = True

        if self._mode is MotionMode.CRUISE:
            target_speed = self._cruise_speed_before_soft_limit(self._target)
            if target_speed != self._target:
                self._target = target_speed
                self._segment = self._plan_velocity(0.0)
                self._mode = MotionMode.STOP

        if self._segment is not None:
            self._segment.elapsed = min(
                self._segment.duration, self._segment.elapsed + dt
            )
            sample = self._segment.sample(self._segment.elapsed)
            if self._segment.state_kind == "velocity":
                previous_velocity = self.velocity_dps
                self.position_deg += 0.5 * (previous_velocity + sample[0]) * dt
                self.velocity_dps, self.acceleration_dps2, self.jerk_dps3 = sample[:3]
                self._enforce_position_limit()
            else:
                self.position_deg, self.velocity_dps, self.acceleration_dps2, self.jerk_dps3 = sample
            if self._segment.elapsed >= self._segment.duration:
                self._segment = None
        elif self._mode is MotionMode.CRUISE:
            self.position_deg += self.velocity_dps * dt

        return MotionReference(
            position_deg=self.position_deg,
            velocity_dps=self.velocity_dps,
            acceleration_dps2=self.acceleration_dps2,
            jerk_dps3=self.jerk_dps3,
            active_mode=self._mode,
            target=self._target,
            intent_sequence=self._intent_sequence,
            intent_age_seconds=(
                None
                if self._intent_received_at is None
                else max(0.0, now - self._intent_received_at)
            ),
            stale_transition=stale_transition_now,
            trajectory_duration_seconds=(
                0.0 if self._segment is None else self._segment.duration
            ),
            trajectory_remaining_seconds=(
                0.0
                if self._segment is None
                else max(0.0, self._segment.duration - self._segment.elapsed)
            ),
        )

    def _plan_position(
        self,
        target_deg: float,
        *,
        allow_rest_to_rest_s_curve: bool = True,
    ) -> _Segment | _SCurveSegment:
        start = (
            self.position_deg,
            self.velocity_dps,
            self.acceleration_dps2,
            self.jerk_dps3,
        )
        if allow_rest_to_rest_s_curve and all(
            abs(value) <= 1e-9 for value in start[1:]
        ):
            return self._plan_rest_to_rest_position(target_deg)
        end = (target_deg, 0.0, 0.0, 0.0)
        for duration in _duration_candidates(initial=0.05):
            coefficients = _polynomial_from_boundary(start, end, duration)
            segment = _Segment(coefficients, duration, state_kind="position")
            if self._segment_fits(segment, position=True):
                return segment
        raise ValueError("could not fit a smooth angle trajectory within configured limits")

    def _plan_rest_to_rest_position(self, target_deg: float) -> _SCurveSegment:
        distance = abs(target_deg - self.position_deg)
        if distance <= 1e-12:
            return _SCurveSegment(self.position_deg, target_deg, (), 0.0)

        direction = math.copysign(1.0, target_deg - self.position_deg)
        velocity_limit = self.limits.max_velocity_dps
        acceleration_limit = self.limits.max_acceleration_dps2
        jerk_limit = self.limits.max_jerk_dps3

        def acceleration_profile(peak_velocity: float) -> tuple[float, float, float]:
            jerk_time = min(
                acceleration_limit / jerk_limit,
                math.sqrt(peak_velocity / jerk_limit),
            )
            acceleration_time = max(
                0.0,
                peak_velocity / (jerk_limit * jerk_time) - jerk_time,
            )
            acceleration_duration = 2.0 * jerk_time + acceleration_time
            return jerk_time, acceleration_time, acceleration_duration

        jerk_time, acceleration_time, acceleration_duration = acceleration_profile(
            velocity_limit
        )
        distance_at_velocity_limit = velocity_limit * acceleration_duration
        if distance >= distance_at_velocity_limit:
            peak_velocity = velocity_limit
            cruise_time = (distance - distance_at_velocity_limit) / peak_velocity
        else:
            lower_velocity = 0.0
            upper_velocity = velocity_limit
            for _ in range(64):
                candidate_velocity = (lower_velocity + upper_velocity) / 2.0
                _candidate_jerk, _candidate_accel, candidate_duration = (
                    acceleration_profile(candidate_velocity)
                )
                if candidate_velocity * candidate_duration < distance:
                    lower_velocity = candidate_velocity
                else:
                    upper_velocity = candidate_velocity
            peak_velocity = (lower_velocity + upper_velocity) / 2.0
            jerk_time, acceleration_time, acceleration_duration = acceleration_profile(
                peak_velocity
            )
            cruise_time = 0.0

        signed_jerk = direction * jerk_limit
        phases = (
            _JerkPhase(jerk_time, signed_jerk),
            _JerkPhase(acceleration_time, 0.0),
            _JerkPhase(jerk_time, -signed_jerk),
            _JerkPhase(cruise_time, 0.0),
            _JerkPhase(jerk_time, -signed_jerk),
            _JerkPhase(acceleration_time, 0.0),
            _JerkPhase(jerk_time, signed_jerk),
        )
        duration = 2.0 * acceleration_duration + cruise_time
        return _SCurveSegment(
            self.position_deg,
            target_deg,
            phases,
            duration,
        )

    def _plan_velocity(self, target_dps: float) -> _Segment:
        start = (self.velocity_dps, self.acceleration_dps2, self.jerk_dps3)
        end = (target_dps, 0.0, 0.0)
        for duration in _duration_candidates(initial=0.05):
            coefficients = _polynomial_from_boundary(start, end, duration)
            segment = _Segment(coefficients, duration, state_kind="velocity")
            if self._segment_fits(segment, position=False):
                return segment
        raise ValueError("could not fit a smooth velocity trajectory within configured limits")

    def _segment_fits(self, segment: _Segment, *, position: bool) -> bool:
        limits = self.limits
        # Dense enough to catch the interior extrema of these low-order
        # polynomials, with a 1% margin against sample-grid underestimation.
        for sample_index in range(201):
            t = segment.duration * sample_index / 200
            value, velocity, acceleration, jerk = segment.sample(t)
            if position:
                rate, accel, jerk_value = velocity, acceleration, jerk
            else:
                rate, accel, jerk_value = value, velocity, acceleration
            if abs(rate) > limits.max_velocity_dps * 1.01:
                return False
            if abs(accel) > limits.max_acceleration_dps2 * 1.01:
                return False
            if abs(jerk_value) > limits.max_jerk_dps3 * 1.01:
                return False
            if position and limits.minimum_angle_deg is not None:
                assert limits.maximum_angle_deg is not None
                if not limits.minimum_angle_deg - 1e-6 <= value <= limits.maximum_angle_deg + 1e-6:
                    return False
        return True

    def _cruise_speed_before_soft_limit(self, requested_dps: float) -> float:
        minimum = self.limits.minimum_angle_deg
        maximum = self.limits.maximum_angle_deg
        if minimum is None or requested_dps == 0:
            return requested_dps
        assert maximum is not None
        if requested_dps > 0:
            remaining = maximum - self.position_deg
            current_toward_speed = max(0.0, self.velocity_dps)
        else:
            remaining = self.position_deg - minimum
            current_toward_speed = max(0.0, -self.velocity_dps)
        amax = self.limits.max_acceleration_dps2
        jmax = self.limits.max_jerk_dps3
        conservative_stop_distance = (
            current_toward_speed**2 / (2.0 * amax)
            + current_toward_speed * amax / jmax
            + amax**3 / (6.0 * jmax**2)
        )
        return 0.0 if remaining <= conservative_stop_distance else requested_dps

    def _enforce_position_limit(self) -> None:
        minimum = self.limits.minimum_angle_deg
        maximum = self.limits.maximum_angle_deg
        if minimum is None:
            return
        assert maximum is not None
        if self.position_deg < minimum:
            self.position_deg = minimum
            self.velocity_dps = max(0.0, self.velocity_dps)
            self.acceleration_dps2 = max(0.0, self.acceleration_dps2)
            self.jerk_dps3 = max(0.0, self.jerk_dps3)
        elif self.position_deg > maximum:
            self.position_deg = maximum
            self.velocity_dps = min(0.0, self.velocity_dps)
            self.acceleration_dps2 = min(0.0, self.acceleration_dps2)
            self.jerk_dps3 = min(0.0, self.jerk_dps3)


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


def _duration_candidates(*, initial: float):
    duration = max(initial, 0.05)
    for _ in range(55):
        if duration > 120:
            return
        yield duration
        duration *= 1.25


def _polynomial_from_boundary(
    start: tuple[float, ...], end: tuple[float, ...], duration: float
) -> tuple[float, ...]:
    """Solve normalized polynomial coefficients for endpoint derivatives."""

    if len(start) != len(end) or len(start) not in (3, 4):
        raise ValueError("trajectory boundary must contain 3 or 4 derivatives")
    boundary_order = len(start)
    degree = boundary_order * 2 - 1
    coefficients = [0.0] * (degree + 1)
    for derivative, value in enumerate(start):
        coefficients[derivative] = value * duration**derivative / math.factorial(derivative)

    matrix: list[list[float]] = []
    rhs: list[float] = []
    for derivative, end_value in enumerate(end):
        row = [
            _falling_factorial(power, derivative)
            for power in range(boundary_order, degree + 1)
        ]
        known = sum(
            coefficients[power] * _falling_factorial(power, derivative)
            for power in range(derivative, boundary_order)
        )
        matrix.append(row)
        rhs.append(end_value * duration**derivative - known)

    solved = _solve_linear_system(matrix, rhs)
    coefficients[boundary_order:] = solved
    return tuple(coefficients)


def _solve_linear_system(matrix: list[list[float]], rhs: list[float]) -> list[float]:
    size = len(rhs)
    augmented = [row[:] + [value] for row, value in zip(matrix, rhs)]
    for column in range(size):
        pivot = max(range(column, size), key=lambda row: abs(augmented[row][column]))
        if abs(augmented[pivot][column]) < 1e-14:
            raise ValueError("trajectory boundary matrix is singular")
        augmented[column], augmented[pivot] = augmented[pivot], augmented[column]
        scale = augmented[column][column]
        augmented[column] = [value / scale for value in augmented[column]]
        for row in range(size):
            if row == column:
                continue
            factor = augmented[row][column]
            augmented[row] = [
                value - factor * pivot_value
                for value, pivot_value in zip(augmented[row], augmented[column])
            ]
    return [augmented[row][-1] for row in range(size)]


def _polynomial_derivative(coefficients: tuple[float, ...], t: float, order: int) -> float:
    if order >= len(coefficients):
        return 0.0
    return sum(
        coefficient * _falling_factorial(power, order) * t ** (power - order)
        for power, coefficient in enumerate(coefficients)
        if power >= order
    )


def _falling_factorial(value: int, order: int) -> int:
    result = 1
    for factor in range(order):
        result *= value - factor
    return result
