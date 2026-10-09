"""Pure single-axis jerk-limited trajectory planning."""

from __future__ import annotations

import math

from gimbalctl.motion.profiles import _JerkPhase, _SCurveSegment, _Segment
from gimbalctl.motion.value_types import AxisLimits, MotionIntent, MotionMode, MotionReference
from gimbalctl.motion.trajectory_polynomial import polynomial_from_boundary as _polynomial_from_boundary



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

def _duration_candidates(*, initial: float):
    duration = max(initial, 0.05)
    for _ in range(55):
        if duration > 120:
            return
        yield duration
        duration *= 1.25
