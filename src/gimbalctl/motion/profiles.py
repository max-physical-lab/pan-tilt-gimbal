"""Pure trajectory curve primitives used by the motion planners."""

from __future__ import annotations

from dataclasses import dataclass

from gimbalctl.motion.trajectory_polynomial import polynomial_derivative as _polynomial_derivative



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
