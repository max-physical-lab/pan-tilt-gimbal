"""Virtual-time gimbal: lets every runner, the recorder and the analysis run end to end with no hardware.

It models only what the benchmark observes: paths planned by the runtime's own coordinated planner (the same code
the control API runs, so durations, peaks and trajectories match the real thing), retargets replanned as a
quintic from the current kinematic state to a stationary pose (the real planner's contract), a first-order drive
lag, 0x35 encoder quantisation in an unaligned raw frame, optional injected ripple (to prove the roughness metrics
react), and motor power that grows with speed. Time advances only in ``sleep``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from gimbalctl.motion.coordinated_planner import CoordinatedWaypointPlanner
from gimbalctl.motion.pointing_geometry import normalized_pan_tilt_curve_length_radians, path_duration_from_reference
from gimbalctl.motion.value_types import AxisLimits

from benchmark.port import AXES, COUNTS_PER_MOTOR_REV, GEAR_RATIO, BenchmarkError, PathPlan, PowerReading, SetupLost

ENCODER_PERIOD_S = 0.005
COMMAND_PERIOD_S = 0.01
STEP_S = 0.001
SETTLE_S = 0.3
RAW_OFFSET_COUNTS = {1: 123456, 2: -98765}
MIN_REPLAN_S = 0.25  # shortest replanned move, so a carrot stream always finds an active path


@dataclass(frozen=True)
class _Segment:
    """Two axes, each a polynomial in ``tau`` seconds since ``t0`` (coefficients low to high order)."""

    t0: float
    duration: float
    coeffs: np.ndarray  # (2, order + 1)

    def at(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        tau = min(max(t - self.t0, 0.0), self.duration)
        pos, vel, acc = np.zeros(2), np.zeros(2), np.zeros(2)
        for axis in range(2):
            poly = np.polynomial.Polynomial(self.coeffs[axis])
            pos[axis] = poly(tau)
            if t < self.t0 + self.duration:
                vel[axis], acc[axis] = poly.deriv(1)(tau), poly.deriv(2)(tau)
        return pos, vel, acc

    def peaks(self) -> np.ndarray:
        """(2, 3) maxima of |velocity|, |acceleration|, |jerk| over the segment."""
        tau = np.linspace(0.0, self.duration, 400)
        out = np.zeros((2, 3))
        for axis in range(2):
            poly = np.polynomial.Polynomial(self.coeffs[axis])
            out[axis] = [np.abs(poly.deriv(k)(tau)).max() for k in (1, 2, 3)]
        return out


@dataclass(frozen=True)
class _Planned:
    """A path planned by the runtime's own planner, started at ``t0``."""

    t0: float
    planner: CoordinatedWaypointPlanner

    @property
    def duration(self) -> float:
        return self.planner.duration_seconds

    def at(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        sample = self.planner.sample(min(max(t - self.t0, 0.0), self.duration))
        return tuple(np.array([sample[node][k] for node in (1, 2)]) for k in range(3))  # type: ignore[return-value]

    def peaks(self) -> np.ndarray:
        return np.array([self.planner.planned_peaks[node] for node in (1, 2)])


def _quintic(pos: np.ndarray, vel: np.ndarray, acc: np.ndarray, goal: np.ndarray, t0: float, duration: float) -> _Segment:
    d = duration
    matrix = np.array([
        [1, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0], [0, 0, 2, 0, 0, 0],
        [1, d, d**2, d**3, d**4, d**5], [0, 1, 2 * d, 3 * d**2, 4 * d**3, 5 * d**4], [0, 0, 2, 6 * d, 12 * d**2, 20 * d**3],
    ], dtype=float)
    coeffs = np.stack([np.linalg.solve(matrix, [pos[a], vel[a], acc[a], goal[a], 0.0, 0.0]) for a in range(2)])
    return _Segment(t0, duration, coeffs)


@dataclass
class SimGimbal:
    drive_lag_s: float = 0.03
    ripple_deg: float = 0.0
    ripple_hz: float = 30.0
    powered: bool = True
    retarget_latency_s: float = 0.0  # the real runtime spends ~150 ms planning each latest-wins retarget
    now: float = 1000.0
    log: list[str] = field(default_factory=list)

    def __post_init__(self) -> None:
        self._ref = {1: False, 2: False}
        self._enabled = {1: self.powered, 2: self.powered}
        self._limits: dict[int, tuple[float, float, float]] = {}
        self._auto_return = {1: 0, 2: 0}
        self._segments: list[_Segment | _Planned] = []
        self._settle_until = 0.0
        self._pose, self._vel, self._acc = np.zeros(2), np.zeros(2), np.zeros(2)
        self._plant = np.zeros(2)
        self._path_started = False
        self._enc_rows: dict[int, list] = {1: [], 2: []}
        self._cmd_rows: dict[int, list] = {1: [], 2: []}
        self._next_enc = self._next_cmd = self.now
        self._power = PowerReading(self.now, {1: 2.0, 2: 4.0})

    # -- time --------------------------------------------------------------------------------------------------
    def clock(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        end = self.now + seconds
        while self.now < end - 1e-12:
            self._step(min(STEP_S, end - self.now))

    def _step(self, dt: float) -> None:
        self.now += dt
        if self._segments:
            current = next((s for s in self._segments if self.now < s.t0 + s.duration), self._segments[-1])
            self._pose, self._vel, self._acc = current.at(self.now)
            if self.now >= self._segments[-1].t0 + self._segments[-1].duration:
                self._segments = []
                self._settle_until = self.now + SETTLE_S
                self._vel, self._acc = np.zeros(2), np.zeros(2)
        self._plant += (self._pose - self._plant) * (1.0 - math.exp(-dt / self.drive_lag_s))
        if self.now >= self._next_cmd:
            self._next_cmd += COMMAND_PERIOD_S
            if self._segments:
                for axis, node in enumerate(AXES):
                    self._cmd_rows[node].append({"sequence": len(self._cmd_rows[node]) + 1, "monotonic": self.now, "position_degrees": float(self._pose[axis])})
        if self.now >= self._next_enc:
            self._next_enc += ENCODER_PERIOD_S
            for axis, node in enumerate(AXES):
                if not self._auto_return[node] or not self._path_started:  # the runtime traces 0x35 rows only from the first path on
                    continue
                degrees = float(self._plant[axis]) + self.ripple_deg * math.sin(2 * math.pi * self.ripple_hz * self.now)
                counts = round(degrees * GEAR_RATIO[node] / 360.0 * COUNTS_PER_MOTOR_REV) + RAW_OFFSET_COUNTS[node]
                self._enc_rows[node].append({
                    "sequence": len(self._enc_rows[node]) + 1, "sample_kind": "raw_encoder_0x35_telemetry", "status": "ok",
                    "monotonic": self.now, "raw_encoder_counts_0x35": counts, "stream_generation": 1,
                })
        speed = np.abs(self._vel)
        self._power = PowerReading(self.now, {n: 2.0 * n + 0.01 * speed[n - 1] for n in AXES})

    # -- reads -------------------------------------------------------------------------------------------------
    def status(self) -> dict:
        return {
            "motor_power": {"enabled": self.powered}, "readiness": {"state": "ready" if self.powered else "off"},
            "axes": [{"node_id": n, "online": self.powered, "can_enabled": self._enabled[n], "collision": False} for n in AXES],
        }

    def power(self) -> PowerReading | None:
        return self._power

    def path_state(self) -> str | None:
        if self._segments:
            return "running"
        return "awaiting_encoder_settle" if self.now < self._settle_until else None

    def encoder_rows(self, node: int, after: int):
        rows = self._enc_rows[node][after:after + 4096]
        return rows, after + len(rows)

    def command_rows(self, node: int, after: int):
        rows = self._cmd_rows[node][after:after + 4096]
        return rows, after + len(rows)

    # -- planning ----------------------------------------------------------------------------------------------
    def _planner(self, waypoints, t_ref_s: float) -> CoordinatedWaypointPlanner | None:
        """The runtime's planner for ``waypoints`` from the held pose at ``T_ref``; None if the pose is already the target."""
        goals = [tuple(float(x) for x in waypoint) for waypoint in waypoints]
        if all(math.hypot(g[0] - self._pose[0], g[1] - self._pose[1]) < 1e-9 for g in goals):
            return None
        defaults = (360.0, 5000.0, 60000.0)  # the hard profile, when a run has not configured limits
        limits = {n: AxisLimits(*self._limits.get(n, defaults), -1e6, 1e6) for n in AXES}
        start = {n: float(self._pose[n - 1]) for n in AXES}
        destinations = [dict(zip(AXES, goal)) for goal in goals]
        try:
            planner = CoordinatedWaypointPlanner(limits, start, destinations)
            length = normalized_pan_tilt_curve_length_radians(planner, pan_axis=1, tilt_axis=2)
            return CoordinatedWaypointPlanner(limits, start, destinations, requested_duration_seconds=path_duration_from_reference(length, reference_time_seconds=t_ref_s))
        except ValueError as exc:
            raise BenchmarkError(f"sim: the planner refuses this path: {exc}") from exc

    @staticmethod
    def _plan_of(planner: CoordinatedWaypointPlanner | None) -> PathPlan:
        if planner is None:
            return PathPlan(0.0, 0.0, {n: (0.0, 0.0, 0.0) for n in AXES})
        return PathPlan(planner.duration_seconds, planner.minimum_duration_seconds, {n: tuple(planner.planned_peaks[n]) for n in AXES})

    def preview(self, pan, tilt, t_ref_s, rate_hz) -> PathPlan:
        return self._plan_of(self._planner([(pan, tilt)], t_ref_s))

    def start_path(self, waypoints, t_ref_s, rate_hz) -> PathPlan:
        if not all(self._ref.values()):
            raise BenchmarkError("sim: position reference not captured")
        waited = 0.0
        while self.path_state() is not None:  # like the real API client, wait for the previous path to finish settling
            if waited > 30.0:
                raise BenchmarkError("sim: axes did not settle")
            self.sleep(0.05)
            waited += 0.05
        planner = self._planner(waypoints, t_ref_s)
        self._segments = [_Planned(self.now, planner)] if planner is not None else []
        self._path_started = True
        return self._plan_of(planner)

    def _replan_to_rest(self, goal_for, *, strict: bool = True) -> None:
        """Shortest quintic from the current kinematic state to rest within the planner limits; ``goal_for(T)`` gives the rest pose.

        Like the real planner, a state it cannot leave within the limits has no solution (``strict``); a stop command
        is not a plan and always succeeds.
        """
        duration = MIN_REPLAN_S
        for _ in range(200 if strict else 1):
            segment = _quintic(self._pose, self._vel, self._acc, goal_for(duration), self.now, duration)
            peaks = segment.peaks()
            # A replan cannot undo the state it starts from, so the ceilings are never below the present velocity/acceleration.
            if not strict or all(
                np.all(peaks[node - 1] <= np.maximum(self._limits.get(node, (1e9,) * 3), (abs(self._vel[node - 1]), abs(self._acc[node - 1]), 0.0)))
                for node in AXES
            ):
                self._segments = [segment]
                return
            duration *= 1.05
        raise BenchmarkError("sim: could not find a shared-time retarget within configured limits")

    def retarget(self, pan, tilt) -> None:
        if self.retarget_latency_s:
            self.sleep(self.retarget_latency_s)
        if not self._segments:
            raise BenchmarkError("sim: latest-wins requires a running coordinated path")
        goal = np.array([pan, tilt], dtype=float)
        self._replan_to_rest(lambda _duration: goal)

    def cancel_path(self) -> None:
        if self._segments:
            pose, vel = self._pose.copy(), self._vel.copy()
            self._replan_to_rest(lambda duration: pose + vel * duration / 2.0, strict=False)  # a constant-deceleration stop distance

    # -- configuration -----------------------------------------------------------------------------------------
    def enable_axis(self, node: int) -> None:
        self._enabled[node] = True

    def set_encoder_auto_return(self, node: int, period_ms: int) -> None:
        self._auto_return[node] = period_ms

    def capture_reference(self, node: int) -> None:
        self._ref[node] = True
        self._pose[node - 1] = self._plant[node - 1] = 0.0
        self._path_started = False
        self._enc_rows[node].clear()  # like the real runtime, a new reference empties the trace rings and restarts their sequences
        self._cmd_rows[node].clear()

    def confirm_enabled(self) -> None:
        if not all(self._enabled.values()):
            raise SetupLost("sim: an axis lost its enable ack")

    def set_limits(self, node: int, velocity_dps: float, acceleration_dps2: float, jerk_dps3: float) -> None:
        if not self._ref[node]:
            raise BenchmarkError("sim: limits need a captured reference")
        self._limits[node] = (velocity_dps, acceleration_dps2, jerk_dps3)

    def release(self, node: int) -> None:
        if self._segments:
            raise BenchmarkError("sim: axis still moving")
        self._ref[node] = False
        self._limits.pop(node, None)
