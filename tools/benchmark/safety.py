"""Motion envelope, preflight and teardown: the gates every benchmark motion passes through.

The control API does not clamp a requested duration to the planner's own limits, so the *runner* is
responsible for refusing anything outside its envelope. Three layers, in order:
1. the envelope bounds the angle range and the kinematic peaks of what is asked (checked on the planner's
   own preview, before any motion command is sent);
2. the planner limits of both axes are set to the envelope, so retargeting can never exceed it;
3. a guard watches readiness and motor power while moving and aborts through ``teardown``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from benchmark.port import AXES, BenchmarkError, GimbalPort, PathPlan, PowerReading
from benchmark.sphere import PAN_WINDOW_DEG, TILT_WINDOW_DEG
from benchmark.trajectories import Limits, Reference, peaks

SETTLE_TIMEOUT_S = 20.0
RANGE_TOLERANCE_DEG = 1e-6  # float noise: a reference ending exactly on the range edge (one full turn) must not be refused for the last ulp


@dataclass(frozen=True)
class Envelope:
    """Largest motion a run may ask for, in Pan/Tilt degrees relative to the captured reference pose."""

    name: str
    limits: Limits
    pan_range_deg: tuple[float, float]
    tilt_range_deg: tuple[float, float]
    max_total_power_w: float = 60.0
    margin: float = 0.9  # a request may use at most this fraction of the limits

    def planner_limits(self, node: int) -> tuple[float, float, float]:
        """Velocity, acceleration and jerk limits a run configures on the runtime planner: the envelope's, times its margin.

        Margin-scaled so the planner never plans at a limit (a retarget from a state sitting on one has no solution).
        """
        i, limits = node - 1, self.limits
        return limits.velocity_dps[i] * self.margin, limits.acceleration_dps2[i] * self.margin, limits.jerk_dps3[i] * self.margin

    def contains(self, pan: float, tilt: float) -> bool:
        tol = RANGE_TOLERANCE_DEG
        return self.pan_range_deg[0] - tol <= pan <= self.pan_range_deg[1] + tol and self.tilt_range_deg[0] - tol <= tilt <= self.tilt_range_deg[1] + tol

    def check_pose(self, pan: float, tilt: float) -> None:
        if not self.contains(pan, tilt):
            raise BenchmarkError(f"pose (pan {pan:g}, tilt {tilt:g}) deg is outside the '{self.name}' envelope pan {self.pan_range_deg} x tilt {self.tilt_range_deg}")

    def check_peaks(self, plan: PathPlan) -> None:
        names = ("velocity", "acceleration", "jerk")
        ceilings = (self.limits.velocity_dps, self.limits.acceleration_dps2, self.limits.jerk_dps3)
        for node, found in plan.peaks.items():
            for name, value, ceiling in zip(names, found, (c[node - 1] for c in ceilings)):
                if value > ceiling * self.margin * 1.001:
                    raise BenchmarkError(f"planned {name} {value:.1f} on axis {node} exceeds {self.margin:.0%} of the '{self.name}' limit {ceiling:g}")

    def check_reference(self, reference: Reference) -> None:
        state = reference.sample(200.0)
        for axis, (lo, hi) in enumerate((self.pan_range_deg, self.tilt_range_deg)):
            if state.pos[:, axis].min() < lo - RANGE_TOLERANCE_DEG or state.pos[:, axis].max() > hi + RANGE_TOLERANCE_DEG:
                raise BenchmarkError(f"reference leaves the '{self.name}' {('pan', 'tilt')[axis]} range {lo:g}..{hi:g} deg")
        found = peaks(reference)
        for axis in range(2):
            for key, ceiling in (("velocity_dps", self.limits.velocity_dps), ("acceleration_dps2", self.limits.acceleration_dps2), ("jerk_dps3", self.limits.jerk_dps3)):
                if found[key][axis] > ceiling[axis] * self.margin * 1.001:
                    raise BenchmarkError(f"reference {key} {found[key][axis]:.1f} on axis {axis + 1} exceeds {self.margin:.0%} of the limit {ceiling[axis]:g}")


# Named speed profiles. Every profile may reach the whole sphere (Pan one full turn, Tilt pole to pole, both measured
# from the pose captured at the start: exactly sphere.PAN_WINDOW_DEG x TILT_WINDOW_DEG); the profiles differ only in
# how hard they drive. "hard" stresses the drive and is refused unless the operator asks for it by name.
FULL_PAN_DEG = PAN_WINDOW_DEG
FULL_TILT_DEG = TILT_WINDOW_DEG
PROFILES: dict[str, Envelope] = {
    "gentle": Envelope("gentle", Limits((60.0, 60.0), (300.0, 300.0), (3000.0, 3000.0)), FULL_PAN_DEG, FULL_TILT_DEG),
    "normal": Envelope("normal", Limits((180.0, 180.0), (1500.0, 1500.0), (15000.0, 15000.0)), FULL_PAN_DEG, FULL_TILT_DEG),
    "hard": Envelope("hard", Limits((360.0, 360.0), (5000.0, 5000.0), (60000.0, 60000.0)), FULL_PAN_DEG, FULL_TILT_DEG),
}


def preflight(port: GimbalPort) -> list[str]:
    """Reasons the gimbal is not ready for a benchmark; an empty list means go."""
    problems: list[str] = []
    try:
        status = port.status()
    except BenchmarkError as exc:
        return [f"control API unreachable: {exc}"]
    if not (status.get("motor_power") or {}).get("enabled"):
        problems.append("motor power (GPIO17) is off")
    readiness = status.get("readiness") or {}
    if readiness.get("state") != "ready":
        problems.append(f"readiness is '{readiness.get('state')}', not 'ready'")
    axes = {a.get("node_id"): a for a in status.get("axes", [])}
    for node in AXES:
        axis = axes.get(node)
        if axis is None or not axis.get("online"):
            problems.append(f"axis {node} is not online")  # CAN-enable is not required: the run enables the axes itself
        elif axis.get("collision"):
            problems.append(f"axis {node} reports a collision")
    if port.path_state() in ("running", "accepted", "awaiting_encoder_settle"):
        problems.append("a planned path is already active")
    return problems


def require_preflight(port: GimbalPort) -> None:
    problems = preflight(port)
    if problems:
        raise BenchmarkError("preflight failed: " + "; ".join(problems))


class Guard:
    """Called from every wait loop; returns a reason to abort, or None."""

    def __init__(self, port: GimbalPort, envelope: Envelope) -> None:
        self._port, self._envelope = port, envelope

    def check(self, reading: PowerReading | None = None) -> str | None:
        if reading is not None:
            if reading.saturated:
                return "motor shunt saturated"
            if reading.total_watts > self._envelope.max_total_power_w:
                return f"motor power {reading.total_watts:.1f} W above the {self._envelope.max_total_power_w:g} W guard"
        state = self._port.path_state()
        if state in ("faulted", "failed", "error"):
            return f"path state '{state}'"
        return None


def wait_for_settle(port: GimbalPort, step, timeout_s: float = SETTLE_TIMEOUT_S) -> bool:
    """Run ``step(dt)`` (which advances time and polls) until no path is active or ``timeout_s`` of the port's clock elapse."""
    deadline = port.clock() + timeout_s
    while port.clock() < deadline:
        if port.path_state() not in ("running", "accepted", "awaiting_encoder_settle"):
            return True
        step(0.05)
    return False


TEARDOWN_RETRY_SECONDS = 15.0


def teardown(port: GimbalPort) -> list[str]:
    """Best effort, in order: cancel the path, let it stop, release both axes, stop encoder streaming.

    The API refuses a release (and a streaming change) until the axis has finished settling, so those two
    steps are retried for up to ``TEARDOWN_RETRY_SECONDS`` instead of being left half done.
    """
    report: list[str] = []

    def attempt(label: str, action, *, patient: bool = False) -> None:
        waited = 0.0
        while True:
            try:
                action()
                report.append(f"{label}: ok")
                return
            except BenchmarkError as exc:
                if not patient or waited >= TEARDOWN_RETRY_SECONDS:
                    report.append(f"{label}: {exc}")
                    return
                port.sleep(0.5)
                waited += 0.5

    attempt("cancel path", port.cancel_path)
    for _ in range(100):  # up to ~5 s for the jerk-limited stop to finish
        try:
            if port.path_state() not in ("running", "accepted", "awaiting_encoder_settle"):
                break
        except BenchmarkError:
            break
        port.sleep(0.05)
    for node in AXES:
        attempt(f"release axis {node}", lambda node=node: port.release(node), patient=True)
    for node in AXES:
        attempt(f"encoder auto-return off axis {node}", lambda node=node: port.set_encoder_auto_return(node, 0), patient=True)
    return report


def t_ref_for_envelope(plan_at_unit: PathPlan, envelope: Envelope, t_ref_unit: float) -> float:
    """T_ref that makes ``plan_at_unit`` (previewed at ``t_ref_unit``) use exactly the envelope margin.

    A T_ref path is a pure time scaling of one geometric curve, so peaks go as 1/k, 1/k^2 and 1/k^3.
    """
    factor = 0.0
    ceilings = (envelope.limits.velocity_dps, envelope.limits.acceleration_dps2, envelope.limits.jerk_dps3)
    for node, found in plan_at_unit.peaks.items():
        scales = (found[0] / ceilings[0][node - 1], math.sqrt(found[1] / ceilings[1][node - 1]), (found[2] / ceilings[2][node - 1]) ** (1.0 / 3.0))
        factor = max(factor, *scales)
    return t_ref_unit * max(factor / envelope.margin, 1e-6)
