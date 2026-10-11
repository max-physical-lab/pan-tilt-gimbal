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
from benchmark.trajectories import Limits, Reference, peaks

SETTLE_TIMEOUT_S = 20.0


@dataclass(frozen=True)
class Envelope:
    """Largest motion a run may ask for, relative to the captured reference pose (theta = Pan, phi = Tilt)."""

    name: str
    limits: Limits
    theta_range_deg: tuple[float, float]
    phi_range_deg: tuple[float, float]
    max_total_power_w: float = 60.0
    margin: float = 0.9  # a request may use at most this fraction of the limits

    def contains(self, theta: float, phi: float) -> bool:
        return self.theta_range_deg[0] <= theta <= self.theta_range_deg[1] and self.phi_range_deg[0] <= phi <= self.phi_range_deg[1]

    def check_pose(self, theta: float, phi: float) -> None:
        if not self.contains(theta, phi):
            raise BenchmarkError(f"pose ({theta:g}, {phi:g}) deg is outside the '{self.name}' envelope {self.theta_range_deg} x {self.phi_range_deg}")

    def check_peaks(self, plan: PathPlan) -> None:
        names = ("velocity", "acceleration", "jerk")
        ceilings = (self.limits.velocity_dps, self.limits.acceleration_dps2, self.limits.jerk_dps3)
        for node, found in plan.peaks.items():
            for name, value, ceiling in zip(names, found, (c[node - 1] for c in ceilings)):
                if value > ceiling * self.margin * 1.001:
                    raise BenchmarkError(f"planned {name} {value:.1f} on axis {node} exceeds {self.margin:.0%} of the '{self.name}' limit {ceiling:g}")

    def check_reference(self, reference: Reference) -> None:
        state = reference.sample(200.0)
        for axis, (lo, hi) in enumerate((self.theta_range_deg, self.phi_range_deg)):
            if state.pos[:, axis].min() < lo or state.pos[:, axis].max() > hi:
                raise BenchmarkError(f"reference leaves the '{self.name}' {('theta', 'phi')[axis]} range {lo:g}..{hi:g} deg")
        found = peaks(reference)
        for axis in range(2):
            for key, ceiling in (("velocity_dps", self.limits.velocity_dps), ("acceleration_dps2", self.limits.acceleration_dps2), ("jerk_dps3", self.limits.jerk_dps3)):
                if found[key][axis] > ceiling[axis] * self.margin * 1.001:
                    raise BenchmarkError(f"reference {key} {found[key][axis]:.1f} on axis {axis + 1} exceeds {self.margin:.0%} of the limit {ceiling[axis]:g}")


# Conservative named profiles. "hard" stresses the drive and is refused unless the operator asks for it by name.
PROFILES: dict[str, Envelope] = {
    "gentle": Envelope("gentle", Limits((60.0, 60.0), (300.0, 300.0), (3000.0, 3000.0)), (-60.0, 60.0), (-20.0, 20.0)),
    "normal": Envelope("normal", Limits((180.0, 180.0), (1500.0, 1500.0), (15000.0, 15000.0)), (-120.0, 120.0), (-30.0, 30.0)),
    "hard": Envelope("hard", Limits((360.0, 360.0), (5000.0, 5000.0), (60000.0, 60000.0)), (-180.0, 180.0), (-40.0, 40.0)),
}


def full_rotation(envelope: Envelope) -> Envelope:
    """Same limits, but Pan may travel a full turn either way (needs a free-spinning Pan cable path)."""
    return Envelope(envelope.name + "+rotation", envelope.limits, (-360.0, 360.0), envelope.phi_range_deg, envelope.max_total_power_w, envelope.margin)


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
        if axis is None or not axis.get("online") or not axis.get("can_enabled"):
            problems.append(f"axis {node} is not online and CAN-enabled")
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
    """Run ``step(dt)`` (which advances time and polls) until no path is active or ``timeout_s`` elapses."""
    waited = 0.0
    while waited < timeout_s:
        if port.path_state() not in ("running", "accepted", "awaiting_encoder_settle"):
            return True
        step(0.05)
        waited += 0.05
    return False


def teardown(port: GimbalPort) -> list[str]:
    """Best effort, in order: cancel the path, let it stop, restore planner limits, stop encoder streaming."""
    report: list[str] = []

    def attempt(label: str, action) -> None:
        try:
            action()
            report.append(f"{label}: ok")
        except BenchmarkError as exc:
            report.append(f"{label}: {exc}")

    attempt("cancel path", port.cancel_path)
    for _ in range(100):  # up to ~5 s for the jerk-limited stop to finish
        try:
            if port.path_state() not in ("running", "accepted", "awaiting_encoder_settle"):
                break
        except BenchmarkError:
            break
        port.sleep(0.05)
    for node in AXES:
        attempt(f"release axis {node}", lambda node=node: port.release(node))
    for node in AXES:
        attempt(f"encoder auto-return off axis {node}", lambda node=node: port.set_encoder_auto_return(node, 0))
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
