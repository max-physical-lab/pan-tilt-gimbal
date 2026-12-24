"""Preflight, the run guard and the abort-safe teardown. Nothing here limits how fast the gimbal moves.

The control runtime owns every motion rule (reference, ranges, planner validation); the benchmark adds only what a
supervised run needs: refuse to start on an unready or already-moving gimbal, stop and release on any exit, and
abort on a faulted path or a saturated motor shunt.
"""

from __future__ import annotations

from benchmark.port import AXES, BenchmarkError, GimbalPort, PowerReading

ACTIVE_PATH_STATES = ("running", "accepted", "stopping", "awaiting_encoder_settle")
FAULT_PATH_STATES = ("fault", "faulted", "failed", "error", "power_off")  # the runtime itself reports "fault", and "power_off" for a path the motor power-off cut short
SETTLE_TIMEOUT_S = 20.0
POWER_ABORT_W = 60.0  # twice the motor supply's observed peak: a stalled or shorted drive, not a fast move
TEARDOWN_RETRY_SECONDS = 15.0
DEAD_BUS_RETRY_SECONDS = 3.0  # on a dead bus every request fails the same way, so waiting longer only delays the report
TRACKING_SETTLE_TOLERANCE_DEG = 0.35  # the control runtime's own "arrived" band: beyond it a path can never finish settling


def preflight(port: GimbalPort) -> list[str]:
    """Reasons the gimbal is not ready for a run; an empty list means go."""
    try:
        status = port.status()
    except BenchmarkError as exc:
        return [f"control API unreachable: {exc}"]
    problems: list[str] = []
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
    if port.path_state() in ACTIVE_PATH_STATES:
        problems.append("a planned path is already active")
    return problems


def require_preflight(port: GimbalPort) -> None:
    problems = preflight(port)
    if problems:
        raise BenchmarkError("preflight failed: " + "; ".join(problems))


class Guard:
    """Called from every wait loop; returns a reason to abort, or None."""

    def __init__(self, port: GimbalPort) -> None:
        self._port = port

    def check(self, reading: PowerReading | None = None) -> str | None:
        if reading is not None:
            if reading.saturated:
                return "motor shunt saturated"
            if reading.total_watts > POWER_ABORT_W:
                return f"motor power {reading.total_watts:.1f} W above the {POWER_ABORT_W:g} W guard"
        state = self._port.path_state()
        if state in FAULT_PATH_STATES:
            return f"path state '{state}'"
        return None


def settle_hint(port: GimbalPort) -> str:
    """Why a path is stuck settling: a steady tracking error means the drive's F5 frame disagrees with its encoder."""
    try:
        axes = (port.status().get("motion_control") or {}).get("axes") or {}
    except BenchmarkError:
        return ""
    stuck = {int(n): a["tracking_error_degrees"] for n, a in axes.items() if abs(a.get("tracking_error_degrees") or 0.0) > TRACKING_SETTLE_TOLERANCE_DEG}
    if not stuck:
        return ""
    detail = ", ".join(f"axis {n} {error:+.2f} deg" for n, error in sorted(stuck.items()))
    return (f"; steady tracking error {detail} (limit {TRACKING_SETTLE_TOLERANCE_DEG} deg) - the servo drive's F5 coordinate has drifted from its encoder "
            "(typically after aborted or released runs); cycle the motor supply (POST /api/power/motor off, then on) and rerun")


def teardown(port: GimbalPort, *, retry_seconds: float = TEARDOWN_RETRY_SECONDS) -> list[str]:
    """Best effort, in order: cancel the path, let it stop, release both axes, stop encoder streaming.

    The API refuses a release (and a streaming change) until the axis has finished settling, so those two
    steps are retried for up to ``retry_seconds`` instead of being left half done.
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
                if not patient or waited >= retry_seconds:
                    report.append(f"{label}: {exc}")
                    return
                port.sleep(0.5)
                waited += 0.5

    attempt("cancel path", port.cancel_path)
    for _ in range(100):  # up to ~5 s for the stop to finish
        try:
            if port.path_state() not in ACTIVE_PATH_STATES:
                break
        except BenchmarkError:
            break
        port.sleep(0.05)
    try:
        faulted = port.path_state() in FAULT_PATH_STATES
    except BenchmarkError:
        faulted = False
    if faulted:  # the runtime refuses to release a faulted axis until the motor supply is cycled, so waiting for it only delays the report (35 s seen)
        retry_seconds = min(retry_seconds, DEAD_BUS_RETRY_SECONDS)
        report.append("path state is a fault: cycle the motor supply (POST /api/power/motor off, then on) before the next run")
    for node in AXES:
        attempt(f"release axis {node}", lambda node=node: port.release(node), patient=True)
    for node in AXES:
        attempt(f"encoder auto-return off axis {node}", lambda node=node: port.set_encoder_auto_return(node, 0), patient=True)
    return report
