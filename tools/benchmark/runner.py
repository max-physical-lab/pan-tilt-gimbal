"""Shared run scaffolding: setup, guarded waits and the abort-safe teardown every benchmark run goes through."""

from __future__ import annotations

import math
from contextlib import contextmanager
from pathlib import Path
from typing import Any, Iterator

from benchmark.port import AXES, BenchmarkError, GimbalPort, SetupLost
from benchmark.recorder import Recorder
from benchmark.safety import Envelope, Guard, require_preflight, t_ref_for_envelope, teardown, wait_for_settle

DEFAULT_ENCODER_PERIOD_MS = 4  # 250 Hz of 0x35 telemetry per axis
BASELINE_SECONDS = 1.0
SETTLE_DWELL_SECONDS = 0.6  # recording continues this long after a move so the settle wobble is captured
UNIT_T_REF_S = 5.0  # preview duration used only to measure the peaks of a geometry
MIN_HOP_DEG = 0.5  # too small to resolve against the encoder; an identical pose is not a move
HOME = (0.0, 0.0)


def envelope_meta(envelope: Envelope) -> dict[str, Any]:
    limits = envelope.limits
    return {
        "name": envelope.name, "velocity_dps": limits.velocity_dps, "acceleration_dps2": limits.acceleration_dps2,
        "jerk_dps3": limits.jerk_dps3, "pan_range_deg": envelope.pan_range_deg, "tilt_range_deg": envelope.tilt_range_deg,
        "max_total_power_w": envelope.max_total_power_w, "margin": envelope.margin,
    }


def set_planner_limits(port: GimbalPort, envelope: Envelope, node: int, caps: tuple[float, float, float] | None = None) -> None:
    """Bound the runtime planner to the envelope (``Envelope.planner_limits``), or tighter (``caps``: velocity, acceleration, jerk)."""
    ceiling = envelope.planner_limits(node)
    port.set_limits(node, *(ceiling if caps is None else tuple(min(c, k) for c, k in zip(ceiling, caps))))


def configure(port: GimbalPort, envelope: Envelope, encoder_period_ms: int) -> None:
    """Stream the encoder, capture the zero pose and bound the planner to the envelope (so retargets cannot exceed it)."""
    for node in AXES:
        port.enable_axis(node)  # idempotent, and required even when status says enabled: a release or a service restart drops the ack
    for node in AXES:
        port.set_encoder_auto_return(node, encoder_period_ms)
    for node in AXES:
        port.capture_reference(node)
    for node in AXES:
        set_planner_limits(port, envelope, node)
    port.confirm_enabled()  # the runtime refuses every path start without the enable ack, and refuses to enable while a reference is held


class Aborted(BenchmarkError):
    pass


SETUP_ATTEMPTS = 3


@contextmanager
def session(
    port: GimbalPort, root: Path, *, kind: str, envelope: Envelope, meta: dict[str, Any], encoder_period_ms: int = DEFAULT_ENCODER_PERIOD_MS,
) -> Iterator[tuple[Recorder, Guard]]:
    """Preflight, configure, record a rest baseline; on any exit stop the motion, restore the drive and seal the manifest."""
    require_preflight(port)
    recorder = Recorder(port, root, kind=kind, meta={**meta, "envelope": envelope_meta(envelope), "encoder_period_ms": encoder_period_ms})
    guard = Guard(port, envelope)
    outcome: dict[str, Any] = {"outcome": "completed"}
    try:
        for attempt in range(1, SETUP_ATTEMPTS + 1):
            try:
                configure(port, envelope, encoder_period_ms)
                break
            except SetupLost as exc:  # released axes can be enabled again; nothing has moved yet
                if attempt == SETUP_ATTEMPTS:
                    raise
                recorder.mark("setup_retry", attempt=attempt, reason=str(exc))
                teardown(port)
        recorder.start(guard)  # after the reference capture: it empties the API's trace rings and restarts their sequences
        recorder.mark("reference_captured")
        reason = recorder.wait(BASELINE_SECONDS, guard=guard)
        if reason:
            raise Aborted(reason)
        recorder.mark("baseline_end")
        yield recorder, guard
    except BaseException as exc:  # noqa: BLE001 - record the reason for every exit, including Ctrl-C, then re-raise
        outcome = {"outcome": "aborted", "reason": f"{type(exc).__name__}: {exc}"}
        recorder.mark("abort", reason=outcome["reason"])
        raise
    finally:
        report = teardown(port)
        recorder.stop()
        try:
            recorder.poll()
        except BenchmarkError as exc:
            report.append(f"final poll: {exc}")
        recorder.close(teardown=report, **outcome)


TRACKING_SETTLE_TOLERANCE_DEG = 0.35  # the control runtime's own "arrived" band: beyond it a path can never finish settling


def _settle_hint(port: GimbalPort) -> str:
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


def settle(port: GimbalPort, recorder: Recorder, guard: Guard) -> None:
    """Wait (recording) until the path has finished and both axes report settled, then dwell for the wobble tail."""
    reason: list[str] = []

    def step(dt: float) -> None:
        found = recorder.wait(dt, guard=guard)
        if found:
            reason.append(found)

    ok = wait_for_settle(port, step)
    if reason:
        raise Aborted(reason[0])
    if not ok:
        raise Aborted("path did not finish settling" + _settle_hint(port))
    reason_after = recorder.wait(SETTLE_DWELL_SECONDS, guard=guard)
    if reason_after:
        raise Aborted(reason_after)


def plan_hop(port: GimbalPort, envelope: Envelope, target: tuple[float, float], rate_hz: int) -> float:
    """T_ref (seconds) for a hop from the current pose to ``target`` (Pan, Tilt) at the envelope margin, verified on the preview."""
    unit = port.preview(target[0], target[1], UNIT_T_REF_S, rate_hz)
    t_ref = t_ref_for_envelope(unit, envelope, UNIT_T_REF_S)
    envelope.check_peaks(port.preview(target[0], target[1], t_ref, rate_hz))
    return t_ref


def hop(
    port: GimbalPort, recorder: Recorder, guard: Guard, envelope: Envelope, here: tuple[float, float], target: tuple[float, float], rate_hz: int, label: str,
) -> None:
    """One rest-to-rest move at the envelope margin (``<label>_start`` / ``<label>_end`` marks); a hop too small to resolve is skipped."""
    if math.hypot(target[0] - here[0], target[1] - here[1]) < MIN_HOP_DEG:
        return
    t_ref = plan_hop(port, envelope, target, rate_hz)
    recorder.mark(f"{label}_start", start=here, target=target, t_ref_s=t_ref)
    plan = port.start_path([target], t_ref, rate_hz)
    reason = recorder.wait(plan.duration_s, guard=guard)
    if reason:
        raise Aborted(reason)
    settle(port, recorder, guard)
    recorder.mark(f"{label}_end")
