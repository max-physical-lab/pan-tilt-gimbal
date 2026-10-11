"""Shared run scaffolding: setup, guarded waits and the abort-safe teardown every benchmark run goes through."""

from __future__ import annotations

from contextlib import contextmanager
from pathlib import Path
from typing import Any, Iterator

from benchmark.port import AXES, BenchmarkError, GimbalPort
from benchmark.recorder import Recorder
from benchmark.safety import Envelope, Guard, require_preflight, teardown, wait_for_settle

DEFAULT_ENCODER_PERIOD_MS = 4  # 250 Hz of 0x35 telemetry per axis
BASELINE_SECONDS = 1.0
SETTLE_DWELL_SECONDS = 0.6  # recording continues this long after a move so the settle wobble is captured


def envelope_meta(envelope: Envelope) -> dict[str, Any]:
    limits = envelope.limits
    return {
        "name": envelope.name, "velocity_dps": limits.velocity_dps, "acceleration_dps2": limits.acceleration_dps2,
        "jerk_dps3": limits.jerk_dps3, "pan_range_deg": envelope.pan_range_deg, "tilt_range_deg": envelope.tilt_range_deg,
        "max_total_power_w": envelope.max_total_power_w, "margin": envelope.margin,
    }


def configure(port: GimbalPort, envelope: Envelope, encoder_period_ms: int) -> None:
    """Stream the encoder, capture the zero pose and bound the planner to the envelope (so retargets cannot exceed it)."""
    axes = {a.get("node_id"): a for a in port.status().get("axes", [])}
    for node in AXES:
        if not (axes.get(node) or {}).get("can_enabled"):
            port.enable_axis(node)  # a restarted control service leaves the drivers un-enabled
    for node in AXES:
        port.set_encoder_auto_return(node, encoder_period_ms)
    for node in AXES:
        port.capture_reference(node)
    limits = envelope.limits
    for node in AXES:
        port.set_limits(node, limits.velocity_dps[node - 1], limits.acceleration_dps2[node - 1], limits.jerk_dps3[node - 1])


class Aborted(BenchmarkError):
    pass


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
        configure(port, envelope, encoder_period_ms)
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
        try:
            recorder.poll()
        except BenchmarkError as exc:
            report.append(f"final poll: {exc}")
        recorder.close(teardown=report, **outcome)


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
        raise Aborted("path did not finish settling")
    reason_after = recorder.wait(SETTLE_DWELL_SECONDS, guard=guard)
    if reason_after:
        raise Aborted(reason_after)
