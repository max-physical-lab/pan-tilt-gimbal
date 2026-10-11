"""One benchmark run: random points flown back to back as a single T_ref path, everything observed written to one JSON file.

Inputs are T_ref and the number of points. Nothing else shapes the motion: no speed, acceleration or jerk setting is
read or written, so the gimbal moves exactly as the control runtime's target-position mode does for that path.
"""

from __future__ import annotations

import json
import math
import os
import platform
import time
import uuid
from dataclasses import asdict
from pathlib import Path
from typing import Any

from gimbalctl.motion.runtime_model import SUPPORTED_POSITION_UPDATE_RATES_HZ

from benchmark.capture import Capture
from benchmark.plan import plan_path
from benchmark.points import random_points
from benchmark.port import AXES, COUNTS_PER_MOTOR_REV, GEAR_RATIO, BenchmarkError, GimbalPort, SetupLost
from benchmark.safety import ACTIVE_PATH_STATES, SETTLE_TIMEOUT_S, Guard, require_preflight, settle_hint, teardown
from benchmark.sphere import Origin

SCHEMA = "gimbal-benchmark/discrete/3"
DEFAULT_F5_HZ = 200  # F5 position writes per second per axis while a path runs (the runtime's update rate)
DEFAULT_AUTO_RETURN_HZ = 250  # 0x35 encoder frames per second per axis
CAN_BITRATE_BPS = 500_000
AUTO_RETURN_TOLERANCE = 0.005
BASELINE_SECONDS = 1.0  # rest before departure, for the encoder/IMU zero
DWELL_SECONDS = 1.0  # recording continues this long after arrival so the settle tail is captured
SETUP_ATTEMPTS = 3


class Aborted(BenchmarkError):
    pass


def auto_return_period_ms(hz: float) -> int:
    """The servo streams its encoder every whole millisecond, so only 1000/n Hz exist: refuse anything else instead of rounding silently."""
    period = round(1000.0 / hz) if math.isfinite(hz) and hz > 0 else 0
    if period < 1 or abs(1000.0 / period - hz) > hz * AUTO_RETURN_TOLERANCE:
        raise BenchmarkError(
            f"auto-return frequency {hz:g} Hz is not available: the servo repeats every whole millisecond, so it is 1000/n Hz "
            f"({', '.join(f'{1000.0 / n:.4g}' for n in range(1, 9))}, ...)"
        )
    return period


def check_f5_hz(hz: int) -> int:
    if isinstance(hz, bool) or hz not in SUPPORTED_POSITION_UPDATE_RATES_HZ:
        raise BenchmarkError(f"F5 frequency {hz!r} Hz is not supported by the position runtime: choose one of {', '.join(map(str, SUPPORTED_POSITION_UPDATE_RATES_HZ))}")
    return int(hz)


def configure(port: GimbalPort, period_ms: int) -> None:
    """Stream the encoder and capture the reference pose (the origin every waypoint is relative to)."""
    for node in AXES:
        port.enable_axis(node)  # idempotent, and required even when status says enabled: a release or a service restart drops the ack
    for node in AXES:
        port.set_encoder_auto_return(node, period_ms)
    for node in AXES:
        port.capture_reference(node)
    port.confirm_enabled()  # the runtime refuses every path start without the enable ack, and refuses to enable while a reference is held


def _setup(port: GimbalPort, period_ms: int, notes: list[str]) -> None:
    for attempt in range(1, SETUP_ATTEMPTS + 1):
        try:
            configure(port, period_ms)
            return
        except SetupLost as exc:  # released axes can be enabled again; nothing has moved yet
            if attempt == SETUP_ATTEMPTS:
                raise
            notes.append(f"setup retry {attempt}: {exc}")
            teardown(port)


def _wait_idle(port: GimbalPort, capture: Capture) -> None:
    """Record until the runtime reports no active path (it also covers the encoder settle), or fail loudly."""
    deadline = port.clock() + SETTLE_TIMEOUT_S
    while port.clock() < deadline:
        if port.path_state() not in ACTIVE_PATH_STATES:
            return
        reason = capture.wait(0.05)
        if reason:
            raise Aborted(reason)
    raise Aborted("path did not finish settling" + settle_hint(port))


def _identity() -> dict[str, Any]:
    return {"python": platform.python_version(), "host": platform.node()}


def run_benchmark(
    port: GimbalPort, out: Path, *, t_ref_s: float, points: int, seed: int = 1, origin: Origin = Origin(),
    f5_hz: int = DEFAULT_F5_HZ, auto_return_hz: float = DEFAULT_AUTO_RETURN_HZ,
) -> Path:
    """Fly ``points`` random directions as one path at ``t_ref_s`` and write the JSON record to ``out`` (returns its path).

    The record is written for every exit, completed or aborted, after the motion is stopped and the drive released.
    """
    if not t_ref_s > 0.0:
        raise BenchmarkError(f"t_ref must be a positive number of seconds, got {t_ref_s!r}")
    period_ms = auto_return_period_ms(auto_return_hz)
    f5_hz = check_f5_hz(f5_hz)
    targets = random_points(points, seed, origin)
    waypoints = [(p.pan_deg, p.tilt_deg) for p in targets]
    require_preflight(port)

    run_id = f"{time.strftime('%Y%m%dT%H%M%S')}-{uuid.uuid4().hex[:8]}"
    started = time.time()
    capture = Capture(port, Guard(port))
    notes: list[str] = []
    result: dict[str, Any] = {"outcome": "completed"}
    plan: dict[str, Any] | None = None
    response: dict[str, Any] | None = None
    try:
        port.start_imu()  # fails loudly while nothing has moved: a run without IMU data is not a run
        _setup(port, period_ms, notes)
        capture.mark("reference_captured")
        plan = plan_path(port.motion_snapshot(), waypoints, t_ref_s, f5_hz)
        capture.start()  # after the reference capture: it empties the API's trace rings and restarts their sequences
        capture.sample_counters()
        if reason := capture.wait(BASELINE_SECONDS):
            raise Aborted(reason)
        capture.sample_counters()
        capture.mark("path_request", t_ref_s=t_ref_s, points=points)
        response = port.start_path(waypoints, t_ref_s, f5_hz)
        if response.get("status") in ("blocked", "already_at_target"):
            raise BenchmarkError(f"the runtime did not start the path: {json.dumps(response, default=str)[:400]}")
        capture.mark("path_started")
        duration = float(((response.get("path") or {}).get("duration_seconds")) or plan["duration_seconds"])
        if reason := capture.wait(duration):
            raise Aborted(reason)
        capture.mark("path_end_expected")
        _wait_idle(port, capture)
        capture.sample_counters()
        capture.mark("path_idle")
        if reason := capture.wait(DWELL_SECONDS):
            raise Aborted(reason)
        capture.sample_counters()
        capture.mark("dwell_end")
    except BaseException as exc:  # noqa: BLE001 - record the reason for every exit, including Ctrl-C, then re-raise
        result = {"outcome": "aborted", "reason": f"{type(exc).__name__}: {exc}"}
        capture.mark("abort", reason=result["reason"])
        raise
    finally:
        report = teardown(port)
        capture.stop()
        try:
            capture.poll()
        except BenchmarkError as exc:
            report.append(f"final poll: {exc}")
        port.stop_imu()
        _write(out, {
            "schema": SCHEMA, "run_id": run_id, "started_unix": started, "finished_unix": time.time(), **result,
            "inputs": {"t_ref_s": t_ref_s, "points": points},
            "settings": {
                "seed": seed, "update_rate_hz": f5_hz, "encoder_period_ms": period_ms, "auto_return_hz": 1000.0 / period_ms,
                "can_bitrate_bps": CAN_BITRATE_BPS,
                "baseline_s": BASELINE_SECONDS, "dwell_s": DWELL_SECONDS, "origin": asdict(origin),
            },
            "encoder_model": {"counts_per_motor_rev": COUNTS_PER_MOTOR_REV, "gear_ratio": {str(n): GEAR_RATIO[n] for n in AXES}},
            "software": _identity(), "api_read_retries": getattr(port, "read_retries", 0), "notes": notes, "teardown": report,
            "points": [asdict(p) for p in targets], "plan": plan, "path_response": response,
            **capture.data(),
        })
    return out


def _write(out: Path, record: dict[str, Any]) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    temporary = out.with_name(out.name + ".part")
    with temporary.open("w", encoding="utf-8") as handle:
        json.dump(record, handle, separators=(",", ":"), default=str)
        handle.flush()
        os.fsync(handle.fileno())
    temporary.replace(out)  # never leave a half-written record under the final name
