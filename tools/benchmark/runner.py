"""One benchmark run: random points flown back to back as a single T_ref path, everything observed written to one JSON file.

Inputs are T_ref and the number of points. Nothing else shapes the motion: no speed, acceleration or jerk setting is
read or written, so the gimbal moves exactly as the control runtime's target-position mode does for that path.

The encoder is sampled one of two ways: the servos stream it themselves (auto-return, ``auto_return_hz``) or the host asks
for it with the F5 frames of the pacer's grid (``encoder_hz``: slot polling, auto-return off, so the host is the only talker).
"""

from __future__ import annotations

import json
import math
import os
import time
import uuid
from dataclasses import asdict
from collections.abc import Callable
from pathlib import Path
from typing import Any

from gimbalctl.motion.runtime_model import SUPPORTED_POSITION_UPDATE_RATES_HZ

from benchmark import identity
from benchmark.capture import Capture
from benchmark.curves import curve_points
from benchmark.plan import plan_path
from benchmark.points import random_points
from benchmark.port import AXES, COUNTS_PER_MOTOR_REV, GEAR_RATIO, BenchmarkError, GimbalPort, SetupLost
from benchmark.safety import (
    ACTIVE_PATH_STATES, DEAD_BUS_RETRY_SECONDS, FAULT_PATH_STATES, SETTLE_TIMEOUT_S, TEARDOWN_RETRY_SECONDS, Guard, require_preflight, settle_hint, teardown,
)
from benchmark.sphere import Origin

SCHEMA = "gimbal-benchmark/discrete/5"
CURVE_SCHEMA = "gimbal-benchmark/continuous/2"
DEFAULT_F5_HZ = 200  # F5 position writes per second per axis while a path runs (the runtime's update rate)
DEFAULT_AUTO_RETURN_HZ = 250  # 0x35 encoder frames per second per axis
CAN_BITRATE_BPS = 500_000
AUTO_RETURN_TOLERANCE = 0.005
MIN_AUTO_RETURN_PERIOD_MS = 4  # see check_bus_traffic
# Slot polling: the runtime accepts 50 Hz up to the F5 rate (a whole number of grid slots per poll). The soft-poll round trip
# measured on 2026-10-12 is p50 ~1.4 ms and p99 ~6 ms, so a reply lands after the next F5 frame once in a while at 500 Hz (2 ms
# slots); 250 Hz is therefore the default and the most a real run takes without the operator insisting (nothing above it was measured).
MIN_ENCODER_HZ = 50
DEFAULT_MAX_ENCODER_HZ = 250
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


def encoder_hz_choices(f5_hz: int) -> list[int]:
    """The polling rates the pacer can keep on a ``f5_hz`` grid: one poll every whole number of slots, 50 Hz and up."""
    return [hz for hz in range(MIN_ENCODER_HZ, f5_hz + 1) if f5_hz % hz == 0]


def default_encoder_hz(f5_hz: int) -> int:
    """The fastest valid polling rate that stays within the measured range (``DEFAULT_MAX_ENCODER_HZ``)."""
    return max((hz for hz in encoder_hz_choices(f5_hz) if hz <= DEFAULT_MAX_ENCODER_HZ), default=MIN_ENCODER_HZ)


def check_encoder_hz(hz: int, f5_hz: int, *, port: GimbalPort | None = None, allow_unsafe: bool = False) -> int:
    """Refuse a polling rate the runtime would refuse (so nothing moves first), and one above the measured range on the real gimbal."""
    if isinstance(hz, bool) or not isinstance(hz, int):
        raise BenchmarkError(f"encoder frequency {hz!r} Hz must be a whole number")
    choices = encoder_hz_choices(f5_hz)
    if hz not in choices:
        raise BenchmarkError(
            f"encoder frequency {hz} Hz is not available at F5 {f5_hz} Hz: the pacer polls on every n-th slot of the F5 grid, so it is F5/n Hz "
            f"and at least {MIN_ENCODER_HZ} Hz; choose one of {', '.join(map(str, choices))}"
        )
    if getattr(port, "real_time", False) and hz > DEFAULT_MAX_ENCODER_HZ and not allow_unsafe:
        raise BenchmarkError(
            f"encoder frequency {hz} Hz is refused on the real gimbal: soft-poll round trips measured p50 1.4 ms / p99 6 ms, so above "
            f"{DEFAULT_MAX_ENCODER_HZ} Hz some replies land after the next F5 frame, and nothing faster has been measured (the soak's --allow-unsafe-auto-return lifts the cap)"
        )
    return hz


def check_bus_traffic(port: GimbalPort, period_ms: int) -> None:
    """Refuse a streaming rate that killed the real bus; the simulator carries no bus and accepts any rate.

    The servo's 0x35 frames and the Pi's F5 frames share one CAN ID (the node address). Two talkers starting on the same ID
    in the same bit time corrupt each other's data field and count a transmit error each; with both running at fixed,
    nearly equal rates the collisions come in long runs. At a 2 ms auto-return period (500 Hz) with F5 at 500 Hz the adapter
    lost the bus 1.25 s into a path on 2026-10-12 and only a Pi reboot brought it back.
    """
    if getattr(port, "real_time", False) and 0 < period_ms < MIN_AUTO_RETURN_PERIOD_MS:
        raise BenchmarkError(
            f"auto-return period {period_ms} ms ({1000.0 / period_ms:g} Hz) is refused on the real gimbal: below {MIN_AUTO_RETURN_PERIOD_MS} ms "
            "(250 Hz) it collides with the F5 frames on the shared CAN ID and has taken the bus down (2026-10-12)"
        )


def configure(port: GimbalPort, period_ms: int, allow_unsafe: bool = False, probe: dict[str, int] | None = None) -> None:
    """Stream the encoder and capture the reference pose (the origin every waypoint is relative to).

    ``probe`` is what the enable probe is told about the path to come (the F5 rate and the polling rate): with it the runtime must confirm that it takes the polling field.
    """
    for node in AXES:
        port.enable_axis(node)  # idempotent, and required even when status says enabled: a release or a service restart drops the ack
    for node in AXES:
        port.set_encoder_auto_return(node, period_ms, allow_unsafe)  # period 0 switches it off: with slot polling the host is the only talker
    for node in AXES:
        port.capture_reference(node)
    port.confirm_enabled(**(probe or {}))  # the runtime refuses every path start without the enable ack, and refuses to enable while a reference is held


def _setup(port: GimbalPort, period_ms: int, notes: list[str], allow_unsafe: bool = False, probe: dict[str, int] | None = None) -> None:
    for attempt in range(1, SETUP_ATTEMPTS + 1):
        try:
            configure(port, period_ms, allow_unsafe, probe)
            return
        except SetupLost as exc:  # released axes can be enabled again; nothing has moved yet
            if attempt == SETUP_ATTEMPTS:
                raise
            notes.append(f"setup retry {attempt}: {exc}")
            teardown(port)


def _wait_idle(port: GimbalPort, capture: Capture) -> str | None:
    """Record until the runtime reports no active path (it also covers the encoder settle), or fail loudly; returns the state it ended in."""
    deadline = port.clock() + SETTLE_TIMEOUT_S
    while port.clock() < deadline:
        state = port.path_state()
        if state not in ACTIVE_PATH_STATES:
            if state in FAULT_PATH_STATES:
                raise Aborted(f"the path ended in state '{state}'")
            return state
        reason = capture.wait(0.05)
        if reason:
            raise Aborted(reason)
    raise Aborted("path did not finish settling" + settle_hint(port))


def run_benchmark(
    port: GimbalPort, out: Path, *, t_ref_s: float, points: int | None = None, curve: str | None = None, seed: int = 1,
    origin: Origin = Origin(), f5_hz: int = DEFAULT_F5_HZ, auto_return_hz: float | None = None, encoder_hz: int | None = None,
) -> Path:
    """Fly ``points`` random directions, or the named continuous ``curve``, as one path at ``t_ref_s`` and write the JSON record to ``out`` (returns its path).

    The encoder is streamed by the servos at ``auto_return_hz`` (default 250 Hz) or, with ``encoder_hz``, asked for by the host
    on the F5 grid with auto-return off; never both. The record is written for every exit, completed or aborted, after the
    motion is stopped and the drive released.
    """
    if not t_ref_s > 0.0:
        raise BenchmarkError(f"t_ref must be a positive number of seconds, got {t_ref_s!r}")
    f5_hz = check_f5_hz(f5_hz)
    if encoder_hz is not None:
        if auto_return_hz:
            raise BenchmarkError("the encoder is either streamed by the servos (--auto-return-hz) or polled by the host (--encoder-hz), not both: that is what slot polling is for")
        encoder_hz = check_encoder_hz(encoder_hz, f5_hz, port=port)
        period_ms = 0
    else:
        period_ms = auto_return_period_ms(DEFAULT_AUTO_RETURN_HZ if auto_return_hz is None else auto_return_hz)
    check_bus_traffic(port, period_ms)
    if (points is None) == (curve is None):
        raise BenchmarkError("give exactly one of points (random directions) or curve (a continuous path)")
    targets = random_points(points, seed, origin) if curve is None else curve_points(curve, seed, origin)
    return fly_path(
        port, out, schema=SCHEMA if curve is None else CURVE_SCHEMA, waypoints=[(p.pan_deg, p.tilt_deg) for p in targets], t_ref_s=t_ref_s,
        f5_hz=f5_hz, period_ms=period_ms, inputs={"t_ref_s": t_ref_s, "points": len(targets)} | ({} if curve is None else {"curve": curve}),
        settings={"seed": seed, "origin": asdict(origin)}, points=[asdict(p) for p in targets], encoder_hz=encoder_hz or None,
    )


def fly_path(
    port: GimbalPort, out: Path, *, schema: str, waypoints: list[tuple[float, float]], t_ref_s: float | Callable[[dict[str, Any]], float],
    f5_hz: int, period_ms: int, inputs: dict[str, Any], settings: dict[str, Any], points: list[dict[str, Any]], allow_unsafe_period: bool = False,
    commands: bool = True, encoder_hz: int | None = None,
) -> Path:
    """Run one recorded path: set up, fly, tear down, write ``out``. ``t_ref_s`` may be a function of the captured motion snapshot.

    Shared by the benchmark and the bus soak, which differ only in the path they ask for and in what they conclude from the record.
    ``encoder_hz`` (with ``period_ms`` 0) asks the runtime to poll the encoders on its F5 grid; the poll replies are the encoder rows.
    """
    require_preflight(port)
    run_id = f"{time.strftime('%Y%m%dT%H%M%S')}-{uuid.uuid4().hex[:8]}"
    started = time.time()
    polling = {"encoder_poll_hz": encoder_hz} if encoder_hz else {}
    capture = Capture(port, Guard(port), liveness="rx" if period_ms == 0 and not encoder_hz else "rows", commands=commands)
    notes: list[str] = []
    result: dict[str, Any] = {"outcome": "completed"}
    plan: dict[str, Any] | None = None
    response: dict[str, Any] | None = None
    failure: BaseException | None = None
    software: dict[str, Any] = identity.client() | {"runtime": None}
    try:
        software["runtime"] = port.release_identity()
        port.start_imu()  # fails loudly while nothing has moved: a run without IMU data is not a run
        _setup(port, period_ms, notes, allow_unsafe_period, {"rate_hz": f5_hz, **polling} if polling else None)
        capture.mark("reference_captured")
        snapshot = port.motion_snapshot()
        t_ref = t_ref_s(snapshot) if callable(t_ref_s) else t_ref_s
        inputs = inputs | {"t_ref_s": t_ref}
        plan = plan_path(snapshot, waypoints, t_ref, f5_hz)
        capture.start()  # after the reference capture: it empties the API's trace rings and restarts their sequences
        capture.sample_counters()
        if reason := capture.wait(BASELINE_SECONDS):
            raise Aborted(reason)
        capture.sample_counters()
        capture.mark("path_request", t_ref_s=t_ref, points=len(waypoints))
        response = port.start_path(waypoints, t_ref, f5_hz, **polling)
        if response.get("status") in ("blocked", "already_at_target"):
            raise BenchmarkError(f"the runtime did not start the path: {json.dumps(response, default=str)[:400]}")
        if encoder_hz and response.get("encoder_poll_hz") != encoder_hz:  # the probe vouched for this runtime; a different answer now is not a path to fly blind
            raise BenchmarkError(f"the runtime accepted the path without encoder_poll_hz {encoder_hz} (it answered {response.get('encoder_poll_hz')!r}): no encoder samples will arrive")
        capture.mark("path_started")
        capture.watch(True)  # from here the encoder streams must keep running until the planned end of the path
        capture.sample_counters()  # dated inside the path: frames counted from here on were sent during it
        duration = float(((response.get("path") or {}).get("duration_seconds")) or plan["duration_seconds"])
        if reason := capture.wait(duration):
            raise Aborted(reason)
        capture.watch(False)  # judged only while the trajectory runs: afterwards the runtime traces rows only while it settles (seen: pauses of 1.3-1.9 s)
        capture.sample_counters()  # still inside the path, before its planned end is marked
        capture.mark("path_end_expected")
        idle_state = _wait_idle(port, capture)
        capture.sample_counters()
        capture.mark("path_idle", state=idle_state)
        if reason := capture.wait(DWELL_SECONDS):
            raise Aborted(reason)
        capture.sample_counters()
        capture.mark("dwell_end")
    except BaseException as exc:  # noqa: BLE001 - record the reason for every exit, including Ctrl-C, then re-raise
        failure = exc
        result = {"outcome": "aborted", "reason": f"{type(exc).__name__}: {exc}"}
        capture.mark("abort", reason=result["reason"])
        raise
    finally:
        capture.watch(False)
        report = teardown(port, retry_seconds=DEAD_BUS_RETRY_SECONDS if capture.bus_dead else TEARDOWN_RETRY_SECONDS)
        if capture.bus_dead:
            notes.append("the CAN bus stopped answering during the run: restart pan-tilt-gimbal-api (reopens the adapter), and reboot the Pi if that is not enough")
        capture.stop()
        try:
            capture.poll()
        except BenchmarkError as exc:
            report.append(f"final poll: {exc}")
        port.stop_imu()
        _write(out, {
            "schema": schema, "run_id": run_id, "started_unix": started, "finished_unix": time.time(), **result,
            "inputs": inputs,
            "settings": {
                "update_rate_hz": f5_hz, "encoder_period_ms": period_ms, "auto_return_hz": 1000.0 / period_ms if period_ms else 0.0, "encoder_poll_hz": encoder_hz,
                "can_bitrate_bps": CAN_BITRATE_BPS, "baseline_s": BASELINE_SECONDS, "dwell_s": DWELL_SECONDS, "commands_recorded": commands, **settings,
            },
            "encoder_model": {"counts_per_motor_rev": COUNTS_PER_MOTOR_REV, "gear_ratio": {str(n): GEAR_RATIO[n] for n in AXES}},
            "software": software, "api_read_retries": getattr(port, "read_retries", 0), "notes": notes, "teardown": report,
            "points": points, "plan": plan, "path_response": response,
            **capture.data(),
        })
        if failure is not None:
            failure.record_path = out  # type: ignore[attr-defined]  # the caller prints where the data of an aborted run is
    return out


def _write(out: Path, record: dict[str, Any]) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    temporary = out.with_name(out.name + ".part")
    with temporary.open("w", encoding="utf-8") as handle:
        json.dump(record, handle, separators=(",", ":"), default=str)
        handle.flush()
        os.fsync(handle.fileno())
    temporary.replace(out)  # never leave a half-written record under the final name
