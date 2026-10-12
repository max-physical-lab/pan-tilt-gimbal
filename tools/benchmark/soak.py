"""Bus soak: stream F5 and the encoder at chosen rates for a fixed time and judge whether the CAN bus carries them.

The path is the smallest the runtime will fly: out and back by a tenth of a degree on both axes, stretched over the
requested time (T_ref is solved from the planner's own path length), so the F5 stream runs at the full chosen rate with
the gimbal practically standing still. It goes through the same API, pacer and encoder trace as a benchmark run, so what
it exercises is the production path and nothing about the bus has to be re-implemented here.

The auto-return rate is the experiment: 0 leaves the servos to the runtime's own 50 Hz polling. Rates that took the bus
down are refused unless ``allow_unsafe_auto_return`` says the operator wants to reproduce that.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

from benchmark import health
from benchmark.plan import plan_path
from benchmark.port import BenchmarkError, GimbalPort
from benchmark.runner import DEFAULT_F5_HZ, auto_return_period_ms, check_bus_traffic, check_f5_hz, fly_path

SCHEMA = "gimbal-benchmark/soak/1"
AMPLITUDE_DEG = 0.1
WAYPOINTS = [(AMPLITUDE_DEG, AMPLITUDE_DEG), (0.0, 0.0)]
MIN_SECONDS, MAX_SECONDS = 5.0, 600.0
GAP_FAIL_S = 0.1  # a healthy stream never pauses this long (its longest gap is about 30 ms)
RATE_TOLERANCE = 0.05
AXIS_NAMES = {"1": "Pan", "2": "Tilt"}


def _t_ref_for(seconds: float, f5_hz: int):
    def solve(snapshot: dict[str, Any]) -> float:
        guess = seconds * math.pi / (4.0 * math.radians(AMPLITUDE_DEG))  # the path is about 4 x the amplitude long on the unit sphere
        duration = plan_path(snapshot, WAYPOINTS, guess, f5_hz)["duration_seconds"]
        return guess * seconds / duration  # the duration is proportional to T_ref

    return solve


def run_soak(
    port: GimbalPort, out: Path, *, seconds: float, f5_hz: int = DEFAULT_F5_HZ, auto_return_hz: float = 0.0, allow_unsafe_auto_return: bool = False,
) -> Path:
    """Run the soak and write its record to ``out`` (same record layout as a benchmark run, schema ``SCHEMA``)."""
    if not MIN_SECONDS <= seconds <= MAX_SECONDS:
        raise BenchmarkError(f"soak time must be between {MIN_SECONDS:g} and {MAX_SECONDS:g} seconds, got {seconds!r}")
    f5_hz = check_f5_hz(f5_hz)
    period_ms = auto_return_period_ms(auto_return_hz) if auto_return_hz else 0
    if not allow_unsafe_auto_return:
        check_bus_traffic(port, period_ms)
    return fly_path(
        port, out, schema=SCHEMA, waypoints=WAYPOINTS, t_ref_s=_t_ref_for(seconds, f5_hz), f5_hz=f5_hz, period_ms=period_ms,
        inputs={"seconds": seconds, "amplitude_deg": AMPLITUDE_DEG}, settings={"allow_unsafe_auto_return": allow_unsafe_auto_return}, points=[],
        allow_unsafe_period=allow_unsafe_auto_return,
    )


def is_soak(record: Any) -> bool:
    return isinstance(record, dict) and str(record.get("schema", "")) == SCHEMA


def analyze_soak(record: dict[str, Any]) -> dict[str, Any]:
    """Per-second delivery of both streams, the bus counters, and a verdict with the reasons for a failure."""
    duration = float(record["plan"]["duration_seconds"]) if record.get("plan") else 0.0
    f5_starts = [float(x["monotonic"]) for node in AXIS_NAMES for x in record["commands"][node] if x.get("path_id")]
    if not f5_starts:
        return {"verdict": "fail", "problems": ["the run stopped before the F5 stream started"], "run": _run_block(record, duration)}
    t0 = min(f5_starts)
    expected_hz = record["settings"]["auto_return_hz"] or None  # without auto-return the runtime polls on its own timer and keeps no encoder rows
    problems: list[str] = []
    if record.get("outcome") != "completed":
        problems.append(f"run {record.get('outcome')}: {record.get('reason')}")
    live = (record.get("health") or {}).get("stream_silent") or []
    if live:
        problems.append(health.describe(live))
    axes: dict[str, Any] = {}
    seconds = max(1, math.ceil(duration - 1e-6))
    for node, name in AXIS_NAMES.items():
        rows = [x for x in record["encoder"][node] if 0.0 <= float(x["monotonic"]) - t0 <= duration]  # the path only, not the rest before it
        enc = np.array([float(x["monotonic"]) for x in rows], float) - t0
        f5 = np.array([float(x["monotonic"]) for x in record["commands"][node] if x.get("path_id")], float) - t0
        gaps = np.diff(enc) if len(enc) > 1 else np.array([])
        per_second = [
            {"t": s, "f5": int(((f5 >= s) & (f5 < s + 1)).sum()), "encoder": int(((enc >= s) & (enc < s + 1)).sum())} for s in range(seconds)
        ]
        rate = len(enc) / duration if duration else 0.0
        axes[node] = {
            "name": name, "f5_rows": int(len(f5)), "encoder_rows": int(len(enc)), "encoder_rate_hz": round(rate, 2),
            "max_gap_ms": round(float(gaps.max()) * 1000.0, 2) if len(gaps) else None,
            "gaps_over_limit": int((gaps > GAP_FAIL_S).sum()), "per_second": per_second,
            "sources": _sources(rows),
        }
        if expected_hz and not len(enc):
            problems.append(f"{name}: no encoder rows during the path")
        elif expected_hz and axes[node]["gaps_over_limit"]:
            problems.append(f"{name}: {axes[node]['gaps_over_limit']} encoder gaps over {GAP_FAIL_S * 1000:g} ms (max {axes[node]['max_gap_ms']} ms)")
        if expected_hz and abs(rate - expected_hz) > expected_hz * RATE_TOLERANCE:
            problems.append(f"{name}: encoder rate {rate:.1f} Hz against the {expected_hz:g} Hz asked for")
        failed = sum(1 for x in record["commands"][node] if x.get("write_status") not in (None, "success"))
        axes[node]["failed_f5_writes"] = failed
        if failed:
            problems.append(f"{name}: {failed} F5 writes failed")
    bus = _bus_counters(record)
    for key in ("rx_errors", "rx_invalid", "adapter_bell"):
        if bus and bus[key]:
            problems.append(f"the bus counters moved: {key} +{bus[key]}")
    rx = None if expected_hz else _rx_stalls(record)
    if rx is not None and (rx["rx_frames"] <= 0 or rx["max_stall_s"] > health.RX_SILENCE_SECONDS):
        problems.append(f"the runtime's received-frame counter moved by {rx['rx_frames']} and stood still for up to {rx['max_stall_s']} s")
    return {
        "verdict": "fail" if problems else "pass", "problems": problems, "run": _run_block(record, duration),
        "axes": axes, "bus": bus, "rx": rx, "health": record.get("health"), "notes": record.get("notes"),
    }


def _sources(rows: list[dict[str, Any]]) -> dict[str, int]:
    counts: dict[str, int] = {}
    for row in rows:
        key = str(row.get("source"))
        counts[key] = counts.get(key, 0) + 1
    return counts


def _rx_stalls(record: dict[str, Any]) -> dict[str, float] | None:
    """How the received-frame counter moved between its reads (about one a second): total, rate and the longest time it stood still."""
    marks = {e["label"]: e["t"] for e in record.get("events", [])}
    start, end = marks.get("path_started", -math.inf), marks.get("path_end_expected", math.inf)
    reads = sorted((c for c in record.get("can_counters") or [] if start <= c["t"] <= end), key=lambda c: c["t"])  # only while the path runs
    if len(reads) < 2:
        return None
    stall, longest, since = 0.0, 0.0, reads[0]["t"]
    for before, after in zip(reads, reads[1:]):
        if after["rx_frames"] != before["rx_frames"]:
            since = after["t"]
        stall = after["t"] - since
        longest = max(longest, stall)
    span = reads[-1]["t"] - reads[0]["t"]
    frames = reads[-1]["rx_frames"] - reads[0]["rx_frames"]
    return {"rx_frames": frames, "rx_hz": round(frames / span, 1) if span > 0 else 0.0, "max_stall_s": round(longest, 2)}


def _bus_counters(record: dict[str, Any]) -> dict[str, int] | None:
    reads = record.get("can_counters") or []
    if len(reads) < 2:
        return None
    first, last = reads[0], reads[-1]
    return {
        "rx_frames": last["rx_frames"] - first["rx_frames"], "f5_stream_frames": last["f5_stream_frames"] - first["f5_stream_frames"],
        "rx_errors": last.get("rx_errors", 0) - first.get("rx_errors", 0), "rx_invalid": last.get("rx_invalid", 0) - first.get("rx_invalid", 0),
        "adapter_bell": last.get("adapter_bell", 0) - first.get("adapter_bell", 0),
    }


def _run_block(record: dict[str, Any], duration: float) -> dict[str, Any]:
    settings = record["settings"]
    return {
        "run_id": record.get("run_id"), "outcome": record.get("outcome"), "seconds": record["inputs"].get("seconds"), "path_duration_s": round(duration, 3),
        "f5_hz": settings["update_rate_hz"], "auto_return_hz": settings["auto_return_hz"], "allow_unsafe_auto_return": settings.get("allow_unsafe_auto_return"),
    }


def format_soak(summary: dict[str, Any]) -> str:
    run = summary["run"]
    mode = f"auto-return {run['auto_return_hz']:g} Hz" if run["auto_return_hz"] else "runtime polling (auto-return off)"
    lines = [f"soak {run['run_id']}: {summary['verdict'].upper()}; {run['path_duration_s']} s at F5 {run['f5_hz']} Hz, {mode}"]
    lines += [f"  PROBLEM: {problem}" for problem in summary["problems"]]
    for node, ax in summary.get("axes", {}).items():
        encoder = f"encoder rows {ax['encoder_rows']} ({ax['encoder_rate_hz']} Hz, sources {ax['sources']}), max gap {ax['max_gap_ms']} ms" if run["auto_return_hz"] else "no encoder rows kept"
        lines.append(f"  {ax['name']:4s} F5 rows {ax['f5_rows']}, {encoder}, failed F5 writes {ax['failed_f5_writes']}")
    if summary.get("rx"):
        lines.append("  runtime received frames: " + ", ".join(f"{k} {v}" for k, v in summary["rx"].items()))
    if summary.get("bus"):
        lines.append("  bus counters over the run: " + ", ".join(f"{k} {v}" for k, v in summary["bus"].items()))
    return "\n".join(lines)
