"""Bus soak: stream F5 and the encoder at chosen rates for a fixed time and judge whether the CAN bus carries them.

The path is the smallest the runtime will fly: out and back by a tenth of a degree on both axes, stretched over the
requested time (T_ref is solved from the planner's own path length), so the F5 stream runs at the full chosen rate with
the gimbal practically standing still. It goes through the same API, pacer and encoder trace as a benchmark run, so what
it exercises is the production path and nothing about the bus has to be re-implemented here.

The encoder traffic is the experiment: ``auto_return_hz`` 0 (the default) leaves the servos to the runtime's own 50 Hz
polling; a rate has the servos stream the encoder; ``encoder_hz`` has the host ask for it on the F5 grid with auto-return
off (slot polling, the host the only talker). Rates that took the bus down are refused unless ``allow_unsafe_auto_return``
says the operator wants to reproduce that (it also lifts the cap on ``encoder_hz``).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

from benchmark import health, identity
from benchmark.analysis import format_polling, poll_summary
from benchmark.plan import plan_path
from benchmark.port import BenchmarkError, GimbalPort
from benchmark.runner import DEFAULT_F5_HZ, auto_return_period_ms, check_bus_traffic, check_encoder_hz, check_f5_hz, fly_path

SCHEMA = "gimbal-benchmark/soak/2"
SCHEMA_PREFIX = "gimbal-benchmark/soak/"
AMPLITUDE_DEG = 0.1
WAYPOINTS = [(AMPLITUDE_DEG, AMPLITUDE_DEG), (0.0, 0.0)]
MIN_SECONDS, MAX_SECONDS = 5.0, 600.0
GAP_FAIL_S = 0.1  # a healthy stream never pauses this long (its longest gap is about 30 ms)
RATE_TOLERANCE = 0.05
F5_DELIVERY_MIN = 0.97  # the pacer's frame counter must show this share of the frames the path needs (real runs: 98.9-100 %)
POLL_LOSS_MAX = 0.02  # share of the queries the pacer wrote that may go unanswered before the soak fails
AXIS_NAMES = {"1": "Pan", "2": "Tilt"}


def _t_ref_for(seconds: float, f5_hz: int):
    def solve(snapshot: dict[str, Any]) -> float:
        guess = seconds * math.pi / (4.0 * math.radians(AMPLITUDE_DEG))  # the path is about 4 x the amplitude long on the unit sphere
        duration = plan_path(snapshot, WAYPOINTS, guess, f5_hz)["duration_seconds"]
        return guess * seconds / duration  # the duration is proportional to T_ref

    return solve


def run_soak(
    port: GimbalPort, out: Path, *, seconds: float, f5_hz: int = DEFAULT_F5_HZ, auto_return_hz: float = 0.0, allow_unsafe_auto_return: bool = False,
    encoder_hz: int | None = None,
) -> Path:
    """Run the soak and write its record to ``out`` (same record layout as a benchmark run, schema ``SCHEMA``)."""
    if not MIN_SECONDS <= seconds <= MAX_SECONDS:
        raise BenchmarkError(f"soak time must be between {MIN_SECONDS:g} and {MAX_SECONDS:g} seconds, got {seconds!r}")
    f5_hz = check_f5_hz(f5_hz)
    if encoder_hz is not None and auto_return_hz:
        raise BenchmarkError("the encoder is either streamed by the servos (--auto-return-hz) or polled by the host (--encoder-hz), not both: that is what slot polling is for")
    if encoder_hz is not None:
        encoder_hz = check_encoder_hz(encoder_hz, f5_hz, port=port, allow_unsafe=allow_unsafe_auto_return)
    period_ms = auto_return_period_ms(auto_return_hz) if auto_return_hz else 0
    if not allow_unsafe_auto_return:
        check_bus_traffic(port, period_ms)
    return fly_path(
        port, out, schema=SCHEMA, waypoints=WAYPOINTS, t_ref_s=_t_ref_for(seconds, f5_hz), f5_hz=f5_hz, period_ms=period_ms,
        inputs={"seconds": seconds, "amplitude_deg": AMPLITUDE_DEG}, settings={"allow_unsafe_auto_return": allow_unsafe_auto_return}, points=[],
        allow_unsafe_period=allow_unsafe_auto_return, commands=False,  # the F5 stream is judged from the runtime's frame counter, not from 400 kB/s of trace rows
        encoder_hz=encoder_hz or None,
    )


def is_soak(record: Any) -> bool:
    return isinstance(record, dict) and str(record.get("schema", "")).startswith(SCHEMA_PREFIX)


def analyze_soak(record: dict[str, Any]) -> dict[str, Any]:
    """Per-second delivery of the encoder stream, the F5 and received-frame counters, and a verdict with the reasons for a failure."""
    duration = float(record["plan"]["duration_seconds"]) if record.get("plan") else 0.0
    marks = {e["label"]: e["t"] for e in record.get("events", [])}
    offset = (record.get("clock") or {}).get("client_minus_device_s")
    recorded = record["settings"].get("commands_recorded", True)  # records from before the soak stopped fetching F5 trace rows carry them
    f5_starts = [float(x["monotonic"]) for node in AXIS_NAMES for x in record["commands"][node] if x.get("path_id")]
    # without auto-return and without slot polling the runtime polls on its own timer and keeps no encoder rows
    expected_hz = record["settings"]["auto_return_hz"] or record["settings"].get("encoder_poll_hz") or None
    if "path_started" not in marks or (recorded and not f5_starts) or (expected_hz and offset is None):
        return {"verdict": "fail", "problems": ["the run stopped before the F5 stream started"], "run": _run_block(record, duration)}
    t0 = min(f5_starts) if recorded and f5_starts else (marks["path_started"] - offset if offset is not None else 0.0)  # with no rows at all there is no clock offset and none is needed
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
            {"t": s, "encoder": int(((enc >= s) & (enc < s + 1)).sum()), **({"f5": int(((f5 >= s) & (f5 < s + 1)).sum())} if recorded else {})} for s in range(seconds)
        ]
        rate = len(enc) / duration if duration else 0.0
        axes[node] = {
            "name": name, "f5_rows": int(len(f5)) if recorded else None, "encoder_rows": int(len(enc)), "encoder_rate_hz": round(rate, 2),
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
        failed = sum(1 for x in record["commands"][node] if x.get("write_status") not in (None, "success")) if recorded else None
        axes[node]["failed_f5_writes"] = failed
        if failed:
            problems.append(f"{name}: {failed} F5 writes failed")
    bus = _bus_counters(record)
    for key in ("rx_errors", "rx_invalid", "adapter_bell"):
        if bus and bus[key]:
            problems.append(f"the bus counters moved: {key} +{bus[key]}")
    polling = poll_summary(record)
    problems += _poll_problems(polling)
    wanted = len(AXIS_NAMES) * record["settings"]["update_rate_hz"] * duration  # F5 frames the pacer must send over the path
    f5 = _f5_delivery(record, wanted)
    if f5["reason"]:
        problems.append(f5["reason"])
    rx = None if expected_hz else _rx_stalls(record)
    if not expected_hz and (rx is None or rx["reads"] < duration / 3.0):
        problems.append("the received-frame counter was read too rarely to tell whether the bus stayed alive")  # a verdict nobody could check is not a pass
    elif rx is not None and (rx["rx_frames"] <= 0 or rx["max_stall_s"] > health.RX_SILENCE_SECONDS):
        problems.append(f"the runtime's received-frame counter moved by {rx['rx_frames']} and stood still for up to {rx['max_stall_s']} s")
    return {
        "verdict": "fail" if problems else "pass", "problems": problems, "run": _run_block(record, duration),
        "axes": axes, "f5": f5, "bus": bus, "rx": rx, "polling": polling, "health": record.get("health"), "notes": record.get("notes"),
    }


def _f5_delivery(record: dict[str, Any], wanted: float) -> dict[str, Any]:
    """What the pacer's cumulative frame counter proves about the F5 frames sent between the path's start and planned end.

    A reading shows the counter as it stood ``pacer_age_s`` before its query time ``t``, give or take ``t_error_s``: an older
    runtime serves it from a stale snapshot (a reading without that age is taken as fresh). Frames counted between a reading taken
    surely at or after the start and one surely at or before the end were sent inside the path (``lower``); frames counted between the
    last reading surely at or before the start and the first surely at or after the end may have been (``upper``). An ``upper`` short of the need fails the
    path and a ``lower`` that reaches it passes. In between, frames no reading places before, inside or after the path
    would decide, so delivery cannot be verified, and an unverified stream fails the soak.
    """
    marks = {e["label"]: e["t"] for e in record.get("events", [])}
    start, end = marks.get("path_started"), marks.get("path_end_expected")
    need = F5_DELIVERY_MIN * wanted
    result: dict[str, Any] = {"verdict": "cannot_verify", "wanted": round(wanted), "lower": None, "upper": None, "inside_s": None, "reason": None}
    reads = sorted(
        (float(c["t"]) - float(c.get("pacer_age_s") or 0.0), float(c.get("t_error_s") or 0.0), int(c["f5_stream_frames"]), c.get("pacer_age_s") is not None)
        for c in record.get("can_counters") or []
    )
    earliest, latest = [t - error for t, error, *_ in reads], [t + error for t, error, *_ in reads]
    if start is None or end is None or not reads:
        why = "the run marks no path start and planned end to place the frame counter in" if reads else "the runtime's frame counters were not read"
        return result | {"reason": f"the F5 stream cannot be verified: {why}"}
    before = [i for i, t in enumerate(latest) if t <= start]
    after = [i for i, t in enumerate(earliest) if t >= end]
    first_in = next((i for i, t in enumerate(earliest) if t >= start), len(reads))
    last_in = max((i for i, t in enumerate(latest) if t <= end), default=-1)
    bracket = [frames for _, _, frames, _ in reads[before[-1] if before else 0:after[0] + 1 if after else len(reads)]]
    if any(later < earlier for earlier, later in zip(bracket, bracket[1:])):
        return result | {"reason": "the F5 stream cannot be verified: the pacer's frame counter went backwards around the path (the CAN owner restarted)"}
    if before and after:
        result["upper"] = reads[after[0]][2] - reads[before[-1]][2]
    if first_in <= last_in:
        result["lower"] = reads[last_in][2] - reads[first_in][2]
        result["inside_s"] = [round(earliest[first_in] - start, 3), round(latest[last_in] - start, 3)]
    lower, upper = result["lower"], result["upper"]
    if upper is not None and upper < need:
        lead, lag = start - latest[before[-1]], earliest[after[0]] - end
        undated = "" if reads[after[0]][3] else "; taken as the counter at their query time: the record does not say how old each counter snapshot was"
        return result | {"verdict": "insufficient", "reason": (
            f"the pacer sent at most {upper} F5 frames during the path, {100.0 * upper / wanted:.1f} % of the {wanted:.0f} it needs "
            f"(counted between readings dated {lead:.2f} s before its start and {lag:.2f} s after its planned end{undated})"
        )}
    if lower is not None and lower >= need:
        return result | {"verdict": "sufficient"}
    if not before or not after:
        why = f"no frame-counter reading is dated {'before the path start' if not before else 'after its planned end'}"
    elif lower is None:
        why = f"no frame-counter reading is dated inside the path; up to {upper} F5 frames were counted around it, and none can be placed inside"
    else:
        why = (f"readings dated {result['inside_s'][0]:.2f}-{result['inside_s'][1]:.2f} s into the {end - start:.2f} s path place only {lower} of the "
               f"{need:.0f} F5 frames needed inside it; up to {upper} were counted around it, and the rest may fall before its start or after its end")
    return result | {"reason": f"the F5 stream cannot be verified: {why}"}


def _poll_problems(polling: dict[str, Any] | None) -> list[str]:
    """What the slot polls' own counters say is wrong: queries the pacer could not write, queries nobody answered, none written at all."""
    counters = (polling or {}).get("counters")
    if not counters:
        return []
    problems: list[str] = []
    if counters["polls_sent"] <= 0:
        problems.append("the pacer wrote no encoder query")
    if counters["polls_failed"]:
        problems.append(f"the pacer failed to write {counters['polls_failed']} encoder queries")
    if counters["polls_sent"] and counters["poll_timeouts"] > POLL_LOSS_MAX * counters["polls_sent"]:
        problems.append(f"{counters['poll_timeouts']} of {counters['polls_sent']} encoder queries got no reply within the window ({100.0 * counters['poll_timeouts'] / counters['polls_sent']:.1f} %, limit {POLL_LOSS_MAX:.0%})")
    return problems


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
    return {"reads": len(reads), "rx_frames": frames, "rx_hz": round(frames / span, 1) if span > 0 else 0.0, "max_stall_s": round(longest, 2)}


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
        "run_id": record.get("run_id"), "software": record.get("software"), "outcome": record.get("outcome"), "seconds": record["inputs"].get("seconds"), "path_duration_s": round(duration, 3),
        "f5_hz": settings["update_rate_hz"], "auto_return_hz": settings["auto_return_hz"], "allow_unsafe_auto_return": settings.get("allow_unsafe_auto_return"),
        "encoder_poll_hz": settings.get("encoder_poll_hz"),
    }


def format_soak(summary: dict[str, Any]) -> str:
    run = summary["run"]
    rows_kept = bool(run["auto_return_hz"] or run.get("encoder_poll_hz"))
    mode = f"auto-return {run['auto_return_hz']:g} Hz" if run["auto_return_hz"] else f"slot polling {run['encoder_poll_hz']} Hz (auto-return off)" if run.get("encoder_poll_hz") else "runtime polling (auto-return off)"
    lines = [f"soak {run['run_id']}: {summary['verdict'].upper()}; {run['path_duration_s']} s at F5 {run['f5_hz']} Hz, {mode}", f"  flown by {identity.describe(run['software'])}"]
    lines += [f"  PROBLEM: {problem}" for problem in summary["problems"]]
    for node, ax in summary.get("axes", {}).items():
        encoder = f"encoder rows {ax['encoder_rows']} ({ax['encoder_rate_hz']} Hz, sources {ax['sources']}), max gap {ax['max_gap_ms']} ms" if rows_kept else "no encoder rows kept"
        f5 = f"F5 rows {ax['f5_rows']}, " if ax["f5_rows"] is not None else ""
        failed = f", failed F5 writes {ax['failed_f5_writes']}" if ax["failed_f5_writes"] is not None else ""
        lines.append(f"  {ax['name']:4s} {f5}{encoder}{failed}")
    if summary.get("polling"):
        lines += ["  " + line for line in format_polling(summary["polling"])]
    if summary.get("rx"):
        lines.append("  runtime received frames: " + ", ".join(f"{k} {v}" for k, v in summary["rx"].items()))
    if summary.get("f5"):
        f5 = summary["f5"]
        lines.append(f"  F5 frames over the path: {f5['verdict']}; placed inside {f5['lower']}, at most {f5['upper']}, of the {f5['wanted']} planned")
    if summary.get("bus"):
        lines.append("  bus counters over the whole capture: " + ", ".join(f"{k} {v}" for k, v in summary["bus"].items()))
    return "\n".join(lines)
