"""Offline analysis of one discrete-benchmark JSON record (numpy only; the graphs live in plots.py).

Time is expressed as seconds since the planned path started on the device clock: the first F5 row of the path minus
the progress it had already made. Encoder and F5 rows come from the same Pi clock, so they need no further alignment.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from benchmark import canload, health, identity
from benchmark.port import BenchmarkError

SCHEMA_PREFIXES = ("gimbal-benchmark/discrete/", "gimbal-benchmark/continuous/")
AXIS_NAMES = {"1": "Pan", "2": "Tilt"}
REST_GUARD_S = 0.05  # encoder rows earlier than this before the path start form the rest baseline
SETTLE_BAND_DEG = 0.35  # the control runtime's own "arrived" band
LAG_SEARCH_S = 0.15
LAG_STEP_S = 0.0025
INTERVAL_LIMIT_US = 12000.0  # intervals beyond this are counted, not binned
BURST_US = 300.0  # rows closer than this arrived back to back
GAP_S = 0.02  # an encoder interval longer than this is reported as a gap
MAX_GAPS = 20
MAX_ERRORS = 5  # failed F5 writes listed individually; the count is always complete
RATE_ROWS = 25  # window of the encoder rate estimate (about 0.1 s at 250 Hz)
RATE_SPAN_LIMIT_S = 0.4  # a window stretching over more than this crosses a stream gap and is not estimated


@dataclass(frozen=True)
class Analysis:
    summary: dict[str, Any]  # JSON-serialisable metrics
    series: dict[str, Any]  # arrays the graphs are drawn from


def load(path: Path) -> dict[str, Any]:
    try:
        record = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise BenchmarkError(f"cannot read {path}: {exc}") from exc
    schema = str(record.get("schema", "")) if isinstance(record, dict) else ""
    if not schema.startswith(SCHEMA_PREFIXES):
        raise BenchmarkError(f"{path} is not a benchmark run record (schema {schema!r})")
    return record


def _path_start(record: dict[str, Any], duration: float) -> float:
    for node in AXIS_NAMES:
        for row in record["commands"][node]:
            if row.get("path_id") and row.get("path_progress_normalized") is not None:
                return float(row["monotonic"]) - float(row["path_progress_normalized"]) * duration
    raise BenchmarkError("the record has no F5 rows of the path: the run stopped before the path started")


def slope_rate(t: np.ndarray, rows: int = RATE_ROWS, max_span: float = RATE_SPAN_LIMIT_S) -> tuple[np.ndarray, np.ndarray]:
    """Rows per second as the least-squares slope of row index against time over ``rows`` consecutive rows.

    Robust to timestamp jitter (unlike 1/interval); NaN where the window crosses a gap in the stream.
    """
    if len(t) < rows:
        return np.array([]), np.array([])
    windows = np.lib.stride_tricks.sliding_window_view(t, rows)
    index = np.arange(rows) - (rows - 1) / 2.0
    centred = windows - windows.mean(axis=1, keepdims=True)
    rate = (centred * index).sum(axis=1) / (centred**2).sum(axis=1)
    rate[(windows[:, -1] - windows[:, 0]) > max_span] = np.nan
    return windows.mean(axis=1), rate


def _round(value: float | None, digits: int = 4) -> float | None:
    return None if value is None or not math.isfinite(value) else round(float(value), digits)


def _tracking(t: np.ndarray, ang: np.ndarray, plan_t: np.ndarray, plan_pos: np.ndarray, duration: float) -> dict[str, Any]:
    fit = np.interp(t, plan_t, plan_pos)  # np.interp holds the end values: the start pose before the path, the last point after it
    error = ang - fit
    on_path = (t >= 0.0) & (t <= duration)
    window = (t >= 0.0) & (t <= duration + 0.5)
    lags = np.arange(-LAG_SEARCH_S, LAG_SEARCH_S + LAG_STEP_S / 2, LAG_STEP_S)
    rms_by_lag = [float(np.sqrt(np.mean((ang[window] - np.interp(t[window] - lag, plan_t, plan_pos)) ** 2))) for lag in lags]
    best = int(np.argmin(rms_by_lag))
    after = np.flatnonzero(t > duration)
    settled_at = None  # seconds after the path end from which the error stays inside the runtime's arrival band
    if len(after) and abs(error[-1]) <= SETTLE_BAND_DEG:
        outside = after[np.abs(error[after]) > SETTLE_BAND_DEG]
        settled_at = 0.0 if not len(outside) else float(t[outside[-1] + 1] - duration)  # the last outside row is never the last row
    return {
        "rms_deg": _round(np.sqrt(np.mean(error[on_path] ** 2))),
        "max_abs_deg": _round(np.abs(error[on_path]).max()),
        "final_error_deg": _round(error[-1]),
        "best_shift_ms": _round(lags[best] * 1000.0, 2),
        "rms_at_best_shift_deg": _round(rms_by_lag[best]),
        "settled_within_band_after_s": _round(settled_at),
    }


def _counter(rows: list[dict[str, Any]], key: str, stream_key: str) -> tuple[np.ndarray, np.ndarray] | None:
    """The counter every row carries and the stream it belongs to; None unless all rows have one (records from before it was kept)."""
    values = [x.get(key) for x in rows]
    if not rows or any(isinstance(v, bool) or not isinstance(v, int) for v in values):
        return None
    return np.array(values, np.int64), np.array([str(x.get(stream_key)) for x in rows])


def _skips(counter: tuple[np.ndarray, np.ndarray] | None) -> tuple[np.ndarray, int] | None:
    """Numbers the counter skipped between consecutive rows (0 where it advanced by one) and how often it failed to advance.

    The counter restarts when its stream changes (a new stream generation, another IMU source), so a change is not a skip.
    """
    if counter is None:
        return None
    sequence, stream = counter
    step, same = np.diff(sequence), stream[1:] == stream[:-1]
    return np.where(same & (step > 1), step - 1, 0), int((same & (step <= 0)).sum())


def _scales(record: dict[str, Any]) -> tuple[float, float, float]:
    """(interval limit in us, gap in s, rate window span in s): the constants, stretched where the host polls the encoder slower than they assume."""
    hz = (record.get("settings") or {}).get("encoder_poll_hz")
    if not hz:
        return INTERVAL_LIMIT_US, GAP_S, RATE_SPAN_LIMIT_S
    return max(INTERVAL_LIMIT_US, 3e6 / hz), max(GAP_S, 2.5 / hz), max(RATE_SPAN_LIMIT_S, 4.0 * RATE_ROWS / hz)


def _intervals(t: np.ndarray, skipped: np.ndarray | None = None, limit_us: float = INTERVAL_LIMIT_US, gap_s: float = GAP_S) -> tuple[np.ndarray, dict[str, Any]]:
    d = np.diff(t) * 1e6
    core = d[d < limit_us]
    gap_at = np.flatnonzero(d > gap_s * 1e6)
    gaps = [{"at_s": _round(t[i]), "ms": _round(d[i] / 1000.0, 2)} | ({} if skipped is None else {"missing_frames": int(skipped[i])}) for i in gap_at[:MAX_GAPS]]
    return d, {
        "intervals": int(len(d)),
        "rows_per_s_overall": _round((len(t) - 1) / (t[-1] - t[0]), 2),
        "mean_us": _round(core.mean(), 1), "median_us": _round(np.median(core), 1), "std_us": _round(core.std(), 1),
        "p01_us": _round(np.percentile(core, 1), 1), "p99_us": _round(np.percentile(core, 99), 1),
        "burst_fraction": _round((d < BURST_US).mean(), 4),
        "beyond_limit": int((d >= limit_us).sum()), "max_ms": _round(d.max() / 1000.0, 2),
        "gaps_over_20ms": gaps, "gap_count": int(len(gap_at)), "gap_threshold_ms": round(gap_s * 1000.0, 1),  # 20 ms unless the host polls slower than that
        # no skipped number across a gap: every frame reached the receiver, just late (a stall, then a burst); skipped numbers: frames it counted but never recorded
        "gaps_delivered_late": None if skipped is None else int((skipped[gap_at] == 0).sum()),
        "gaps_with_missing_frames": None if skipped is None else int((skipped[gap_at] > 0).sum()),
    }


def _sequence_loss(rows: int, skipped: np.ndarray, reversals: int) -> dict[str, Any]:
    """Frames the receiver's own counter numbered that never became a row, from the gaps in that counter."""
    missing = int(skipped.sum())
    return {"frames_counted": rows + missing, "frames_missing": missing, "jumps": int((skipped > 0).sum()), "reversals": reversals}


def _write_health(commands: list[dict[str, Any]], t0: float) -> dict[str, Any] | None:
    """Did every F5 write reach the bus: the runtime records each attempt's outcome, which a rate statistic would hide."""
    rows = [x for x in commands if x.get("write_status") is not None]
    if not rows:
        return None
    failed = [x for x in rows if x["write_status"] != "success"]
    cost = np.array([x["can_write_duration_ms"] for x in rows if isinstance(x.get("can_write_duration_ms"), (int, float))], float)
    return {
        "rows_checked": len(rows), "failed_writes": len(failed), "stale_generation_writes": sum(bool(x.get("stale_generation_at_completion")) for x in rows),
        "errors": [
            {"at_s": _round(float(x["monotonic"]) - t0), "status": x["write_status"], "type": x.get("write_error_type"), "message": str(x.get("write_error_message"))[:120]}
            for x in failed[:MAX_ERRORS]
        ],
        "can_write_ms_p99": _round(np.percentile(cost, 99), 3) if len(cost) else None, "can_write_ms_max": _round(cost.max(), 3) if len(cost) else None,
    }


def _hops(record: dict[str, Any], t0: float, duration: float, plan: dict[str, Any], series: dict[str, Any]) -> dict[str, Any] | None:
    """Score every hop (the stretch between two random points) on its own, with the hop edges taken from the runtime's own F5 rows.

    Each F5 row carries the index of the planner segment it was computed in; the first row of a segment is where the
    runtime considers the hop to have begun. Those edges are compared with the plan's knot times as a consistency check.
    """
    starts: dict[int, float] = {}
    count = 0
    for node in AXIS_NAMES:
        for x in record["commands"][node]:
            hop, total = x.get("path_segment_index"), x.get("path_segment_count")
            if x.get("path_id") and isinstance(hop, int) and isinstance(total, int):
                count = max(count, total)
                starts[hop] = min(starts.get(hop, math.inf), float(x["monotonic"]) - t0)
    if not count:
        return None
    edges = [0.0] + [next((starts[j] for j in range(k, count) if j in starts), duration) for k in range(1, count)] + [duration]
    edges = np.maximum.accumulate(np.array(edges))
    knots = plan.get("waypoint_times_s") or []
    offset_ms = np.abs(edges[1:-1] - np.array(knots[1:count], float)) * 1000.0 if len(knots) == count + 1 else np.array([])
    axes: dict[str, Any] = {}
    for node, name in AXIS_NAMES.items():
        t, ang, pos = series["enc_t"][node], series["enc_deg"][node], series["plan_pos"][node]
        error = ang - np.interp(t, series["plan_t"], pos)
        f5_t = np.array([float(x["monotonic"]) - t0 for x in record["commands"][node] if x.get("path_id")])
        rows = []
        for k in range(count):
            a, b = float(edges[k]), float(edges[k + 1])
            inside = (t >= a) & ((t < b) if k < count - 1 else (t <= b))
            e = error[inside]
            rows.append({
                "hop": k, "travel_deg": _round(np.interp(b, series["plan_t"], pos) - np.interp(a, series["plan_t"], pos)),
                "rms_deg": _round(np.sqrt(np.mean(e**2))) if len(e) else None, "max_abs_deg": _round(np.abs(e).max()) if len(e) else None,
                "end_error_deg": _round(e[-1]) if len(e) else None, "encoder_rows": int(inside.sum()),
                "f5_rows": int(((f5_t >= a) & ((f5_t < b) if k < count - 1 else (f5_t <= b))).sum()),
            })
        scored = [r for r in rows if r["rms_deg"] is not None]
        axes[node] = {
            "name": name, "median_rms_deg": _round(np.median([r["rms_deg"] for r in scored])) if scored else None,
            "worst_rms_hop": max(scored, key=lambda r: r["rms_deg"])["hop"] if scored else None,
            "worst_end_error_hop": max(scored, key=lambda r: abs(r["end_error_deg"]))["hop"] if scored else None,
            "rows": rows,
        }
    return {
        "count": count, "edges_s": [_round(float(v)) for v in edges],
        "edge_vs_plan_knot_max_ms": _round(float(offset_ms.max()), 2) if len(offset_ms) else None, "axes": axes,
    }


def analyze(record: dict[str, Any]) -> Analysis:
    plan = record.get("plan")
    if not plan:
        raise BenchmarkError("the record has no plan: the run stopped before the path was planned")
    duration = float(plan["duration_seconds"])
    t0 = _path_start(record, duration)
    plan_t = np.array(plan["time"], float)
    model = record["encoder_model"]
    limit_us, gap_s, span_s = _scales(record)
    series: dict[str, Any] = {
        "t0": t0, "duration": duration, "interval_limit_us": limit_us, "plan_t": plan_t, "knots": list(plan["waypoint_times_s"]),
        "plan_pos": {}, "enc_t": {}, "enc_deg": {}, "enc_rate": {}, "enc_intervals_us": {}, "cmd_t": {}, "cmd_hold": {}, "f5_rate": {},
    }
    tracking: dict[str, Any] = {}
    f5: dict[str, Any] = {}
    encoder: dict[str, Any] = {}
    for node, name in AXIS_NAMES.items():
        plan_pos = np.array(plan["axes"][node]["position"], float)
        series["plan_pos"][node] = plan_pos
        rows = record["encoder"][node]
        if len(rows) < 10:
            raise BenchmarkError(f"{name} has only {len(rows)} encoder rows")
        t = np.array([x["monotonic"] for x in rows], float) - t0
        counts = np.array([x["raw_encoder_counts_0x35"] for x in rows], float)
        rest_rows = t < -REST_GUARD_S
        if rest_rows.sum() < 5:
            rest_rows = np.arange(len(t)) < 5
        raw = (counts - np.median(counts[rest_rows])) / model["counts_per_motor_rev"] / model["gear_ratio"][node] * 360.0
        window = (t >= 0.0) & (t <= duration)
        fit = np.interp(t, plan_t, plan_pos)
        sign = 1.0
        if window.sum() > 2 and raw[window].std() > 0 and fit[window].std() > 0:
            sign = 1.0 if np.corrcoef(raw[window], fit[window])[0, 1] >= 0 else -1.0
        ang = sign * raw
        series["enc_t"][node], series["enc_deg"][node] = t, ang
        series["enc_rate"][node] = slope_rate(t, max_span=span_s)
        tracking[node] = {"name": name, "encoder_sign": int(sign), "rest_rows": int(rest_rows.sum()), **_tracking(t, ang, plan_t, plan_pos, duration)}
        skips = _skips(_counter(rows, "source_sequence", "stream_generation"))
        series["enc_intervals_us"][node], encoder[node] = _intervals(t, None if skips is None else skips[0], limit_us, gap_s)
        encoder[node]["name"] = name
        encoder[node]["sequence"] = None if skips is None else _sequence_loss(len(rows), *skips)

        commands = record["commands"][node]
        tc = np.array([x["monotonic"] for x in commands], float) - t0
        hold = np.array([bool(x.get("hold")) for x in commands])
        series["cmd_t"][node], series["cmd_hold"][node] = tc, hold
        series["f5_rate"][node] = (tc[:-1], 1.0 / np.diff(tc)) if len(tc) > 1 else (np.array([]), np.array([]))
        moving = np.array([bool(x.get("path_id")) for x in commands])
        position = np.array([x.get("position_degrees") or 0.0 for x in commands], float)
        interval = np.diff(tc[moving]) * 1e6
        holds = tc[hold]
        f5[node] = {
            "name": name, "path_writes": int(moving.sum()),
            "path_rate_hz": _round((moving.sum() - 1) / (tc[moving][-1] - tc[moving][0]), 3),
            "interval_median_us": _round(np.median(interval), 1), "interval_p99_us": _round(np.percentile(interval, 99), 1),
            "interval_max_us": _round(interval.max(), 1), "interval_std_us": _round(interval.std(), 1),
            "hold_writes": int(hold.sum()), "hold_period_median_s": _round(np.median(np.diff(holds)), 3) if len(holds) > 1 else None,
            "max_deviation_from_plan_deg": _round(np.abs(np.interp(tc[moving], plan_t, plan_pos) - position[moving]).max()),
            "write_health": _write_health(commands, t0),
        }
    marks = {e["label"]: e["t"] for e in record.get("events", [])}
    start_latency = marks["path_started"] - marks["path_request"] if {"path_started", "path_request"} <= marks.keys() else None
    hops = None if record["inputs"].get("curve") else _hops(record, t0, duration, plan, series)  # a continuous curve has no hops: its waypoints are not stops
    validity = health.assess(record, duration, series["enc_t"])
    can = canload.analyze(record, t0, duration, series)
    series["can"] = None if can is None else can[1]
    summary = {
        "run": {
            "run_id": record.get("run_id"), "software": record.get("software"), "outcome": record.get("outcome"), "reason": record.get("reason"),
            "valid": validity["valid"], "problems": validity["problems"], "encoder_last_row_s": validity["encoder_last_row_s"],
            "t_ref_s": record["inputs"]["t_ref_s"], "points": record["inputs"]["points"], "curve": record["inputs"].get("curve"), "seed": record["settings"]["seed"],
            "start_request_latency_s": _round(start_latency, 2), "path_duration_s": _round(duration, 4), "path_length_rad": _round(plan["time_scaling"]["path_length_radians"], 4),
            "peak_planned_velocity_dps": {n: _round(plan["axes"][n]["peaks"]["velocity_degrees_per_second"], 1) for n in AXIS_NAMES},
            "f5_update_rate_hz": record["settings"]["update_rate_hz"], "encoder_period_ms": record["settings"]["encoder_period_ms"],
            "auto_return_hz": record["settings"].get("auto_return_hz", 1000.0 / record["settings"]["encoder_period_ms"] if record["settings"]["encoder_period_ms"] else 0.0),
            "encoder_poll_hz": record["settings"].get("encoder_poll_hz"),
        },
        "tracking": tracking, "hops": hops, "f5": f5, "encoder_intervals": encoder, "polling": poll_summary(record),
        "can_bus": None if can is None else can[0], "imu": _imu(record, t0), "power": _power(record, t0, duration), "clock": record.get("clock", {}).get("client_minus_device_s"),
    }
    return Analysis(summary, series)


POLL_COUNTERS = ("polls_scheduled", "polls_sent", "polls_fenced", "polls_failed", "poll_slots_skipped", "poll_timeouts", "poll_ambiguous_replies")


def _spread(values: np.ndarray, **named: float) -> dict[str, float | None] | None:
    return None if not len(values) else {name: _round(np.percentile(values, q), 3) for name, q in named.items()}


def poll_summary(record: dict[str, Any]) -> dict[str, Any] | None:
    """What slot polling did over the run (None for a record whose encoder the host did not poll).

    Per axis: the round trip of each query (``poll_rtt_ms``), the margin by which its reply was seen ahead of the axis's next
    F5 frame (negative: only after that frame was due, so the reply competed with it for the bus) and the replies that could
    not be attributed to one query. Overall: the pacer's and the feedback service's own counters, as the delta over the run.
    """
    hz = (record.get("settings") or {}).get("encoder_poll_hz")
    if not hz:
        return None
    axes: dict[str, Any] = {}
    for node, name in AXIS_NAMES.items():
        rows = [x for x in (record.get("encoder") or {}).get(node, []) if x.get("poll_rtt_ms") is not None]
        rtt = np.array([x["poll_rtt_ms"] for x in rows], float)
        margin = np.array([x["reply_to_next_f5_margin_ms"] for x in rows if x.get("reply_to_next_f5_margin_ms") is not None], float)
        axes[node] = {
            "name": name, "replies": len(rows),
            "rtt_ms": _spread(rtt, p50=50, p99=99, max=100), "margin_ms": _spread(margin, min=0, p01=1, p50=50),
            "replies_after_next_f5": int((margin < 0).sum()), "ambiguous_replies": sum(1 for x in rows if (x.get("poll_outstanding") or 0) > 1),
        }
    reads = record.get("can_counters") or []
    counters = None
    if len(reads) >= 2 and "polls_sent" in reads[-1]:
        counters = {key: int(reads[-1].get(key, 0) - reads[0].get(key, 0)) for key in POLL_COUNTERS}
    return {"encoder_poll_hz": hz, "axes": axes, "counters": counters}


def format_polling(polling: dict[str, Any]) -> list[str]:
    lines = []
    c = polling["counters"]
    if c:
        lines.append(
            f"slot polling {polling['encoder_poll_hz']} Hz: queries scheduled {c['polls_scheduled']}, written {c['polls_sent']}, fenced {c['polls_fenced']}, failed {c['polls_failed']}, "
            f"slots without a query {c['poll_slots_skipped']}; unanswered {c['poll_timeouts']}, replies not attributable to one query {c['poll_ambiguous_replies']}"
        )
    for ax in polling["axes"].values():
        r, m = ax["rtt_ms"], ax["margin_ms"]
        lines.append(
            f"     {ax['name']:4s} poll replies {ax['replies']}: round trip " + ("none" if r is None else f"p50 {r['p50']} ms, p99 {r['p99']} ms, max {r['max']} ms")
            + "; reply seen before the next F5 by " + ("none" if m is None else f"min {m['min']} ms (p1 {m['p01']}, median {m['p50']})")
            + f", after it for {ax['replies_after_next_f5']}, ambiguous {ax['ambiguous_replies']}"
        )
    return lines


def _imu(record: dict[str, Any], t0: float) -> dict[str, Any] | None:
    every = record.get("imu", [])
    rows = [x for x in every if isinstance(x.get("gyro_dps"), list) and x.get("monotonic") is not None]
    if len(rows) < 10:
        return None
    t = np.array([x["monotonic"] for x in rows], float) - t0
    gyro = np.array([x["gyro_dps"] for x in rows], float)
    rest = t < -REST_GUARD_S
    bias = gyro[rest].mean(axis=0) if rest.sum() >= 5 else None
    duration = record["plan"]["duration_seconds"]
    moving = (t >= 0.0) & (t <= duration)
    out: dict[str, Any] = {"rows": len(rows), "rate_hz": _round((len(rows) - 1) / (t[-1] - t[0]), 2), "rest_bias_dps": None if bias is None else [_round(v, 3) for v in bias]}
    skips = _skips(_counter(every, "sequence", "source_id"))  # over every row: one that carries no gyro sample still advanced the counter
    out["sequence"] = None if skips is None else _sequence_loss(len(every), *skips)
    out["rows_without_gyro"] = len(every) - len(rows)
    if bias is not None and moving.any():
        norm = np.linalg.norm(gyro[moving] - bias, axis=1)
        out["gyro_peak_dps"], out["gyro_rms_dps"] = _round(norm.max(), 1), _round(np.sqrt(np.mean(norm**2)), 1)
    return out


def _power(record: dict[str, Any], t0: float, duration: float) -> dict[str, Any] | None:
    offset = (record.get("clock") or {}).get("client_minus_device_s")
    rows = record.get("power") or []
    if offset is None or not rows:
        return None
    t = np.array([x["t"] for x in rows], float) - offset - t0
    moving = (t >= 0.0) & (t <= duration)
    out: dict[str, Any] = {"readings": len(rows)}
    for node in AXIS_NAMES:
        watts = np.array([x["watts"].get(node, np.nan) for x in rows], float)
        if moving.any():
            out[node] = {"name": AXIS_NAMES[node], "mean_w": _round(np.nanmean(watts[moving]), 2), "peak_w": _round(np.nanmax(watts[moving]), 2)}
    return out


def _sequence_text(loss: dict[str, Any] | None) -> str:
    if loss is None:
        return "no counter in this record"
    text = f"{loss['frames_missing']} of {loss['frames_counted']} counted frames missing in {loss['jumps']} jump{'' if loss['jumps'] == 1 else 's'}" if loss["frames_missing"] else f"counter unbroken over {loss['frames_counted']} frames"
    return text + (f", {loss['reversals']} rows did not advance it" if loss["reversals"] else "")


def _health_text(health: dict[str, Any] | None) -> str:
    if health is None:
        return "no write outcomes in this record"
    cost = f"CAN write p99 {health['can_write_ms_p99']} ms, max {health['can_write_ms_max']} ms"
    stale = f", {health['stale_generation_writes']} completed after their generation was replaced" if health["stale_generation_writes"] else ""
    if not health["failed_writes"]:
        return f"all {health['rows_checked']} succeeded{stale} ({cost})"
    first = health["errors"][0]
    return f"{health['failed_writes']} of {health['rows_checked']} FAILED{stale}, first at {first['at_s']} s: {first['status']} {first['type']} {first['message']} ({cost})"


def _stimulus(run: dict[str, Any]) -> str:
    if run.get("curve"):
        return f"curve {run['curve']} ({run['points']} waypoints, seed {run['seed']})"
    return f"{run['points']} points (seed {run['seed']})"


def _encoder_mode(run: dict[str, Any]) -> str:
    return f"slot polling {run['encoder_poll_hz']} Hz (auto-return off)" if run.get("encoder_poll_hz") else f"auto-return {run['auto_return_hz']:g} Hz"


def format_summary(summary: dict[str, Any]) -> str:
    run = summary["run"]
    lines = [f"INVALID RUN: {problem}" for problem in run.get("problems", [])]
    lines += [
        f"run {run['run_id']}: {run['outcome']}; T_ref {run['t_ref_s']:g} s, {_stimulus(run)}, F5 {run['f5_update_rate_hz']} Hz, "
        f"{_encoder_mode(run)}, planned path {run['path_duration_s']:.2f} s (start request answered after {run['start_request_latency_s']} s) "
        f"({run['path_length_rad']:.2f} rad), peak planned speed "
        + ", ".join(f"{AXIS_NAMES[n]} {v:g} deg/s" for n, v in run["peak_planned_velocity_dps"].items()),
        f"flown by {identity.describe(run['software'])}",
    ]
    for node, name in AXIS_NAMES.items():
        k, f, e = summary["tracking"][node], summary["f5"][node], summary["encoder_intervals"][node]
        lines.append(
            f"{name:4s} tracking: rms {k['rms_deg']} deg, max {k['max_abs_deg']} deg, final {k['final_error_deg']} deg, best shift {k['best_shift_ms']} ms "
            f"(rms {k['rms_at_best_shift_deg']} deg there), settled after {k['settled_within_band_after_s']} s"
        )
        lines.append(
            f"     F5: {f['path_writes']} writes at {f['path_rate_hz']} Hz (interval median {f['interval_median_us']} us, p99 {f['interval_p99_us']} us, max {f['interval_max_us']} us), "
            f"{f['hold_writes']} hold writes every {f['hold_period_median_s']} s, plan deviation max {f['max_deviation_from_plan_deg']} deg"
        )
        lines.append(
            f"     encoder: {e['intervals']} intervals, mean {e['mean_us']} us, median {e['median_us']} us, std {e['std_us']} us, "
            f"p1..p99 {e['p01_us']}..{e['p99_us']} us, {e['burst_fraction']:.1%} back to back, {e['gap_count']} gaps over {e['gap_threshold_ms']:g} ms (max {e['max_ms']} ms)"
        )
        lines.append(f"     encoder frames: {_sequence_text(e['sequence'])}" + (f"; gaps: {e['gaps_delivered_late']} delivered late (counter unbroken), {e['gaps_with_missing_frames']} with frames missing" if e["gap_count"] and e["sequence"] else ""))
        lines.append(f"     F5 writes: {_health_text(f['write_health'])}")
    if summary.get("polling"):
        lines += format_polling(summary["polling"])
    hops = summary.get("hops")
    if hops:
        check = hops["edge_vs_plan_knot_max_ms"]
        lines.append(f"hops: {hops['count']} (edges from the runtime's F5 segment index" + ("" if check is None else f", within {check} ms of the plan's knots") + ")")
        for node, ax in hops["axes"].items():
            worst, end = (ax["rows"][ax[key]] if ax[key] is not None else None for key in ("worst_rms_hop", "worst_end_error_hop"))
            if worst and end:
                lines.append(
                    f"     {ax['name']:4s} hop rms median {ax['median_rms_deg']} deg; worst hop {worst['hop']} (rms {worst['rms_deg']} deg, max {worst['max_abs_deg']} deg over {worst['travel_deg']} deg of travel); "
                    f"largest error at a hop end: hop {end['hop']} ({end['end_error_deg']} deg)"
                )
    bus = summary.get("can_bus")
    if bus:
        for label in ("rest", "path"):
            w = bus[label]
            if w:
                by = w["nominal_pct_mean_by_frame"]
                lines.append(
                    f"CAN bus ({label}): {w['nominal_pct_mean']}% of {bus['bitrate_bps'] // 1000} kbit/s over {bus['window_s'] * 1000:g} ms windows (peak {w['nominal_pct_peak']}%); "
                    f"worst-case stuffing {w['worst_case_pct_mean']}% (peak {w['worst_case_pct_peak']}%); by frame: "
                    + ", ".join(f"{canload.LABELS[name]} {pct}%" for name, pct in by.items())
                )
        check = bus.get("counter_check")
        if check:
            lines.append(
                f"counter check: runtime F5 counter {check['f5_stream_frames_counter']} vs {check['f5_path_rows']} F5 path rows; "
                f"other writes counter {check['relayed_frames_counter']} (hold rows {check['hold_rows']})"
                + (f"; encoder queries scheduled {check['polls_scheduled_counter']}, written {check['polls_sent_counter']}, fenced {check['polls_fenced_counter']}" if "polls_sent_counter" in check else "")
                + (f"; adapter read errors {check['rx_errors_counter']}, invalid lines {check['rx_invalid_counter']}, BELLs {check['adapter_bell_counter']}" if check["rx_errors_counter"] or check["rx_invalid_counter"] or check["adapter_bell_counter"] else "")
            )
    if summary["imu"]:
        imu = summary["imu"]
        lines.append(f"IMU: {imu['rows']} rows at {imu['rate_hz']} Hz ({_sequence_text(imu['sequence'])}" + (f"; {imu['rows_without_gyro']} further row{'' if imu['rows_without_gyro'] == 1 else 's'} without a gyro sample" if imu["rows_without_gyro"] else "") + f"), rest bias {imu['rest_bias_dps']} deg/s, gyro peak {imu.get('gyro_peak_dps')} deg/s")
    if summary["power"]:
        lines.append("power: " + ", ".join(f"{v['name']} mean {v['mean_w']} W peak {v['peak_w']} W" for k, v in summary["power"].items() if k in AXIS_NAMES))
    return "\n".join(lines)
