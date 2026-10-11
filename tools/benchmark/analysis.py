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

from benchmark import canload
from benchmark.port import BenchmarkError

SCHEMA_PREFIX = "gimbal-benchmark/discrete/"
AXIS_NAMES = {"1": "Pan", "2": "Tilt"}
REST_GUARD_S = 0.05  # encoder rows earlier than this before the path start form the rest baseline
SETTLE_BAND_DEG = 0.35  # the control runtime's own "arrived" band
LAG_SEARCH_S = 0.15
LAG_STEP_S = 0.0025
INTERVAL_LIMIT_US = 12000.0  # intervals beyond this are counted, not binned
BURST_US = 300.0  # rows closer than this arrived back to back
GAP_S = 0.02  # an encoder interval longer than this is reported as a gap
MAX_GAPS = 20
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
    if not schema.startswith(SCHEMA_PREFIX):
        raise BenchmarkError(f"{path} is not a discrete benchmark record (schema {schema!r})")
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


def _intervals(t: np.ndarray) -> tuple[np.ndarray, dict[str, Any]]:
    d = np.diff(t) * 1e6
    core = d[d < INTERVAL_LIMIT_US]
    gaps = [{"at_s": _round(t[i]), "ms": _round(d[i] / 1000.0, 2)} for i in np.flatnonzero(d > GAP_S * 1e6)[:MAX_GAPS]]
    return d, {
        "intervals": int(len(d)),
        "rows_per_s_overall": _round((len(t) - 1) / (t[-1] - t[0]), 2),
        "mean_us": _round(core.mean(), 1), "median_us": _round(np.median(core), 1), "std_us": _round(core.std(), 1),
        "p01_us": _round(np.percentile(core, 1), 1), "p99_us": _round(np.percentile(core, 99), 1),
        "burst_fraction": _round((d < BURST_US).mean(), 4),
        "beyond_limit": int((d >= INTERVAL_LIMIT_US).sum()), "max_ms": _round(d.max() / 1000.0, 2),
        "gaps_over_20ms": gaps,
    }


def analyze(record: dict[str, Any]) -> Analysis:
    plan = record.get("plan")
    if not plan:
        raise BenchmarkError("the record has no plan: the run stopped before the path was planned")
    duration = float(plan["duration_seconds"])
    t0 = _path_start(record, duration)
    plan_t = np.array(plan["time"], float)
    model = record["encoder_model"]
    series: dict[str, Any] = {
        "t0": t0, "duration": duration, "plan_t": plan_t, "knots": list(plan["waypoint_times_s"]),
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
        series["enc_rate"][node] = slope_rate(t)
        tracking[node] = {"name": name, "encoder_sign": int(sign), "rest_rows": int(rest_rows.sum()), **_tracking(t, ang, plan_t, plan_pos, duration)}
        series["enc_intervals_us"][node], encoder[node] = _intervals(t)
        encoder[node]["name"] = name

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
        }
    marks = {e["label"]: e["t"] for e in record.get("events", [])}
    start_latency = marks["path_started"] - marks["path_request"] if {"path_started", "path_request"} <= marks.keys() else None
    can = canload.analyze(record, t0, duration, series)
    series["can"] = None if can is None else can[1]
    summary = {
        "run": {
            "run_id": record.get("run_id"), "outcome": record.get("outcome"), "reason": record.get("reason"),
            "t_ref_s": record["inputs"]["t_ref_s"], "points": record["inputs"]["points"], "seed": record["settings"]["seed"],
            "start_request_latency_s": _round(start_latency, 2), "path_duration_s": _round(duration, 4), "path_length_rad": _round(plan["time_scaling"]["path_length_radians"], 4),
            "peak_planned_velocity_dps": {n: _round(plan["axes"][n]["peaks"]["velocity_degrees_per_second"], 1) for n in AXIS_NAMES},
            "f5_update_rate_hz": record["settings"]["update_rate_hz"], "encoder_period_ms": record["settings"]["encoder_period_ms"],
            "auto_return_hz": record["settings"].get("auto_return_hz", 1000.0 / record["settings"]["encoder_period_ms"]),
        },
        "tracking": tracking, "f5": f5, "encoder_intervals": encoder,
        "can_bus": None if can is None else can[0], "imu": _imu(record, t0), "power": _power(record, t0, duration), "clock": record.get("clock", {}).get("client_minus_device_s"),
    }
    return Analysis(summary, series)


def _imu(record: dict[str, Any], t0: float) -> dict[str, Any] | None:
    rows = [x for x in record.get("imu", []) if isinstance(x.get("gyro_dps"), list) and x.get("monotonic") is not None]
    if len(rows) < 10:
        return None
    t = np.array([x["monotonic"] for x in rows], float) - t0
    gyro = np.array([x["gyro_dps"] for x in rows], float)
    rest = t < -REST_GUARD_S
    bias = gyro[rest].mean(axis=0) if rest.sum() >= 5 else None
    duration = record["plan"]["duration_seconds"]
    moving = (t >= 0.0) & (t <= duration)
    out: dict[str, Any] = {"rows": len(rows), "rate_hz": _round((len(rows) - 1) / (t[-1] - t[0]), 2), "rest_bias_dps": None if bias is None else [_round(v, 3) for v in bias]}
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


def format_summary(summary: dict[str, Any]) -> str:
    run = summary["run"]
    lines = [
        f"run {run['run_id']}: {run['outcome']}; T_ref {run['t_ref_s']:g} s, {run['points']} points (seed {run['seed']}), F5 {run['f5_update_rate_hz']} Hz, "
        f"auto-return {run['auto_return_hz']:g} Hz, planned path {run['path_duration_s']:.2f} s (start request answered after {run['start_request_latency_s']} s) "
        f"({run['path_length_rad']:.2f} rad), peak planned speed "
        + ", ".join(f"{AXIS_NAMES[n]} {v:g} deg/s" for n, v in run["peak_planned_velocity_dps"].items()),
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
            f"p1..p99 {e['p01_us']}..{e['p99_us']} us, {e['burst_fraction']:.1%} back to back, {len(e['gaps_over_20ms'])} gaps over 20 ms (max {e['max_ms']} ms)"
        )
    bus = summary.get("can_bus")
    if bus:
        for label in ("rest", "path"):
            w = bus[label]
            if w:
                by = w["nominal_pct_mean_by_frame"]
                lines.append(
                    f"CAN bus ({label}): {w['nominal_pct_mean']}% of {bus['bitrate_bps'] // 1000} kbit/s over {bus['window_s'] * 1000:g} ms windows (peak {w['nominal_pct_peak']}%); "
                    f"worst-case stuffing {w['worst_case_pct_mean']}% (peak {w['worst_case_pct_peak']}%); by frame: F5 write {by['f5_write']}%, "
                    f"F5 reply (modelled) {by['f5_reply']}%, encoder auto-return {by['auto_return']}%"
                )
        check = bus.get("counter_check")
        if check:
            lines.append(
                f"counter check: runtime F5 counter {check['f5_stream_frames_counter']} vs {check['f5_path_rows']} F5 path rows; "
                f"other writes counter {check['relayed_frames_counter']} (hold rows {check['hold_rows']})"
            )
    if summary["imu"]:
        imu = summary["imu"]
        lines.append(f"IMU: {imu['rows']} rows at {imu['rate_hz']} Hz, rest bias {imu['rest_bias_dps']} deg/s, gyro peak {imu.get('gyro_peak_dps')} deg/s")
    if summary["power"]:
        lines.append("power: " + ", ".join(f"{v['name']} mean {v['mean_w']} W peak {v['peak_w']} W" for k, v in summary["power"].items() if k in AXIS_NAMES))
    return "\n".join(lines)
