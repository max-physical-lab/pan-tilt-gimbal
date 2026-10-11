"""Score a recorded run, and compare two runs with paired statistics. Pure functions over ``Run``; no hardware."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any

import numpy as np

from benchmark.metrics import StepResult, TrackingResult, jerk_quantisation_floor, resample, step_response, timing_stats, tracking
from benchmark.port import AXES, COUNTS_PER_MOTOR_REV, GEAR_RATIO, BenchmarkError
from benchmark.session import Run
from benchmark.stats import Comparison, paired_bootstrap
from benchmark.trajectories import Limits, from_spec, min_jerk_duration

ONSET_DEG = 0.002  # commanded departure from the previous goal that counts as "the move began"
MOVING_DEG = 0.5  # an axis participates in a move (or a reference) if it travels at least this far
RATE_HZ = 500.0


def _limits(meta: dict[str, Any]) -> Limits:
    env = meta["envelope"]
    scale = env["margin"]
    return Limits(tuple(v * scale for v in env["velocity_dps"]), tuple(v * scale for v in env["acceleration_dps2"]), tuple(v * scale for v in env["jerk_dps3"]))


def _nan_safe(values: list[float], fn) -> float:
    kept = [v for v in values if math.isfinite(v)]
    return float(fn(kept)) if kept else math.nan


@dataclass
class MoveScore:
    index: int
    start: tuple[float, float]
    target: tuple[float, float]
    arrived: bool
    arrival_s: float
    rise_s: float
    overshoot_deg: float
    settle_rms_mdeg: float
    jerk_rms_dps3: float
    jerk_cost: float
    time_efficiency: float
    planned_s: float
    sphere: tuple[float, float] | None = None  # the (theta, phi) the target was given as
    plan_lag_ms: float = math.nan  # encoder minus the planner's trajectory, per the best time shift (negative: the encoder leads)
    plan_rms_mdeg: float = math.nan  # worst axis: error against the planner's trajectory after that shift
    plan_max_mdeg: float = math.nan
    plan_hp8_mdeg: float = math.nan  # worst axis: the part of that error above 8 Hz - the roughness the eye and ear find
    plan_band_mdeg: float = math.nan  # worst axis: the 10-40 Hz part


@dataclass
class PowerScore:
    idle_w: float
    median_w: float
    p95_w: float
    peak_w: float
    suggested_fan_full_scale_w: float  # peak rounded up: where a power-proportional fan duty would reach 100 %


@dataclass
class Report:
    kind: str
    run_id: str
    warnings: list[str]
    timing: dict[str, Any]
    power: PowerScore | None
    moves: list[MoveScore] = field(default_factory=list)
    tracks: list[dict[str, Any]] = field(default_factory=list)
    summary: dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _timing(run: Run) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for node in AXES:
        out[f"encoder_{node}"] = asdict(timing_stats(run.enc[node][0]))
        if run.cmd[node][0].size > 2:
            out[f"command_{node}"] = asdict(timing_stats(run.cmd[node][0]))
    return out


def _jerk_floor(run: Run) -> float:
    """RMS jerk that encoder quantisation alone would show (worst axis); a jerk number near it is noise, not motion."""
    floors = []
    for node in AXES:
        gap_ms = timing_stats(run.enc[node][0]).median_gap_ms
        if math.isfinite(gap_ms) and gap_ms > 0:
            floors.append(jerk_quantisation_floor(360.0 / COUNTS_PER_MOTOR_REV / GEAR_RATIO[node], 1e3 / gap_ms))
    return max(floors) if floors else math.nan


def _power(run: Run) -> PowerScore | None:
    if run.power_t.size < 4:
        return None
    total = sum(np.nan_to_num(run.power_w[node]) for node in AXES)
    baseline_end = next((e["t"] for e in run.events if e["label"] == "baseline_end"), run.power_t[0])
    idle = total[run.power_t <= baseline_end]
    moving = total[run.power_t > baseline_end]
    if moving.size == 0:
        return None
    peak = float(np.max(moving))
    return PowerScore(float(np.median(idle)) if idle.size else math.nan, float(np.median(moving)), float(np.percentile(moving, 95)), peak, float(math.ceil(peak)))


def _onset(run: Run, previous_goal: tuple[float, float], after: float) -> float | None:
    """Device time of the first commanded setpoint, on either axis, that departs from the previous goal.

    The two axes' command rows are separate rings (a stationary axis only logs keepalives), so each is searched on
    its own clock instead of being paired by index.
    """
    departures = []
    for axis, node in enumerate(AXES):
        t, x = run.cmd[node]
        later = np.nonzero((np.abs(x - previous_goal[axis]) > ONSET_DEG) & (t >= after))[0]
        if later.size:
            departures.append(float(t[later[0]]))
    return min(departures) if departures else None


def _planned_move(run: Run, mark: dict[str, Any], duration_s: float):
    """The planner's trajectory for one recorded hop, rebuilt offline from its start, target, duration and the run's limits."""
    from benchmark.planning import planned_reference  # the runtime's own planner; only loaded when a hop is scored against it

    env = run.meta["envelope"]
    rows = [[env[k][axis] * env["margin"] for k in ("velocity_dps", "acceleration_dps2", "jerk_dps3")] + list(env[r])
            for axis, r in enumerate(("pan_range_deg", "tilt_range_deg"))]
    return planned_reference({"kind": "planned_path", "start": list(mark["start"]), "waypoints": [list(mark["target"])], "limits": rows, "duration_s": duration_s})


def _plan_residual(run: Run, mark: dict[str, Any], duration_s: float) -> dict[str, float] | None:
    reference = _planned_move(run, mark, duration_s)
    t0 = _flight_t0(run, mark, reference)
    if t0 is None:
        return None
    found: list[TrackingResult] = []
    for axis, node in enumerate(AXES):
        if abs(mark["target"][axis] - mark["start"][axis]) < MOVING_DEG:
            continue
        t, x = run.enc[node]
        window = (t >= t0 - 0.3) & (t <= t0 + reference.duration + 0.3)
        try:
            found.append(tracking(reference, axis, t[window] - t0, x[window], rate_hz=RATE_HZ))
        except ValueError:
            return None
    if not found:
        return None
    return {
        "plan_lag_ms": float(np.median([r.lag_ms for r in found])), "plan_rms_mdeg": max(r.rms_mdeg for r in found),
        "plan_max_mdeg": max(r.max_mdeg for r in found), "plan_hp8_mdeg": max(r.hp8_rms_mdeg for r in found),
        "plan_band_mdeg": max(r.band10_40_rms_mdeg for r in found),
    }


def analyse_discrete(run: Run) -> Report:
    limits = _limits(run.meta)
    report = Report("discrete", run.meta["run_id"], list(run.warnings), _timing(run), _power(run))
    starts = {e["index"]: e for e in run.marks("move_start")}
    planned = {e["index"]: e for e in run.marks("move_planned")}
    ends = {e["index"]: e for e in run.marks("move_end")}
    for index in sorted(ends):
        mark = starts[index]
        start, target = tuple(mark["start"]), tuple(mark["target"])
        t_begin = run.device_time(mark["t"])
        t_end = run.device_time(ends[index]["t"])
        onset = _onset(run, start, t_begin - 0.05)
        if onset is None:
            report.warnings.append(f"move {index}: no commanded departure found; skipped")
            continue
        results: list[StepResult] = []
        for axis, node in enumerate(AXES):
            distance = abs(target[axis] - start[axis])
            if distance < MOVING_DEG:
                continue
            t, x = run.enc[node]
            window = (t >= onset - 0.3) & (t <= t_end)
            before = x[(t >= onset - 0.2) & (t < onset)]
            measured_start = float(np.median(before)) if before.size else start[axis]
            results.append(step_response(
                t[window], x[window], start=measured_start, goal=target[axis], command_t=onset, rate_hz=RATE_HZ,
                ideal_time_s=min_jerk_duration(np.array([abs(target[0] - start[0]), abs(target[1] - start[1])]), limits),
            ))
        if not results:
            continue
        residual = _plan_residual(run, mark, planned[index]["planned_duration_s"])
        if residual is None:
            report.warnings.append(f"move {index}: could not be aligned with the planner's trajectory; no plan-residual metrics")
        report.moves.append(MoveScore(
            index, start, target, all(r.arrived for r in results), max(r.arrival_s for r in results),
            _nan_safe([r.rise_s for r in results], max), max(r.overshoot_deg for r in results),
            _nan_safe([r.settle_rms_mdeg for r in results], max), max(r.kinematics.jerk_rms_dps3 for r in results),
            sum(r.kinematics.jerk_cost for r in results), _nan_safe([r.time_efficiency for r in results], min),
            planned[index]["planned_duration_s"], tuple(mark["target_sphere"]) if mark.get("target_sphere") else None,
            **(residual or {}),
        ))
    moves = report.moves
    finite = lambda name: [getattr(m, name) for m in moves if math.isfinite(getattr(m, name))]  # noqa: E731
    report.summary = {
        "moves": float(len(moves)),
        "arrived_fraction": float(np.mean([m.arrived for m in moves])) if moves else math.nan,
        "arrival_s_median": _nan_safe(finite("arrival_s"), np.median),
        "time_efficiency_median": _nan_safe(finite("time_efficiency"), np.median),
        "overshoot_deg_median": _nan_safe(finite("overshoot_deg"), np.median),
        "settle_rms_mdeg_median": _nan_safe(finite("settle_rms_mdeg"), np.median),
        "jerk_rms_dps3_median": _nan_safe(finite("jerk_rms_dps3"), np.median),
        "jerk_noise_floor_dps3": _jerk_floor(run),
        "plan_hp8_mdeg_median": _nan_safe(finite("plan_hp8_mdeg"), np.median),
        "plan_band_mdeg_median": _nan_safe(finite("plan_band_mdeg"), np.median),
        "plan_rms_mdeg_median": _nan_safe(finite("plan_rms_mdeg"), np.median),
        "plan_max_mdeg_median": _nan_safe(finite("plan_max_mdeg"), np.median),
    }
    return report


def _unaligned_rms(reference, axis: int, t: np.ndarray, x: np.ndarray) -> float:
    grid, values = resample(t, x, RATE_HZ)
    keep = (grid >= 0.0) & (grid <= reference.duration)
    return float(np.sqrt(np.mean((values[keep] - reference(grid[keep]).pos[:, axis]) ** 2))) * 1e3


def _plan_departure_s(reference) -> float:
    """When the plan first moves ``ONSET_DEG`` away from its start pose (seconds on the plan's own clock)."""
    state = reference.sample(1000.0)
    moved = np.flatnonzero(np.max(np.abs(state.pos - state.pos[0]), axis=1) > ONSET_DEG)
    return float(state.t[moved[0]]) if moved.size else 0.0


def _flight_t0(run: Run, arm: dict[str, Any], reference) -> float | None:
    """Device time at which a planned path's own clock reads zero.

    The request's round trip says when the path started only to within a fraction of a second, but the runtime's
    command rows say exactly when the commanded pose left the start: that instant, less the plan's own departure
    time, is the plan's zero. The remaining offset (the drive's latency) is what the lag metric reports.
    """
    start, armed = reference(0.0).pos[0], run.device_time(arm["t"])
    left = []
    for axis, node in enumerate(AXES):
        times, commanded = run.cmd[node]
        moved = (times >= armed) & (np.abs(commanded - start[axis]) > ONSET_DEG)
        if moved.any():
            left.append(float(times[moved][0]))
    return min(left) - _plan_departure_s(reference) if left else None


def analyse_tracking(run: Run) -> Report:
    report = Report(run.kind, run.meta["run_id"], list(run.warnings), _timing(run), _power(run))
    arms = {e["index"]: e for e in run.marks("track_arm")}
    max_lag_s = max(0.25, float(run.meta.get("lead_s", 0.0)) + 1.0)  # the carrot leads the reference, so the gimbal may run that far ahead of it
    for mark in run.marks("track_start"):
        index = mark["index"]
        reference = from_spec(arms[index]["spec"])
        if reference.meta.get("planned"):
            t0 = _flight_t0(run, arms[index], reference)
            if t0 is None:
                report.warnings.append(f"track {index}: the runtime's commands never left the start pose; no alignment possible")
                continue
        else:
            t0 = run.device_time(mark["t0"])
        row: dict[str, Any] = {"index": index, "reference": arms[index].get("name", reference.name), "duration_s": reference.duration, "axes": {}}
        for axis, node in enumerate(AXES):
            if float(np.ptp(reference.sample(100.0).pos[:, axis])) < MOVING_DEG:
                continue
            t, x = run.enc[node]
            window = (t >= t0 - 0.5) & (t <= t0 + reference.duration + 0.5)
            if window.sum() < 32:
                report.warnings.append(f"track {index} axis {node}: too few encoder samples")
                continue
            result: TrackingResult = tracking(reference, axis, t[window] - t0, x[window], rate_hz=RATE_HZ, max_lag_s=max_lag_s)
            row["axes"][node] = {**asdict(result), "raw_rms_mdeg": _unaligned_rms(reference, axis, t[window] - t0, x[window])}
        report.tracks.append(row)
    flat = [a for track in report.tracks for a in track["axes"].values()]
    pick = lambda key: _nan_safe([a[key] for a in flat], np.median)  # noqa: E731
    report.summary = {
        "tracks": float(len(report.tracks)),
        "lag_ms_median": pick("lag_ms"),
        "hp8_rms_mdeg_median": pick("hp8_rms_mdeg"),
        "band10_40_rms_mdeg_median": pick("band10_40_rms_mdeg"),
        "rms_mdeg_median": pick("rms_mdeg"),
        "raw_rms_mdeg_median": pick("raw_rms_mdeg"),
        "max_mdeg_median": pick("max_mdeg"),
        "carrots": float(len(run.marks("carrot"))),
        "carrots_refused": float(len(run.marks("carrot_refused"))),  # the planner found no trajectory from its own state
        "path_restarts": float(len(run.marks("path_restart"))),  # the previous path had ended: a ~3 s settle and a new start
    }
    latencies = [m["latency_s"] for m in run.marks("carrot") if "latency_s" in m]
    if latencies:  # how long each retarget call blocked the carrot loop: the runtime's planning time plus any CAN stalls
        report.summary["retarget_latency_s_median"] = float(np.median(latencies))
        report.summary["retarget_latency_s_max"] = float(np.max(latencies))
    if run.marks("path_restart") or run.marks("carrot_refused"):
        report.warnings.append(
            f"the follower was refused or restarted: {len(run.marks('carrot_refused'))} carrots had no solution, "
            f"{len(run.marks('path_restart'))} paths ended between carrots; tracking error includes those gaps"
        )
    return report


def analyse(run: Run) -> Report:
    if run.kind == "discrete":
        return analyse_discrete(run)
    if run.kind in ("tracking", "retarget"):
        return analyse_tracking(run)
    raise BenchmarkError(f"unknown run kind {run.kind!r}")


# metric name -> (extractor over the paired unit, "lower is smoother")
def _paired_values(report: Report) -> dict[str, dict[Any, float]]:
    if report.kind == "discrete":
        return {
            name: {m.index: getattr(m, name) for m in report.moves if math.isfinite(getattr(m, name))}
            for name in ("arrival_s", "overshoot_deg", "settle_rms_mdeg", "plan_hp8_mdeg", "plan_band_mdeg", "plan_rms_mdeg", "jerk_rms_dps3", "jerk_cost")
        }
    out: dict[str, dict[Any, float]] = {}
    for key in ("lag_ms", "hp8_rms_mdeg", "band10_40_rms_mdeg", "rms_mdeg", "raw_rms_mdeg"):
        out[key] = {(t["index"], node): a[key] for t in report.tracks for node, a in t["axes"].items() if math.isfinite(a[key])}
    return out


def compare(a: Report, b: Report) -> dict[str, Comparison | None]:
    """Paired by move index (discrete) or by reference and axis (tracking); both runs must use the same suite."""
    if a.kind != b.kind:
        raise BenchmarkError(f"cannot compare a {a.kind} run with a {b.kind} run")
    left, right = _paired_values(a), _paired_values(b)
    out: dict[str, Comparison | None] = {}
    for name in left:
        shared = sorted(set(left[name]) & set(right[name]), key=str)
        out[name] = paired_bootstrap(np.array([left[name][k] for k in shared]), np.array([right[name][k] for k in shared])) if len(shared) >= 3 else None
    return out


def format_report(report: Report) -> str:
    lines = [f"{report.kind} run {report.run_id}"]
    for warning in report.warnings:
        lines.append(f"  ! {warning}")
    if report.kind == "discrete":
        lines.append("  idx  theta   phi   pan/tilt start -> target (deg)       arrive s  eff   over deg  settle mdeg  hp8 mdeg  plan rms  plan max  jerk rms")
        for m in report.moves:
            at = f"{m.sphere[0]:5.1f} {m.sphere[1]:5.1f}" if m.sphere else "    -     -"
            lines.append(
                f"  {m.index:3d}  {at}  ({m.start[0]:7.1f},{m.start[1]:6.1f}) -> ({m.target[0]:7.1f},{m.target[1]:6.1f})  "
                f"{m.arrival_s:7.2f}  {m.time_efficiency:4.2f}  {m.overshoot_deg:7.3f}  {m.settle_rms_mdeg:10.1f}  {m.plan_hp8_mdeg:8.1f}  {m.plan_rms_mdeg:8.1f}  {m.plan_max_mdeg:8.1f}  {m.jerk_rms_dps3:9.0f}{'' if m.arrived else '  NOT ARRIVED'}"
            )
    else:
        lines.append("  track  curve            axis  lag ms   hp8 mdeg  10-40Hz mdeg  rms mdeg  raw rms mdeg  max mdeg")
        for t in report.tracks:
            for node, a in t["axes"].items():
                lines.append(
                    f"  {t['index']:5d}  {str(t['reference'])[:15]:15s} {node:4d}  {a['lag_ms']:6.1f}  {a['hp8_rms_mdeg']:8.2f}  {a['band10_40_rms_mdeg']:12.2f}  {a['rms_mdeg']:8.1f}  {a['raw_rms_mdeg']:12.1f}  {a['max_mdeg']:8.1f}"
                )
    lines.append("  summary: " + ", ".join(f"{k}={v:.4g}" for k, v in report.summary.items()))
    jerk, floor = report.summary.get("jerk_rms_dps3_median"), report.summary.get("jerk_noise_floor_dps3")
    if jerk is not None and floor and jerk < 2.0 * floor:
        lines.append("  note: median jerk is within 2x of the encoder quantisation noise floor; rely on the plan residual (hp8, rms), settle, overshoot and arrival")
    if report.power:
        p = report.power
        lines.append(f"  motor power: idle {p.idle_w:.1f} W, median {p.median_w:.1f} W, p95 {p.p95_w:.1f} W, peak {p.peak_w:.1f} W -> fan full-scale {p.suggested_fan_full_scale_w:.0f} W")
    return "\n".join(lines)


def format_comparison(result: dict[str, Comparison | None]) -> str:
    lines = ["  metric                 change (B-A)   95% CI                  relative   verdict"]
    for name, c in result.items():
        if c is None:
            lines.append(f"  {name:22s} too few paired samples")
            continue
        verdict = "no difference" if not c.significant else ("B smoother" if c.median_difference < 0 else "B ROUGHER")
        lines.append(f"  {name:22s} {c.median_difference:+12.4g}  [{c.ci_low:+.4g}, {c.ci_high:+.4g}]  {c.relative_change:+8.1%}   {verdict}")
    return "\n".join(lines)
