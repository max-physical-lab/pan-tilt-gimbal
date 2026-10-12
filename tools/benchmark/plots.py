"""Graphs of one analysed benchmark record, drawn in Computer Modern (matplotlib's bundled cmr10 and mathtext 'cm').

cmr10 follows the OT1 layout, so plain text avoids ``| < > _`` and unicode symbols; those go through mathtext.
Figures are built on ``Figure`` objects inside an ``rc_context``: no pyplot state, no global style change.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np

from benchmark import canload
from benchmark.analysis import AXIS_NAMES, Analysis
from benchmark.port import BenchmarkError

STYLE = {
    "font.family": "serif", "font.serif": ["cmr10"], "mathtext.fontset": "cm", "axes.formatter.use_mathtext": True,
    "axes.unicode_minus": False, "font.size": 12, "axes.grid": True, "grid.alpha": 0.25, "savefig.dpi": 150,
}
COLORS = {"1": "#1f6fd1", "2": "#e8730c"}
CAN_COLORS = {"f5_write": "#7b3294", "auto_return": "#2a9d4a", "poll_request": "#d9a406", "poll_reply": "#2a9d4a"}
GREEN, RED = "#2a9d4a", "#c0392b"
DEG = r"$^{\circ}$"
BIN_US = 100.0


def _matplotlib():
    try:
        import matplotlib
        from matplotlib.figure import Figure
    except ImportError as exc:
        raise BenchmarkError("graphs need matplotlib: run through `uv run` (it is in the dev group) or pass --no-plots") from exc
    return matplotlib, Figure


def _encoder_hz(settings: dict[str, Any]) -> float:
    """The rate the encoder was asked for: the host's poll rate, or the servos' auto-return rate."""
    return float(settings.get("encoder_poll_hz") or 1000.0 / settings["encoder_period_ms"])


def _encoder_kind(settings: dict[str, Any]) -> str:
    return "slot poll reply" if settings.get("encoder_poll_hz") else "encoder auto-return"


def _t_ref(record: dict[str, Any]) -> str:
    return rf"$T_{{\mathrm{{ref}}}}={record['inputs']['t_ref_s']:g}$ s"


def plot_trajectory(record: dict[str, Any], analysis: Analysis, path: Path) -> Path:
    """Planned (solid) and encoder (dashed) Pan/Tilt angle; below, on the same time axis: F5 write rate and encoder rate, and the CAN bus occupation."""
    matplotlib, Figure = _matplotlib()
    summary, s = analysis.summary, analysis.series
    duration, settings = s["duration"], record["settings"]
    with matplotlib.rc_context(STYLE):
        can = s["can"]
        fig = Figure(figsize=(13, 10.4 if can else 8.4))
        axes = fig.subplots(3 if can else 2, 1, sharex=True, gridspec_kw={"height_ratios": [3, 1.8, 1.3] if can else [3, 1.8], "hspace": 0.08})
        ax, bx = axes[0], axes[1]
        last = max(max(s["enc_t"][n][-1], s["cmd_t"][n][-1]) for n in AXIS_NAMES)
        x_lo, x_hi = min(s["enc_t"]["1"][0], -1.0) - 0.1, min(last, duration + 4.0) + 0.15  # past the hold writes there is only teardown
        for node, name in AXIS_NAMES.items():
            plan_pos = s["plan_pos"][node]
            ax.plot(np.concatenate([[x_lo], s["plan_t"], [x_hi]]), np.concatenate([[plan_pos[0]], plan_pos, [plan_pos[-1]]]),
                    "-", color=COLORS[node], lw=2.0, label=f"{name} plan")
            ax.plot(s["enc_t"][node], s["enc_deg"][node], "--", color=COLORS[node], lw=1.3, dashes=(4, 2.2), label=f"{name} encoder")
        run, tracking = summary["run"], summary["tracking"]
        if not run.get("curve"):  # a continuous curve has dozens of waypoints that are not stops: marking them would only hide the data
            for index, knot in enumerate(s["knots"][1:], start=1):
                ax.axvline(knot, color="0.75", lw=0.7, ls=":", zorder=0)
                ax.text(knot, 1.005, str(index), transform=ax.get_xaxis_transform(), ha="center", va="bottom", fontsize=9, color="0.4")
            ax.text(0.0, 1.045, "waypoint reached:", transform=ax.get_xaxis_transform(), ha="left", va="bottom", fontsize=9, color="0.4")
        ax.set_ylabel("angle relative to captured pose (deg)")
        ax.legend(ncol=2, loc="center right", bbox_to_anchor=(0.995, 0.38), fontsize=10, framealpha=0.9)
        stimulus = f"curve {run['curve']}" if run.get("curve") else f"{run['points']} random points (seed {run['seed']})"
        ax.set_title(
            rf"{'Continuous' if run.get('curve') else 'Discrete'} benchmark: {_t_ref(record)}, {stimulus}, planned path {run['path_duration_s']:.2f} s"
            "\n"
            "peak planned speed " + ", ".join(f"{AXIS_NAMES[n]} {v:.0f}" for n, v in run["peak_planned_velocity_dps"].items()) + " deg/s; "
            "encoder vs plan RMS over the path: " + ", ".join(f"{AXIS_NAMES[n]} {tracking[n]['rms_deg']:.1f}{DEG}" for n in AXIS_NAMES),
            fontsize=12, pad=30,
        )

        encoder_hz, f5_hz = _encoder_hz(settings), settings["update_rate_hz"]
        for node, style, lw in (("1", "-", 1.6), ("2", ":", 2.2)):
            name = AXIS_NAMES[node]
            tc, rate = s["f5_rate"][node]
            bx.step(tc, rate, where="post", color=RED, ls=style, lw=lw, label=f"F5 write, {name}")  # 1 / interval of two consecutive writes
            if node == "1":
                hold = s["cmd_hold"][node][:-1]
                bx.plot(tc[hold], rate[hold], "o", color=RED, ms=5, label="F5 hold write")
            bx.plot(*s["enc_rate"][node], style, color=GREEN, lw=lw, label=f"{_encoder_kind(settings)}, {name}")
        for level, color in ((encoder_hz, GREEN), (f5_hz, RED)):
            bx.axhline(level, color=color, lw=0.6, alpha=0.5)
            bx.text(x_hi, level + 4, f"set {level:g} Hz", ha="right", va="bottom", fontsize=9, color=color)
        bx.axvspan(0, duration, color="0.92", zorder=0)
        bx.set_ylim(0, max(300.0, f5_hz * 1.12))  # F5 runs up to 500 Hz: the fixed 300 cut it off
        bx.set_ylabel("update rate (Hz)")
        bx.legend(loc="center", ncol=2, fontsize=9.5, framealpha=0.92, bbox_to_anchor=(0.8, 0.5))
        bx.set_xlim(x_lo, x_hi)
        if can:
            cx = axes[2]
            bus = summary["can_bus"]
            names = list(can["nominal"])
            cx.stackplot(can["t"], *[can["nominal"][n] for n in names], colors=[CAN_COLORS[n] for n in names], alpha=0.85, labels=[canload.LABELS[n] for n in names])
            cx.plot(can["t"], can["total_worst"], "--", color="0.2", lw=1.2, label="total, worst-case bit stuffing")
            cx.axvspan(0, duration, color="0.92", zorder=0)
            cx.set_ylim(0, max(can["total_worst"].max() * 1.45, 5.0))
            cx.set_ylabel(f"CAN bus occupation\n(% of {bus['bitrate_bps'] / 1000:g} kbit/s)")
            cx.legend(loc="upper right", ncol=2, fontsize=9, framealpha=0.92)
        axes[-1].set_xlabel("time since the planned path started (s)")
        note = (r"F5 rate: 1 / interval between two consecutive writes, no averaging.   "
                r"Encoder rate: slope of row index against time over 25 consecutive rows ($\approx$ 0.1 s).")
        if can:
            note += "\n" + (f"CAN occupation: recorded F5 and encoder frames over {canload.WINDOW_S * 1000:g} ms windows times their MKS frame lengths.\n"
                             "The servos send no F5 replies (response mode none). The runtime's own polls and setup traffic are not included. The bus itself cannot be tapped.")
        fig.text(0.075, 0.012, note, fontsize=9.5, color="0.3")
        fig.subplots_adjust(left=0.075, right=0.985, top=0.9 if can else 0.88, bottom=0.125 if can else 0.1)
        fig.savefig(path)
    return path


def plot_intervals(record: dict[str, Any], analysis: Analysis, path: Path) -> Path:
    """Histogram (probability density, 100 us bins) of the time between consecutive encoder rows, linear and log."""
    matplotlib, Figure = _matplotlib()
    limit_us = analysis.series["interval_limit_us"]
    edges = np.arange(0.0, limit_us + BIN_US, BIN_US)
    period_us = 1e6 / _encoder_hz(record["settings"])
    with matplotlib.rc_context(STYLE):
        fig = Figure(figsize=(11, 8.2))
        lin, log = fig.subplots(2, 1, sharex=True, gridspec_kw={"height_ratios": [1.15, 1], "hspace": 0.1})
        notes = []
        for node, name in AXIS_NAMES.items():
            d = analysis.series["enc_intervals_us"][node]
            counts, _ = np.histogram(d, bins=edges)
            density = counts / (len(d) * BIN_US)  # per microsecond, normalised by every interval including those beyond the plot
            for axes in (lin, log):
                axes.stairs(density, edges, color=COLORS[node], lw=1.6, label=f"{name} (N = {len(d)} intervals)" if axes is lin else None)
                axes.stairs(density, edges, color=COLORS[node], fill=True, alpha=0.14)
            e = analysis.summary["encoder_intervals"][node]
            notes.append(rf"{name}: mean {e['mean_us']:.0f} $\mu$s, median {e['median_us']:.0f} $\mu$s, std {e['std_us']:.0f} $\mu$s; "
                         rf"{e['beyond_limit']} beyond {limit_us / 1000:g} ms (max {e['max_ms']:.0f} ms)")
        for axes in (lin, log):
            axes.axvline(period_us, color="0.4", lw=0.9, ls="--")
            axes.set_ylabel(r"probability density ($\mu\mathrm{s}^{-1}$)")
        lin.text(period_us + 90, 0.96, f"set {period_us / 1000:g} ms", transform=lin.get_xaxis_transform(), fontsize=10, color="0.3", va="top")
        lin.legend(loc="upper right", fontsize=11)
        lin.set_title(rf"Encoder row interval distribution ({_encoder_kind(record['settings'])}), {_t_ref(record)} run, whole record, bin width {BIN_US:g} $\mu$s", fontsize=12, pad=10)
        log.set_yscale("log")
        log.set_xlim(0, limit_us)
        log.set_xlabel(r"interval between consecutive encoder rows ($\mu$s)")
        log.grid(which="both")
        fig.text(0.5, 0.015, "\n".join(notes), ha="center", va="bottom", fontsize=10)
        fig.subplots_adjust(left=0.1, right=0.98, top=0.94, bottom=0.17)
        fig.savefig(path)
    return path


def plot_all(record: dict[str, Any], analysis: Analysis, stem: Path) -> list[Path]:
    return [
        plot_trajectory(record, analysis, stem.with_name(stem.name + "-trajectory.png")),
        plot_intervals(record, analysis, stem.with_name(stem.name + "-encoder-interval.png")),
    ]
