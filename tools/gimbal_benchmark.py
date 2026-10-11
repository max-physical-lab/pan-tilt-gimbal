#!/usr/bin/env python3
"""Discrete-motion benchmark for the pan/tilt gimbal: random points flown back to back, recorded, analysed and plotted.

  gimbal_benchmark.py run --t-ref 8 --points 12 --simulate      virtual-time model, no hardware
  gimbal_benchmark.py run --t-ref 8 --points 12 --execute       MOVES THE REAL GIMBAL
  gimbal_benchmark.py analyze benchmark_runs/<record>.json      redo the analysis and graphs of a recorded run

Two inputs shape the motion and nothing else does:
  --t-ref   seconds a half turn (pi rad on the unit sphere) takes: the control runtime's target-position time scale
  --points  how many random directions to visit, one after another, with no pause between them

Two settings control the traffic on the CAN bus, not the motion:
  --auto-return-hz  how often each servo streams its encoder (0x35); the servo repeats every whole millisecond, so 1000/n Hz
  --f5-hz           how often the Pi writes an F5 position target per axis while a path runs (100, 200, 300, 400, 500)
and the record observes the bus occupation (share of 500 kbit/s) from the Pi's frame counters.

The points are joined into one path by the control runtime's own planner (the same code its target-position mode
runs), so there is no speed, acceleration or jerk setting here.

Pipeline, one stem per run (<out>/gimbal-benchmark-<time>-tref<T>-n<N>):
  <stem>.json                    the record: plan plus the complete encoder, F5 command, IMU and motor-power series
  <stem>.analysis.json           metrics: tracking error and lag, F5 rate and jitter, encoder interval statistics, IMU, power
  <stem>-trajectory.png          plan vs encoder angle, with the F5 and encoder update rates on the same time axis
  <stem>-encoder-interval.png    distribution of the time between consecutive encoder auto-return rows
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import time
from pathlib import Path

from benchmark.analysis import analyze, format_summary, load
from benchmark.api import DEFAULT_CONTROL_URL, DEFAULT_POWER_URL, HttpGimbal
from benchmark.plots import plot_all
from benchmark.points import MAX_POINTS
from benchmark.port import BenchmarkError
from benchmark.runner import DEFAULT_AUTO_RETURN_HZ, DEFAULT_F5_HZ, run_benchmark
from benchmark.sim import SimGimbal

DEFAULT_OUT = Path("benchmark_runs")


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    run = sub.add_parser("run", help="fly a run and analyse it", description="Fly random points back to back as one T_ref path and record everything.")
    run.add_argument("--t-ref", type=float, required=True, metavar="SECONDS", help="time scale: seconds for a half turn (pi rad) of path")
    run.add_argument("--points", type=int, required=True, metavar="N", help=f"number of random points to visit (1..{MAX_POINTS})")
    mode = run.add_mutually_exclusive_group(required=True)
    mode.add_argument("--simulate", action="store_true", help="use the virtual-time model (no hardware)")
    mode.add_argument("--execute", action="store_true", help="MOVE THE REAL GIMBAL")
    run.add_argument("--auto-return-hz", type=float, default=DEFAULT_AUTO_RETURN_HZ, metavar="HZ", help=f"encoder auto-return frequency per axis, 1000/n Hz (default {DEFAULT_AUTO_RETURN_HZ})")
    run.add_argument("--f5-hz", type=int, default=DEFAULT_F5_HZ, metavar="HZ", help=f"F5 position update frequency per axis in motion: 100, 200, 300, 400 or 500 (default {DEFAULT_F5_HZ})")
    run.add_argument("--seed", type=int, default=1, help="seed of the random points (same seed, same points)")
    run.add_argument("--out", type=Path, default=DEFAULT_OUT, help="output .json file, or a directory to put a named file in (default: benchmark_runs/)")
    run.add_argument("--url", default=DEFAULT_CONTROL_URL, help="control API")
    run.add_argument("--power-url", default=DEFAULT_POWER_URL, help="power monitor API ('none' disables)")
    run.add_argument("--imu-ssh", default=None, metavar="USER@HOST", help="ssh target that can reach the Pi's loopback IMU stream (default: the control host)")
    run.add_argument("--no-analyze", action="store_true", help="stop after writing the record")
    ana = sub.add_parser("analyze", help="metrics and graphs of a recorded run")
    ana.add_argument("record", type=Path, help="a record written by `run`")
    ana.add_argument("--out", type=Path, default=None, help="directory for the analysis files (default: next to the record)")
    ana.add_argument("--no-plots", action="store_true", help="metrics only")
    return parser


def _output(path: Path, t_ref: float, points: int) -> Path:
    if path.suffix == ".json":
        return path
    return path / f"gimbal-benchmark-{time.strftime('%Y%m%dT%H%M%S')}-tref{t_ref:g}-n{points}.json"


def _analyse(record_path: Path, out_dir: Path | None, *, plots: bool, plots_required: bool) -> None:
    record = load(record_path)
    analysis = analyze(record)
    stem = (out_dir or record_path.parent) / record_path.stem
    stem.parent.mkdir(parents=True, exist_ok=True)
    metrics = stem.with_name(stem.name + ".analysis.json")
    metrics.write_text(json.dumps(analysis.summary, indent=2) + "\n", encoding="utf-8")
    print(format_summary(analysis.summary))
    print(f"wrote {metrics}")
    if not plots:
        return
    try:
        for figure in plot_all(record, analysis, stem):
            print(f"wrote {figure}")
    except BenchmarkError as exc:
        if plots_required:
            raise
        print(f"graphs skipped: {exc}", file=sys.stderr)


def _run(args: argparse.Namespace) -> int:
    if args.simulate:
        port = SimGimbal()
    else:
        port = HttpGimbal(args.url, None if args.power_url == "none" else args.power_url, imu_ssh=args.imu_ssh)
        print(f"MOVING THE REAL GIMBAL: {args.points} random points, T_ref {args.t_ref:g} s, F5 {args.f5_hz} Hz, auto-return {args.auto_return_hz:g} Hz")
    out = run_benchmark(
        port, _output(args.out, args.t_ref, args.points), t_ref_s=args.t_ref, points=args.points, seed=args.seed,
        f5_hz=args.f5_hz, auto_return_hz=args.auto_return_hz,
    )
    print(f"recorded {out} ({out.stat().st_size / 1e6:.1f} MB)")
    if not args.no_analyze:
        _analyse(out, None, plots=True, plots_required=False)  # the record is safe on disk: missing graphs must not fail the run
    return 0


def _analyze(args: argparse.Namespace) -> int:
    _analyse(args.record, args.out, plots=not args.no_plots, plots_required=True)
    return 0


def _stop_like_ctrl_c(signum, frame) -> None:  # noqa: ARG001
    raise KeyboardInterrupt


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    # A background job inherits "ignore SIGINT" and a plain SIGTERM would skip the teardown: route both through it.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, _stop_like_ctrl_c)
    try:
        return {"run": _run, "analyze": _analyze}[args.command](args)
    except BenchmarkError as exc:
        print(f"refused: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("interrupted: the gimbal was told to stop and released", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
