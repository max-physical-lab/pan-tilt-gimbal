#!/usr/bin/env python3
"""Discrete-motion benchmark for the pan/tilt gimbal: random points flown back to back, recorded to one JSON file.

  gimbal_benchmark.py --t-ref 8 --points 12 --simulate        virtual-time model, no hardware
  gimbal_benchmark.py --t-ref 8 --points 12 --execute         MOVES THE REAL GIMBAL

Two inputs shape the motion and nothing else does:
  --t-ref   seconds a half turn (pi rad on the unit sphere) takes: the control runtime's target-position time scale
  --points  how many random directions to visit, one after another, with no pause between them

The points are joined into one path by the control runtime's own planner (the same code its target-position mode
runs), so there is no speed, acceleration or jerk setting here. The output file holds the plan and the complete
encoder, F5 command, IMU and motor-power time series of the run.
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import time
from pathlib import Path

from benchmark.api import DEFAULT_CONTROL_URL, DEFAULT_POWER_URL, HttpGimbal
from benchmark.points import MAX_POINTS
from benchmark.port import BenchmarkError
from benchmark.runner import run_benchmark
from benchmark.sim import SimGimbal

DEFAULT_OUT = Path("benchmark_runs")


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--t-ref", type=float, required=True, metavar="SECONDS", help="time scale: seconds for a half turn (pi rad) of path")
    parser.add_argument("--points", type=int, required=True, metavar="N", help=f"number of random points to visit (1..{MAX_POINTS})")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--simulate", action="store_true", help="use the virtual-time model (no hardware)")
    mode.add_argument("--execute", action="store_true", help="MOVE THE REAL GIMBAL")
    parser.add_argument("--seed", type=int, default=1, help="seed of the random points (same seed, same points)")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT, help="output .json file, or a directory to put a named file in (default: benchmark_runs/)")
    parser.add_argument("--url", default=DEFAULT_CONTROL_URL, help="control API")
    parser.add_argument("--power-url", default=DEFAULT_POWER_URL, help="power monitor API ('none' disables)")
    parser.add_argument("--imu-ssh", default=None, metavar="USER@HOST", help="ssh target that can reach the Pi's loopback IMU stream (default: the control host)")
    return parser


def _output(path: Path, t_ref: float, points: int) -> Path:
    if path.suffix == ".json":
        return path
    return path / f"gimbal-benchmark-{time.strftime('%Y%m%dT%H%M%S')}-tref{t_ref:g}-n{points}.json"


def _stop_like_ctrl_c(signum, frame) -> None:  # noqa: ARG001
    raise KeyboardInterrupt


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    # A background job inherits "ignore SIGINT" and a plain SIGTERM would skip the teardown: route both through it.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, _stop_like_ctrl_c)
    try:
        if args.simulate:
            port = SimGimbal()
        else:
            port = HttpGimbal(args.url, None if args.power_url == "none" else args.power_url, imu_ssh=args.imu_ssh)
            print(f"MOVING THE REAL GIMBAL: {args.points} random points, T_ref {args.t_ref:g} s")
        out = run_benchmark(port, _output(args.out, args.t_ref, args.points), t_ref_s=args.t_ref, points=args.points, seed=args.seed)
    except BenchmarkError as exc:
        print(f"refused: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("interrupted: the gimbal was told to stop and released", file=sys.stderr)
        return 130
    record = json.loads(out.read_text(encoding="utf-8"))
    counts = record["counts"]
    print(f"recorded {out} ({out.stat().st_size / 1e6:.1f} MB): path {record['plan']['duration_seconds']:.1f} s, "
          f"encoder {counts['encoder']}, commands {counts['commands']}, imu {counts['imu']}, power {counts['power']}, "
          f"dropped rows {counts['gap_rows']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
