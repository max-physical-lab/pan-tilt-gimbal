#!/usr/bin/env python3
"""Discrete-motion benchmark for the pan/tilt gimbal: random points flown back to back, recorded, analysed and plotted.

  gimbal_benchmark.py run --t-ref 8 --points 12 --simulate      virtual-time model, no hardware
  gimbal_benchmark.py run --t-ref 8 --points 12 --execute       MOVES THE REAL GIMBAL
  gimbal_benchmark.py run --t-ref 4 --curve spiral --simulate   one continuous curve (spiral | figure8 | wander) instead of random points
  gimbal_benchmark.py analyze benchmark_runs/<record>.json      redo the analysis and graphs of a recorded run
  gimbal_benchmark.py run --t-ref 8 --points 12 --f5-hz 500 --encoder-hz 250 --execute
                                                                the host polls the encoder on the F5 grid, servos stay quiet
  gimbal_benchmark.py soak --seconds 30 --f5-hz 500 --auto-return-hz 250 --execute
                                                                the CAN bus under a chosen F5/encoder load, on a path that
                                                                barely moves (0.1 deg out and back); judges the bus, not the motion
  gimbal_benchmark.py soak --seconds 180 --f5-hz 500 --encoder-hz 250 --execute
                                                                the same soak with slot polling: the host is the only talker

Two inputs shape the motion and nothing else does:
  --t-ref   seconds a half turn (pi rad on the unit sphere) takes: the control runtime's target-position time scale
  --points  how many random directions to visit, one after another, with no pause between them
            (or --curve NAME: one smooth curve through 32 waypoints; the other input is then T_ref alone)

Three settings control the traffic on the CAN bus, not the motion:
  --f5-hz           how often the Pi writes an F5 position target per axis while a path runs (100, 200, 300, 400, 500)
  --auto-return-hz  how often each servo streams its encoder (0x35) by itself; the servo repeats every whole millisecond, so
                    1000/n Hz (default 250). The servos then talk on the same CAN ID as the Pi, which is why they are kept slow
  --encoder-hz      instead: the Pi asks for the encoder with the F5 frames (slot polling) and the servos stay silent, so the
                    host is the only talker on the bus. An integer or `auto`; it must be F5/n Hz for a whole n and at least
                    50 Hz (F5 500: 50, 100, 125, 250, 500; F5 200: 50, 100, 200). `auto` is the fastest of those up to 250 Hz.
                    Not combinable with --auto-return-hz. A real run refuses more than 250 Hz: the soft-poll round trip
                    measured p50 1.4 ms and p99 6 ms, so at F5 500 (2 ms slots) a reply can land after the next F5 frame; nothing
                    faster has been measured (soak: --allow-unsafe-auto-return lifts the cap). Each reply row carries
                    poll_rtt_ms and reply_to_next_f5_margin_ms, and the analysis reports both.
and the record observes the bus occupation (share of 500 kbit/s) from the Pi's frame counters. A real run refuses an
auto-return faster than 250 Hz: below a 4 ms period the servo's frames collide with the F5 frames on the shared CAN ID.

The points are joined into one path by the control runtime's own planner (the same code its target-position mode
runs), so there is no speed, acceleration or jerk setting here.

Exit codes: 0 the run completed and its data is valid; 2 refused before anything moved; 3 the run aborted or its data is
invalid (the record and, where possible, its analysis are still written); 130 interrupted.

Pipeline, one stem per run (<out>/gimbal-benchmark-<time>-tref<T>-n<N>):
  <stem>.json                    the record: plan plus the complete encoder, F5 command, IMU and motor-power series
  <stem>.analysis.json           metrics: tracking error and lag, F5 rate and jitter, encoder interval statistics, IMU, power
  <stem>-trajectory.png          plan vs encoder angle, with the F5 and encoder update rates on the same time axis
  <stem>-encoder-interval.png    distribution of the time between consecutive encoder rows (auto-return or slot-poll replies)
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
from benchmark.curves import CURVES
from benchmark.plots import plot_all
from benchmark.points import MAX_POINTS
from benchmark.port import BenchmarkError
from benchmark.runner import DEFAULT_AUTO_RETURN_HZ, DEFAULT_F5_HZ, default_encoder_hz, run_benchmark
from benchmark.sim import SimGimbal
from benchmark.soak import MAX_SECONDS, MIN_SECONDS, analyze_soak, format_soak, is_soak, run_soak

DEFAULT_OUT = Path("benchmark_runs")


def _encoder_hz_arg(text: str) -> int | str:
    """``--encoder-hz``: a whole number of Hz, or ``auto``; whether that rate exists at the chosen F5 rate is checked when the run starts."""
    if text == "auto":
        return text
    try:
        return int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is neither a whole number of Hz nor 'auto'") from None


def _encoder_hz(args: argparse.Namespace) -> int | None:
    return default_encoder_hz(args.f5_hz) if args.encoder_hz == "auto" else args.encoder_hz


def _encoder_text(args: argparse.Namespace, auto_return_hz: float | None) -> str:
    return f"encoder polled on the F5 grid at {_encoder_hz(args)} Hz" if args.encoder_hz is not None else f"auto-return {DEFAULT_AUTO_RETURN_HZ if auto_return_hz is None else auto_return_hz:g} Hz"


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    run = sub.add_parser("run", help="fly a run and analyse it", description="Fly random points back to back as one T_ref path and record everything.")
    run.add_argument("--t-ref", type=float, required=True, metavar="SECONDS", help="time scale: seconds for a half turn (pi rad) of path")
    stimulus = run.add_mutually_exclusive_group(required=True)
    stimulus.add_argument("--points", type=int, metavar="N", help=f"number of random points to visit (1..{MAX_POINTS})")
    stimulus.add_argument("--curve", choices=CURVES, help="fly one continuous curve instead: no stop between its waypoints")
    mode = run.add_mutually_exclusive_group(required=True)
    mode.add_argument("--simulate", action="store_true", help="use the virtual-time model (no hardware)")
    mode.add_argument("--execute", action="store_true", help="MOVE THE REAL GIMBAL")
    run.add_argument("--auto-return-hz", type=float, default=None, metavar="HZ", help=f"encoder auto-return frequency per axis, 1000/n Hz (default {DEFAULT_AUTO_RETURN_HZ} unless --encoder-hz is given)")
    run.add_argument("--encoder-hz", type=_encoder_hz_arg, default=None, metavar="HZ|auto", help="poll the encoder from the host on the F5 grid at F5/n Hz (>= 50) with auto-return off; `auto` takes the fastest up to 250 Hz")
    run.add_argument("--f5-hz", type=int, default=DEFAULT_F5_HZ, metavar="HZ", help=f"F5 position update frequency per axis in motion: 100, 200, 300, 400 or 500 (default {DEFAULT_F5_HZ})")
    run.add_argument("--seed", type=int, default=1, help="seed of the random points (same seed, same points)")
    run.add_argument("--out", type=Path, default=DEFAULT_OUT, help="output .json file, or a directory to put a named file in (default: benchmark_runs/)")
    run.add_argument("--url", default=DEFAULT_CONTROL_URL, help="control API")
    run.add_argument("--power-url", default=DEFAULT_POWER_URL, help="power monitor API ('none' disables)")
    run.add_argument("--imu-ssh", default=None, metavar="USER@HOST", help="ssh target that can reach the Pi's loopback IMU stream (default: the control host)")
    run.add_argument("--no-analyze", action="store_true", help="stop after writing the record")
    soak = sub.add_parser(
        "soak", help="load the CAN bus with F5 and encoder traffic and judge it",
        description="Stream F5 at --f5-hz and the encoder at --auto-return-hz over a path that moves 0.1 deg, for --seconds, and report whether the bus carried it.",
    )
    soak.add_argument("--seconds", type=float, required=True, metavar="SECONDS", help=f"soak time, {MIN_SECONDS:g}..{MAX_SECONDS:g}")
    soak_mode = soak.add_mutually_exclusive_group(required=True)
    soak_mode.add_argument("--simulate", action="store_true", help="use the virtual-time model (no hardware)")
    soak_mode.add_argument("--execute", action="store_true", help="MOVE THE REAL GIMBAL (0.1 deg)")
    soak.add_argument("--f5-hz", type=int, default=DEFAULT_F5_HZ, metavar="HZ", help="F5 update frequency per axis: 100, 200, 300, 400 or 500")
    soak.add_argument("--auto-return-hz", type=float, default=0.0, metavar="HZ", help="encoder auto-return frequency per axis, 1000/n Hz; 0 (default) leaves the runtime's own polling")
    soak.add_argument("--encoder-hz", type=_encoder_hz_arg, default=None, metavar="HZ|auto", help="poll the encoder from the host on the F5 grid at F5/n Hz (>= 50) with auto-return off; `auto` takes the fastest up to 250 Hz")
    soak.add_argument("--allow-unsafe-auto-return", action="store_true", help="accept an auto-return faster than 250 Hz, or an --encoder-hz above 250 (auto-return 500 Hz took the real bus down on 2026-10-12)")
    soak.add_argument("--out", type=Path, default=DEFAULT_OUT, help="output .json file, or a directory (default: benchmark_runs/)")
    soak.add_argument("--url", default=DEFAULT_CONTROL_URL, help="control API")
    soak.add_argument("--power-url", default=DEFAULT_POWER_URL, help="power monitor API ('none' disables)")
    soak.add_argument("--imu-ssh", default=None, metavar="USER@HOST", help="ssh target that can reach the Pi's loopback IMU stream (default: the control host)")
    ana = sub.add_parser("analyze", help="metrics and graphs of a recorded run")
    ana.add_argument("record", type=Path, help="a record written by `run`")
    ana.add_argument("--out", type=Path, default=None, help="directory for the analysis files (default: next to the record)")
    ana.add_argument("--no-plots", action="store_true", help="metrics only")
    return parser


def _output(path: Path, t_ref: float, stimulus: str) -> Path:
    if path.suffix == ".json":
        return path
    return path / f"gimbal-benchmark-{time.strftime('%Y%m%dT%H%M%S')}-tref{t_ref:g}-{stimulus}.json"


def _analyse(record_path: Path, out_dir: Path | None, *, plots: bool, plots_required: bool) -> dict:
    record = load(record_path)
    analysis = analyze(record)
    stem = (out_dir or record_path.parent) / record_path.stem
    stem.parent.mkdir(parents=True, exist_ok=True)
    metrics = stem.with_name(stem.name + ".analysis.json")
    metrics.write_text(json.dumps(analysis.summary, indent=2) + "\n", encoding="utf-8")
    print(format_summary(analysis.summary))
    print(f"wrote {metrics}")
    if not plots:
        return analysis.summary
    try:
        for figure in plot_all(record, analysis, stem):
            print(f"wrote {figure}")
    except BenchmarkError as exc:
        if plots_required:
            raise
        print(f"graphs skipped: {exc}", file=sys.stderr)
    return analysis.summary


def _run(args: argparse.Namespace) -> int:
    if args.simulate:
        port = SimGimbal()
    else:
        port = HttpGimbal(args.url, None if args.power_url == "none" else args.power_url, imu_ssh=args.imu_ssh)
        print(f"MOVING THE REAL GIMBAL: {f'curve {args.curve}' if args.curve else f'{args.points} random points'}, T_ref {args.t_ref:g} s, F5 {args.f5_hz} Hz, {_encoder_text(args, args.auto_return_hz)}")
    try:
        out = run_benchmark(
            port, _output(args.out, args.t_ref, args.curve or f"n{args.points}"), t_ref_s=args.t_ref, points=args.points, curve=args.curve, seed=args.seed,
            f5_hz=args.f5_hz, auto_return_hz=args.auto_return_hz, encoder_hz=_encoder_hz(args),
        )
    except BenchmarkError as exc:
        record = getattr(exc, "record_path", None)
        if record is None:
            raise  # refused before anything moved: there is no record
        print(f"aborted: {exc}", file=sys.stderr)
        print(f"recorded {record} ({record.stat().st_size / 1e6:.1f} MB) - the run did not complete", file=sys.stderr)
        if not args.no_analyze:
            try:
                _analyse(record, None, plots=True, plots_required=False)
            except BenchmarkError as inner:
                print(f"analysis skipped: {inner}", file=sys.stderr)
        return 3
    print(f"recorded {out} ({out.stat().st_size / 1e6:.1f} MB)")
    if args.no_analyze:
        return 0
    summary = _analyse(out, None, plots=True, plots_required=False)  # the record is safe on disk: missing graphs must not fail the run
    return 0 if summary["run"]["valid"] else 3


def _soak_output(path: Path, args: argparse.Namespace) -> Path:
    if path.suffix == ".json":
        return path
    encoder = f"enc-{_encoder_hz(args)}" if args.encoder_hz is not None else f"ar-{args.auto_return_hz:g}"
    return path / f"gimbal-soak-{time.strftime('%Y%m%dT%H%M%S')}-f5-{args.f5_hz}-{encoder}.json"


def _judge_soak(record_path: Path, out_dir: Path | None = None) -> int:
    try:
        record = json.loads(record_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise BenchmarkError(f"cannot read {record_path}: {exc}") from exc
    summary = analyze_soak(record)
    target = (out_dir or record_path.parent) / (record_path.stem + ".analysis.json")
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(format_soak(summary))
    print(f"wrote {target}")
    return 0 if summary["verdict"] == "pass" else 3


def _soak(args: argparse.Namespace) -> int:
    if args.simulate:
        port = SimGimbal()
    else:
        port = HttpGimbal(args.url, None if args.power_url == "none" else args.power_url, imu_ssh=args.imu_ssh)
        print(f"MOVING THE REAL GIMBAL by 0.1 deg: {args.seconds:g} s, F5 {args.f5_hz} Hz, {_encoder_text(args, args.auto_return_hz)}")
    target = _soak_output(args.out, args)
    try:
        out = run_soak(port, target, seconds=args.seconds, f5_hz=args.f5_hz, auto_return_hz=args.auto_return_hz, allow_unsafe_auto_return=args.allow_unsafe_auto_return, encoder_hz=_encoder_hz(args))
    except BenchmarkError as exc:
        record = getattr(exc, "record_path", None)
        if record is None:
            raise
        print(f"aborted: {exc}", file=sys.stderr)
        print(f"recorded {record} ({record.stat().st_size / 1e6:.1f} MB) - the soak did not complete", file=sys.stderr)
        _judge_soak(record)
        return 3
    print(f"recorded {out} ({out.stat().st_size / 1e6:.1f} MB)")
    return _judge_soak(out)


def _analyze(args: argparse.Namespace) -> int:
    try:
        if is_soak(json.loads(args.record.read_text(encoding="utf-8"))):
            return _judge_soak(args.record, args.out)
    except (OSError, ValueError):
        pass  # unreadable: load() below says why
    summary = _analyse(args.record, args.out, plots=not args.no_plots, plots_required=True)
    return 0 if summary["run"]["valid"] else 3


def _stop_like_ctrl_c(signum, frame) -> None:  # noqa: ARG001
    raise KeyboardInterrupt


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    # A background job inherits "ignore SIGINT" and a plain SIGTERM would skip the teardown: route both through it.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, _stop_like_ctrl_c)
    try:
        return {"run": _run, "soak": _soak, "analyze": _analyze}[args.command](args)
    except BenchmarkError as exc:
        print(f"refused: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("interrupted: the gimbal was told to stop and released", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
