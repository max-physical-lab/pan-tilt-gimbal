#!/usr/bin/env python3
"""Smoothness benchmark for the pan/tilt gimbal: discrete targets and continuous trajectory tracking.

  plan    <discrete|tracking>   show what a run would ask for and check it against the envelope (moves nothing)
  run     <discrete|tracking>   --simulate (virtual-time model, no hardware) or --execute (MOVES THE REAL GIMBAL)
  report  <run dir>             score a recorded run offline
  compare <run A> <run B>       paired statistics: is B smoother than A?

Raw evidence (encoder, commands, power, events + SHA-256 manifest) is stored per run, so any metric can be
recomputed later. Real motion needs --execute; the default profile 'gentle' is deliberately slow.
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
from pathlib import Path

from benchmark.api import DEFAULT_CONTROL_URL, DEFAULT_POWER_URL, HttpGimbal
from benchmark.discrete import actuator_poses, random_suite, run_discrete, standard_suite
from benchmark.port import BenchmarkError
from benchmark.report import analyse, compare, format_comparison, format_report
from benchmark.safety import PROFILES, Envelope
from benchmark.session import load
from benchmark.sim import SimGimbal
from benchmark.sphere import Origin, check_sphere
from benchmark.tracking import DEFAULT_CARROT_HZ, DEFAULT_LEAD_S, run_tracking, suite_envelope, tracking_suite
from benchmark.trajectories import min_jerk_duration

DEFAULT_OUT = Path("benchmark_runs")
ON_DEVICE_CONTROL_URL = "http://127.0.0.1:8765"
ON_DEVICE_POWER_URL = "http://127.0.0.1:8766"


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("plan", "run"):
        p = sub.add_parser(name)
        p.add_argument("kind", choices=("discrete", "tracking"))
        p.add_argument("--profile", choices=sorted(PROFILES), default="gentle", help="how hard to drive; every profile covers the whole sphere (default: gentle)")
        p.add_argument("--suite", default=None, help="discrete: standard | random; tracking: standard | rotation")
        p.add_argument("--seed", type=int, default=1, help="seed for the random discrete suite / random tracking reference")
        p.add_argument("--targets", type=int, default=16, help="number of poses in the random discrete suite")
        p.add_argument("--origin-theta", type=float, default=90.0, help="discrete: polar angle (0..180) the gimbal points at when the run starts (default 90, horizontal)")
        p.add_argument("--origin-phi", type=float, default=0.0, help="discrete: azimuth (0..360) the gimbal points at when the run starts (default 0, +x)")
        p.add_argument("--rate", type=int, default=200, choices=(100, 200, 300, 400, 500), help="planner update rate, Hz")
        p.add_argument("--repeats", type=int, default=1, help="discrete: repeat the suite this many times")
        p.add_argument("--carrot-hz", type=float, default=DEFAULT_CARROT_HZ, help="tracking: retarget rate")
        p.add_argument("--lead", type=float, default=DEFAULT_LEAD_S, help="tracking: seconds the carrot leads the reference")
        p.add_argument("--encoder-period-ms", type=int, default=4)
    run = sub.choices["run"]
    mode = run.add_mutually_exclusive_group(required=True)
    mode.add_argument("--simulate", action="store_true", help="use the virtual-time model (no hardware)")
    mode.add_argument("--execute", action="store_true", help="MOVE THE REAL GIMBAL")
    run.add_argument("--url", default=None, help=f"control API (default {DEFAULT_CONTROL_URL})")
    run.add_argument("--power-url", default=None, help=f"power monitor API (default {DEFAULT_POWER_URL}; 'none' disables)")
    run.add_argument("--on-device", action="store_true", help="running on the Pi itself: use localhost and the Pi's own clock domain")
    run.add_argument("--out", type=Path, default=DEFAULT_OUT)
    run.add_argument("--ripple-mdeg", type=float, default=0.0, help="--simulate only: inject 30 Hz ripple, to see the metrics react")
    rep = sub.add_parser("report")
    rep.add_argument("run_dir", type=Path)
    rep.add_argument("--json", action="store_true")
    rep.add_argument("--no-verify", action="store_true", help="skip the SHA-256 manifest check")
    cmp_ = sub.add_parser("compare")
    cmp_.add_argument("run_a", type=Path)
    cmp_.add_argument("run_b", type=Path)
    return parser


def _envelope(args: argparse.Namespace) -> Envelope:
    envelope = PROFILES[args.profile]
    if args.kind == "tracking":
        envelope = suite_envelope(args.suite or "standard", envelope)
    return envelope


def _origin(args: argparse.Namespace) -> Origin:
    check_sphere(args.origin_theta, args.origin_phi)
    return Origin(args.origin_theta, args.origin_phi)


def _discrete_suite(args: argparse.Namespace, envelope: Envelope):
    name = args.suite or "standard"
    if name == "standard":
        return standard_suite(envelope)
    if name == "random":
        return random_suite(envelope, args.seed, args.targets)
    raise BenchmarkError(f"unknown discrete suite {name!r} (standard | random)")


def _plan(args: argparse.Namespace) -> int:
    envelope = _envelope(args)
    print(f"profile {envelope.name}: pan {envelope.pan_range_deg}, tilt {envelope.tilt_range_deg}, margin {envelope.margin:.0%}, "
          f"limits v={envelope.limits.velocity_dps[0]:g} a={envelope.limits.acceleration_dps2[0]:g} j={envelope.limits.jerk_dps3[0]:g}")
    scaled = envelope.limits.__class__(*(tuple(v * envelope.margin for v in axis) for axis in (envelope.limits.velocity_dps, envelope.limits.acceleration_dps2, envelope.limits.jerk_dps3)))
    if args.kind == "discrete":
        suite = _discrete_suite(args, envelope)
        origin = _origin(args)
        here, total = (0.0, 0.0), 0.0
        print(f"       theta   phi  ->   pan   tilt   (pointing from theta {origin.polar_deg:g}, phi {origin.azimuth_deg:g}; hops are Pan/Tilt degrees)")
        for index, (sphere, target) in enumerate(zip(suite.targets, actuator_poses(suite, origin))):
            envelope.check_pose(*target)
            ideal = min_jerk_duration([abs(target[0] - here[0]), abs(target[1] - here[1])], scaled)
            total += ideal
            print(f"  {index:2d}  {sphere[0]:6.1f} {sphere[1]:6.1f}  -> {target[0]:6.1f} {target[1]:6.1f}   ideal {ideal:5.2f} s")
            here = target
        print(f"{len(suite.targets)} hops, ideal motion time {total * args.repeats:.1f} s x {args.repeats} repeat(s) (+ settle dwell per hop)")
    else:
        references = tracking_suite(args.suite or "standard", envelope, args.seed)
        for index, ref in enumerate(references):
            envelope.check_reference(ref)
            slowed = ref.meta.get("time_scale")
            print(f"  {index}  {ref.name:22s} {ref.duration:6.1f} s" + (f"  (slowed x{slowed:.2f} to fit the envelope)" if slowed else ""))
        print(f"{len(references)} references at {args.carrot_hz:g} Hz carrot, lead {args.lead:g} s")
    print("envelope check passed; nothing was moved")
    return 0


def _port(args: argparse.Namespace):
    if args.simulate:
        return SimGimbal(ripple_deg=args.ripple_mdeg / 1000.0)
    control = args.url or (ON_DEVICE_CONTROL_URL if args.on_device else DEFAULT_CONTROL_URL)
    power = args.power_url or (ON_DEVICE_POWER_URL if args.on_device else DEFAULT_POWER_URL)
    return HttpGimbal(control, None if power == "none" else power)


def _run(args: argparse.Namespace) -> int:
    envelope = _envelope(args)
    port = _port(args)
    args.out.mkdir(parents=True, exist_ok=True)
    if args.execute:
        print(f"MOVING THE REAL GIMBAL: profile {envelope.name}, pan {envelope.pan_range_deg}, tilt {envelope.tilt_range_deg}")
    if args.kind == "discrete":
        directory = run_discrete(
            port, args.out, suite=_discrete_suite(args, envelope), envelope=envelope, rate_hz=args.rate, repeats=args.repeats,
            encoder_period_ms=args.encoder_period_ms, origin=_origin(args),
        )
    else:
        name = args.suite or "standard"
        directory = run_tracking(
            port, args.out, references=tracking_suite(name, envelope, args.seed), envelope=envelope, rate_hz=args.rate,
            carrot_hz=args.carrot_hz, lead_s=args.lead, suite_name=name, encoder_period_ms=args.encoder_period_ms,
        )
    print(f"recorded {directory}")
    print(format_report(analyse(load(directory))))
    return 0


def _report(args: argparse.Namespace) -> int:
    report = analyse(load(args.run_dir, verify=not args.no_verify))
    print(json.dumps(report.to_dict(), indent=2, default=str) if args.json else format_report(report))
    return 0


def _compare(args: argparse.Namespace) -> int:
    a, b = analyse(load(args.run_a)), analyse(load(args.run_b))
    print(f"A {a.run_id}\nB {b.run_id}")
    print(format_comparison(compare(a, b)))
    return 0


def _stop_like_ctrl_c(signum, frame) -> None:  # noqa: ARG001
    raise KeyboardInterrupt


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    # A background job inherits "ignore SIGINT" and a plain SIGTERM would skip the teardown: route both through it.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, _stop_like_ctrl_c)
    try:
        return {"plan": _plan, "run": _run, "report": _report, "compare": _compare}[args.command](args)
    except BenchmarkError as exc:
        print(f"refused: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("interrupted: the gimbal was told to stop and released", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
