"""Command line interface for the external gear pair generator."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .generator import generate_pair, make_candidate_specs, make_spec, parse_ratio


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Generate correctly phased external spur or herringbone gear pairs as STEP. "
            "Ratio is input:output, e.g. 1:6."
        )
    )
    parser.add_argument("--center-distance", type=float, required=True, help="pitch-center distance in mm")
    parser.add_argument("--ratio", required=True, help="input:output ratio, e.g. 1:6")
    parser.add_argument(
        "--gear-type",
        choices=("herringbone", "spur"),
        default="herringbone",
        help="gear type; default: herringbone",
    )
    parser.add_argument("--input-teeth", type=int, default=None, help="force one exact input tooth count")
    parser.add_argument("--count", type=int, default=5, help="representative candidates; default: 5")
    parser.add_argument("--all-candidates", action="store_true", help="generate every feasible candidate")
    parser.add_argument("--min-teeth", type=int, default=12, help="candidate minimum teeth; default: 12")
    parser.add_argument("--max-teeth", type=int, default=200, help="candidate maximum teeth; default: 200")
    parser.add_argument("--face-width", type=float, default=10.0, help="total axial width in mm; default: 10")
    parser.add_argument("--helix-angle", type=float, default=None, help="herringbone helix angle in degrees; default: 30")
    parser.add_argument("--pressure-angle", type=float, default=20.0, help="pressure angle in degrees; default: 20")
    parser.add_argument("--input-bore", type=float, default=5.0, help="input bore diameter in mm; default: 5")
    parser.add_argument("--output-bore", type=float, default=8.0, help="output bore diameter in mm; default: 8")
    parser.add_argument("--output-dir", type=Path, default=Path("output"), help="output directory; default: ./output")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        ratio = parse_ratio(args.ratio)
        if args.input_teeth is not None and args.all_candidates:
            raise ValueError("--input-teeth and --all-candidates cannot be combined")
        if args.gear_type == "spur":
            if args.helix_angle is not None and args.helix_angle != 0:
                raise ValueError("--gear-type spur requires --helix-angle 0, or omit it")
            helix_angle = 0.0
        else:
            helix_angle = 30.0 if args.helix_angle is None else args.helix_angle
        common = {
            "gear_type": args.gear_type,
            "face_width": args.face_width,
            "helix_angle_deg": helix_angle,
            "pressure_angle_deg": args.pressure_angle,
            "input_bore_diameter": args.input_bore,
            "output_bore_diameter": args.output_bore,
        }
        if args.input_teeth is not None:
            specs = [make_spec(args.center_distance, ratio, input_teeth=args.input_teeth, **common)]
        else:
            specs = make_candidate_specs(
                args.center_distance,
                ratio,
                count=args.count,
                all_candidates=args.all_candidates,
                min_teeth=args.min_teeth,
                max_teeth=args.max_teeth,
                **common,
            )
    except ValueError as exc:
        raise SystemExit(f"error: {exc}") from exc

    rows = []
    rejected = []
    for rank, spec in enumerate(specs, start=1):
        candidate_dir = args.output_dir / (
            f"{spec.gear_type}_{rank:02d}_mt_{spec.transverse_module:.6f}_"
            f"mn_{spec.normal_module:.6f}_teeth_{spec.input_teeth}_to_{spec.output_teeth}"
        )
        try:
            generated = generate_pair(spec, candidate_dir)
        except RuntimeError as exc:
            rejected.append(
                {
                    "rank": rank,
                    "input_teeth": spec.input_teeth,
                    "output_teeth": spec.output_teeth,
                    "transverse_module": spec.transverse_module,
                    "normal_module": spec.normal_module,
                    "reason": str(exc),
                }
            )
            continue
        rows.append(
            {
                "rank": rank,
                "input_teeth": spec.input_teeth,
                "output_teeth": spec.output_teeth,
                "transverse_module": spec.transverse_module,
                "normal_module": spec.normal_module,
                "output_phase_deg": spec.output_phase_deg,
                "interference_volume_mm3": generated.interference_volume,
                "undercut_enabled": generated.undercut_enabled,
                "relative_dir": str(candidate_dir.relative_to(args.output_dir)),
                "pair_step": str(generated.pair_step.relative_to(args.output_dir)),
                "input_step": str(generated.input_step.relative_to(args.output_dir)),
                "output_step": str(generated.output_step.relative_to(args.output_dir)),
            }
        )

    if not rows:
        raise SystemExit("error: no valid STEP candidate was generated")

    args.output_dir.mkdir(parents=True, exist_ok=True)
    index_path = args.output_dir / "candidates.json"
    index_path.write_text(
        json.dumps(
            {
                "generator": "herringbone-gear-generator",
                "version": "0.3.0",
                "gear_type": args.gear_type,
                "units": "mm",
                "ratio_input_to_output": f"{ratio.numerator}:{ratio.denominator}",
                "center_distance": args.center_distance,
                "sort": "transverse module ascending",
                "candidates": rows,
                "rejected_candidates": rejected,
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )

    print(f"gear type = {args.gear_type}")
    print(f"ratio input:output = {ratio.numerator}:{ratio.denominator}")
    print(f"center distance = {args.center_distance:.6f} mm")
    print("rank  m_t(mm)    m_n(mm)    teeth     phase(deg)  interference(mm3)  pair STEP")
    for row in rows:
        print(
            f"{row['rank']:>4}  {row['transverse_module']:>9.6f}  "
            f"{row['normal_module']:>9.6f}  "
            f"{row['input_teeth']}:{row['output_teeth']:<6}  "
            f"{row['output_phase_deg']:>10.6f}  "
            f"{row['interference_volume_mm3']:>17.9f}  {row['pair_step']}"
        )
    print(f"index JSON = {index_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
