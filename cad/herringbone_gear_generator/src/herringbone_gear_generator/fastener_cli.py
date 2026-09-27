"""CLI for catalog-backed metric screws, nuts, and heat-set inserts."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

from .fasteners import (
    generate_heatset_insert,
    generate_nut,
    generate_screw,
    heatset_manufacturers,
    list_heatset_catalog,
    list_nut_catalog,
    list_screw_catalog,
)
from .standoffs import (
    generate_standoff,
    list_standoff_catalog,
    resolve_standoff_catalog,
    standoff_spec_custom,
    standoff_spec_from_catalog,
)


def _add_detail_flag(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--simple",
        action="store_true",
        help="use simplified geometry without modeled thread details",
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Generate catalog-backed metric fastener STEP files. "
            "Geometry comes from bd_warehouse; unsupported custom heat-set dimensions are rejected."
        )
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    list_parser = subparsers.add_parser("list", help="list installed package catalogs")
    list_subparsers = list_parser.add_subparsers(dest="list_kind", required=True)

    heatset_list = list_subparsers.add_parser("heatset", help="list heat-set insert catalog entries")
    heatset_list.add_argument("--manufacturer", choices=heatset_manufacturers())
    heatset_list.add_argument("--size", dest="thread_size", help="filter by M2 or M2-0.4")
    heatset_list.add_argument("--json", action="store_true", dest="as_json")

    screw_list = list_subparsers.add_parser("screw", help="list screw heads, standards, and sizes")
    screw_list.add_argument("--head", help="filter by alias, e.g. socket or countersunk")
    screw_list.add_argument("--standard", help="filter by package standard, e.g. iso4762")
    screw_list.add_argument("--size", dest="thread_size", help="filter by M2 or M2-0.4")
    screw_list.add_argument("--json", action="store_true", dest="as_json")

    nut_list = list_subparsers.add_parser("nut", help="list nut kinds, standards, and sizes")
    nut_list.add_argument("--kind", help="filter by alias, e.g. hex or thin")
    nut_list.add_argument("--standard", help="filter by package standard, e.g. iso4032")
    nut_list.add_argument("--size", dest="thread_size", help="filter by M2 or M2-0.4")
    nut_list.add_argument("--json", action="store_true", dest="as_json")

    standoff_list = list_subparsers.add_parser(
        "standoff", help="list documented metric brass male/female hex standoffs"
    )
    standoff_list.add_argument("--size", dest="thread_size", help="filter by M2, M2.5, M3, or M4")
    standoff_list.add_argument("--json", action="store_true", dest="as_json")

    heatset = subparsers.add_parser("heatset", help="generate a catalog heat-set insert")
    heatset.add_argument("--catalog-key", help="exact bd_warehouse key")
    heatset.add_argument("--size", help="metric thread size, e.g. M2 or M2-0.4")
    heatset.add_argument("--outer-diameter", type=float, help="catalog outside diameter in mm")
    heatset.add_argument("--height", type=float, help="catalog height in mm")
    heatset.add_argument("--manufacturer", choices=heatset_manufacturers())
    heatset.add_argument("--output", type=Path, required=True, help="output STEP path")
    _add_detail_flag(heatset)

    screw = subparsers.add_parser("screw", help="generate a catalog metric screw")
    screw.add_argument("--head", required=True, help="head alias, e.g. socket, button, hex, pan")
    screw.add_argument("--standard", help="bd_warehouse standard; default depends on head")
    screw.add_argument("--size", required=True, help="metric thread size, e.g. M2 or M2-0.4")
    screw.add_argument("--length", type=float, required=True, help="nominal screw length in mm")
    screw.add_argument("--hand", choices=("right", "left"), default="right")
    screw.add_argument("--output", type=Path, required=True, help="output STEP path")
    _add_detail_flag(screw)

    nut = subparsers.add_parser("nut", help="generate a catalog metric nut")
    nut.add_argument("--kind", required=True, help="nut alias, e.g. hex, thin, dome, square")
    nut.add_argument("--standard", help="bd_warehouse standard; default depends on nut kind")
    nut.add_argument("--size", required=True, help="metric thread size, e.g. M4 or M4-0.7")
    nut.add_argument("--hand", choices=("right", "left"), default="right")
    nut.add_argument("--output", type=Path, required=True, help="output STEP path")
    _add_detail_flag(nut)

    standoff = subparsers.add_parser(
        "standoff",
        help="generate a metric brass male/female hex standoff or an explicit custom variant",
    )
    standoff.add_argument("--part", help="exact manufacturer catalog part, e.g. R30-3001002")
    standoff.add_argument("--size", help="catalog metric size or custom thread size, e.g. M3")
    standoff.add_argument("--body-length", type=float, help="hex body length in mm (custom mode)")
    standoff.add_argument("--body-flats", type=float, help="hex body across-flats size in mm (custom mode)")
    standoff.add_argument("--male-length", type=float, help="top male stud length in mm (custom mode)")
    standoff.add_argument("--female-depth", type=float, help="bottom blind female thread depth in mm (custom mode)")
    standoff.add_argument("--output", type=Path, required=True, help="output STEP path")
    _add_detail_flag(standoff)

    return parser


def _print_rows(rows: list[dict[str, Any]], *, as_json: bool) -> None:
    if as_json:
        print(json.dumps(rows, indent=2, ensure_ascii=False))
        return
    if not rows:
        print("no catalog entries")
        return
    columns = list(rows[0])
    print("  ".join(columns))
    for row in rows:
        print("  ".join(str(row[column]) for column in columns))
    print(f"entries = {len(rows)}")


def main() -> int:
    args = build_parser().parse_args()
    try:
        if args.command == "list":
            if args.list_kind == "heatset":
                rows = [entry.to_dict() for entry in list_heatset_catalog(
                    manufacturer=args.manufacturer, thread_size=args.thread_size
                )]
            elif args.list_kind == "screw":
                rows = list_screw_catalog(
                    head=args.head, standard=args.standard, thread_size=args.thread_size
                )
            elif args.list_kind == "nut":
                rows = list_nut_catalog(
                    kind=args.kind, standard=args.standard, thread_size=args.thread_size
                )
            else:
                rows = [entry.to_dict() for entry in list_standoff_catalog(thread_size=args.thread_size)]
            _print_rows(rows, as_json=args.as_json)
            return 0

        if args.command == "heatset":
            if bool(args.catalog_key) == bool(args.size):
                raise ValueError("use either --catalog-key or --size with --outer-diameter and --height")
            if args.size and (args.outer_diameter is None or args.height is None):
                raise ValueError("--size requires --outer-diameter and --height")
            generated = generate_heatset_insert(
                output=args.output,
                size=args.size,
                outer_diameter=args.outer_diameter,
                height=args.height,
                manufacturer=args.manufacturer,
                catalog_key=args.catalog_key,
                simple=args.simple,
            )
        elif args.command == "screw":
            generated = generate_screw(
                output=args.output,
                head=args.head,
                standard=args.standard,
                size=args.size,
                length=args.length,
                hand=args.hand,
                simple=args.simple,
            )
        elif args.command == "nut":
            generated = generate_nut(
                output=args.output,
                kind=args.kind,
                standard=args.standard,
                size=args.size,
                hand=args.hand,
                simple=args.simple,
            )
        else:
            custom_values = (
                args.body_length,
                args.body_flats,
                args.male_length,
                args.female_depth,
            )
            if args.part is not None or (
                args.size is not None and all(value is None for value in custom_values)
            ):
                if any(value is not None for value in custom_values):
                    raise ValueError(
                        "catalog standoff selection cannot be mixed with custom dimensions"
                    )
                entry = resolve_standoff_catalog(thread_size=args.size, part=args.part)
                spec = standoff_spec_from_catalog(entry)
            else:
                if args.size is None or any(value is None for value in custom_values):
                    raise ValueError(
                        "custom standoff mode needs --size, --body-length, --body-flats, "
                        "--male-length, and --female-depth"
                    )
                spec = standoff_spec_custom(
                    thread_size=args.size,
                    body_length=args.body_length,
                    body_flats=args.body_flats,
                    male_length=args.male_length,
                    female_depth=args.female_depth,
                )
            generated = generate_standoff(output=args.output, spec=spec, simple=args.simple)
    except (RuntimeError, ValueError) as exc:
        raise SystemExit(f"error: {exc}") from exc

    print(f"STEP = {generated.step_path}")
    print(f"metadata JSON = {generated.metadata_json}")
    print(f"solid count = {generated.metadata['shape_check']['solid_count']}")
    print(f"bounding box = {generated.metadata['shape_check']['bounding_box_mm']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
