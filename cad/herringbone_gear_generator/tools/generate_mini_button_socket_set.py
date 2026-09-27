"""Generate the requested 100 mm miniature button-head socket screw set.

M3 uses the installed bd_warehouse ISO 7380-1 catalog entry.  M1.6 and M2.5
are commercially available supplier extensions, but are not in the formal
ISO 7380-1 size range.  Their published envelope dimensions are injected into
the same bd_warehouse ButtonHeadScrew geometry so the thread and STEP export
remain package-backed.  The output metadata deliberately records this
standards boundary and the supplier sources.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from bd_warehouse.fastener import ButtonHeadScrew
from build123d import Compound, export_step


OUTPUT_DIR = Path(__file__).resolve().parents[1] / "output" / "fasteners"
OUTPUT_STEM = "M1.6_M2.5_M3_button_socket_L100"


def output_path(*, simple: bool) -> Path:
    suffix = "_simple" if simple else ""
    return OUTPUT_DIR / f"{OUTPUT_STEM}{suffix}.step"


class SupplierExtensionButtonHeadScrew(ButtonHeadScrew):
    """bd_warehouse button-head geometry with explicitly sourced extensions."""

    fastener_data = dict(ButtonHeadScrew.fastener_data)
    fastener_data.update(
        {
            # Hardware Specialty: M1.6-0.35, dk=2.9, k=0.8, hex=1.0.
            # No public supplier value for socket depth was found; the
            # conservative 0.4 mm value is recorded as an inferred CAD value.
            "M1.6-0.35": {
                "iso7380_1:dk": "2.9",
                "iso7380_1:dl": "1.5",
                "iso7380_1:k": "0.8",
                "iso7380_1:rf": "2.8",
                "iso7380_1:s": "1.0",
                "iso7380_1:t": "0.4",
                "iso7380_1:short": "3",
                "iso7380_1:long": "100",
            },
            # Westfield / Aspen / Misumi: M2.5-0.45, dk=4.5, k=1.5,
            # hex=1.5, socket depth=0.8.  dL/rf are reference CAD profile
            # values because the supplier tables do not make them definitive.
            "M2.5-0.45": {
                "iso7380_1:dk": "4.5",
                "iso7380_1:dl": "2.0",
                "iso7380_1:k": "1.5",
                "iso7380_1:rf": "3.2",
                "iso7380_1:s": "1.5",
                "iso7380_1:t": "0.8",
                "iso7380_1:short": "4",
                "iso7380_1:long": "100",
            },
        }
    )


SOURCE_DIMENSIONS = {
    "M1.6-0.35": {
        "status": "supplier_extension_not_formal_iso_7380_1",
        "pitch_mm": 0.35,
        "head_diameter_mm": 2.9,
        "head_height_mm": 0.8,
        "hex_socket_width_mm": 1.0,
        "socket_depth_mm": 0.4,
        "socket_depth_provenance": "inferred_cad_value_not_published_by_source",
        "source": "Hardware Specialty product listing",
        "source_url": "https://www.hardwarespecialty.com/Product/1159346",
    },
    "M2.5-0.45": {
        "status": "supplier_extension_not_formal_iso_7380_1",
        "pitch_mm": 0.45,
        "head_diameter_mm": 4.5,
        "head_height_mm": 1.5,
        "hex_socket_width_mm": 1.5,
        "socket_depth_mm": 0.8,
        "source": "Westfield / Aspen / Misumi supplier dimensional tables",
        "source_urls": [
            "https://www.westfieldfasteners.co.uk/Bolts-Screws-Metric/Socket-Head-Button-Dome-Screw-M2.5x4-A2-Stainless.html",
            "https://www.aspenfasteners.com/content/2D_PDF/product64/ME125-25045X8.PDF",
            "https://my.misumi-ec.com/pdf/fa/2014/p2_185.pdf",
        ],
    },
    "M3-0.5": {
        "status": "formal_iso_7380_1_catalog_entry",
        "source": "bd_warehouse ButtonHeadScrew fastener catalog",
        "source_url": "https://github.com/gumyr/bd_warehouse",
    },
}


def shape_stats(shape) -> dict[str, object]:
    if not shape.is_valid:
        raise RuntimeError("generated compound is not a valid OCC shape")
    solids = shape.solids()
    # ``simple=False`` keeps the helical thread as separate OCC solids, while
    # ``simple=True`` produces one plain shaft plus the button head per part.
    # The aggregate count is retained as an export QA datum in both modes.
    if len(solids) < 3:
        raise RuntimeError(f"expected at least 3 exported solids, got {len(solids)}")
    bbox = shape.bounding_box()
    return {
        "valid": True,
        "source_part_count": 3,
        "exported_solid_count": len(solids),
        "bounding_box_mm": {
            "x": float(bbox.size.X),
            "y": float(bbox.size.Y),
            "z": float(bbox.size.Z),
        },
        "volume_mm3": float(shape.volume),
    }


def main(*, simple: bool) -> None:
    output = output_path(simple=simple)
    parts = []
    entries = []
    # Separate centres are intentional: importing the STEP shows three
    # independently selectable solids instead of overlapping them.
    for index, size in enumerate(("M1.6-0.35", "M2.5-0.45", "M3-0.5")):
        screw_class = (
            SupplierExtensionButtonHeadScrew
            if size in {"M1.6-0.35", "M2.5-0.45"}
            else ButtonHeadScrew
        )
        screw = screw_class(
            size,
            length=100,
            fastener_type="iso7380_1",
            hand="right",
            simple=simple,
        )
        x_offset = index * 10.0
        parts.append(screw.translate((x_offset, 0, 0)))
        entry = {
            "size": size.split("-")[0],
            "pitch_mm": float(size.split("-")[1]),
            "length_mm": 100.0,
            "head": "button / round",
            "drive": "internal hex",
            "detail_mode": "simple" if simple else "threaded",
            "placement_center_x_mm": x_offset,
            "bd_warehouse_class": screw_class.__name__,
            "dimensions": SOURCE_DIMENSIONS[size],
        }
        if size == "M3-0.5":
            entry["bd_warehouse_nominal_lengths_mm"] = screw.nominal_lengths
            entry["length_note"] = (
                "100 mm is a parametric length; the installed ISO 7380-1 M3 catalog "
                "stock range ends at 30 mm."
            )
        else:
            entry["length_note"] = (
                "100 mm is a parametric supplier-extension length; it is not claimed "
                "as an off-the-shelf nominal stock length."
            )
        entries.append(entry)

    compound = Compound(parts)
    stats = shape_stats(compound)
    output.parent.mkdir(parents=True, exist_ok=True)
    export_step(compound, str(output))
    metadata_path = output.with_suffix(".json")
    metadata_path.write_text(
        json.dumps(
            {
                "generator": "herringbone-gear-generator",
                "tool_version": "0.3.0",
                "kind": "metric_screw_set",
                "units": "mm",
                "geometry_source": "bd_warehouse.fastener.ButtonHeadScrew",
                "package_versions": {
                    "bd_warehouse": "0.3.0",
                    "build123d": "0.11.1",
                },
                "requested": {
                    "sizes": ["M1.6", "M2.5", "M3"],
                    "length_mm": 100.0,
                    "head": "button / round",
                    "drive": "internal hex",
                    "detail_mode": "simple" if simple else "threaded",
                },
                "standards_note": (
                    "ISO 7380-1 formally covers M3-M16. M1.6 and M2.5 are included "
                    "as explicitly labeled supplier extensions; this file must not be "
                    "used as a claim that those sizes are ISO 7380-1 dimensional parts."
                ),
                "parts": entries,
                "shape_check": stats,
                "files": {"step": output.name},
            },
            indent=2,
            ensure_ascii=False,
        )
        + "\n",
        encoding="utf-8",
    )
    print(f"STEP = {output}")
    print(f"metadata JSON = {metadata_path}")
    print(json.dumps(stats, ensure_ascii=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description=(
            "Generate M1.6/M2.5/M3 100 mm button-head socket screws in one STEP. "
            "Use --simple to omit modeled helical threads and reduce compute cost."
        )
    )
    parser.add_argument(
        "--simple",
        action="store_true",
        help="omit modeled threads; export plain shanks with button heads",
    )
    main(simple=parser.parse_args().simple)
