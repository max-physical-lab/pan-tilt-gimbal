"""Catalog-backed metric fastener STEP generation.

This module is intentionally an adapter, not a second fastener CAD library.
The thread, head, nut, and heat-set knurl geometry all come from
``bd_warehouse.fastener``.  The adapter only normalizes user-facing metric
sizes, selects a catalog entry, exports STEP, and records provenance.
"""

from __future__ import annotations

import importlib.metadata
import json
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from bd_warehouse.fastener import (
    ButtonHeadScrew,
    ButtonHeadWithCollarScrew,
    CheeseHeadScrew,
    CounterSunkScrew,
    DomedCapNut,
    HexHeadScrew,
    HexHeadWithFlangeScrew,
    HexNut,
    HexNutWithFlange,
    HeatSetNut,
    LowProfileScrew,
    PanHeadScrew,
    PanHeadWithCollarScrew,
    RaisedCheeseHeadScrew,
    RaisedCounterSunkOvalHeadScrew,
    SetScrew,
    SocketHeadCapScrew,
    SquareNut,
    UnchamferedHexagonNut,
)
from build123d import export_step


# ISO metric coarse pitch values.  These are only an input shorthand; the
# selected bd_warehouse table remains the authority for whether a size exists
# for a particular screw/nut standard.
COARSE_PITCHES: dict[float, float] = {
    1.4: 0.3,
    1.6: 0.35,
    2.0: 0.4,
    2.5: 0.45,
    3.0: 0.5,
    3.5: 0.6,
    4.0: 0.7,
    5.0: 0.8,
    6.0: 1.0,
    8.0: 1.25,
    10.0: 1.5,
    12.0: 1.75,
    14.0: 2.0,
    16.0: 2.0,
    20.0: 2.5,
    24.0: 3.0,
}


@dataclass(frozen=True)
class HeatSetCatalogEntry:
    """One manufacturer-specific heat-set insert entry."""

    manufacturer: str
    catalog_key: str
    thread_size: str
    outer_diameter: float
    height: float
    base_diameter: float
    knurls: int
    drill: str
    part: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "manufacturer": self.manufacturer,
            "catalog_key": self.catalog_key,
            "thread_size": self.thread_size,
            "outer_diameter_mm": self.outer_diameter,
            "height_mm": self.height,
            "base_diameter_mm": self.base_diameter,
            "knurls": self.knurls,
            "drill": self.drill,
            "part": self.part,
        }


@dataclass(frozen=True)
class GeneratedFastener:
    """An exported fastener and its machine-readable provenance."""

    kind: str
    step_path: Path
    metadata_json: Path
    metadata: dict[str, Any]
    shape: Any


@dataclass(frozen=True)
class ScrewHeadSpec:
    alias: str
    description: str
    cls: type
    default_standard: str


@dataclass(frozen=True)
class NutSpec:
    alias: str
    description: str
    cls: type
    default_standard: str


SCREW_HEADS: dict[str, ScrewHeadSpec] = {
    "button": ScrewHeadSpec("button", "button head", ButtonHeadScrew, "iso7380_1"),
    "button-collar": ScrewHeadSpec(
        "button-collar", "button head with collar", ButtonHeadWithCollarScrew, "iso7380_2"
    ),
    "cheese": ScrewHeadSpec("cheese", "cheese head", CheeseHeadScrew, "iso1207"),
    "countersunk": ScrewHeadSpec(
        "countersunk", "countersunk head", CounterSunkScrew, "iso10642"
    ),
    "hex": ScrewHeadSpec("hex", "hexagon head", HexHeadScrew, "iso4017"),
    "hex-flange": ScrewHeadSpec(
        "hex-flange", "hexagon head with flange", HexHeadWithFlangeScrew, "din1665"
    ),
    "low-profile": ScrewHeadSpec("low-profile", "low profile", LowProfileScrew, "OpenBuilds"),
    "pan": ScrewHeadSpec("pan", "pan head", PanHeadScrew, "iso1580"),
    "pan-collar": ScrewHeadSpec(
        "pan-collar", "pan head with collar", PanHeadWithCollarScrew, "din967"
    ),
    "raised-cheese": ScrewHeadSpec(
        "raised-cheese", "raised cheese head", RaisedCheeseHeadScrew, "iso7045"
    ),
    "raised-countersunk": ScrewHeadSpec(
        "raised-countersunk", "raised countersunk oval head", RaisedCounterSunkOvalHeadScrew, "iso7047"
    ),
    "set": ScrewHeadSpec("set", "set screw", SetScrew, "iso4026"),
    "socket": ScrewHeadSpec("socket", "socket head cap screw", SocketHeadCapScrew, "iso4762"),
}

_SCREW_ALIASES = {
    "csk": "countersunk",
    "counter-sunk": "countersunk",
    "hexagon": "hex",
    "socket-head": "socket",
    "socket-head-cap": "socket",
}


NUTS: dict[str, NutSpec] = {
    "dome": NutSpec("dome", "domed cap nut", DomedCapNut, "din1587"),
    "hex": NutSpec("hex", "regular hex nut", HexNut, "iso4032"),
    "hex-flange": NutSpec("hex-flange", "hex nut with flange", HexNutWithFlange, "din1665"),
    "high": NutSpec("high", "high hex nut", HexNut, "iso4033"),
    "square": NutSpec("square", "square nut", SquareNut, "din557"),
    "thin": NutSpec("thin", "thin hex nut", HexNut, "iso4035"),
    "unchamfered": NutSpec(
        "unchamfered", "unchamfered hexagon nut", UnchamferedHexagonNut, "iso4036"
    ),
}

_NUT_ALIASES = {"cap": "dome", "hexagon": "hex", "regular": "hex"}


def _format_number(value: float) -> str:
    return format(value, ".12g")


def _number(value: str) -> float:
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise ValueError(f"invalid positive number: {value!r}")
    return result


def normalize_metric_size(value: str) -> str:
    """Normalize ``M2``, ``M2-0.4``, or ``M2x0.4`` to package syntax."""

    raw = value.strip().upper().replace("×", "-").replace("X", "-")
    match = re.fullmatch(r"M\s*(\d+(?:\.\d+)?)(?:\s*-\s*(\d+(?:\.\d+)?))?", raw)
    if not match:
        raise ValueError(f"invalid metric size {value!r}; use M2 or M2-0.4")
    diameter = _number(match.group(1))
    pitch = (
        _number(match.group(2))
        if match.group(2) is not None
        else COARSE_PITCHES.get(diameter)
    )
    if pitch is None:
        raise ValueError(
            f"no built-in ISO coarse-pitch shorthand for M{_format_number(diameter)}; "
            "provide the full size as Mx-pitch"
        )
    return f"M{_format_number(diameter)}-{_format_number(pitch)}"


def _metric_sort_key(size: str) -> tuple[float, float]:
    normalized = normalize_metric_size(size)
    diameter, pitch = normalized[1:].split("-", 1)
    return float(diameter), float(pitch)


def _heatset_field(catalog_key: str, manufacturer: str, field: str) -> str:
    raw = HeatSetNut.fastener_data[catalog_key].get(f"{manufacturer}:{field}", "")
    if raw in (None, ""):
        raise ValueError(
            f"heat-set catalog entry {catalog_key!r} has no {field!r} data for {manufacturer!r}"
        )
    return str(raw).strip()


_HEATSET_THREAD_RE = re.compile(r"^(M\d+(?:\.\d+)?-\d+(?:\.\d+)?)")


def _heatset_entry(manufacturer: str, catalog_key: str) -> HeatSetCatalogEntry:
    match = _HEATSET_THREAD_RE.match(catalog_key)
    if match is None:
        raise ValueError(f"unrecognised heat-set catalog key {catalog_key!r}")
    return HeatSetCatalogEntry(
        manufacturer=manufacturer,
        catalog_key=catalog_key,
        thread_size=normalize_metric_size(match.group(1)),
        outer_diameter=float(_heatset_field(catalog_key, manufacturer, "s")),
        height=float(_heatset_field(catalog_key, manufacturer, "m")),
        base_diameter=float(_heatset_field(catalog_key, manufacturer, "dc")),
        knurls=int(float(_heatset_field(catalog_key, manufacturer, "knurls"))),
        drill=_heatset_field(catalog_key, manufacturer, "drill"),
        part=_heatset_field(catalog_key, manufacturer, "part"),
    )


def heatset_manufacturers() -> list[str]:
    """Return the manufacturer/catalog names shipped by bd_warehouse."""

    return sorted(HeatSetNut.types())


def list_heatset_catalog(
    *, manufacturer: str | None = None, thread_size: str | None = None
) -> list[HeatSetCatalogEntry]:
    """List real heat-set entries; no arbitrary dimensions are synthesized."""

    manufacturers = [manufacturer] if manufacturer else heatset_manufacturers()
    unknown = sorted(set(manufacturers) - set(heatset_manufacturers()))
    if unknown:
        raise ValueError(
            f"unknown heat-set manufacturer {unknown[0]!r}; choose from {heatset_manufacturers()}"
        )
    normalized_thread = normalize_metric_size(thread_size) if thread_size else None
    entries: list[HeatSetCatalogEntry] = []
    for current in manufacturers:
        for catalog_key in HeatSetNut.sizes(current):
            try:
                entry = _heatset_entry(current, catalog_key)
            except ValueError:
                # A catalog table can contain rows for another manufacturer.
                continue
            if normalized_thread is None or entry.thread_size == normalized_thread:
                entries.append(entry)
    return sorted(
        entries,
        key=lambda entry: (
            _metric_sort_key(entry.thread_size),
            entry.height,
            entry.outer_diameter,
            entry.manufacturer,
            entry.catalog_key,
        ),
    )


def resolve_heatset_catalog(
    *,
    thread_size: str | None = None,
    outer_diameter: float | None = None,
    height: float | None = None,
    manufacturer: str | None = None,
    catalog_key: str | None = None,
) -> HeatSetCatalogEntry:
    """Resolve an exact catalog entry and reject unsupported custom dimensions."""

    if catalog_key:
        candidates = [
            entry
            for entry in list_heatset_catalog(manufacturer=manufacturer)
            if entry.catalog_key == catalog_key
        ]
    else:
        if thread_size is None or outer_diameter is None or height is None:
            raise ValueError("heat-set selection needs size, outer diameter, and height")
        normalized_thread = normalize_metric_size(thread_size)
        requested_diameter = _number(str(outer_diameter))
        requested_height = _number(str(height))
        candidates = [
            entry
            for entry in list_heatset_catalog(manufacturer=manufacturer)
            if (
                entry.thread_size == normalized_thread
                and math.isclose(entry.outer_diameter, requested_diameter, abs_tol=1e-7)
                and math.isclose(entry.height, requested_height, abs_tol=1e-7)
            )
        ]

    if len(candidates) == 1:
        return candidates[0]
    if len(candidates) > 1:
        labels = ", ".join(f"{entry.manufacturer}:{entry.catalog_key}" for entry in candidates)
        raise ValueError(f"dimensions match multiple manufacturer catalogs: {labels}")

    if catalog_key:
        raise ValueError(
            f"catalog key {catalog_key!r} was not found"
            + (f" for {manufacturer!r}" if manufacturer else "")
        )
    available = list_heatset_catalog(manufacturer=manufacturer, thread_size=thread_size)
    details = ", ".join(
        f"{entry.manufacturer}:{entry.outer_diameter:g}x{entry.height:g} ({entry.catalog_key})"
        for entry in available
    )
    raise ValueError(
        "requested heat-set dimensions are not in the installed manufacturer catalogs; "
        "custom body geometry is intentionally not generated"
        + (f". Available for {normalize_metric_size(thread_size)}: {details}" if details else "")
    )


def _resolve_screw_head(head: str) -> ScrewHeadSpec:
    key = head.strip().lower().replace("_", "-").replace(" ", "-")
    key = _SCREW_ALIASES.get(key, key)
    try:
        return SCREW_HEADS[key]
    except KeyError as exc:
        raise ValueError(f"unknown screw head {head!r}; choose from {sorted(SCREW_HEADS)}") from exc


def _resolve_nut(kind: str) -> NutSpec:
    key = kind.strip().lower().replace("_", "-").replace(" ", "-")
    key = _NUT_ALIASES.get(key, key)
    try:
        return NUTS[key]
    except KeyError as exc:
        raise ValueError(f"unknown nut kind {kind!r}; choose from {sorted(NUTS)}") from exc


def resolve_screw(*, head: str, size: str, standard: str | None = None) -> tuple[ScrewHeadSpec, str, str]:
    spec = _resolve_screw_head(head)
    selected_standard = standard or spec.default_standard
    if selected_standard not in spec.cls.types():
        raise ValueError(
            f"standard {selected_standard!r} is not supported by {spec.alias}; "
            f"choose from {sorted(spec.cls.types())}"
        )
    normalized_size = normalize_metric_size(size)
    if normalized_size not in spec.cls.sizes(selected_standard):
        raise ValueError(
            f"{normalized_size} is not in {selected_standard}; "
            f"choose from {spec.cls.sizes(selected_standard)}"
        )
    return spec, selected_standard, normalized_size


def list_screw_catalog(
    *, head: str | None = None, standard: str | None = None, thread_size: str | None = None
) -> list[dict[str, Any]]:
    specs = [_resolve_screw_head(head)] if head else list(SCREW_HEADS.values())
    normalized_thread = normalize_metric_size(thread_size) if thread_size else None
    rows: list[dict[str, Any]] = []
    for spec in specs:
        standards = [standard] if standard else sorted(spec.cls.types())
        for current_standard in standards:
            if current_standard not in spec.cls.types():
                if head is None and standard is not None:
                    continue
                raise ValueError(
                    f"standard {current_standard!r} is not supported by {spec.alias}; "
                    f"choose from {sorted(spec.cls.types())}"
                )
            metric_sizes = [
                size for size in spec.cls.sizes(current_standard) if size.upper().startswith("M")
            ]
            for size in sorted(metric_sizes, key=_metric_sort_key):
                if normalized_thread is None or size == normalized_thread:
                    rows.append(
                        {
                            "head": spec.alias,
                            "description": spec.description,
                            "class": spec.cls.__name__,
                            "standard": current_standard,
                            "size": size,
                        }
                    )
    return rows


def resolve_nut(*, kind: str, size: str, standard: str | None = None) -> tuple[NutSpec, str, str]:
    spec = _resolve_nut(kind)
    selected_standard = standard or spec.default_standard
    if selected_standard not in spec.cls.types():
        raise ValueError(
            f"standard {selected_standard!r} is not supported by {spec.alias}; "
            f"choose from {sorted(spec.cls.types())}"
        )
    normalized_size = normalize_metric_size(size)
    if normalized_size not in spec.cls.sizes(selected_standard):
        raise ValueError(
            f"{normalized_size} is not in {selected_standard}; "
            f"choose from {spec.cls.sizes(selected_standard)}"
        )
    return spec, selected_standard, normalized_size


def list_nut_catalog(
    *, kind: str | None = None, standard: str | None = None, thread_size: str | None = None
) -> list[dict[str, Any]]:
    specs = [_resolve_nut(kind)] if kind else list(NUTS.values())
    normalized_thread = normalize_metric_size(thread_size) if thread_size else None
    rows: list[dict[str, Any]] = []
    for spec in specs:
        standards = [standard] if standard else sorted(spec.cls.types())
        for current_standard in standards:
            if current_standard not in spec.cls.types():
                if kind is None and standard is not None:
                    continue
                raise ValueError(
                    f"standard {current_standard!r} is not supported by {spec.alias}; "
                    f"choose from {sorted(spec.cls.types())}"
                )
            metric_sizes = [
                size for size in spec.cls.sizes(current_standard) if size.upper().startswith("M")
            ]
            for size in sorted(metric_sizes, key=_metric_sort_key):
                if normalized_thread is None or size == normalized_thread:
                    rows.append(
                        {
                            "kind": spec.alias,
                            "description": spec.description,
                            "class": spec.cls.__name__,
                            "standard": current_standard,
                            "size": size,
                        }
                    )
    return rows


def _shape_stats(shape: Any) -> dict[str, Any]:
    if not shape.is_valid:
        raise RuntimeError("bd_warehouse returned an invalid OCC shape")
    solids = shape.solids()
    if not solids:
        raise RuntimeError("bd_warehouse returned no solid")
    bbox = shape.bounding_box()
    return {
        "valid": True,
        "solid_count": len(solids),
        "bounding_box_mm": {
            "x": float(bbox.size.X),
            "y": float(bbox.size.Y),
            "z": float(bbox.size.Z),
        },
        "volume_mm3": float(shape.volume),
    }


def _package_versions() -> dict[str, str]:
    return {
        "bd_warehouse": importlib.metadata.version("bd-warehouse"),
        "build123d": importlib.metadata.version("build123d"),
    }


def _export_generated(
    *, kind: str, shape: Any, output: Path, metadata: dict[str, Any]
) -> GeneratedFastener:
    stats = _shape_stats(shape)
    output.parent.mkdir(parents=True, exist_ok=True)
    export_step(shape, str(output))
    metadata = {
        "generator": "herringbone-gear-generator",
        "tool_version": "0.3.0",
        "kind": kind,
        "units": "mm",
        "geometry_source": "bd_warehouse.fastener",
        "package_versions": _package_versions(),
        "shape_check": stats,
        **metadata,
        "files": {"step": output.name},
    }
    metadata_path = output.with_suffix(".json")
    metadata_path.write_text(
        json.dumps(metadata, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    return GeneratedFastener(
        kind=kind,
        step_path=output,
        metadata_json=metadata_path,
        metadata=metadata,
        shape=shape,
    )


def generate_heatset_insert(
    *,
    output: Path,
    size: str | None = None,
    outer_diameter: float | None = None,
    height: float | None = None,
    manufacturer: str | None = None,
    catalog_key: str | None = None,
    simple: bool = False,
) -> GeneratedFastener:
    entry = resolve_heatset_catalog(
        thread_size=size,
        outer_diameter=outer_diameter,
        height=height,
        manufacturer=manufacturer,
        catalog_key=catalog_key,
    )
    shape = HeatSetNut(
        entry.catalog_key,
        fastener_type=entry.manufacturer,
        simple=simple,
    )
    return _export_generated(
        kind="heatset_insert",
        shape=shape,
        output=output,
        metadata={
            "detail_mode": "simple" if simple else "threaded",
            "catalog": entry.to_dict(),
        },
    )


def generate_screw(
    *,
    output: Path,
    head: str,
    size: str,
    length: float,
    standard: str | None = None,
    hand: str = "right",
    simple: bool = False,
) -> GeneratedFastener:
    spec, selected_standard, normalized_size = resolve_screw(
        head=head, size=size, standard=standard
    )
    if not math.isfinite(length) or length <= 0:
        raise ValueError("screw length must be a positive finite number")
    shape = spec.cls(
        normalized_size,
        length=length,
        fastener_type=selected_standard,
        hand=hand,
        simple=simple,
    )
    nominal_lengths = getattr(shape, "nominal_lengths", None)
    return _export_generated(
        kind="metric_screw",
        shape=shape,
        output=output,
        metadata={
            "detail_mode": "simple" if simple else "threaded",
            "head": spec.alias,
            "head_description": spec.description,
            "class": spec.cls.__name__,
            "standard": selected_standard,
            "size": normalized_size,
            "length_mm": length,
            "hand": hand,
            "nominal_lengths_mm": nominal_lengths,
        },
    )


def generate_nut(
    *,
    output: Path,
    kind: str,
    size: str,
    standard: str | None = None,
    hand: str = "right",
    simple: bool = False,
) -> GeneratedFastener:
    spec, selected_standard, normalized_size = resolve_nut(
        kind=kind, size=size, standard=standard
    )
    shape = spec.cls(
        normalized_size,
        fastener_type=selected_standard,
        hand=hand,
        simple=simple,
    )
    return _export_generated(
        kind="metric_nut",
        shape=shape,
        output=output,
        metadata={
            "detail_mode": "simple" if simple else "threaded",
            "nut_kind": spec.alias,
            "description": spec.description,
            "class": spec.cls.__name__,
            "standard": selected_standard,
            "size": normalized_size,
            "hand": hand,
        },
    )
