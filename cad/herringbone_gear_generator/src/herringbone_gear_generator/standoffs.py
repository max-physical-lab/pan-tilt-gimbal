"""Catalog-backed metric brass male/female hex standoff generation.

The catalog entries are manufacturer variants, not an invented ISO dimension
table.  Thread geometry is delegated to ``bd_warehouse.IsoThread``; this
module only adapts documented dimensions and adds the standoff body.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from bd_warehouse.fastener import SocketHeadCapScrew
from bd_warehouse.thread import IsoThread
from build123d import Align, Cylinder, Pos, RegularPolygon, extrude

from .fasteners import COARSE_PITCHES, _metric_sort_key, normalize_metric_size
from .fasteners import GeneratedFastener, _export_generated


_MIN_RADIAL_WALL_MM = 0.25
_STEP_THREAD_END_MARGIN_MM = 0.35


@dataclass(frozen=True)
class StandoffCatalogEntry:
    """Documented dimensions for one male/female hex brass standoff."""

    manufacturer: str
    series: str
    part: str
    thread_size: str
    body_length: float
    body_flats: float
    male_length: float
    female_thread_min_depth: float
    material: str
    finish: str
    source_url: str

    def __post_init__(self) -> None:
        normalized = normalize_metric_size(self.thread_size)
        object.__setattr__(self, "thread_size", normalized)
        for field in (
            "body_length",
            "body_flats",
            "male_length",
            "female_thread_min_depth",
        ):
            value = getattr(self, field)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{field} must be a positive finite number")
        if self.female_thread_min_depth > self.body_length:
            raise ValueError("female_thread_min_depth cannot exceed body_length")

    @property
    def overall_length(self) -> float:
        return self.body_length + self.male_length

    def to_dict(self) -> dict[str, Any]:
        return {
            "manufacturer": self.manufacturer,
            "series": self.series,
            "part": self.part,
            "thread_size": self.thread_size,
            "body_length_mm": self.body_length,
            "body_flats_mm": self.body_flats,
            "male_length_mm": self.male_length,
            "female_thread_min_depth_mm": self.female_thread_min_depth,
            "overall_length_mm": self.overall_length,
            "material": self.material,
            "finish": self.finish,
            "source_url": self.source_url,
            "dimension_status": "manufacturer_catalog_entry",
        }


@dataclass(frozen=True)
class StandoffSpec:
    """Geometry inputs for a male/female hex standoff."""

    thread_size: str
    body_length: float
    body_flats: float
    male_length: float
    female_depth: float
    dimension_status: str
    catalog: dict[str, Any] | None = None

    def __post_init__(self) -> None:
        normalized = normalize_metric_size(self.thread_size)
        object.__setattr__(self, "thread_size", normalized)
        for field in ("body_length", "body_flats", "male_length"):
            value = getattr(self, field)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{field} must be a positive finite number")
        if not math.isfinite(self.female_depth) or self.female_depth <= 0:
            raise ValueError("female_depth must be a positive finite number")
        if self.female_depth > self.body_length:
            raise ValueError("female_depth cannot exceed body_length")
        diameter, _ = _thread_dimensions(self.thread_size)
        minimum_flats = diameter + 2.0 * _MIN_RADIAL_WALL_MM + 0.01
        if self.body_flats < minimum_flats:
            raise ValueError(
                "body_flats is too small for the thread bore; require at least "
                f"{minimum_flats:.3f} mm for {_MIN_RADIAL_WALL_MM:.2f} mm radial wall"
            )

    @property
    def overall_length(self) -> float:
        return self.body_length + self.male_length

    def to_dict(self) -> dict[str, Any]:
        return {
            "thread_size": self.thread_size,
            "body_length_mm": self.body_length,
            "body_flats_mm": self.body_flats,
            "male_length_mm": self.male_length,
            "female_depth_mm": self.female_depth,
            "overall_length_mm": self.overall_length,
            "dimension_status": self.dimension_status,
            "catalog": self.catalog,
        }


# Harwin official product pages.  These are representative standard catalog
# variants for the common R20/R25/R30/R40 male/female families.  The source
# page remains authoritative for availability and any future revision.
STANDOFF_CATALOG: tuple[StandoffCatalogEntry, ...] = (
    StandoffCatalogEntry(
        manufacturer="Harwin",
        series="R20-300",
        part="R20-3000802",
        thread_size="M2",
        body_length=8.0,
        body_flats=4.0,
        male_length=4.0,
        female_thread_min_depth=4.0,
        material="brass CW614N",
        finish="nickel",
        source_url="https://www.harwin.com/products/R20-3000802",
    ),
    StandoffCatalogEntry(
        manufacturer="Harwin",
        series="R25-300",
        part="R25-3000502",
        thread_size="M2.5",
        body_length=5.0,
        body_flats=5.0,
        male_length=5.0,
        female_thread_min_depth=2.5,
        material="brass CW614N",
        finish="nickel",
        source_url="https://www.harwin.com/products/R25-3000502",
    ),
    StandoffCatalogEntry(
        manufacturer="Harwin",
        series="R30-300",
        part="R30-3001002",
        thread_size="M3",
        body_length=10.0,
        body_flats=5.0,
        male_length=6.0,
        female_thread_min_depth=6.0,
        material="brass CW614N",
        finish="nickel",
        source_url="https://www.harwin.com/products/R30-3001002",
    ),
    StandoffCatalogEntry(
        manufacturer="Harwin",
        series="R40-300",
        part="R40-3001002",
        thread_size="M4",
        body_length=10.0,
        body_flats=7.0,
        male_length=8.0,
        female_thread_min_depth=6.5,
        material="brass CW614N",
        finish="nickel",
        source_url="https://www.harwin.com/products/R40-3001002",
    ),
)


def list_standoff_catalog(*, thread_size: str | None = None) -> list[StandoffCatalogEntry]:
    """List documented manufacturer variants, optionally filtered by M-size."""

    normalized = normalize_metric_size(thread_size) if thread_size else None
    entries = [
        entry for entry in STANDOFF_CATALOG if normalized is None or entry.thread_size == normalized
    ]
    return sorted(
        entries,
        key=lambda entry: (
            _metric_sort_key(entry.thread_size),
            entry.body_length,
            entry.body_flats,
            entry.part,
        ),
    )


def resolve_standoff_catalog(
    *,
    thread_size: str | None = None,
    part: str | None = None,
) -> StandoffCatalogEntry:
    """Resolve one exact catalog variant and reject unknown parts."""

    if thread_size is None and part is None:
        raise ValueError("standoff selection needs --size or --part")
    normalized = normalize_metric_size(thread_size) if thread_size else None
    candidates = [
        entry
        for entry in STANDOFF_CATALOG
        if (normalized is None or entry.thread_size == normalized)
        and (part is None or entry.part == part)
    ]
    if len(candidates) == 1:
        return candidates[0]
    if len(candidates) > 1:
        labels = ", ".join(entry.part for entry in candidates)
        raise ValueError(f"multiple catalog entries match; choose --part from {labels}")
    if part:
        raise ValueError(f"unknown standoff catalog part {part!r}")
    available = ", ".join(entry.part for entry in list_standoff_catalog(thread_size=thread_size))
    raise ValueError(
        f"no documented standoff catalog entry for {normalize_metric_size(thread_size)!r}"
        + (f"; available: {available}" if available else "")
    )


def standoff_spec_from_catalog(entry: StandoffCatalogEntry) -> StandoffSpec:
    """Convert a documented catalog entry to a generation spec.

    The catalog only promises a minimum female thread depth.  The generated
    approximation uses that minimum and records the choice in metadata.
    """

    return StandoffSpec(
        thread_size=entry.thread_size,
        body_length=entry.body_length,
        body_flats=entry.body_flats,
        male_length=entry.male_length,
        female_depth=entry.female_thread_min_depth,
        dimension_status="manufacturer_catalog_entry_minimum_thread_depth_modeled",
        catalog=entry.to_dict(),
    )


def standoff_spec_custom(
    *,
    thread_size: str,
    body_length: float,
    body_flats: float,
    male_length: float,
    female_depth: float,
) -> StandoffSpec:
    """Build an explicitly custom, non-catalog geometry specification."""

    return StandoffSpec(
        thread_size=thread_size,
        body_length=body_length,
        body_flats=body_flats,
        male_length=male_length,
        female_depth=female_depth,
        dimension_status="user_custom",
    )


def _thread_dimensions(thread_size: str) -> tuple[float, float]:
    normalized = normalize_metric_size(thread_size)
    diameter, pitch = normalized[1:].split("-", 1)
    return float(diameter), float(pitch)


def _thread_form(thread_size: str) -> str:
    diameter, pitch = _thread_dimensions(thread_size)
    coarse_pitch = COARSE_PITCHES.get(diameter)
    if coarse_pitch is not None and math.isclose(pitch, coarse_pitch, rel_tol=0.0, abs_tol=1e-9):
        return "ISO metric coarse pitch"
    return "ISO metric user-specified pitch"


def _tap_drill_diameter(thread_size: str) -> float:
    """Use bd_warehouse's soft-material tap-drill table for the blind bore."""

    normalized = normalize_metric_size(thread_size)
    try:
        screw = SocketHeadCapScrew(
            normalized,
            length=1.0,
            fastener_type="iso4762",
            simple=True,
        )
    except ValueError as exc:
        raise ValueError(
            f"bd_warehouse has no catalog tap-drill data for {normalized}; "
            "use a supported metric size or add a sourced catalog entry"
        ) from exc
    return float(screw.tap_hole_diameters["Soft"])


def _bounded_external_thread(
    *, diameter: float, pitch: float, length: float, z_offset: float
) -> Any:
    """Return catalog thread geometry with a STEP-safe nominal end envelope.

    OCC can report an oversized bounding box after STEP re-import when a
    helical thread terminates exactly on a planar end.  Keep the thread source
    in bd_warehouse, trim its solids below a small end margin, and let the
    nominal-diameter core occupy the remaining end.  This preserves a useful
    threaded stud while making the exported envelope deterministic.
    """

    thread = IsoThread(
        major_diameter=diameter,
        pitch=pitch,
        length=length,
        external=True,
        end_finishes=("square", "square"),
        simple=False,
    ).locate(Pos(Z=z_offset))
    envelope = Cylinder(
        diameter / 2.0 + 0.001,
        length,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    ).move(Pos(Z=z_offset))
    margin = max(_STEP_THREAD_END_MARGIN_MM, pitch / 2.0)
    pieces = [
        piece
        for piece in thread.intersect(envelope)
        if piece.bounding_box().max.Z <= z_offset + length - margin
    ]
    return pieces


def build_standoff(spec: StandoffSpec, *, simple: bool = False) -> Any:
    """Build one male/female hex standoff as a STEP-exportable shape."""

    diameter, pitch = _thread_dimensions(spec.thread_size)
    hex_profile = RegularPolygon(
        spec.body_flats / math.sqrt(3.0),
        side_count=6,
        major_radius=True,
    )
    body = extrude(hex_profile.faces()[0], amount=spec.body_length)

    if spec.female_depth > 0:
        tap_drill = _tap_drill_diameter(spec.thread_size)
        bore = Cylinder(
            tap_drill / 2.0,
            spec.female_depth,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        if not simple:
            internal_thread = IsoThread(
                major_diameter=diameter + 0.01,
                pitch=pitch,
                length=spec.female_depth,
                external=False,
                # A fading entry avoids a coincident planar thread edge for
                # short/non-integral-pitch catalog depths (notably M2.5).
                end_finishes=("fade", "square"),
                interference=0.0,
                simple=False,
            )
            bore = bore.fuse(internal_thread)
        body = body.cut(bore)

    if simple:
        male = Cylinder(
            diameter / 2.0,
            spec.male_length,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        ).move(Pos(Z=spec.body_length))
    else:
        male_core = Cylinder(
            diameter / 2.0,
            spec.male_length,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        ).move(Pos(Z=spec.body_length))
        male = male_core
        for thread_piece in _bounded_external_thread(
            diameter=diameter,
            pitch=pitch,
            length=spec.male_length,
            z_offset=spec.body_length,
        ):
            male = male.fuse(thread_piece)

    return body.fuse(male)


def generate_standoff(
    *, output: Any, spec: StandoffSpec, simple: bool = False
) -> GeneratedFastener:
    """Generate and export one brass male/female hex standoff."""

    shape = build_standoff(spec, simple=simple)
    generated = _export_generated(
        kind="metric_brass_standoff",
        shape=shape,
        output=output,
        metadata={
            "geometry_source": "build123d.RegularPolygon+bd_warehouse.IsoThread",
            "detail_mode": "simple" if simple else "threaded",
            "material_intent": "brass",
            "thread_form": _thread_form(spec.thread_size),
            "standoff": spec.to_dict(),
            "female_depth_semantics": (
                "modeled_at_catalog_minimum"
                if spec.catalog is not None
                else "user_supplied_exact_geometry"
            ),
        },
    )
    return generated
