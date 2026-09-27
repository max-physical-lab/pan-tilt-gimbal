"""Correctly phased, parameterized herringbone gear-pair STEP generator."""

from .generator import (
    GearPairSpec,
    GeneratedGearPair,
    build_pair,
    candidate_tooth_counts,
    generate_pair,
    make_candidate_specs,
    make_spec,
    parse_ratio,
)
from .fasteners import (
    GeneratedFastener,
    HeatSetCatalogEntry,
    generate_heatset_insert,
    generate_nut,
    generate_screw,
    list_heatset_catalog,
    list_nut_catalog,
    list_screw_catalog,
    normalize_metric_size,
)
from .standoffs import (
    StandoffCatalogEntry,
    StandoffSpec,
    generate_standoff,
    list_standoff_catalog,
    resolve_standoff_catalog,
    standoff_spec_custom,
    standoff_spec_from_catalog,
)

__all__ = [
    "GearPairSpec",
    "GeneratedGearPair",
    "build_pair",
    "candidate_tooth_counts",
    "generate_pair",
    "make_candidate_specs",
    "make_spec",
    "parse_ratio",
    "GeneratedFastener",
    "HeatSetCatalogEntry",
    "generate_heatset_insert",
    "generate_nut",
    "generate_screw",
    "list_heatset_catalog",
    "list_nut_catalog",
    "list_screw_catalog",
    "normalize_metric_size",
    "StandoffCatalogEntry",
    "StandoffSpec",
    "generate_standoff",
    "list_standoff_catalog",
    "resolve_standoff_catalog",
    "standoff_spec_custom",
    "standoff_spec_from_catalog",
]
