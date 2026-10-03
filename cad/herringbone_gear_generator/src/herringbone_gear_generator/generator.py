"""Build and export a correctly meshing external spur or herringbone pair.

The important contract is deliberately kept here instead of hidden in a CAD
library call:

* the requested center distance uses transverse pitch diameters;
* spur gears use the derived transverse module directly;
* herringbone gears receive normal module, which the CAD library converts to
  transverse module;
* the output gear is shifted by half a tooth pitch so tooth tips do not face
  tooth tips at the line of centers;
* OCC intersection volume is checked before any STEP is written.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from fractions import Fraction
from pathlib import Path
from typing import Any, Literal

from build123d import Align, Compound, Cylinder, Pos, export_step
from py_gearworks import HelicalGear, SpurGear

GearType = Literal["herringbone", "spur"]


@dataclass(frozen=True)
class GearPairSpec:
    """Complete geometric specification for one external gear pair."""

    center_distance: float
    ratio: Fraction
    input_teeth: int
    output_teeth: int
    normal_module: float
    transverse_module: float
    gear_type: GearType = "herringbone"
    face_width: float = 10.0
    helix_angle_deg: float = 30.0
    pressure_angle_deg: float = 20.0
    input_bore_diameter: float = 5.0
    output_bore_diameter: float = 8.0

    @property
    def pitch_diameter_input(self) -> float:
        return self.transverse_module * self.input_teeth

    @property
    def pitch_diameter_output(self) -> float:
        return self.transverse_module * self.output_teeth

    @property
    def output_phase_rad(self) -> float:
        """Half an output tooth pitch at the line of centers."""

        return math.pi / self.output_teeth

    @property
    def output_phase_deg(self) -> float:
        return math.degrees(self.output_phase_rad)

    def metadata(self) -> dict[str, Any]:
        values = asdict(self)
        values["ratio"] = f"{self.ratio.numerator}:{self.ratio.denominator}"
        values.update(
            {
                "pitch_diameter_input": self.pitch_diameter_input,
                "pitch_diameter_output": self.pitch_diameter_output,
                "pitch_center_distance_check": (
                    self.pitch_diameter_input + self.pitch_diameter_output
                )
                / 2.0,
                "input_phase_deg": 0.0,
                "output_phase_deg": self.output_phase_deg,
                "gear_type": self.gear_type,
                "module_formula": (
                    "m=2*C/(z1+z2)"
                    if self.gear_type == "spur"
                    else "m_t=2*C/(z1+z2); m_n=m_t*cos(helix_angle)"
                ),
            }
        )
        return values


@dataclass(frozen=True)
class GeneratedGearPair:
    spec: GearPairSpec
    input_shape: Any
    output_shape: Any
    pair_shape: Any
    input_step: Path
    output_step: Path
    pair_step: Path
    metadata_json: Path
    undercut_enabled: bool
    interference_volume: float


def parse_ratio(value: str) -> Fraction:
    """Parse ``1:6``, ``1/6``, or shorthand ``6`` as input:output ratio."""

    raw = value.strip()
    if not raw:
        raise ValueError("ratio must not be empty")

    separator = ":" if ":" in raw else "/" if "/" in raw else None
    try:
        if separator is None:
            ratio = Fraction(1, 1) / Fraction(raw)
        else:
            left, right = (part.strip() for part in raw.split(separator, 1))
            ratio = Fraction(left) / Fraction(right)
    except (ValueError, ZeroDivisionError) as exc:
        raise ValueError(
            f"invalid ratio {value!r}; use input:output such as 1:6"
        ) from exc

    if ratio <= 0:
        raise ValueError("ratio must be positive")
    return ratio


def candidate_tooth_counts(
    ratio: Fraction,
    *,
    min_teeth: int = 12,
    max_teeth: int = 200,
) -> list[tuple[int, int]]:
    """Return feasible tooth pairs, ordered by transverse module ascending."""

    if min_teeth < 4 or max_teeth < min_teeth:
        raise ValueError("tooth-count bounds are invalid")

    input_base = ratio.numerator
    output_base = ratio.denominator
    lower = max(
        math.ceil(min_teeth / input_base),
        math.ceil(min_teeth / output_base),
    )
    upper = min(
        max_teeth // input_base,
        max_teeth // output_base,
    )
    if lower > upper:
        raise ValueError(
            f"ratio {ratio.numerator}:{ratio.denominator} cannot fit between "
            f"{min_teeth} and {max_teeth} teeth"
        )

    return [
        (multiplier * input_base, multiplier * output_base)
        for multiplier in range(upper, lower - 1, -1)
    ]


def _choose_tooth_counts(
    ratio: Fraction,
    target_input_teeth: int,
    *,
    min_teeth: int = 12,
    max_teeth: int = 200,
) -> tuple[int, int]:
    candidates = candidate_tooth_counts(
        ratio,
        min_teeth=min_teeth,
        max_teeth=max_teeth,
    )
    return min(
        candidates,
        key=lambda pair: (
            abs(pair[0] - target_input_teeth),
            sum(pair),
            pair[0],
        ),
    )


def make_spec(
    center_distance: float,
    ratio: Fraction,
    *,
    input_teeth: int | None = None,
    target_input_teeth: int = 20,
    gear_type: GearType = "herringbone",
    face_width: float = 10.0,
    helix_angle_deg: float | None = None,
    pressure_angle_deg: float = 20.0,
    input_bore_diameter: float = 5.0,
    output_bore_diameter: float = 8.0,
) -> GearPairSpec:
    """Validate dimensions and derive normal/transverse modules."""

    if gear_type not in ("herringbone", "spur"):
        raise ValueError("gear_type must be 'herringbone' or 'spur'")
    if helix_angle_deg is None:
        helix_angle_deg = 30.0 if gear_type == "herringbone" else 0.0
    if gear_type == "spur" and not math.isclose(
        helix_angle_deg, 0.0, rel_tol=0.0, abs_tol=1e-12
    ):
        raise ValueError("spur gears require a helix angle of 0 degrees")
    if gear_type == "spur":
        helix_angle_deg = 0.0

    numeric_values = (
        center_distance,
        face_width,
        helix_angle_deg,
        pressure_angle_deg,
        input_bore_diameter,
        output_bore_diameter,
    )
    if not all(math.isfinite(float(value)) for value in numeric_values):
        raise ValueError("all dimensions and angles must be finite")
    if center_distance <= 0:
        raise ValueError("center_distance must be positive")
    if face_width <= 0:
        raise ValueError("face_width must be positive")
    if gear_type == "herringbone" and not 0 < helix_angle_deg < 45:
        raise ValueError("herringbone helix_angle_deg must be between 0 and 45 degrees")
    if not 0 < pressure_angle_deg < 45:
        raise ValueError("pressure_angle_deg must be between 0 and 45 degrees")
    if input_bore_diameter < 0 or output_bore_diameter < 0:
        raise ValueError("bore diameters must be non-negative")

    if input_teeth is None:
        input_teeth, output_teeth = _choose_tooth_counts(
            ratio,
            target_input_teeth,
        )
    else:
        if input_teeth < 4:
            raise ValueError("input_teeth must be at least 4")
        if input_teeth % ratio.numerator != 0:
            raise ValueError(
                f"input_teeth {input_teeth} is incompatible with ratio "
                f"{ratio.numerator}:{ratio.denominator}"
            )
        output_teeth = (input_teeth // ratio.numerator) * ratio.denominator

    transverse_module = 2.0 * center_distance / (input_teeth + output_teeth)
    helix_angle_rad = math.radians(helix_angle_deg)
    normal_module = transverse_module * math.cos(helix_angle_rad)

    # Conservative standard full-depth root diameter check in the transverse
    # plane. It prevents a bore from removing the gear rim before OCC runs.
    input_root_diameter = transverse_module * (input_teeth - 2.4)
    output_root_diameter = transverse_module * (output_teeth - 2.4)
    if input_bore_diameter >= input_root_diameter:
        raise ValueError(
            f"input bore {input_bore_diameter:g} mm is too large for root "
            f"diameter {input_root_diameter:.3f} mm"
        )
    if output_bore_diameter >= output_root_diameter:
        raise ValueError(
            f"output bore {output_bore_diameter:g} mm is too large for root "
            f"diameter {output_root_diameter:.3f} mm"
        )

    return GearPairSpec(
        center_distance=center_distance,
        ratio=ratio,
        input_teeth=input_teeth,
        output_teeth=output_teeth,
        normal_module=normal_module,
        transverse_module=transverse_module,
        gear_type=gear_type,
        face_width=face_width,
        helix_angle_deg=helix_angle_deg,
        pressure_angle_deg=pressure_angle_deg,
        input_bore_diameter=input_bore_diameter,
        output_bore_diameter=output_bore_diameter,
    )


def make_candidate_specs(
    center_distance: float,
    ratio: Fraction,
    *,
    count: int = 5,
    all_candidates: bool = False,
    min_teeth: int = 12,
    max_teeth: int = 200,
    gear_type: GearType = "herringbone",
    face_width: float = 10.0,
    helix_angle_deg: float | None = None,
    pressure_angle_deg: float = 20.0,
    input_bore_diameter: float = 5.0,
    output_bore_diameter: float = 8.0,
) -> list[GearPairSpec]:
    """Create representative candidates from small to large module."""

    if count < 1:
        raise ValueError("count must be positive")
    pairs = candidate_tooth_counts(
        ratio,
        min_teeth=min_teeth,
        max_teeth=max_teeth,
    )
    if all_candidates or count >= len(pairs):
        selected_pairs = pairs
    elif count == 1:
        selected_pairs = [_choose_tooth_counts(ratio, target_input_teeth=20)]
    else:
        indices = [round(i * (len(pairs) - 1) / (count - 1)) for i in range(count)]
        selected_pairs = [pairs[index] for index in indices]

    return [
        make_spec(
            center_distance,
            ratio,
            input_teeth=input_teeth,
            gear_type=gear_type,
            face_width=face_width,
            helix_angle_deg=helix_angle_deg,
            pressure_angle_deg=pressure_angle_deg,
            input_bore_diameter=input_bore_diameter,
            output_bore_diameter=output_bore_diameter,
        )
        for input_teeth, _output_teeth in selected_pairs
    ]


def _add_bore(shape: Any, center_x: float, diameter: float, face_width: float) -> Any:
    if diameter == 0:
        return shape
    cutter = Pos(center_x, 0, 0) * Cylinder(
        radius=diameter / 2.0,
        height=face_width + 2.0,
        align=(Align.CENTER, Align.CENTER, Align.CENTER),
    )
    return shape - cutter


def _build_once(spec: GearPairSpec, undercut_enabled: bool) -> tuple[Any, Any, Any, float]:
    pressure = math.radians(spec.pressure_angle_deg)
    if spec.gear_type == "spur":
        input_gear = SpurGear(
            number_of_teeth=spec.input_teeth,
            module=spec.transverse_module,
            height=spec.face_width,
            center=[0.0, 0.0, 0.0],
            angle=0.0,
            pressure_angle=pressure,
            enable_undercut=undercut_enabled,
            z_anchor=0.5,
        )
        output_gear = SpurGear(
            number_of_teeth=spec.output_teeth,
            module=spec.transverse_module,
            height=spec.face_width,
            center=[spec.center_distance, 0.0, 0.0],
            angle=spec.output_phase_rad,
            pressure_angle=pressure,
            enable_undercut=undercut_enabled,
            z_anchor=0.5,
        )
    else:
        helix = math.radians(spec.helix_angle_deg)
        input_gear = HelicalGear(
            number_of_teeth=spec.input_teeth,
            module=spec.normal_module,
            height=spec.face_width,
            center=[0.0, 0.0, 0.0],
            angle=0.0,
            helix_angle=helix,
            herringbone=True,
            pressure_angle=pressure,
            enable_undercut=undercut_enabled,
            z_anchor=0.5,
        )
        output_gear = HelicalGear(
            number_of_teeth=spec.output_teeth,
            module=spec.normal_module,
            height=spec.face_width,
            center=[spec.center_distance, 0.0, 0.0],
            angle=spec.output_phase_rad,
            helix_angle=-helix,
            herringbone=True,
            pressure_angle=pressure,
            enable_undercut=undercut_enabled,
            z_anchor=0.5,
        )

    input_shape = _add_bore(
        input_gear.build_part(),
        0.0,
        spec.input_bore_diameter,
        spec.face_width,
    )
    output_shape = _add_bore(
        output_gear.build_part(),
        spec.center_distance,
        spec.output_bore_diameter,
        spec.face_width,
    )
    pair_shape = Compound([input_shape, output_shape])
    intersection = input_shape & output_shape
    interference_volume = float(intersection.volume)

    actual_pitch_distance = input_gear.pitch_radius + output_gear.pitch_radius
    if not math.isclose(
        actual_pitch_distance,
        spec.center_distance,
        rel_tol=0.0,
        abs_tol=1e-7,
    ):
        raise RuntimeError(
            "pitch-distance invariant failed: "
            f"expected {spec.center_distance:.9f}, "
            f"got {actual_pitch_distance:.9f}"
        )
    if not input_shape.is_valid or not output_shape.is_valid or not pair_shape.is_valid:
        raise RuntimeError("OCC reported an invalid gear solid")
    if interference_volume > 0.01:
        raise RuntimeError(
            f"gear teeth interfere by {interference_volume:.6f} mm^3; "
            "check module, phase, or center distance"
        )
    return input_shape, output_shape, pair_shape, interference_volume


def build_pair(spec: GearPairSpec) -> tuple[Any, Any, Any, bool, float]:
    """Build a valid pair, trying undercut fallback only when necessary."""

    last_error: Exception | None = None
    for undercut_enabled in (True, False):
        try:
            input_shape, output_shape, pair_shape, interference_volume = _build_once(
                spec,
                undercut_enabled,
            )
            return (
                input_shape,
                output_shape,
                pair_shape,
                undercut_enabled,
                interference_volume,
            )
        except Exception as exc:
            last_error = exc
    raise RuntimeError(f"unable to build valid gear pair: {last_error}") from last_error


def generate_pair(spec: GearPairSpec, output_dir: Path) -> GeneratedGearPair:
    """Generate individual and paired STEP files plus a JSON sidecar."""

    output_dir.mkdir(parents=True, exist_ok=True)
    input_step = output_dir / "input_gear.step"
    output_step = output_dir / "output_gear.step"
    pair_name = f"{spec.gear_type}_gear_pair"
    pair_step = output_dir / f"{pair_name}.step"
    metadata_json = output_dir / f"{pair_name}.json"

    (
        input_shape,
        output_shape,
        pair_shape,
        undercut_enabled,
        interference_volume,
    ) = build_pair(spec)
    export_step(input_shape, str(input_step))
    export_step(output_shape, str(output_step))
    export_step(pair_shape, str(pair_step))

    metadata = {
        "generator": "herringbone-gear-generator",
        "version": "0.3.0",
        "geometry_kernel": "build123d/OCC",
        "gear_generator": "py_gearworks",
        "units": "mm",
        "external_pair": True,
        "gear_type": spec.gear_type,
        "undercut_enabled": undercut_enabled,
        "interference_volume_mm3": interference_volume,
        "spec": spec.metadata(),
        "files": {
            "input": input_step.name,
            "output": output_step.name,
            "pair": pair_step.name,
        },
    }
    metadata_json.write_text(
        json.dumps(metadata, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    return GeneratedGearPair(
        spec=spec,
        input_shape=input_shape,
        output_shape=output_shape,
        pair_shape=pair_shape,
        input_step=input_step,
        output_step=output_step,
        pair_step=pair_step,
        metadata_json=metadata_json,
        undercut_enabled=undercut_enabled,
        interference_volume=interference_volume,
    )
