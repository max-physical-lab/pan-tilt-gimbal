import json

import pytest

from herringbone_gear_generator.fasteners import (
    generate_heatset_insert,
    generate_nut,
    generate_screw,
    normalize_metric_size,
    resolve_heatset_catalog,
)


def test_metric_shorthand_uses_iso_coarse_pitch() -> None:
    assert normalize_metric_size("M2") == "M2-0.4"
    assert normalize_metric_size("M3x0.5") == "M3-0.5"


def test_heatset_selection_is_an_exact_manufacturer_catalog_match() -> None:
    entry = resolve_heatset_catalog(
        thread_size="M2",
        outer_diameter=3.2,
        height=4.0,
        manufacturer="AE-SamZhihui",
    )
    assert entry.catalog_key == "M2-0.4-H4-D3.2"
    assert entry.outer_diameter == pytest.approx(3.2)
    assert entry.height == pytest.approx(4.0)

    with pytest.raises(ValueError, match="custom body geometry is intentionally not generated"):
        resolve_heatset_catalog(
            thread_size="M2",
            outer_diameter=3.21,
            height=4.0,
            manufacturer="AE-SamZhihui",
        )


def test_catalog_fasteners_export_valid_step(tmp_path) -> None:
    heatset = generate_heatset_insert(
        output=tmp_path / "M2_heatset.step",
        size="M2",
        outer_diameter=3.2,
        height=4.0,
        manufacturer="AE-SamZhihui",
    )
    screw = generate_screw(
        output=tmp_path / "M2_socket.step",
        head="socket",
        size="M2",
        length=8.0,
    )
    nut = generate_nut(
        output=tmp_path / "M4_hex.step",
        kind="hex",
        size="M4",
    )

    for generated in (heatset, screw, nut):
        assert generated.step_path.is_file()
        assert generated.metadata_json.is_file()
        assert generated.metadata["shape_check"]["valid"] is True
        assert generated.metadata["shape_check"]["solid_count"] > 0
        assert json.loads(generated.metadata_json.read_text(encoding="utf-8"))["shape_check"][
            "valid"
        ] is True

    assert heatset.metadata["catalog"]["catalog_key"] == "M2-0.4-H4-D3.2"
    assert screw.metadata["standard"] == "iso4762"
    assert nut.metadata["standard"] == "iso4032"
    assert nut.metadata["kind"] == "metric_nut"
