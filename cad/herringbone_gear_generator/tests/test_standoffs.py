import pytest
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.STEPControl import STEPControl_Reader

from herringbone_gear_generator.standoffs import (
    _thread_form,
    generate_standoff,
    list_standoff_catalog,
    resolve_standoff_catalog,
    standoff_spec_custom,
    standoff_spec_from_catalog,
)


def test_catalog_contains_documented_common_metric_sizes() -> None:
    entries = list_standoff_catalog()
    assert [entry.thread_size for entry in entries] == ["M2-0.4", "M2.5-0.45", "M3-0.5", "M4-0.7"]
    assert entries[0].part == "R20-3000802"
    assert entries[-1].body_flats == pytest.approx(7.0)


def test_catalog_resolution_preserves_official_dimensions() -> None:
    entry = resolve_standoff_catalog(thread_size="M3")
    assert entry.part == "R30-3001002"
    assert entry.body_length == pytest.approx(10.0)
    assert entry.body_flats == pytest.approx(5.0)
    assert entry.male_length == pytest.approx(6.0)
    assert entry.female_thread_min_depth == pytest.approx(6.0)
    assert entry.overall_length == pytest.approx(16.0)
    assert entry.to_dict()["dimension_status"] == "manufacturer_catalog_entry"


def test_unknown_size_is_rejected_in_catalog_mode() -> None:
    with pytest.raises(ValueError, match="no documented standoff catalog entry"):
        resolve_standoff_catalog(thread_size="M1.6")


def _imported_step_z_size(path) -> float:
    reader = STEPControl_Reader()
    assert "RetDone" in str(reader.ReadFile(str(path)))
    assert reader.TransferRoots() > 0
    box = Bnd_Box()
    BRepBndLib.Add_s(reader.OneShape(), box)
    limits = box.Get()
    return float(limits[5] - limits[2])


@pytest.mark.parametrize("thread_size", ("M2", "M2.5", "M3", "M4"))
def test_catalog_standoff_exports_valid_threaded_step(tmp_path, thread_size) -> None:
    entry = resolve_standoff_catalog(thread_size=thread_size)
    spec = standoff_spec_from_catalog(entry)
    threaded = generate_standoff(
        output=tmp_path / f"{thread_size}_standoff_threaded.step", spec=spec, simple=False
    )

    assert threaded.step_path.is_file()
    assert threaded.metadata_json.is_file()
    assert threaded.metadata["shape_check"]["valid"] is True
    assert threaded.metadata["shape_check"]["solid_count"] == 1
    assert threaded.metadata["standoff"]["body_flats_mm"] == pytest.approx(entry.body_flats)
    assert _imported_step_z_size(threaded.step_path) <= spec.overall_length + 1e-5
    assert threaded.metadata["detail_mode"] == "threaded"
    assert threaded.metadata["female_depth_semantics"] == "modeled_at_catalog_minimum"


def test_catalog_standoff_exports_valid_simple_step(tmp_path) -> None:
    entry = resolve_standoff_catalog(thread_size="M3")
    spec = standoff_spec_from_catalog(entry)
    simple = generate_standoff(output=tmp_path / "M3_standoff_simple.step", spec=spec, simple=True)

    assert simple.step_path.is_file()
    assert simple.metadata["shape_check"]["valid"] is True
    assert simple.metadata["shape_check"]["solid_count"] == 1
    assert simple.metadata["detail_mode"] == "simple"
    assert _imported_step_z_size(simple.step_path) == pytest.approx(spec.overall_length, abs=1e-5)


def test_custom_mini_standoff_is_marked_custom() -> None:
    spec = standoff_spec_custom(
        thread_size="M1.6",
        body_length=6.0,
        body_flats=3.0,
        male_length=4.0,
        female_depth=3.0,
    )
    assert spec.dimension_status == "user_custom"


def test_custom_standoff_rejects_missing_female_thread_and_thin_body() -> None:
    with pytest.raises(ValueError, match="female_depth must be a positive"):
        standoff_spec_custom(
            thread_size="M3",
            body_length=8.0,
            body_flats=5.0,
            male_length=5.0,
            female_depth=0.0,
        )
    with pytest.raises(ValueError, match="body_flats is too small"):
        standoff_spec_custom(
            thread_size="M3",
            body_length=8.0,
            body_flats=3.4,
            male_length=5.0,
            female_depth=4.0,
        )


def test_custom_pitch_is_not_labeled_as_coarse() -> None:
    assert _thread_form("M3-0.35") == "ISO metric user-specified pitch"
