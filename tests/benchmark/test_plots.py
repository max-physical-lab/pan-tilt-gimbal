from __future__ import annotations

import warnings

import pytest

pytest.importorskip("matplotlib")

from benchmark.plots import STYLE, plot_all  # noqa: E402


def test_both_graphs_are_written_as_png(tmp_path, sim_record, sim_analysis) -> None:
    written = plot_all(sim_record, sim_analysis, tmp_path / "run")
    assert [p.name for p in written] == ["run-trajectory.png", "run-encoder-interval.png"]
    for path in written:
        assert path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n" and path.stat().st_size > 20_000


def test_graphs_use_computer_modern_without_a_single_missing_glyph(tmp_path, sim_record, sim_analysis) -> None:
    import matplotlib
    from matplotlib import font_manager

    assert STYLE["font.serif"] == ["cmr10"] and STYLE["mathtext.fontset"] == "cm"
    assert font_manager.findfont("cmr10", fallback_to_default=False).endswith("cmr10.ttf")
    before = dict(matplotlib.rcParams)
    with warnings.catch_warnings():
        warnings.simplefilter("error")  # a missing glyph is only a warning in matplotlib; here it is a failure
        plot_all(sim_record, sim_analysis, tmp_path / "run")
    assert dict(matplotlib.rcParams) == before  # drawing never changes the global style
