from __future__ import annotations

import json
import math

import pytest

from benchmark.analysis import analyze, format_summary, load
from benchmark.curves import CURVES, WAYPOINTS, curve_points
from benchmark.points import MAX_POINTS
from benchmark.port import BenchmarkError
from benchmark.runner import CURVE_SCHEMA, run_benchmark
from benchmark.sim import SimGimbal
from benchmark.sphere import PAN_WINDOW_DEG, TILT_WINDOW_DEG, Origin


@pytest.mark.parametrize("name", CURVES)
def test_every_curve_is_a_valid_path_for_the_runtime_planner(name: str) -> None:
    points = curve_points(name)
    assert 2 <= len(points) <= MAX_POINTS and WAYPOINTS <= MAX_POINTS
    here = (0.0, 0.0)  # the planner refuses a waypoint equal to the previous position, the captured pose included
    for point in points:
        assert PAN_WINDOW_DEG[0] <= point.pan_deg < PAN_WINDOW_DEG[1] and TILT_WINDOW_DEG[0] <= point.tilt_deg <= TILT_WINDOW_DEG[1]
        assert math.hypot(point.pan_deg - here[0], point.tilt_deg - here[1]) > 1e-6
        here = (point.pan_deg, point.tilt_deg)


def test_the_figure_eight_is_a_closed_loop_through_the_start_pose() -> None:
    points = curve_points("figure8")
    assert (points[-1].pan_deg, points[-1].tilt_deg) == (0.0, 0.0) and (points[0].pan_deg, points[0].tilt_deg) != (0.0, 0.0)


def test_only_the_wander_depends_on_the_seed() -> None:
    assert curve_points("wander", 3) == curve_points("wander", 3) != curve_points("wander", 4)
    assert curve_points("spiral", 3) == curve_points("spiral", 4) and curve_points("figure8", 3) == curve_points("figure8", 4)


def test_a_curve_that_crosses_the_pan_window_seam_is_refused_not_unwound() -> None:
    with pytest.raises(BenchmarkError, match="seam"):
        curve_points("spiral", origin=Origin(azimuth_deg=90.0))  # the seam (phi 270) now lies inside the curve


def test_an_unknown_curve_is_named() -> None:
    with pytest.raises(BenchmarkError, match="unknown curve"):
        curve_points("loop")


def test_a_simulated_curve_run_is_recorded_and_analysed_without_hops(tmp_path) -> None:
    out = tmp_path / "curve.json"
    run_benchmark(SimGimbal(), out, t_ref_s=2.0, curve="figure8")
    record = json.loads(out.read_text())
    assert record["schema"] == CURVE_SCHEMA and record["outcome"] == "completed"
    assert record["inputs"] == {"t_ref_s": 2.0, "points": len(record["points"]), "curve": "figure8"}
    analysis = analyze(load(out))
    run = analysis.summary["run"]
    assert run["valid"] and run["curve"] == "figure8" and analysis.summary["hops"] is None
    assert "curve figure8" in format_summary(analysis.summary)


@pytest.mark.parametrize("kwargs", [{}, {"points": 3, "curve": "spiral"}])
def test_exactly_one_stimulus_is_required(tmp_path, kwargs) -> None:
    with pytest.raises(BenchmarkError, match="exactly one"):
        run_benchmark(SimGimbal(), tmp_path / "x.json", t_ref_s=2.0, **kwargs)
