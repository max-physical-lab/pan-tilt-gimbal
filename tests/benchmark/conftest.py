from __future__ import annotations

import pytest

from benchmark.analysis import analyze, load
from benchmark.runner import run_benchmark
from benchmark.sim import SimGimbal


@pytest.fixture(scope="session")
def sim_record_path(tmp_path_factory):
    out = tmp_path_factory.mktemp("sim-record") / "run.json"
    run_benchmark(SimGimbal(drive_lag_s=0.03), out, t_ref_s=3.0, points=5, seed=2)
    return out


@pytest.fixture(scope="session")
def sim_record(sim_record_path):
    return load(sim_record_path)


@pytest.fixture(scope="session")
def sim_analysis(sim_record):
    return analyze(sim_record)
