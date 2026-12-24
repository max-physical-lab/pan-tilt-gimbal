"""A record names the code that flew it: the client's commit and the runtime's release."""

from __future__ import annotations

import json
import subprocess

import pytest

import gimbal_benchmark as cli
from benchmark import identity
from benchmark.port import BenchmarkError
from benchmark.runner import run_benchmark
from benchmark.sim import SimGimbal


def _git(folder, *args: str) -> str:
    done = subprocess.run(
        ["git", "-C", str(folder), "-c", "user.name=t", "-c", "user.email=t@t", *args], check=True, capture_output=True, text=True,
    )
    return done.stdout.strip()


def test_the_client_is_named_by_its_commit_and_whether_the_checkout_was_edited(tmp_path) -> None:
    _git(tmp_path, "init", "-q")
    (tmp_path / "a.py").write_text("1")
    _git(tmp_path, "add", "a.py")
    _git(tmp_path, "commit", "-qm", "one")
    head = _git(tmp_path, "rev-parse", "HEAD")
    assert identity.client(tmp_path) | {"python": "", "host": ""} == {"python": "", "host": "", "commit": head, "dirty": False}
    (tmp_path / "new.py").write_text("2")
    assert identity.client(tmp_path)["dirty"] is True


def test_a_client_outside_a_checkout_says_that_its_commit_is_unknown(tmp_path) -> None:
    named = identity.client(tmp_path / "missing")
    assert named["commit"] is None and named["dirty"] is None and named["python"]


def test_a_run_and_a_soak_record_the_client_and_the_runtime_and_print_them(tmp_path, capsys) -> None:
    assert cli.main(["run", "--t-ref", "5", "--points", "3", "--simulate", "--out", str(tmp_path / "run")]) == 0
    assert cli.main(["soak", "--seconds", "5", "--simulate", "--out", str(tmp_path / "soak")]) == 0
    records = [json.loads(p.read_text()) for p in tmp_path.glob("*/*.json") if ".analysis" not in p.name and ".soak" not in p.name]
    assert len(records) == 2
    for record in records:
        assert set(record["software"]) == {"python", "host", "commit", "dirty", "runtime"}
        assert record["software"]["runtime"] == {"control_core": {"release_id": "simulated"}, "facade": {"release_id": "simulated"}}
    assert capsys.readouterr().out.count("runtime core simulated, facade simulated") == 2


def test_a_runtime_that_cannot_name_its_release_stops_the_run_before_anything_moves(tmp_path) -> None:
    port = SimGimbal()

    def refuse():
        raise BenchmarkError("no release")

    port.release_identity = refuse
    with pytest.raises(BenchmarkError, match="no release"):
        run_benchmark(port, tmp_path / "x.json", t_ref_s=5.0, points=3)
    record = json.loads((tmp_path / "x.json").read_text())
    assert record["outcome"] == "aborted" and record["path_response"] is None and record["software"]["runtime"] is None


def test_a_record_from_before_the_versions_were_kept_prints_them_as_unknown() -> None:
    assert identity.describe({"python": "3.13.5", "host": "h"}) == "client commit unknown; runtime core unknown, facade unknown"
    assert identity.describe(None) == "client commit unknown; runtime core unknown, facade unknown"
    named = {"commit": "a" * 40, "dirty": True, "runtime": {"control_core": {"release_id": "b" * 64}, "facade": {"release_id": "r7"}}}
    assert identity.describe(named) == f"client commit {'a' * 12} (edited); runtime core {'b' * 12}, facade r7"
