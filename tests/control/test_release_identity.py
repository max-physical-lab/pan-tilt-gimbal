from __future__ import annotations

import importlib.util
import os
from pathlib import Path
import shutil

SOURCE = Path(__file__).parents[2] / "src" / "gimbalctl" / "service" / "release_identity.py"


def _load(tree: Path):
    path = tree / "src" / "gimbalctl" / "service" / "release_identity.py"
    path.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy(SOURCE, path)
    spec = importlib.util.spec_from_file_location("release_identity_under_test", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_a_release_names_its_commit_and_a_checkout_does_not(tmp_path) -> None:
    (tmp_path / "release").mkdir()
    (tmp_path / "release" / "COMMIT").write_text("a" * 40 + "\n")
    identity = _load(tmp_path / "release").runtime_release_identity()
    assert identity["commit"] == "a" * 40 and identity["process_id"] == os.getpid() and identity["process_started_at"].endswith("Z")
    assert _load(tmp_path / "checkout").runtime_release_identity()["commit"] == "dev"


def test_every_process_start_has_its_own_instance_id(tmp_path) -> None:
    first, second = _load(tmp_path), _load(tmp_path)
    assert first.runtime_release_identity()["process_instance_id"] == first.PROCESS_INSTANCE_ID != second.PROCESS_INSTANCE_ID
