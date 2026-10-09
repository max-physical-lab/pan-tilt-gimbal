from __future__ import annotations

import hashlib
import importlib.util
import json
from pathlib import Path
import sys


IDENTITY_PATH = Path(__file__).parents[1] / "src" / "gimbalctl" / "service" / "release_identity.py"
SPEC = importlib.util.spec_from_file_location("gimbal_release_identity_test", IDENTITY_PATH)
assert SPEC is not None and SPEC.loader is not None
identity_module = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = identity_module
SPEC.loader.exec_module(identity_module)


def test_runtime_identity_checks_each_pinned_artifact(monkeypatch, tmp_path) -> None:
    entrypoint = tmp_path / "service.py"
    dependency = tmp_path / "dependency.py"
    entrypoint.write_text("print('release')\n", encoding="utf-8")
    dependency.write_text("VALUE = 1\n", encoding="utf-8")
    release_id = "a" * 64
    artifacts = {
        str(entrypoint): hashlib.sha256(entrypoint.read_bytes()).hexdigest(),
        str(dependency): hashlib.sha256(dependency.read_bytes()).hexdigest(),
    }
    manifest = tmp_path / "runtime-artifacts.json"
    manifest.write_text(
        json.dumps(
            {
                "schema": identity_module.ARTIFACTS_SCHEMA,
                "release_id": release_id,
                "component": "test-service",
                "artifacts": artifacts,
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("GIMBAL_RELEASE_ID", release_id)
    monkeypatch.setenv("GIMBAL_RELEASE_ARTIFACTS_FILE", str(manifest))

    identity = identity_module.runtime_release_identity(entrypoint, component="test-service")

    assert identity["release_id"] == release_id
    assert identity["component"] == "test-service"
    assert identity["artifact_sha256"] == artifacts[str(entrypoint)]
    assert identity["artifacts"] == artifacts
    assert identity["process_started_at"].endswith("Z")
    assert len(identity["process_instance_id"]) == 32
    assert identity["process_instance_id"] == identity_module.runtime_release_identity(
        entrypoint, component="test-service"
    )["process_instance_id"]

    dependency.write_text("VALUE = 2\n", encoding="utf-8")
    try:
        identity_module.runtime_release_identity(entrypoint, component="test-service")
    except RuntimeError as error:
        assert "hash mismatch" in str(error)
    else:
        raise AssertionError("runtime started with an artifact that differs from its release pin")


def test_runtime_identity_rejects_component_or_release_mismatch(monkeypatch, tmp_path) -> None:
    entrypoint = tmp_path / "service.py"
    entrypoint.write_text("print('release')\n", encoding="utf-8")
    digest = hashlib.sha256(entrypoint.read_bytes()).hexdigest()
    manifest = tmp_path / "runtime-artifacts.json"
    manifest.write_text(
        json.dumps(
            {
                "schema": identity_module.ARTIFACTS_SCHEMA,
                "release_id": "expected-release",
                "component": "expected-component",
                "artifacts": {str(entrypoint): digest},
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("GIMBAL_RELEASE_ID", "wrong-release")
    monkeypatch.setenv("GIMBAL_RELEASE_ARTIFACTS_FILE", str(manifest))

    try:
        identity_module.runtime_release_identity(entrypoint, component="expected-component")
    except RuntimeError as error:
        assert "release id mismatch" in str(error)
    else:
        raise AssertionError("runtime identity accepted another release's manifest")


def test_runtime_identity_hashes_exact_loaded_files_and_derives_a_stable_release_id(monkeypatch, tmp_path) -> None:
    monkeypatch.delenv("GIMBAL_RELEASE_ID", raising=False)
    monkeypatch.delenv("GIMBAL_RELEASE_ARTIFACTS_FILE", raising=False)
    entrypoint = tmp_path / "service.py"
    asset = tmp_path / "page.html"
    entrypoint.write_bytes(b"service-v1")
    asset.write_bytes(b"page-on-disk")
    loaded_page = b"page-loaded-by-process"

    identity = identity_module.runtime_release_identity(
        entrypoint,
        component="local-panel",
        loaded_artifacts={asset: loaded_page},
    )
    again = identity_module.runtime_release_identity(
        entrypoint,
        component="local-panel",
        loaded_artifacts={asset: loaded_page},
    )

    assert identity["release_id"] == again["release_id"]
    assert identity["artifacts"][str(asset.resolve())] == hashlib.sha256(loaded_page).hexdigest()
    assert identity["artifacts"][str(entrypoint.resolve())] == hashlib.sha256(entrypoint.read_bytes()).hexdigest()
    assert identity["process_id"] > 0
    assert identity["release_id"] is not None
