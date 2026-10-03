from __future__ import annotations

import copy
import hashlib
from pathlib import Path
import subprocess

from tools import gimbal_release as release
from tools import gimbal_runtime_status as runtime_status


def test_tailnet_panel_status_inventory_matches_release_artifacts() -> None:
    assert runtime_status.COMPONENTS["tailnet-panel"]["artifacts"] == release.TAILNET_PANEL_ARTIFACTS
    assert "web/gimbal_stop_requests.mjs" in runtime_status.COMPONENTS["tailnet-panel"]["artifacts"]


def test_control_runtime_status_inventory_matches_release_artifacts() -> None:
    artifacts = runtime_status.COMPONENTS["gimbal-control-runtime"]["artifacts"]

    assert "src/gimbalctl/position_coordinates.py" in artifacts
    assert "src/gimbalctl/coordinated_path_planning.py" in artifacts
    assert "src/gimbalctl/axis_position_state.py" in artifacts
    assert "src/gimbalctl/motion_axis_profiles.py" in artifacts
    assert "src/gimbalctl/position_feedback.py" in artifacts
    assert "src/gimbalctl/position_controller.py" in artifacts
    assert "src/gimbalctl/motion_snapshot.py" in artifacts
    assert "tools/gimbal_camera_host.py" in artifacts
    assert artifacts == release.CONTROL_RUNTIME_ARTIFACTS


def _git(root: Path, *args: str) -> str:
    result = subprocess.run(
        ["git", "-C", str(root), *args],
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    return result.stdout.strip()


def _commit(root: Path, filename: str, content: str, message: str) -> str:
    (root / filename).write_text(content, encoding="utf-8")
    _git(root, "add", filename)
    _git(root, "commit", "-m", message)
    return _git(root, "rev-parse", "HEAD")


def test_commit_distance_reports_ancestor_divergence_and_unrelated_histories(tmp_path: Path) -> None:
    root = tmp_path / "repo"
    root.mkdir()
    _git(root, "init", "-q")
    _git(root, "config", "user.name", "Runtime status tests")
    _git(root, "config", "user.email", "runtime-status@example.invalid")
    first = _commit(root, "base.txt", "one\n", "base")
    _git(root, "branch", "-M", "main")
    second = _commit(root, "main.txt", "two\n", "main child")
    _git(root, "checkout", "-q", "-b", "side", first)
    side = _commit(root, "side.txt", "side\n", "side child")
    git = release.GitRepository(root)

    assert git.commit_distance(first, second) == {
        "relation": "behind", "running_only": 0, "target_only": 1,
    }
    assert git.commit_distance(second, first) == {
        "relation": "ahead", "running_only": 1, "target_only": 0,
    }
    assert git.commit_distance(second, side) == {
        "relation": "diverged", "running_only": 1, "target_only": 1,
    }

    _git(root, "checkout", "-q", "--orphan", "unrelated")
    _git(root, "rm", "-q", "-rf", ".")
    unrelated = _commit(root, "unrelated.txt", "other root\n", "unrelated root")
    assert git.commit_distance(second, unrelated) == {
        "relation": "unrelated", "running_only": 2, "target_only": 1,
    }


def test_runtime_status_requires_process_release_and_loaded_hashes_to_agree(
    tmp_path: Path, monkeypatch
) -> None:
    configs = copy.deepcopy(runtime_status.COMPONENTS)
    panel = configs["tailnet-panel"]
    base = tmp_path / "panel"
    releases = base / "releases"
    release_id = "a" * 64
    release_root = releases / release_id
    release_root.mkdir(parents=True)
    hashes = {}
    for relative in panel["artifacts"]:
        path = release_root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(("fixture:" + relative).encode())
        hashes[relative] = hashlib.sha256(path.read_bytes()).hexdigest()
    panel["current"] = str(base / "current")
    panel["artifact_root"] = str(releases)
    panel["record_root"] = str(tmp_path / "records")
    Path(panel["current"]).symlink_to(release_root)
    record = {
        "release_id": release_id,
        "source_commit": "b" * 40,
        "adapter_version": "2",
        "artifact_hashes": hashes,
    }
    record["record_sha256"] = hashlib.sha256(runtime_status._canonical(record)).hexdigest()
    loaded = {
        str(release_root / relative): digest
        for relative, digest in hashes.items()
        if relative != "deploy/pan-tilt-gimbal-panel.service"
    }

    monkeypatch.setattr(runtime_status, "COMPONENTS", configs)
    monkeypatch.setattr(runtime_status, "_unit", lambda _unit: {
        "LoadState": "loaded", "ActiveState": "active", "SubState": "running",
        "MainPID": "123", "UnitFileState": "enabled", "ExecStart": "panel", "ActiveEnterTimestamp": "now",
    })
    monkeypatch.setattr(runtime_status, "_process", lambda _pid: {
        "pid": 123, "started_at": "now", "exe": "/usr/bin/python3", "cmdline": [],
        "release_id": release_id, "artifact_manifest": None,
    })
    monkeypatch.setattr(runtime_status, "_read_manifest", lambda *_args: (None, "not used"))
    monkeypatch.setattr(runtime_status, "_read_deployment_record", lambda *_args: (record, None))
    monkeypatch.setattr(runtime_status, "_http_json", lambda _url: {
        "status": "ok",
        "release": {"component": "tailnet-panel", "release_id": release_id, "artifacts": loaded},
    })
    monkeypatch.setattr(runtime_status, "_health", lambda *_args: {"healthy": True, "status": "ok"})

    status = runtime_status._component_status("tailnet-panel")
    assert status["source_commit"] == "b" * 40
    assert status["source_proof"] == "sealed-release-record"
    assert status["consistent"] is True
    assert all(status["consistency"].values())

    monkeypatch.setattr(runtime_status, "_process", lambda _pid: {
        "pid": 123, "started_at": "now", "exe": "/usr/bin/python3", "cmdline": [],
        "release_id": "c" * 64, "artifact_manifest": None,
    })
    mismatched = runtime_status._component_status("tailnet-panel")
    assert mismatched["consistent"] is False
    assert mismatched["consistency"]["active_release_matches_process"] is False


def test_release_artifact_order_reads_pinned_component_tuple() -> None:
    source = b'''
TAILNET_PANEL_RUNTIME_ARTIFACTS = ("src/gimbalctl/__init__.py", "tools/panel.py")
TAILNET_PANEL_UNIT = "deploy/panel.service"
TAILNET_PANEL_ARTIFACTS = (*TAILNET_PANEL_RUNTIME_ARTIFACTS, TAILNET_PANEL_UNIT)
'''
    assert release._artifact_order_from_source(source, "tailnet-panel") == (
        "src/gimbalctl/__init__.py", "tools/panel.py", "deploy/panel.service",
    )


def test_legacy_release_backtrace_requires_release_id_and_full_hashes(monkeypatch) -> None:
    first = "a" * 40
    second = "b" * 40
    artifacts = ("src/gimbalctl/__init__.py", "tools/panel.py")
    hashes = {path: hashlib.sha256(path.encode()).hexdigest() for path in artifacts}

    class Git:
        def __init__(self, commits):
            self.available = commits

        def commits(self):
            return self.available

        def blob_sha256(self, commit, path):
            return hashes[path] if commit in {first, second} else None

    monkeypatch.setattr(release, "_artifact_order_candidates", lambda *_args: [artifacts])
    component = {
        "component": "tailnet-panel",
        "release_id": release._status_release_id(first, artifacts, hashes),
        "artifact_hashes": hashes,
    }

    resolved = release._verified_status_commit(Git([first, second]), component)
    assert resolved == (first, "unique-release-id-and-artifact-match", None)

    # Both commits have identical file bytes, but the release ID binds the
    # source commit, so hash equality alone cannot claim the other version.
    missing_source = release._verified_status_commit(Git([second]), component)
    assert missing_source[0] is None
    assert missing_source[1] == "unknown"
    assert "no local Git commit" in (missing_source[2] or "")


def test_old_manifest_verify_uses_its_pinned_git_snapshot_not_current_path_map(
    tmp_path: Path, monkeypatch
) -> None:
    root = tmp_path / release.REPOSITORY_NAME
    files = {"docs/old-release.md": ("100644", b"historical\n")}
    git = type("FakeGitForPinnedVerify", (), {
        "resolve_commit": lambda _self, value: "a" * 40 if value == "base" else "b" * 40,
        "head": lambda _self: "b" * 40,
        "dirty_paths": lambda _self: set(),
        "changed_paths": lambda _self, _base, _commit: [("A", "docs/old-release.md")],
        "file_at": lambda _self, _commit, path: files.get(path),
    })()
    manifest = release.build_manifest(root, "base", git=git, created_at_utc="2026-10-03T00:00:00Z")
    monkeypatch.setattr(release, "GitRepository", lambda _root: git)
    monkeypatch.setattr(release, "component_for_path", lambda _path: (_ for _ in ()).throw(release.ReleaseError("new path map")))

    release.revalidate_manifest(root, manifest, check_dirty=False, for_verify=True, git=git)
