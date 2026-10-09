"""Plan dirtiness, manifest revalidation, preflight, apply and verify gates."""

from __future__ import annotations

import ast
import hashlib
import json
import subprocess
from datetime import datetime, timedelta, timezone
from pathlib import Path
from unittest.mock import Mock, patch

import pytest
from gimbal_release_support import (
    COMMIT,
    FakeGit,
    VALID_TFT_SOURCE,
    make_camera_stream_git,
    make_migration_git,
    make_preflight,
)
from release_namespace import patch_release, set_release
from tools.release import (
    release_adapters,
    release_apply,
    release_components,
    release_firmware,
    release_git,
    release_helpers,
    release_manifest,
    release_paths,
    release_pins,
    release_preflight,
    release_remote,
    release_verify,
)


OTHER_COMMIT = "b" * 40
OTHER_HEAD = "c" * 40


def test_firmware_builder_reads_static_ast_and_rejects_changed_encoder():
    assert release_firmware.firmware_bytes_from_source(VALID_TFT_SOURCE) == b"MG\x01\x01\x01\xaa"
    changed = VALID_TFT_SOURCE.replace(b"encoded.append(FIRMWARE_VERSION)", b"encoded.append(0)")
    with pytest.raises(release_helpers.ReleaseError, match="encoder changed"):
        release_firmware.firmware_bytes_from_source(changed)


def test_git_repository_uses_mocked_shell_free_git_calls(tmp_path: Path):
    runner = Mock(return_value=subprocess.CompletedProcess(["git"], 0, stdout=(COMMIT + "\n").encode(), stderr=b""))
    git = release_git.GitRepository(tmp_path, runner=runner)

    assert git.resolve_commit("HEAD") == COMMIT
    runner.assert_called_once()
    args = runner.call_args.args[0]
    assert args[:2] == ["git", "rev-parse"]
    assert "shell" not in runner.call_args.kwargs


def test_non_head_plan_requires_explicit_read_only_override(tmp_path: Path):
    root = tmp_path / release_components.REPOSITORY_NAME
    files = {"docs/release-note.md": ("100644", b"note\n")}
    git = FakeGit(files, [("A", "docs/release-note.md")], commit=OTHER_COMMIT, head=OTHER_HEAD)

    with pytest.raises(release_helpers.ReleaseError, match="not HEAD"):
        release_manifest.build_manifest(root, "base", "candidate", git=git)
    plan = release_manifest.build_manifest(root, "base", "candidate", allow_non_head=True, git=git)
    assert plan["non_head_override"] is True
    assert plan["components"][0]["id"] == "documentation"


def test_plan_rejects_dirty_candidate_path_but_ignores_unrelated_dirty_files(tmp_path: Path):
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    files = {"docs/release-note.md": ("100644", b"note\n")}
    changed = [("A", "docs/release-note.md")]
    dirty_candidate = FakeGit(files, changed, dirty={"docs/release-note.md"})
    with pytest.raises(release_helpers.ReleaseError, match="Dirty candidate"):
        release_manifest.build_manifest(root, "base", git=dirty_candidate)

    unrelated_dirty = FakeGit(files, changed, dirty={"src/gimbalctl/can/bus.py"})
    plan = release_manifest.build_manifest(root, "base", git=unrelated_dirty)
    assert plan["changed_files"][0]["path"] == "docs/release-note.md"


def test_plan_refuses_dirty_migration_artifact_closure(migration_release, monkeypatch: pytest.MonkeyPatch):
    root, _git, _manifest = migration_release
    dirty_git, _ = make_migration_git(dirty={"tools/gimbal_tft_display.py"})
    set_release(monkeypatch, "APPROVED_MIGRATION_DEPLOYER_SHA256",
        hashlib.sha256(dirty_git.files[release_pins.MIGRATION_DEPLOYER][1]).hexdigest(),
    )
    with pytest.raises(release_helpers.ReleaseError, match="Dirty candidate"):
        release_manifest.build_manifest(root, "base", git=dirty_git)


def test_plan_refuses_dirty_artifact_even_when_not_in_candidate_diff(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, deployer_bytes = make_migration_git(dirty={release_paths.MIGRATION_ARTIFACTS[0]})
    git.changes = [("M", release_pins.MIGRATION_DEPLOYER)]
    set_release(monkeypatch, "APPROVED_MIGRATION_DEPLOYER_SHA256",
        hashlib.sha256(deployer_bytes).hexdigest(),
    )
    with pytest.raises(release_helpers.ReleaseError, match="migration artifact"):
        release_manifest.build_manifest(root, "base", git=git)


def test_manifest_revalidation_detects_candidate_hash_change(migration_release):
    root, git, manifest = migration_release
    path = release_paths.MIGRATION_ARTIFACTS[-1]
    mode, content = git.files[path]
    git.files[path] = (mode, content + b"changed")
    with pytest.raises(release_helpers.ReleaseError, match="no longer match Git"):
        release_manifest.revalidate_manifest(root, manifest, check_dirty=False, git=git)


def test_camera_historical_engine_manifest_is_read_only_verifiable(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, _wrapper = make_camera_stream_git()
    historical_engine = b"historical, reviewed camera verifier engine\n"
    git.files[release_pins.CAMERA_STREAM_ENGINE] = ("100644", historical_engine)
    historical_hash = hashlib.sha256(historical_engine).hexdigest()
    current_hash = release_pins.APPROVED_CAMERA_STREAM_ENGINE_SHA256
    set_release(monkeypatch, "APPROVED_CAMERA_STREAM_ENGINE_SHA256", historical_hash)
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    assert manifest["components"][0]["apply_supported"] is True

    set_release(monkeypatch, "APPROVED_CAMERA_STREAM_ENGINE_SHA256", current_hash)
    with pytest.raises(release_helpers.ReleaseError, match="no longer match Git"):
        release_manifest.revalidate_manifest(root, manifest, check_dirty=False, git=git)

    release_manifest.revalidate_manifest(root, manifest, check_dirty=False, git=git, for_verify=True)


def test_saved_manifest_digest_detects_tampering(migration_release, tmp_path: Path):
    _root, _git, manifest = migration_release
    altered = dict(manifest)
    altered["commit"] = OTHER_COMMIT
    path = tmp_path / "release.json"
    path.write_text(json.dumps(altered), encoding="utf-8")
    with pytest.raises(release_helpers.ReleaseError, match="SHA-256 mismatch"):
        release_manifest.load_manifest(path)


def test_preflight_requires_all_checks_matching_manifest_and_fresh_timestamp(migration_release, tmp_path: Path):
    _root, _git, manifest = migration_release
    preflight = make_preflight(manifest)
    path = tmp_path / "preflight.json"
    path.write_text(json.dumps(preflight), encoding="utf-8")
    assert release_preflight._load_preflight(path, manifest)["passed"] is True

    conflicted_checks = dict(preflight["checks"], migration_lock_clear=False)
    conflicted = make_preflight(manifest, checks=conflicted_checks)
    path.write_text(json.dumps(conflicted), encoding="utf-8")
    with pytest.raises(release_helpers.ReleaseError, match="passing check"):
        release_preflight._load_preflight(path, manifest)

    stale = make_preflight(manifest, created=datetime.now(timezone.utc) - timedelta(minutes=6))
    path.write_text(json.dumps(stale), encoding="utf-8")
    with pytest.raises(release_helpers.ReleaseError, match="stale"):
        release_preflight._load_preflight(path, manifest)


def test_apply_missing_preflight_never_invokes_deployer(migration_release, tmp_path: Path):
    root, git, manifest = migration_release
    missing_preflight = tmp_path / "missing-preflight.json"
    receipt = tmp_path / "release-receipt.json"
    with patch_release("GitRepository", return_value=git), patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match="Cannot read preflight"):
            release_apply.apply_release(root, manifest, missing_preflight, receipt)
    run.assert_not_called()


def test_apply_invokes_only_the_pinned_migration_deployer_when_mocked(migration_release, tmp_path: Path):
    root, git, manifest = migration_release
    preflight_path = tmp_path / "preflight.json"
    preflight_path.write_text(json.dumps(make_preflight(manifest)), encoding="utf-8")
    receipt_path = tmp_path / "receipt.json"
    component = manifest["components"][0]
    release_id = release_adapters._release_id(component, manifest["commit"])
    output = (
        f"TFT_MIGRATION_RUNTIME_OK release_id={release_id} driver=panel-mipi-dbi-spi render_count=3\n"
        f"PERSISTENCE_PENDING reboot_required=yes reboot_performed=no "
        f"backup=/var/backups/pan-tilt-gimbal-tft-migrations/20260928T000000Z-{release_id[:12]}\n"
        "UNTOUCHED api_pid=10 imu_pid=11 fan_pid=12 experiment_state=active GPIO17=unchanged\n"
    ).encode()
    completed = subprocess.CompletedProcess([], 0, stdout=output, stderr=b"")
    with (
        patch_release("GitRepository", return_value=git),
        patch.object(release_git.subprocess, "run", return_value=completed) as run,
    ):
        result = release_apply.apply_release(root, manifest, preflight_path, receipt_path)

    assert run.call_args.args[0] == ["bash", str(root / release_pins.MIGRATION_DEPLOYER), release_pins.LYRA_TARGET]
    assert result["receipt"]["status"] == "success"
    assert result["receipt"]["rollback_supported"] is True
    assert result["receipt"]["safety_receipts"]["gpio17_unchanged"] is True
    assert result["receipt"]["boot_persistence_verified"] is False
    assert json.loads(receipt_path.read_text(encoding="utf-8"))["release_id"] == release_id


def test_apply_unsupported_component_never_invokes_deployer(tmp_path: Path):
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    files = {"tools/gimbal_control_api_facade.py": ("100644", b"source\n")}
    git = FakeGit(files, [("M", "tools/gimbal_control_api_facade.py")])
    manifest = release_manifest.build_manifest(root, "base", git=git)
    with patch_release("GitRepository", return_value=git), patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match="unsupported for release apply"):
            release_apply.apply_release(root, manifest, tmp_path / "unused", tmp_path / "receipt")
    run.assert_not_called()


def test_verify_reports_process_identity_only_and_preserves_unknown(migration_release):
    root, git, manifest = migration_release
    expected_release = release_adapters._release_id(manifest["components"][0], manifest["commit"])
    checks = {"migration_receipt_matches_release": False, "rollback_backup_present": False}
    remote_result = {
        "passed": False,
        "checks": checks,
        "services": {},
        "running_release_identity": "unknown",
        "running_release_identity_source": None,
        "process_id": "unknown",
        "status_release_id_cross_check": "unknown",
    }
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_remote", return_value=remote_result) as remote,
    ):
        result = release_verify.verify_release(root, manifest)
    assert result["components"][0]["running_release_identity"] == "unknown"
    assert result["components"][0]["running_release_identity_source"] is None
    assert result["components"][0]["expected_release_identity"] == expected_release
    assert result["components"][0]["source_commit"] == manifest["commit"]
    assert result["components"][0]["checks"] == checks
    assert remote.call_args.args[1] == "verify"
    remote_source = release_remote._remote_script().decode()
    assert 'Path("/proc", pid, "environ").read_bytes()' in remote_source
    assert 'command(["sudo", "-n", "cat", str(RECEIPT)])' in remote_source
    assert "_migration_backup_status(" in remote_source
    assert '\"rollback_backup_checks\": backup_status.get(\"checks\", {})' in remote_source
    assert "os.lstat(path)" in remote_source
    assert "O_NOFOLLOW" in remote_source
    assert "while chunk := os.read(descriptor, 1024 * 1024)" in remote_source
    assert "hashlib.file_digest" not in remote_source
    assert "sha256sum" not in remote_source
    remote_python = remote_source.split("<<'PY'\n", 1)[1].rsplit("\nPY\n", 1)[0]
    parsed_remote = ast.parse(remote_python)
    inspector_assignment = next(
        node
        for node in parsed_remote.body
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "BACKUP_PATH_INSPECTOR" for target in node.targets)
    )
    assert isinstance(inspector_assignment.value, ast.Constant)
    assert isinstance(inspector_assignment.value.value, str)
    compile(inspector_assignment.value.value, "<remote-backup-inspector>", "exec")
