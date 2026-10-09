"""Rollback receipt gates."""

from __future__ import annotations

import hashlib
import json
import subprocess
from datetime import datetime
from pathlib import Path
from unittest.mock import patch

import pytest
from gimbal_release_support import make_success_receipt, seal_receipt
from tools.release import gimbal_release as release, release_git, release_helpers, release_pins, release_rollback


def test_rollback_requires_explicit_receipt_and_refuses_unsupported_restore(migration_release, tmp_path: Path):
    _root, _git, _manifest = migration_release
    missing = tmp_path / "no-receipt.json"
    with pytest.raises(release_helpers.ReleaseError, match="Cannot safely open release receipt"):
        release_rollback.rollback_release(missing)

    receipt = make_success_receipt(_manifest)
    receipt["rollback_supported"] = False
    seal_receipt(receipt)
    path = tmp_path / "receipt.json"
    path.write_text(json.dumps(receipt), encoding="utf-8")
    with pytest.raises(release_helpers.ReleaseError, match="Rollback is not supported"):
        release_rollback.rollback_release(path)


def test_rollback_dispatches_exact_fixed_target_free_argv_and_reseals_receipt(migration_release, tmp_path: Path):
    root, _git, manifest = migration_release
    path = tmp_path / "receipt.json"
    original = make_success_receipt(manifest)
    path.write_text(json.dumps(original), encoding="utf-8")
    success_line = (
        f"TFT_MIGRATION_ROLLED_BACK release_id={original['release_id']} "
        "old_renderer=active runtime_panel=unchanged reboot_performed=no\n"
    ).encode()
    completed = subprocess.CompletedProcess([], 0, stdout=success_line, stderr=b"")

    with patch.object(release_git.subprocess, "run", return_value=completed) as run:
        result = release_rollback.rollback_release(path, root=root)

    assert run.call_args.args[0] == [
        "bash",
        str(root / release_pins.MIGRATION_DEPLOYER),
        "--rollback",
        original["release_id"],
    ]
    assert run.call_args.kwargs["cwd"] == root
    assert release_pins.LYRA_TARGET not in run.call_args.args[0]
    saved = json.loads(path.read_text(encoding="utf-8"))
    assert saved["status"] == "rolled_back"
    assert saved["rollback"]["output_sha256"] == hashlib.sha256(success_line).hexdigest()
    datetime.fromisoformat(saved["rollback"]["rolled_back_at_utc"].replace("Z", "+00:00"))
    assert saved["receipt_sha256"] == release_helpers._record_digest(saved, "receipt_sha256")
    assert result["receipt"] == saved
    assert result["deployer_stdout"] == success_line.decode()
    assert not list(tmp_path.glob(f".{path.name}.*"))


def test_rollback_cli_does_not_accept_arbitrary_target():
    with pytest.raises(SystemExit):
        release.build_parser().parse_args(
            ["rollback", "--receipt", "/tmp/receipt.json", "--target", "attacker@example.invalid"]
        )


@pytest.mark.parametrize(
    ("returncode", "output_kind", "stderr", "error"),
    [
        (1, "failure", b"remote error\n", "deployer failed"),
        (0, "wrong-id", b"", "ambiguous"),
        (0, "extra-line", b"", "ambiguous"),
        (0, "missing-newline", b"", "ambiguous"),
    ],
)
def test_rollback_failure_or_ambiguous_output_never_changes_receipt(
    migration_release,
    tmp_path: Path,
    returncode: int,
    output_kind: str,
    stderr: bytes,
    error: str,
):
    _root, _git, manifest = migration_release
    receipt = make_success_receipt(manifest)
    success_line = (
        f"TFT_MIGRATION_ROLLED_BACK release_id={receipt['release_id']} "
        "old_renderer=active runtime_panel=unchanged reboot_performed=no\n"
    ).encode()
    stdout = {
        "failure": b"rollback failed\n",
        "wrong-id": success_line.replace(receipt["release_id"].encode(), b"f" * 64),
        "extra-line": success_line + b"extra\n",
        "missing-newline": success_line[:-1],
    }[output_kind]
    path = tmp_path / "receipt.json"
    path.write_text(json.dumps(receipt), encoding="utf-8")
    before = path.read_bytes()
    completed = subprocess.CompletedProcess([], returncode, stdout=stdout, stderr=stderr)

    with patch.object(release_git.subprocess, "run", return_value=completed):
        with pytest.raises(release_helpers.ReleaseError, match=error):
            release_rollback.rollback_release(path, root=tmp_path)

    assert path.read_bytes() == before


@pytest.mark.parametrize(
    ("mutation", "error"),
    [
        (lambda receipt: receipt.__setitem__("release_id", "f" * 64), "integrity check failed"),
        (lambda receipt: (receipt.__setitem__("status", "failed"), seal_receipt(receipt)), "successful, verified"),
        (lambda receipt: (receipt.__setitem__("rollback_supported", False), seal_receipt(receipt)), "not supported"),
        (
            lambda receipt: (receipt.__setitem__("component_ids", ["legacy-tft-migration", "gimbal-api"]), seal_receipt(receipt)),
            "only for component_ids",
        ),
        (lambda receipt: (receipt.pop("backup"), seal_receipt(receipt)), "supported receipt schema"),
    ],
)
def test_rollback_refuses_tampered_unverified_or_unsupported_receipts(
    migration_release, tmp_path: Path, mutation, error: str
):
    _root, _git, manifest = migration_release
    receipt = make_success_receipt(manifest)
    mutation(receipt)
    path = tmp_path / "receipt.json"
    path.write_text(json.dumps(receipt), encoding="utf-8")

    with patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match=error):
            release_rollback.rollback_release(path, root=tmp_path)
    run.assert_not_called()


def test_rollback_refuses_symlink_receipt_without_touching_target(migration_release, tmp_path: Path):
    _root, _git, manifest = migration_release
    target = tmp_path / "valid-receipt.json"
    target.write_text(json.dumps(make_success_receipt(manifest)), encoding="utf-8")
    link = tmp_path / "receipt.json"
    link.symlink_to(target)
    before = target.read_bytes()

    with patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match="safely open"):
            release_rollback.rollback_release(link, root=tmp_path)
    run.assert_not_called()
    assert target.read_bytes() == before


def test_rollback_does_not_overwrite_receipt_replaced_during_deployer(migration_release, tmp_path: Path):
    _root, _git, manifest = migration_release
    path = tmp_path / "receipt.json"
    original = make_success_receipt(manifest)
    path.write_text(json.dumps(original), encoding="utf-8")
    replacement = tmp_path / "replacement.json"
    replacement.write_text('{"owned_by":"concurrent_writer"}\n', encoding="utf-8")
    expected_output = (
        f"TFT_MIGRATION_ROLLED_BACK release_id={original['release_id']} "
        "old_renderer=active runtime_panel=unchanged reboot_performed=no\n"
    ).encode()
    completed = subprocess.CompletedProcess([], 0, stdout=expected_output, stderr=b"")

    def replace_receipt(*_args, **_kwargs):
        replacement.replace(path)
        return completed

    with patch.object(release_git.subprocess, "run", side_effect=replace_receipt):
        with pytest.raises(release_helpers.ReleaseError, match="replaced during rollback"):
            release_rollback.rollback_release(path, root=tmp_path)

    assert path.read_text(encoding="utf-8") == '{"owned_by":"concurrent_writer"}\n'
    assert not replacement.exists()
