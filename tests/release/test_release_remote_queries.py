"""TFT rollback support, migration backup inspection and read-only remote queries."""

from __future__ import annotations

import ast
import hashlib
import subprocess
from pathlib import Path
from unittest.mock import patch

import pytest
from tools.release import release_git, release_helpers, release_pins, release_remote


def test_tft_rollback_support_requires_every_real_backup_snapshot():
    release_id = "a" * 64
    backup_root = "/fixture/backups"
    backup = f"{backup_root}/20260928T010203Z-{release_id[:12]}"
    receipt = {
        "boot_config_before_sha256": "1" * 64,
        "cmdline_before_sha256": "2" * 64,
        "boot_config_runtime_sha256": "3" * 64,
        "cmdline_runtime_sha256": "4" * 64,
        "framebuffer_console_binding_before": "1",
        "framebuffer_console_backup_sha256": "5" * 64,
        "framebuffer_console_path": "/sys/class/vtconsole/vtcon1",
        "framebuffer_console_binding_after": "0",
    }
    files = {
        "config.txt": "1" * 64,
        "cmdline.txt": "2" * 64,
        "rollback-gimbal-config.txt": "3" * 64,
        "rollback-gimbal-cmdline.txt": "4" * 64,
        "p900-tft-display": "b2a80f23fc1aa97d7ab1a772fbf87bffe4813aab84a2b34b0b4e7cb1d1bf3a6a",
        "p900-tft-backlight-on": "e4f6d43851c2be9982b401c8d92f3856de72dde165ff693da79dad535c1c63b1",
        "p900-tft-display.service": "05933c82c2c075b01d39040e5a69b3bbf8bbcfc676b8e6e7d29ebb6fcbd2cb7d",
        "p900-tft-backlight.service": "e9d421a5aa4d89bf623dea4d25df1f453ed3eb22dabc35979accf1c734219a4b",
        "p900-st7789.bin": "faf4ba533f3ca481ee95e20e7074a0724399d662948191cc1815f044fb0b5255",
        "p900-st7789.txt": "4489e646e7d6d4df9fb0d57176d052c2bb1513d1356f2063e2d5bd7f52ae7052",
        "framebuffer-console.txt": "5" * 64,
    }

    def inspect(path: Path, include_hash: bool):
        if str(path) == backup:
            return {"kind": "directory"}
        digest = files.get(path.name)
        if digest is None or not include_hash:
            return {"kind": "missing"}
        return {"kind": "file", "nlink": 1, "sha256": digest}

    verified = release_remote._migration_backup_status(
        backup, receipt, release_id, inspect, backup_root=backup_root
    )
    assert verified["passed"] is True
    assert len(verified["checks"]) == 12
    assert verified["backup_dir"] == backup

    legacy_receipt = {
        key: value for key, value in receipt.items() if not key.startswith("framebuffer_console_")
    }
    legacy_files = {name: digest for name, digest in files.items() if name != "framebuffer-console.txt"}

    def inspect_legacy(path: Path, include_hash: bool):
        if str(path) == backup:
            return {"kind": "directory"}
        digest = legacy_files.get(path.name)
        if digest is None or not include_hash:
            return {"kind": "missing"}
        return {"kind": "file", "nlink": 1, "sha256": digest}

    legacy_verified = release_remote._migration_backup_status(
        backup, legacy_receipt, release_id, inspect_legacy, backup_root=backup_root
    )
    assert legacy_verified["passed"] is True
    assert len(legacy_verified["checks"]) == 11
    assert "framebuffer-console.txt" not in legacy_verified["checks"]

    partial_receipt = {**legacy_receipt, "framebuffer_console_binding_after": "0"}
    partial = release_remote._migration_backup_status(
        backup, partial_receipt, release_id, inspect_legacy, backup_root=backup_root
    )
    assert partial["passed"] is False
    assert partial["checks"]["framebuffer_console_receipt_schema"] is False

    del files["p900-st7789.bin"]
    missing_snapshot = release_remote._migration_backup_status(
        backup, receipt, release_id, inspect, backup_root=backup_root
    )
    assert missing_snapshot["passed"] is False
    assert missing_snapshot["checks"]["p900-st7789.bin"] is False
    assert missing_snapshot["backup_dir"] is None

    files["p900-st7789.bin"] = "f" * 64
    corrupt_snapshot = release_remote._migration_backup_status(
        backup, receipt, release_id, inspect, backup_root=backup_root
    )
    assert corrupt_snapshot["passed"] is False
    assert corrupt_snapshot["checks"]["p900-st7789.bin"] is False


def test_tft_rollback_backup_rejects_symlinked_directory_and_unscoped_path(tmp_path):
    release_id = "b" * 64
    root = "/fixture/backups"
    backup = f"{root}/20260928T010203Z-{release_id[:12]}"
    receipt = {}

    symlink = release_remote._migration_backup_status(
        backup,
        receipt,
        release_id,
        lambda _path, _include_hash: {"kind": "other"},
        backup_root=root,
    )
    assert symlink["passed"] is False
    assert symlink["checks"]["backup_directory"] is False

    real_directory = tmp_path / "real-backup"
    real_directory.mkdir()
    symlinked_backup = tmp_path / f"20260928T010203Z-{release_id[:12]}"
    symlinked_backup.symlink_to(real_directory, target_is_directory=True)
    actual_symlink = release_remote._migration_backup_status(
        str(symlinked_backup),
        receipt,
        release_id,
        release_remote._inspect_migration_backup_path,
        backup_root=str(tmp_path),
    )
    assert actual_symlink["passed"] is False
    assert actual_symlink["checks"]["backup_directory"] is False

    calls: list[Path] = []

    def should_not_inspect(path: Path, _include_hash: bool):
        calls.append(path)
        return {"kind": "directory"}

    unscoped = release_remote._migration_backup_status(
        f"{root}/../outside",
        receipt,
        release_id,
        should_not_inspect,
        backup_root=root,
    )
    assert unscoped["passed"] is False
    assert calls == []


def test_migration_backup_inspector_hashes_regular_file_and_rejects_links(tmp_path):
    source = tmp_path / "snapshot"
    source.write_bytes(b"original boot config\n")
    symlink = tmp_path / "snapshot-link"
    symlink.symlink_to(source)
    hardlink = tmp_path / "snapshot-hardlink"
    hardlink.hardlink_to(source)

    inspected = release_remote._inspect_migration_backup_path(source, True)
    assert inspected == {
        "kind": "file",
        "nlink": 2,
    }
    assert "sha256" not in inspected
    assert release_remote._inspect_migration_backup_path(symlink, True) == {"kind": "other"}
    assert release_remote._inspect_migration_backup_path(hardlink, True) == {
        "kind": "file",
        "nlink": 2,
    }

    release_id = "b" * 64
    backup_root = str(tmp_path)
    backup = f"{backup_root}/20260928T010203Z-{release_id[:12]}"
    backup_path = Path(backup)
    backup_path.mkdir()
    linked_snapshot = backup_path / "config.txt"
    linked_snapshot.write_bytes(b"boot config\n")
    (backup_path / "config-hardlink.txt").hardlink_to(linked_snapshot)
    def inspect_backup(path: Path, include_hash: bool):
        if path == backup_path:
            return {"kind": "directory"}
        return release_remote._inspect_migration_backup_path(path, include_hash)

    full_snapshot = release_remote._migration_backup_status(
        backup,
        {
            "boot_config_before_sha256": hashlib.sha256(b"boot config\n").hexdigest(),
            "cmdline_before_sha256": "2" * 64,
            "boot_config_runtime_sha256": "3" * 64,
            "cmdline_runtime_sha256": "4" * 64,
            "framebuffer_console_binding_before": "1",
            "framebuffer_console_backup_sha256": "5" * 64,
            "framebuffer_console_path": "/sys/class/vtconsole/vtcon1",
            "framebuffer_console_binding_after": "0",
        },
        release_id,
        inspect_backup,
        backup_root=backup_root,
    )
    assert full_snapshot["passed"] is False
    assert full_snapshot["checks"]["config.txt"] is False

    hardlink.unlink()
    inspected = release_remote._inspect_migration_backup_path(source, True)
    assert inspected["kind"] == "file"
    assert inspected["nlink"] == 1
    assert inspected["sha256"] == hashlib.sha256(source.read_bytes()).hexdigest()
    assert release_remote._inspect_migration_backup_path(tmp_path / "missing", True) == {"kind": "missing"}


def test_remote_query_rejects_unknown_units_before_ssh():
    with patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match="unknown or unsafe systemd unit"):
            release_remote._run_remote(release_pins.LYRA_TARGET, "snapshot", "", ["reboot.service"])
    run.assert_not_called()


def test_remote_query_rejects_invalid_release_identity_before_ssh():
    with patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match="invalid release identity"):
            release_remote._run_remote(release_pins.LYRA_TARGET, "verify", "not-a-sha256")
    run.assert_not_called()


def test_remote_query_uses_mocked_read_only_ssh():
    completed = subprocess.CompletedProcess([], 0, stdout=b'{"passed":true}', stderr=b"")
    with patch.object(release_git.subprocess, "run", return_value=completed) as run:
        result = release_remote._run_remote(
            release_pins.LYRA_TARGET,
            "snapshot",
            "",
            ["pan-tilt-gimbal-api.service"],
        )
    assert result == {"passed": True}
    command = run.call_args.args[0]
    assert command[0] == "ssh"
    assert release_pins.LYRA_TARGET in command
    assert "snapshot" in command
    assert b"systemctl" in run.call_args.kwargs["input"]


def test_embedded_remote_python_is_syntactically_valid_and_reads_pid_environment():
    script = release_remote._remote_script().decode("utf-8")
    remote_python = script.split("<<'PY'\n", maxsplit=1)[1].split("\nPY\n", maxsplit=1)[0]
    ast.parse(remote_python)
    assert 'Path("/proc", pid, "environ").read_bytes()' in remote_python
    assert 'Path("/sys/bus/spi/devices/spi0.0/uevent")' in remote_python
    assert '"boot_persistence_verified"' in remote_python
    assert '"legacy_runtime_panel_and_driver_present"' in remote_python
    assert '"rollback_backup_present"' in remote_python
    assert '\"backup_dir\": backup_dir if backup_dir_exists else None' in remote_python
    assert 'value(["dtoverlay", "-l"])' not in remote_python
    assert "sha256sum" not in remote_python
