from __future__ import annotations

import hashlib
import io
import os
from pathlib import Path, PurePosixPath
import subprocess
import tarfile

import pytest

from tools.release import deploy_camera_stream as deploy


ROOT = Path(__file__).parents[2]
UNIT_BYTES = (ROOT / deploy.UNIT_ARTIFACT).read_bytes()
CONFIG_BYTES = (ROOT / deploy.CONFIG_ARTIFACT).read_bytes()
SUPERVISOR_BYTES = (ROOT / deploy.SUPERVISOR_ARTIFACT).read_bytes()
HASHES = {
    deploy.UNIT_ARTIFACT: hashlib.sha256(UNIT_BYTES).hexdigest(),
    deploy.CONFIG_ARTIFACT: hashlib.sha256(CONFIG_BYTES).hexdigest(),
    deploy.SUPERVISOR_ARTIFACT: hashlib.sha256(SUPERVISOR_BYTES).hexdigest(),
}


def _make_archive(path: Path, files: dict[str, bytes]) -> None:
    with tarfile.open(path, "w") as archive:
        parents = {parent.as_posix() for name in files for parent in PurePosixPath(name).parents}
        for parent in sorted(parents - {"."}):
            directory = tarfile.TarInfo(parent + "/")
            directory.type = tarfile.DIRTYPE
            archive.addfile(directory)
        for name, content in files.items():
            info = tarfile.TarInfo(name)
            info.size = len(content)
            archive.addfile(info, io.BytesIO(content))


def test_camera_config_only_binds_webrtc_to_the_allowlisted_tailnet_address() -> None:
    assert deploy._candidate_config_valid(CONFIG_BYTES)
    assert not deploy._candidate_config_valid(CONFIG_BYTES.replace(b"100.99.30.38:8889", b"0.0.0.0:8889"))
    assert not deploy._candidate_config_valid(CONFIG_BYTES + b"\nrecord: true\n")
    assert not deploy._candidate_config_valid(CONFIG_BYTES + b"\napi: true\n")
    assert not deploy._candidate_config_valid(CONFIG_BYTES + b"\nwebrtcAddress: 192.168.1.8:8889\n")


def test_camera_unit_uses_service_account_and_does_not_start_at_boot_by_release_action() -> None:
    assert deploy._candidate_unit_valid(UNIT_BYTES)
    assert b"User=mediamtx" in UNIT_BYTES
    assert b"Group=video" in UNIT_BYTES
    assert b"WantedBy=multi-user.target" in UNIT_BYTES
    assert not deploy._candidate_unit_valid(UNIT_BYTES + b"\nExecStart=/usr/bin/sh -c unsafe\n")


def test_preflight_rejects_an_unmanaged_systemd_unit_with_the_same_name() -> None:
    assert deploy._unit_source_is_managed_or_absent({"load": "not-found", "fragment": ""})
    assert deploy._unit_source_is_managed_or_absent(
        {"load": "loaded", "fragment": str(deploy.UNIT_PATH)}
    )
    assert not deploy._unit_source_is_managed_or_absent(
        {"load": "loaded", "fragment": f"/usr/lib/systemd/system/{deploy.UNIT}"}
    )
    assert not deploy._unit_state_restorable(
        {"load": "loaded", "active": "failed", "pid": "0", "enabled": "disabled", "fragment": str(deploy.UNIT_PATH)}
    )


def test_dropin_validation_covers_runtime_vendor_prefix_and_type_wide_paths(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    roots = [tmp_path / "etc/systemd/system", tmp_path / "run/systemd/system", tmp_path / "usr/lib/systemd/system"]
    monkeypatch.setattr(deploy, "_systemd_unit_search_paths", lambda: roots)
    monkeypatch.setattr(
        deploy,
        "_camera_unit_status",
        lambda: {"load": "not-found", "active": "inactive", "pid": "0", "enabled": "not-found"},
    )
    names = deploy._unit_dropin_directory_names()
    assert f"{deploy.UNIT}.d" in names
    assert "pan-tilt-gimbal-.service.d" in names
    assert "service.d" in names
    for root, name in zip(roots, (f"{deploy.UNIT}.d", "pan-tilt-gimbal-.service.d", "service.d")):
        dropin = root / name
        dropin.mkdir(parents=True)
        (dropin / "override.conf").write_text("[Service]\nExecStartPre=/bin/true\n", encoding="utf-8")
        assert not deploy._unit_dropins_absent()
        (dropin / "override.conf").unlink()
        dropin.rmdir()


def test_runtime_parent_creation_overrides_a_restrictive_umask(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    parent = tmp_path / "camera-config"
    destination = parent / "mediamtx-camera.yml"
    monkeypatch.setattr(
        deploy,
        "_runtime_directory_safe",
        lambda path, *, may_create=False: (path == parent.parent) or (path == parent and (may_create or parent.exists())),
    )
    old_umask = os.umask(0o077)
    try:
        deploy._ensure_runtime_parent(destination)
    finally:
        os.umask(old_umask)
    assert parent.is_dir()
    assert parent.stat().st_mode & 0o777 == 0o755


def test_camera_service_stop_failure_is_not_ignored(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(
        deploy,
        "_camera_unit_status",
        lambda: {"load": "loaded", "active": "active", "pid": "42", "enabled": "disabled"},
    )

    def failed_stop(action: str, unit: str, *, required: bool = True) -> None:
        assert action == "stop"
        assert unit == deploy.UNIT
        assert required is True
        raise deploy.DeployError("stop failed")

    monkeypatch.setattr(deploy, "_systemctl", failed_stop)
    with pytest.raises(deploy.DeployError, match="stop failed"):
        deploy._stop_camera_service()


def test_ssh_rollback_rejects_shell_metacharacters_in_backup_path(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(deploy, "_run", lambda *_args, **_kwargs: pytest.fail("ssh must not run"))
    with pytest.raises(deploy.DeployError, match="release-scoped camera backup path"):
        deploy._ssh_rollback("a" * 64, "/var/backups/pan-tilt-gimbal-camera-stream/ok;id")


def test_rollback_does_not_report_success_when_restored_files_fail_readback(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    unit_path = tmp_path / "etc/systemd/system" / deploy.UNIT
    config_path = tmp_path / "etc/pan-tilt-gimbal/mediamtx-camera.yml"
    supervisor_path = tmp_path / "usr/local/libexec/pan-tilt-gimbal-camera-stream-supervisor.py"
    paths = (unit_path, config_path, supervisor_path)
    for path, mode in zip(paths, (0o644, 0o644, 0o755)):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b"active release")
        path.chmod(mode)
    monkeypatch.setattr(deploy, "UNIT_PATH", unit_path)
    monkeypatch.setattr(deploy, "CONFIG_PATH", config_path)
    monkeypatch.setattr(deploy, "CONFIG_DIR", config_path.parent)
    monkeypatch.setattr(deploy, "SUPERVISOR_PATH", supervisor_path)
    monkeypatch.setattr(deploy, "SUPERVISOR_DIR", supervisor_path.parent)
    monkeypatch.setattr(deploy, "RUNTIME_PATHS", paths)
    monkeypatch.setattr(deploy, "LOCK_PATH", tmp_path / "run/lock/camera.lock")
    expected_hashes = {path.as_posix(): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}
    current_service = {
        "load": "loaded",
        "active": "inactive",
        "pid": "0",
        "enabled": "disabled",
        "fragment": str(unit_path),
    }
    state = {
        "deployed_hashes": expected_hashes,
        "files": {path.as_posix(): {"present": False} for path in paths},
        "camera_service_before": {"load": "not-found", "active": "inactive", "pid": "0", "enabled": "not-found", "fragment": ""},
    }
    monkeypatch.setattr(deploy, "_load_backup", lambda *_args: state)
    monkeypatch.setattr(deploy, "_camera_unit_status", lambda: current_service)
    monkeypatch.setattr(deploy, "_unit_dropins_absent", lambda: True)
    monkeypatch.setattr(deploy, "_validated_restore_entries", lambda *_args: [])
    monkeypatch.setattr(deploy, "_stop_camera_service", lambda: None)
    monkeypatch.setattr(deploy, "_restore_files", lambda *_args: None)
    monkeypatch.setattr(deploy, "_restore_service_state", lambda *_args: None)
    monkeypatch.setattr(deploy, "_files_match_backup_state", lambda *_args: False)
    monkeypatch.setattr(deploy, "_runtime_directories_match_backup", lambda *_args: True)
    monkeypatch.setattr(deploy, "_camera_service_matches_backup", lambda *_args: True)
    monkeypatch.setattr(deploy, "_preserved_snapshot", lambda: {})
    monkeypatch.setattr(
        deploy,
        "_run",
        lambda args, **_kwargs: subprocess.CompletedProcess(args, 0, stdout=b"", stderr=b""),
    )

    with pytest.raises(deploy.DeployError, match="post-restore verification failed: restored_files_match_backup"):
        deploy._run_rollback("a" * 64, "/var/backups/pan-tilt-gimbal-camera-stream/20260928T010203Z-aaaaaaaaaaaa")


def _prepare_rollback_scenario(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    *,
    fail_first_daemon_reload: bool = True,
) -> tuple[tuple[Path, ...], tuple[bytes, ...], tuple[int, ...], object, dict[str, str], dict[str, int]]:
    unit_path = tmp_path / "etc/systemd/system" / deploy.UNIT
    config_path = tmp_path / "etc/pan-tilt-gimbal/mediamtx-camera.yml"
    supervisor_path = tmp_path / "usr/local/libexec/pan-tilt-gimbal-camera-stream-supervisor.py"
    paths = (unit_path, config_path, supervisor_path)
    active_contents = (b"active unit", b"active config", b"active supervisor")
    modes = (0o644, 0o644, 0o755)
    for path, content, mode in zip(paths, active_contents, modes):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)
        path.chmod(mode)

    monkeypatch.setattr(deploy, "UNIT_PATH", unit_path)
    monkeypatch.setattr(deploy, "CONFIG_PATH", config_path)
    monkeypatch.setattr(deploy, "CONFIG_DIR", config_path.parent)
    monkeypatch.setattr(deploy, "SUPERVISOR_PATH", supervisor_path)
    monkeypatch.setattr(deploy, "SUPERVISOR_DIR", supervisor_path.parent)
    monkeypatch.setattr(deploy, "RUNTIME_PATHS", paths)
    monkeypatch.setattr(deploy, "LOCK_PATH", tmp_path / "run/lock/camera.lock")
    monkeypatch.setattr(deploy, "_runtime_directory_safe", lambda *_args, **_kwargs: True)

    expected_hashes = {
        path.as_posix(): hashlib.sha256(content).hexdigest()
        for path, content in zip(paths, active_contents)
    }
    service_absent = {"load": "not-found", "active": "inactive", "pid": "0", "enabled": "not-found", "fragment": ""}
    service_installed = {
        "load": "loaded",
        "active": "inactive",
        "pid": "0",
        "enabled": "disabled",
        "fragment": str(unit_path),
    }
    state = {
        "deployed_hashes": expected_hashes,
        "files": {path.as_posix(): {"present": False} for path in paths},
        "camera_service_before": service_absent,
        "config_directory_existed": False,
        "supervisor_directory_existed": False,
    }
    monkeypatch.setattr(deploy, "_load_backup", lambda *_args: state)
    monkeypatch.setattr(deploy, "_unit_dropins_absent", lambda: True)
    monkeypatch.setattr(deploy, "_preserved_snapshot", lambda: {})

    def camera_status() -> dict[str, str]:
        return service_installed if unit_path.exists() else service_absent

    monkeypatch.setattr(deploy, "_camera_unit_status", camera_status)
    daemon_reload_calls = {"count": 0}

    def run(args: list[str], **_kwargs: object) -> subprocess.CompletedProcess[bytes]:
        if args[:2] == ["/usr/bin/systemctl", "daemon-reload"]:
            daemon_reload_calls["count"] += 1
            code = int(fail_first_daemon_reload and daemon_reload_calls["count"] == 1)
            return subprocess.CompletedProcess(args, code, stdout=b"", stderr=b"reload failed")
        return subprocess.CompletedProcess(args, 0, stdout=b"", stderr=b"")

    monkeypatch.setattr(deploy, "_run", run)
    return paths, active_contents, modes, camera_status, service_installed, daemon_reload_calls


def test_failed_rollback_restores_active_release_and_pre_rollback_service_state(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    paths, active_contents, modes, camera_status, service_installed, daemon_reload_calls = (
        _prepare_rollback_scenario(tmp_path, monkeypatch)
    )

    with pytest.raises(deploy.DeployError, match="active release and pre-rollback service state were restored"):
        deploy._run_rollback("a" * 64, "/var/backups/pan-tilt-gimbal-camera-stream/20260928T010203Z-aaaaaaaaaaaa")

    assert [path.read_bytes() for path in paths] == list(active_contents)
    assert [path.stat().st_mode & 0o777 for path in paths] == list(modes)
    assert camera_status() == service_installed
    assert daemon_reload_calls["count"] == 2


def test_partial_rollback_restore_recovers_active_release(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    paths, active_contents, modes, camera_status, service_installed, daemon_reload_calls = (
        _prepare_rollback_scenario(tmp_path, monkeypatch, fail_first_daemon_reload=False)
    )

    def partial_restore(*_args: object) -> None:
        paths[1].write_bytes(b"partially restored config")
        raise deploy.DeployError("restore interrupted")

    monkeypatch.setattr(deploy, "_restore_files", partial_restore)
    with pytest.raises(deploy.DeployError, match="active release and pre-rollback service state were restored"):
        deploy._run_rollback("a" * 64, "/var/backups/pan-tilt-gimbal-camera-stream/20260928T010203Z-aaaaaaaaaaaa")

    assert [path.read_bytes() for path in paths] == list(active_contents)
    assert [path.stat().st_mode & 0o777 for path in paths] == list(modes)
    assert camera_status() == service_installed
    assert daemon_reload_calls["count"] == 1


def test_failed_active_release_recovery_is_reported_as_incomplete(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    paths, _active_contents, _modes, _camera_status, _service_installed, _daemon_reload_calls = (
        _prepare_rollback_scenario(tmp_path, monkeypatch, fail_first_daemon_reload=False)
    )

    def partial_restore(*_args: object) -> None:
        paths[1].write_bytes(b"partially restored config")
        raise deploy.DeployError("restore interrupted")

    def failed_recovery_write(*_args: object, **_kwargs: object) -> None:
        raise deploy.DeployError("recovery write blocked")

    monkeypatch.setattr(deploy, "_restore_files", partial_restore)
    monkeypatch.setattr(deploy, "_atomic_install", failed_recovery_write)
    with pytest.raises(deploy.DeployError, match="recovery to the active release was incomplete.*recovery write blocked"):
        deploy._run_rollback("a" * 64, "/var/backups/pan-tilt-gimbal-camera-stream/20260928T010203Z-aaaaaaaaaaaa")


def test_restore_validates_all_backups_before_replacing_any_live_file(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    unit_path = tmp_path / "etc/systemd/system" / deploy.UNIT
    config_path = tmp_path / "etc/pan-tilt-gimbal/mediamtx-camera.yml"
    supervisor_path = tmp_path / "usr/local/libexec/pan-tilt-gimbal-camera-stream-supervisor.py"
    paths = (unit_path, config_path, supervisor_path)
    monkeypatch.setattr(deploy, "UNIT_PATH", unit_path)
    monkeypatch.setattr(deploy, "CONFIG_PATH", config_path)
    monkeypatch.setattr(deploy, "CONFIG_DIR", config_path.parent)
    monkeypatch.setattr(deploy, "SUPERVISOR_PATH", supervisor_path)
    monkeypatch.setattr(deploy, "SUPERVISOR_DIR", supervisor_path.parent)
    monkeypatch.setattr(deploy, "RUNTIME_PATHS", paths)
    backup_directory = tmp_path / "backup"
    files: dict[str, dict[str, object]] = {}

    for index, path in enumerate(paths):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b"deployed")
        original = f"previous-{index}".encode()
        backup_path = backup_directory / "files" / path.as_posix().lstrip("/")
        backup_path.parent.mkdir(parents=True, exist_ok=True)
        backup_path.write_bytes(b"corrupt" if index == len(paths) - 1 else original)
        backup_path.chmod(0o600)
        files[path.as_posix()] = {
            "present": True,
            "backup_path": str(backup_path),
            "sha256": hashlib.sha256(original).hexdigest(),
            "mode": 0o644,
            "uid": os.geteuid(),
            "gid": os.getegid(),
        }

    state = {
        "files": files,
        "config_directory_existed": True,
        "supervisor_directory_existed": True,
    }
    with pytest.raises(deploy.DeployError, match="camera backup file hash mismatch"):
        deploy._restore_files(backup_directory, state)

    assert [path.read_bytes() for path in paths] == [b"deployed"] * len(paths)


def test_preserved_service_verification_allows_later_pid_changes_but_checks_state() -> None:
    before = {
        "pan-tilt-gimbal-panel.service": {
            "load": "loaded",
            "active": "active",
            "enabled": "enabled",
            "fragment": "/etc/systemd/system/pan-tilt-gimbal-panel.service",
            "pid": "946",
        }
    }
    after_panel_release = {
        "pan-tilt-gimbal-panel.service": {
            **before["pan-tilt-gimbal-panel.service"],
            "pid": "14290",
        }
    }
    stopped_later = {
        "pan-tilt-gimbal-panel.service": {
            **after_panel_release["pan-tilt-gimbal-panel.service"],
            "active": "inactive",
        }
    }

    assert deploy._preserved_services_operational_state_matches(before, after_panel_release)
    assert not deploy._preserved_services_operational_state_matches(before, stopped_later)
    assert not deploy._preserved_services_operational_state_matches(
        {"pan-tilt-gimbal-panel.service": {"load": "loaded"}},
        {"pan-tilt-gimbal-panel.service": "invalid"},  # type: ignore[dict-item]
    )


def test_readiness_supervisor_binds_only_loopback_and_probes_tailnet_media() -> None:
    assert deploy._candidate_supervisor_valid(SUPERVISOR_BYTES)
    assert b'LoopbackReadinessServer(("127.0.0.1", READINESS_PORT)' in SUPERVISOR_BYTES
    assert b'HTTPConnection(TAILSCALE_IPV4, READINESS_PORT' in SUPERVISOR_BYTES
    assert not deploy._candidate_supervisor_valid(
        SUPERVISOR_BYTES.replace(b'("127.0.0.1", READINESS_PORT)', b'("0.0.0.0", READINESS_PORT)')
    )


def test_artifact_parser_requires_exact_paths_and_hashes() -> None:
    entries = [f"{path}={HASHES[path]}" for path in deploy.ARTIFACT_PATHS]
    assert deploy._parse_artifacts(entries) == HASHES
    with pytest.raises(deploy.DeployError, match="exact reviewed file set"):
        deploy._parse_artifacts(entries[:1])
    with pytest.raises(deploy.DeployError, match="unapproved"):
        deploy._parse_artifacts([*entries, "README.md=" + "0" * 64])


def test_verify_can_read_a_historical_candidate_but_deployment_still_requires_head(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    files = {
        deploy.UNIT_ARTIFACT: UNIT_BYTES,
        deploy.CONFIG_ARTIFACT: CONFIG_BYTES,
        deploy.SUPERVISOR_ARTIFACT: SUPERVISOR_BYTES,
    }
    hashes = {path: hashlib.sha256(content).hexdigest() for path, content in files.items()}
    monkeypatch.setattr(deploy, "_text", lambda *_args: "b" * 40)
    monkeypatch.setattr(deploy, "_git_blob", lambda _commit, path: files[path])

    with pytest.raises(deploy.DeployError, match="not the checked-out commit"):
        deploy._assert_candidate_source("a" * 40, hashes)
    assert deploy._assert_candidate_source("a" * 40, hashes, require_head=False) == (
        UNIT_BYTES,
        CONFIG_BYTES,
        SUPERVISOR_BYTES,
    )


def test_remote_cli_accepts_pinned_artifacts_after_named_options(monkeypatch: pytest.MonkeyPatch) -> None:
    captured = []
    monkeypatch.setattr(deploy, "_remote_command", lambda args: captured.append(args) or 0)
    artifacts = [f"{path}={HASHES[path]}" for path in deploy.ARTIFACT_PATHS]

    assert deploy.main(["preflight", "a" * 64, "b" * 40, "--remote", "--archive", "-", *artifacts]) == 0
    assert captured[0].remote is True
    assert captured[0].mode == "preflight"
    assert captured[0].artifacts == artifacts


def test_archive_rejects_extra_or_hash_mismatched_artifacts(tmp_path: Path) -> None:
    archive_path = tmp_path / "camera.tar"
    _make_archive(
        archive_path,
        {
            deploy.UNIT_ARTIFACT: UNIT_BYTES,
            deploy.CONFIG_ARTIFACT: CONFIG_BYTES,
            deploy.SUPERVISOR_ARTIFACT: SUPERVISOR_BYTES,
        },
    )
    assert deploy._find_archive(str(archive_path), HASHES) == {
        deploy.UNIT_ARTIFACT: UNIT_BYTES,
        deploy.CONFIG_ARTIFACT: CONFIG_BYTES,
        deploy.SUPERVISOR_ARTIFACT: SUPERVISOR_BYTES,
    }

    _make_archive(
        archive_path,
        {
            deploy.UNIT_ARTIFACT: UNIT_BYTES,
            deploy.CONFIG_ARTIFACT: CONFIG_BYTES,
            deploy.SUPERVISOR_ARTIFACT: SUPERVISOR_BYTES,
            "extra.txt": b"extra",
        },
    )
    with pytest.raises(deploy.DeployError, match="exact reviewed file set"):
        deploy._find_archive(str(archive_path), HASHES)

    with tarfile.open(archive_path, "w") as archive:
        directory = tarfile.TarInfo("unreviewed/")
        directory.type = tarfile.DIRTYPE
        archive.addfile(directory)
        for name, content in {
            deploy.UNIT_ARTIFACT: UNIT_BYTES,
            deploy.CONFIG_ARTIFACT: CONFIG_BYTES,
            deploy.SUPERVISOR_ARTIFACT: SUPERVISOR_BYTES,
        }.items():
            info = tarfile.TarInfo(name)
            info.size = len(content)
            archive.addfile(info, io.BytesIO(content))
    with pytest.raises(deploy.DeployError, match="exact reviewed file set"):
        deploy._find_archive(str(archive_path), HASHES)


def test_archive_accepts_the_parent_directory_entries_from_git_archive(tmp_path: Path) -> None:
    archive_path = tmp_path / "camera.tar"
    with tarfile.open(archive_path, "w") as archive:
        for name in ("deploy/", "deploy/config/", "deploy/units/", "tools/"):
            directory = tarfile.TarInfo(name)
            directory.type = tarfile.DIRTYPE
            archive.addfile(directory)
        for name, content in {
            deploy.UNIT_ARTIFACT: UNIT_BYTES,
            deploy.CONFIG_ARTIFACT: CONFIG_BYTES,
            deploy.SUPERVISOR_ARTIFACT: SUPERVISOR_BYTES,
        }.items():
            info = tarfile.TarInfo(name)
            info.size = len(content)
            archive.addfile(info, io.BytesIO(content))

    assert deploy._find_archive(str(archive_path), HASHES) == {
        deploy.UNIT_ARTIFACT: UNIT_BYTES,
        deploy.CONFIG_ARTIFACT: CONFIG_BYTES,
        deploy.SUPERVISOR_ARTIFACT: SUPERVISOR_BYTES,
    }


def test_release_archive_builder_emits_only_exact_files_with_fixed_modes(tmp_path: Path) -> None:
    archive_path = tmp_path / "camera.tar"
    files = {
        deploy.UNIT_ARTIFACT: UNIT_BYTES,
        deploy.CONFIG_ARTIFACT: CONFIG_BYTES,
        deploy.SUPERVISOR_ARTIFACT: SUPERVISOR_BYTES,
    }
    deploy._write_artifact_archive(archive_path, files)

    with tarfile.open(archive_path, "r:") as archive:
        members = archive.getmembers()
    assert {member.name for member in members} == set(deploy.ARTIFACT_PATHS)
    assert all(member.isfile() and member.mode == 0o644 for member in members)
    assert deploy._find_archive(str(archive_path), HASHES) == files


def test_apply_failure_restores_absent_files_without_starting_other_services(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    etc = tmp_path / "etc"
    unit_path = etc / "systemd/system" / deploy.UNIT
    config_dir = etc / "pan-tilt-gimbal"
    config_path = config_dir / "mediamtx-camera.yml"
    supervisor_path = tmp_path / "usr/local/libexec/pan-tilt-gimbal-camera-stream-supervisor.py"
    backup_root = tmp_path / "backups" / "pan-tilt-gimbal-camera-stream"
    lock_path = tmp_path / "run/lock/camera.lock"
    monkeypatch.setattr(deploy, "UNIT_PATH", unit_path)
    monkeypatch.setattr(deploy, "CONFIG_DIR", config_dir)
    monkeypatch.setattr(deploy, "CONFIG_PATH", config_path)
    monkeypatch.setattr(deploy, "SUPERVISOR_PATH", supervisor_path)
    monkeypatch.setattr(deploy, "SUPERVISOR_DIR", supervisor_path.parent)
    monkeypatch.setattr(
        deploy,
        "ARTIFACT_TARGETS",
        {
            deploy.UNIT_ARTIFACT: unit_path,
            deploy.CONFIG_ARTIFACT: config_path,
            deploy.SUPERVISOR_ARTIFACT: supervisor_path,
        },
    )
    monkeypatch.setattr(deploy, "RUNTIME_PATHS", tuple(deploy.ARTIFACT_TARGETS.values()))
    monkeypatch.setattr(deploy, "BACKUP_ROOT", backup_root)
    monkeypatch.setattr(deploy, "LOCK_PATH", lock_path)
    monkeypatch.setattr(deploy, "_camera_unit_status", lambda: {"load": "not-found", "active": "inactive", "pid": "0", "enabled": "not-found"})
    preserved = {name: {"load": "loaded", "active": "active", "pid": "123", "enabled": "enabled"} for name in deploy.REMOTE_SERVICES}
    monkeypatch.setattr(deploy, "_preserved_snapshot", lambda: preserved)
    passing_preflight = {key: True for key in deploy.PREFLIGHT_CHECKS}
    monkeypatch.setattr(deploy, "_preflight_checks", lambda *_args: (passing_preflight, {}))
    monkeypatch.setattr(deploy, "_ensure_runtime_parent", lambda _path: None)
    failed_runtime = {key: True for key in deploy.RUNTIME_CHECKS}
    failed_runtime["config_hash_matches"] = False
    monkeypatch.setattr(deploy, "_runtime_checks", lambda *_args: (failed_runtime, {}, None))

    def fake_atomic_install(path: Path, content: bytes, mode: int = 0o644) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(path.suffix + ".tmp")
        temporary.write_bytes(content)
        temporary.chmod(mode)
        temporary.replace(path)

    monkeypatch.setattr(deploy, "_atomic_install", fake_atomic_install)
    remote_calls: list[list[str]] = []

    def fake_run(args: list[str], **_kwargs):
        remote_calls.append(args)
        return subprocess.CompletedProcess(args, 0, stdout=b"", stderr=b"")

    monkeypatch.setattr(deploy, "_run", fake_run)
    archive_path = tmp_path / "bundle.tar"
    _make_archive(
        archive_path,
        {
            deploy.UNIT_ARTIFACT: UNIT_BYTES,
            deploy.CONFIG_ARTIFACT: CONFIG_BYTES,
            deploy.SUPERVISOR_ARTIFACT: SUPERVISOR_BYTES,
        },
    )
    release_id = deploy.release_identity("a" * 40, HASHES)

    with pytest.raises(deploy.DeployError, match="previous files/service state were restored"):
        deploy._run_apply(release_id, "a" * 40, HASHES, str(archive_path))

    assert not unit_path.exists()
    assert not config_path.exists()
    assert not config_dir.exists()
    assert all("restart" not in args and "start" not in args for args in remote_calls)
