from __future__ import annotations

import hashlib
from pathlib import Path
import subprocess
import tarfile

import pytest

from tools import gimbal_camera_stream_deploy as deploy


ROOT = Path(__file__).parents[1]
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
        for name, content in files.items():
            info = tarfile.TarInfo(name)
            info.size = len(content)
            archive.addfile(info, __import__("io").BytesIO(content))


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
            archive.addfile(info, __import__("io").BytesIO(content))
    with pytest.raises(deploy.DeployError, match="exact reviewed file set"):
        deploy._find_archive(str(archive_path), HASHES)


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
        deploy._run_apply(release_id, HASHES, str(archive_path))

    assert not unit_path.exists()
    assert not config_path.exists()
    assert not config_dir.exists()
    assert all("restart" not in args and "start" not in args for args in remote_calls)
