from __future__ import annotations

import hashlib
import io
import os
from pathlib import Path
import tarfile
import time
from unittest.mock import patch

import pytest

from tools import gimbal_imu_observer_deploy as deploy


def _hashes() -> dict[str, str]:
    return {path: hashlib.sha256(path.encode()).hexdigest() for path in deploy.ARTIFACT_PATHS}


def test_release_identity_requires_the_exact_artifact_allowlist() -> None:
    hashes = _hashes()
    identity = deploy.release_identity("a" * 40, hashes)
    assert len(identity) == 64
    with pytest.raises(deploy.DeployError, match="exact reviewed file set"):
        deploy.parse_artifacts([f"{path}={digest}" for path, digest in list(hashes.items())[:-1]])
    with pytest.raises(deploy.DeployError, match="unapproved"):
        deploy.parse_artifacts([*([f"{path}={digest}" for path, digest in hashes.items()]), "../bad=" + "0" * 64])


def test_sensor_preflight_requires_fresh_independent_52hz_channels(monkeypatch: pytest.MonkeyPatch) -> None:
    now = 100.0
    monkeypatch.setattr(deploy.time, "monotonic", lambda: now)
    status = {
        "state": "sampling_52hz",
        "status_monotonic": 99.0,
        "sample_age_seconds": 0.01,
        "latest": {"metrics": {"gyro_sample_rate_hz": 52.0, "accel_sample_rate_hz": 52.5}},
    }
    assert deploy._sensor_is_fresh_at_52hz(status)
    status["latest"]["metrics"]["gyro_sample_rate_hz"] = 5.0
    assert not deploy._sensor_is_fresh_at_52hz(status)


def test_sensor_preflight_rejects_stale_or_missing_samples(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(deploy.time, "monotonic", lambda: 100.0)
    stale = {
        "state": "sampling_52hz",
        "status_monotonic": 96.0,
        "sample_age_seconds": 0.2,
        "latest": {"metrics": {"gyro_sample_rate_hz": 52.0, "accel_sample_rate_hz": 52.0}},
    }
    assert not deploy._sensor_is_fresh_at_52hz(stale)
    assert not deploy._sensor_is_fresh_at_52hz({"state": "stopped"})


def test_i2c_owner_check_fails_closed_when_proc_cannot_be_read(monkeypatch: pytest.MonkeyPatch) -> None:
    original = Path.iterdir

    def denied(path: Path):
        if path == Path("/proc"):
            raise PermissionError("blocked")
        return original(path)

    monkeypatch.setattr(Path, "iterdir", denied)
    assert deploy._i2c_device_owners() is None


def _write_release_archive(path: Path, *, unsafe_name: str | None = None) -> dict[str, bytes]:
    payloads = {name: f"artifact:{name}".encode() for name in deploy.ARTIFACT_PATHS}
    with tarfile.open(path, "w") as archive:
        for name, content in payloads.items():
            member = tarfile.TarInfo(name)
            member.size = len(content)
            archive.addfile(member, io.BytesIO(content))
        if unsafe_name:
            member = tarfile.TarInfo(unsafe_name)
            member.size = 1
            archive.addfile(member, io.BytesIO(b"x"))
    return payloads


def test_release_archive_accepts_only_hash_verified_regular_artifacts() -> None:
    payloads = {name: f"artifact:{name}".encode() for name in deploy.ARTIFACT_PATHS}
    hashes = {name: hashlib.sha256(value).hexdigest() for name, value in payloads.items()}
    release_id = hashlib.sha256(f"{time.time_ns()}".encode()).hexdigest()
    approved = Path("/tmp") / f"pan-tilt-gimbal-imu-observer-{release_id}-{os.getpid()}.tar"
    try:
        _write_release_archive(approved)
        assert deploy._parse_archive(str(approved), hashes) == payloads
        approved.unlink()
        _write_release_archive(approved, unsafe_name="../escape")
        with pytest.raises(deploy.DeployError, match="unsafe path"):
            deploy._parse_archive(str(approved), hashes)
    finally:
        approved.unlink(missing_ok=True)


def test_staged_release_directories_are_traversable_by_unprivileged_service(tmp_path: Path) -> None:
    staging = tmp_path / ".staging"
    nested = staging / "tools" / "gimbalctl"
    nested.mkdir(parents=True)
    (nested / "entry.py").write_text("pass\n", encoding="utf-8")
    staging.chmod(0o700)
    (staging / "tools").chmod(0o700)
    nested.chmod(0o700)

    deploy._make_release_tree_traversable(staging)

    assert (staging.stat().st_mode & 0o777) == 0o755
    assert ((staging / "tools").stat().st_mode & 0o777) == 0o755
    assert (nested.stat().st_mode & 0o777) == 0o755
    assert (nested / "entry.py").read_text(encoding="utf-8") == "pass\n"


def test_local_and_remote_cli_parse_rollback_as_an_explicit_backup_operation() -> None:
    release_id = "a" * 64
    backup = "/var/backups/pan-tilt-gimbal-imu-observer/20260928T010203Z-aaaaaaaaaaaa"
    with patch.object(deploy, "_local_rollback", return_value=0) as local_rollback:
        assert deploy.main(["rollback", release_id, "--backup", backup]) == 0
    local_rollback.assert_called_once_with(release_id, backup)

    with patch.object(
        deploy,
        "remote_rollback",
        return_value={"status": "rolled_back", "observer_restored": True},
    ) as remote_rollback:
        assert deploy.main(["--remote", "rollback", release_id, "--backup", backup]) == 0
    remote_rollback.assert_called_once_with(release_id, backup)
