from __future__ import annotations

import hashlib
import io
import json
import os
from pathlib import Path
import tarfile
import time
from unittest.mock import patch

import pytest

from tools.release import deploy_imu_observer as deploy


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


def test_sensor_gap_gate_requires_zero_hardware_gap_estimates_and_sse_intervals() -> None:
    assert deploy._sensor_gap_estimates_are_zero(
        {"gyro_gap_estimate": 0, "accel_gap_estimate": 0},
        {"gyro_gap_estimate": 0, "accel_gap_estimate": 0},
    )
    assert not deploy._sensor_gap_estimates_are_zero(
        {"gyro_gap_estimate": 1, "accel_gap_estimate": 0},
        {"gyro_gap_estimate": 0, "accel_gap_estimate": 0},
    )
    assert not deploy._sensor_gap_estimates_are_zero(
        {"gyro_gap_estimate": 0},
        {"gyro_gap_estimate": 0, "accel_gap_estimate": 0},
    )
    assert not deploy._sensor_gap_estimates_are_zero(
        {"gyro_gap_estimate": True, "accel_gap_estimate": 0},
        {"gyro_gap_estimate": 0, "accel_gap_estimate": 0},
    )
    assert not deploy._sensor_gap_estimates_are_zero(
        {"gyro_gap_estimate": 0, "accel_gap_estimate": 0.0},
        {"gyro_gap_estimate": 0, "accel_gap_estimate": 0},
    )


def test_capture_idle_gate_accepts_acknowledged_terminal_request_but_not_pending_or_open_capture(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    request_path = tmp_path / "request.json"
    status_path = tmp_path / "status.json"
    monkeypatch.setattr(deploy, "CAPTURE_REQUEST_PATH", request_path)
    monkeypatch.setattr(deploy, "CAPTURE_STATUS_PATH", status_path)
    request_id = "e17dbaf5-b5bc-46a2-bb95-806e862eaa31"
    request_path.write_text(json.dumps({"request_id": request_id, "action": "stop"}), encoding="utf-8")
    status_path.write_text(json.dumps({
        "request_id": request_id,
        "state": "complete",
        "ended_at_utc": "2026-09-28T06:00:00Z",
    }), encoding="utf-8")
    assert deploy._capture_is_idle()

    status_path.write_text(json.dumps({
        "request_id": request_id,
        "state": "waiting_for_api_status",
    }), encoding="utf-8")
    assert not deploy._capture_is_idle()

    status_path.write_text(json.dumps({
        "request_id": request_id,
        "state": "error",
        "run_id": "active-run",
        "path": "/captures/active-run/imu.jsonl",
    }), encoding="utf-8")
    assert not deploy._capture_is_idle()


def test_observer_policy_rejects_unrestricted_device_access() -> None:
    policy = {
        "User": "chenliangyu",
        "Group": "chenliangyu",
        "SupplementaryGroups": "i2c",
        "DevicePolicy": "closed",
        "DeviceAllow": "/dev/i2c-1 rw",
        "NoNewPrivileges": "yes",
        "ProtectSystem": "strict",
        "WorkingDirectory": "/opt/pan-tilt-gimbal-imu-observer/current",
    }
    assert deploy._observer_runtime_policy_is_expected(policy)
    policy["DevicePolicy"] = "auto"
    assert not deploy._observer_runtime_policy_is_expected(policy)


def test_release_tree_access_check_runs_as_the_service_account(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    root = tmp_path / "release"
    root.mkdir()
    for relative in (*deploy.ARTIFACT_PATHS, "runtime-artifacts.json", "release.env"):
        path = root.joinpath(*relative.split("/"))
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b"readable")
    monkeypatch.setattr(deploy, "_run", lambda *_args, **_kwargs: __import__("subprocess").CompletedProcess([], 0))

    assert deploy._release_tree_accessible_by_service(root, "chenliangyu")
    assert not deploy._release_tree_accessible_by_service(root, "root")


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


def test_an_installed_release_is_judged_by_its_own_recorded_layout(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Preflight runs the new adapter against a release published before files moved."""
    root = tmp_path / "release"
    legacy_conf = root / "deploy" / "pan-tilt-gimbal-imu-observer-release.conf"  # pre-move layout
    legacy_module = root / "src" / "gimbalctl" / "imu.py"
    contents = {legacy_conf: b"[Service]\n# managed\n", legacy_module: b"legacy"}
    for path, payload in contents.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(payload)
    for name in ("release.env",):
        (root / name).write_bytes(b"x")
    (root / "runtime-artifacts.json").write_text(
        json.dumps({"artifacts": {str(path): hashlib.sha256(payload).hexdigest() for path, payload in contents.items()}}),
        encoding="utf-8",
    )
    monkeypatch.setattr(deploy, "_run", lambda *_args, **_kwargs: __import__("subprocess").CompletedProcess([], 0))

    assert not (root / "src" / "gimbalctl" / "hardware" / "imu.py").exists()
    assert deploy._release_tree_accessible_by_service(root, "chenliangyu")
    assert deploy._release_dropin(root) == legacy_conf
    assert deploy._active_dropin_matches_release(root)
    legacy_conf.write_bytes(b"[Service]\n# tampered\n")
    assert not deploy._active_dropin_matches_release(root)
    assert deploy._release_dropin(tmp_path / "unrecorded") == (
        tmp_path / "unrecorded" / "deploy" / "units" / "pan-tilt-gimbal-imu-observer-release.conf"
    )


def test_i2c_gate_allows_the_observer_and_the_fan_api_power_monitor_only(monkeypatch) -> None:
    monkeypatch.setattr(deploy, "_unit_properties", lambda unit: {"MainPID": "200"} if "fan-api" in unit else {})
    assert deploy._i2c_owned_by_known_sensor_services({100}, "100")  # unprivileged view: fan descriptors are hidden
    assert deploy._i2c_owned_by_known_sensor_services({100, 200}, "100")
    assert not deploy._i2c_owned_by_known_sensor_services({100, 300}, "100")  # a foreign holder
    assert not deploy._i2c_owned_by_known_sensor_services({200}, "100")  # the observer must hold it
    assert not deploy._i2c_owned_by_known_sensor_services(None, "100")  # unreadable /proc is not a pass
    assert not deploy._i2c_owned_by_known_sensor_services({100}, "0")
    assert not deploy._i2c_owned_by_known_sensor_services({100}, None)


@pytest.mark.parametrize("stream_hz", [52, 104, 208, 416])
def test_the_deploy_gate_matches_the_observers_own_stream_timing(stream_hz: int) -> None:
    from gimbalctl.hardware.imu_fifo import STREAM_HZ_CHOICES
    from gimbalctl.hardware.imu_timing import StreamTiming

    low, high, gap, probe = deploy._stream_gate({"rate": {"stream_hz": stream_hz}})
    timing = StreamTiming(stream_hz)
    assert (low, high) == pytest.approx(timing.gate_band_hz)
    assert gap == pytest.approx(timing.gate_gap_seconds) and probe == timing.probe_samples
    assert deploy.STREAM_HZ_CHOICES == STREAM_HZ_CHOICES


@pytest.mark.parametrize("status", [{}, {"rate": {}}, {"rate": {"stream_hz": 100}}, {"rate": {"stream_hz": True}}, {"rate": "x"}])
def test_a_status_without_a_valid_stream_rate_is_judged_at_the_52hz_contract(status) -> None:
    assert deploy._stream_gate(status) == (45.0, 58.0, 1.5 / 52.0, 20)


def test_a_faster_stream_is_fresh_in_its_own_band_and_stale_in_the_52hz_band(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(deploy.time, "monotonic", lambda: 100.0)
    status = {
        "state": "sampling_52hz",
        "status_monotonic": 99.0,
        "sample_age_seconds": 0.01,
        "rate": {"stream_hz": 208},
        "latest": {"metrics": {"gyro_sample_rate_hz": 211.0, "accel_sample_rate_hz": 210.0}},
    }
    assert deploy._sensor_is_fresh_at_52hz(status)
    del status["rate"]
    assert not deploy._sensor_is_fresh_at_52hz(status)  # an observer that reports nothing is held to 52 Hz
