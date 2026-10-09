from __future__ import annotations

import hashlib
import io
import json
import os
import stat
import struct
from pathlib import Path, PurePosixPath
import subprocess
import tarfile
import time
from types import SimpleNamespace

import pytest

from tools.release import deploy_tailnet_panel as deploy
from tools.release import gimbal_release as release


def test_panel_deployer_and_release_share_the_exact_artifact_closure() -> None:
    assert deploy.ARTIFACT_PATHS == release.TAILNET_PANEL_ARTIFACTS
    assert "web/gimbal_stop_requests.mjs" in deploy.ARTIFACT_PATHS
    assert "web/gimbal_control_api_client.mjs" in deploy.ARTIFACT_PATHS
    assert "web/gimbal_telemetry_history.mjs" in deploy.ARTIFACT_PATHS


def _hashes() -> dict[str, str]:
    return {path: hashlib.sha256(f"artifact:{path}".encode()).hexdigest() for path in deploy.ARTIFACT_PATHS}


def _write_test_archive(
    archive_path: Path,
    *,
    omitted: set[str] | None = None,
    extra_member: tuple[str, bytes, bytes | None] | None = None,
    duplicate_path: str | None = None,
    include_directories: bool = True,
) -> None:
    omitted = omitted or set()
    with tarfile.open(archive_path, "w") as archive:
        directories = {
            parent.as_posix()
            for path in deploy.ARTIFACT_PATHS
            for parent in PurePosixPath(path).parents
            if parent.as_posix() != "."
        }
        if include_directories:
            for directory in sorted(directories, key=lambda item: (item.count("/"), item)):
                info = tarfile.TarInfo(directory + "/")
                info.type = tarfile.DIRTYPE
                archive.addfile(info)
        for path in deploy.ARTIFACT_PATHS:
            if path in omitted:
                continue
            content = f"artifact:{path}".encode()
            info = tarfile.TarInfo(PurePosixPath(path).as_posix())
            info.size = len(content)
            archive.addfile(info, io.BytesIO(content))
        if duplicate_path is not None:
            content = f"duplicate:{duplicate_path}".encode()
            info = tarfile.TarInfo(duplicate_path)
            info.size = len(content)
            archive.addfile(info, io.BytesIO(content))
        if extra_member is not None:
            name, member_type, linkname = extra_member
            info = tarfile.TarInfo(name)
            info.type = member_type
            info.linkname = linkname or ""
            if member_type == tarfile.REGTYPE:
                content = b"unapproved"
                info.size = len(content)
                archive.addfile(info, io.BytesIO(content))
            else:
                archive.addfile(info)


def _rollback_fixture(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> dict[str, object]:
    release_id = "c" * 64
    release_root = tmp_path / "opt" / "pan-tilt-gimbal-panel"
    current_release = release_root / "releases" / release_id
    previous_release = release_root / "releases" / ("d" * 64)
    current_release.mkdir(parents=True)
    previous_release.mkdir()
    current_script = current_release / "tools" / "release" / "deploy_tailnet_panel.py"
    current_script.parent.mkdir(parents=True)
    current_script.write_bytes(b"pinned rollback adapter")
    previous_unit = b"[Service]\nExecStart=/previous\n"
    current_unit = b"[Service]\nExecStart=/current\n"
    unit_path = tmp_path / "etc" / "systemd" / "pan-tilt-gimbal-panel.service"
    unit_path.parent.mkdir(parents=True)
    unit_path.write_bytes(current_unit)
    backup_root = tmp_path / "backups"
    backup_dir = backup_root / release_id
    backup_dir.mkdir(parents=True)
    (backup_dir / "pan-tilt-gimbal-panel.service").write_bytes(previous_unit)
    state_root = tmp_path / "state"
    state_root.mkdir()
    record_path = state_root / f"{release_id}.json"
    managed_route = {
        "Web": {
            f"{deploy.TAILNET_DOMAIN}:443": {
                "Handlers": {"/": {"Proxy": "http://127.0.0.1:8787"}}
            }
        }
    }
    record = {
        "release_id": release_id,
        "status": "success",
        "artifact_hashes": {
            "tools/release/deploy_tailnet_panel.py": hashlib.sha256(current_script.read_bytes()).hexdigest()
        },
        "installed_unit_sha256": hashlib.sha256(current_unit).hexdigest(),
        "backup_directory": str(backup_dir),
        "previous_release_path": str(previous_release),
        "previous_unit_present": True,
        "previous_unit_sha256": hashlib.sha256(previous_unit).hexdigest(),
        "previous_unit_active": "active",
        "previous_unit_enabled": "enabled",
        "previous_serve_config": {},
        "serve_added_by_release": True,
        "serve_config_after": managed_route,
    }
    record_path.write_text("{}\n", encoding="utf-8")
    runtime: dict[str, object] = {
        "release_id": release_id,
        "unit": current_unit,
        "enabled": "enabled",
        "active": "active",
        "serve": managed_route,
    }
    lock_path = tmp_path / "lock" / "panel.lock"
    monkeypatch.setattr(deploy, "RELEASE_ROOT", release_root)
    monkeypatch.setattr(deploy, "UNIT_PATH", unit_path)
    monkeypatch.setattr(deploy, "BACKUP_ROOT", backup_root)
    monkeypatch.setattr(deploy, "STATE_ROOT", state_root)
    monkeypatch.setattr(deploy, "LOCK_PATH", lock_path)
    monkeypatch.setattr(deploy, "__file__", str(current_script))
    monkeypatch.setattr(deploy, "_read_release_record", lambda candidate: record if candidate == release_id else None)
    monkeypatch.setattr(
        deploy,
        "_current_release",
        lambda: (
            runtime["release_id"],
            release_root / "releases" / str(runtime["release_id"]) if runtime["release_id"] else None,
        ),
    )
    monkeypatch.setattr(deploy, "_systemd_installed_unit_hash", lambda: hashlib.sha256(current_unit).hexdigest())
    monkeypatch.setattr(
        deploy,
        "_unit_value",
        lambda _unit, property_name: {
            "UnitFileState": runtime["enabled"],
            "ActiveState": runtime["active"],
        }.get(property_name, ""),
    )
    monkeypatch.setattr(deploy, "_serve_status", lambda: (runtime["serve"], "live status"))
    return {
        "release_id": release_id,
        "current_release": current_release,
        "previous_release": previous_release,
        "current_unit": current_unit,
        "previous_unit": previous_unit,
        "record_path": record_path,
        "record_bytes": record_path.read_bytes(),
        "record": record,
        "runtime": runtime,
        "managed_route": managed_route,
    }


def test_panel_apply_cleans_exact_remote_bundle_even_when_scp_times_out(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(deploy, "_assert_candidate_source", lambda _commit, _hashes: None)
    calls: list[tuple[str, list[str], float]] = []

    def fake_run(args: list[str], *, timeout: float = 10, input_bytes: bytes | None = None):
        del input_bytes
        calls.append((args[0], args, timeout))
        if args[0] == "git":
            Path(args[4]).write_bytes(b"fake commit-pinned archive")
            return subprocess.CompletedProcess(args, 0, b"", b"")
        if args[0] == "scp":
            assert timeout == 60
            # Model a timed-out client after Lyra has received the complete file.
            raise deploy.DeployError("simulated SCP timeout")
        return subprocess.CompletedProcess(args, 0, b"", b"")

    monkeypatch.setattr(deploy, "_run", fake_run)

    with pytest.raises(deploy.DeployError, match="simulated SCP timeout"):
        deploy._apply_local("a" * 64, "b" * 40, _hashes())

    scp_call = next(args for command, args, _timeout in calls if command == "scp")
    cleanup_call = next(args for command, args, _timeout in calls if command == "ssh")
    assert cleanup_call[-4:-1] == ["rm", "-f", "--"]
    assert cleanup_call[-1] == scp_call[-1].split(":", 1)[1]


def test_release_identity_is_commit_and_ordered_artifact_bound() -> None:
    hashes = _hashes()
    release_id = deploy.release_identity("a" * 40, hashes)

    assert release_id == deploy.release_identity("a" * 40, dict(reversed(list(hashes.items()))))
    assert release_id != deploy.release_identity("b" * 40, hashes)
    with pytest.raises(deploy.DeployError, match="exact reviewed file set"):
        deploy.release_identity("a" * 40, {key: value for key, value in hashes.items() if key != deploy.UNIT_RELATIVE_PATH})


def test_panel_preflight_requires_a_fresh_consistent_renderer_preview(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    status_path = tmp_path / "status.json"
    frame_path = tmp_path / "frame.png"
    heartbeat = time.monotonic_ns()
    frame = b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR" + struct.pack(">II", 240, 320) + bytes(8)
    digest = hashlib.sha256(frame).hexdigest()
    status = {
        "runtime_release": {"release_id": "tft-release"},
        "display": {
            "state": "rendered",
            "width": 240,
            "height": 320,
            "mirror": {
                "source": "renderer-output",
                "sequence": 7,
                "sha256": digest,
                "heartbeat_monotonic_ns": heartbeat,
            },
        },
    }
    status_path.write_text(json.dumps(status), encoding="utf-8")
    frame_path.write_bytes(frame)
    monkeypatch.setattr(deploy, "DISPLAY_STATUS_PATH", status_path)
    monkeypatch.setattr(deploy, "DISPLAY_FRAME_PATH", frame_path)
    monkeypatch.setattr(deploy.time, "monotonic_ns", lambda: heartbeat + 1_000_000)

    assert deploy._tft_renderer_preview_ready()

    status["display"]["mirror"]["source"] = "framebuffer"
    status_path.write_text(json.dumps(status), encoding="utf-8")
    assert not deploy._tft_renderer_preview_ready()


def test_panel_preflight_rejects_stale_renderer_preview(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    status_path = tmp_path / "status.json"
    frame_path = tmp_path / "frame.png"
    heartbeat = time.monotonic_ns() - deploy.DISPLAY_FRAME_MAX_AGE_NS - 1
    frame = b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR" + struct.pack(">II", 240, 320) + bytes(8)
    status = {
        "runtime_release": {"release_id": "tft-release"},
        "display": {
            "state": "rendered",
            "width": 240,
            "height": 320,
            "mirror": {
                "source": "renderer-output",
                "sequence": 7,
                "sha256": hashlib.sha256(frame).hexdigest(),
                "heartbeat_monotonic_ns": heartbeat,
            },
        },
    }
    status_path.write_text(json.dumps(status), encoding="utf-8")
    frame_path.write_bytes(frame)
    monkeypatch.setattr(deploy, "DISPLAY_STATUS_PATH", status_path)
    monkeypatch.setattr(deploy, "DISPLAY_FRAME_PATH", frame_path)

    assert not deploy._tft_renderer_preview_ready()


def test_panel_runtime_check_validates_the_served_display_png(monkeypatch: pytest.MonkeyPatch) -> None:
    image = b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR" + struct.pack(">II", 240, 320) + bytes(8)
    headers = {
        "content_type": "image/png",
        "X-Display-Source": "renderer-output",
        "ETag": f'"{hashlib.sha256(image).hexdigest()}"',
    }

    class Response:
        status = 200

        def __enter__(self) -> Response:
            return self

        def __exit__(self, *_args: object) -> None:
            return None

        def read(self, _maximum: int) -> bytes:
            return image

    response = Response()
    response.headers = SimpleNamespace(
        get_content_type=lambda: headers["content_type"],
        get=lambda name: headers.get(name),
    )
    monkeypatch.setattr(deploy, "urlopen", lambda *_args, **_kwargs: response)

    assert deploy._display_preview_endpoint_healthy()

    headers["X-Display-Source"] = "framebuffer"
    assert not deploy._display_preview_endpoint_healthy()


def test_in_progress_current_release_does_not_need_receipt_but_normal_read_does(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    release_id = "a" * 64
    release_root = tmp_path / "opt" / "pan-tilt-gimbal-panel"
    release_path = release_root / "releases" / release_id
    release_path.mkdir(parents=True)
    current = release_root / "current"
    current.symlink_to(release_path)
    original_lstat = Path.lstat

    def root_owned_lstat(path: Path) -> os.stat_result:
        result = original_lstat(path)
        if path != current:
            return result
        return os.stat_result(
            (
                stat.S_IFLNK | 0o777,
                result.st_ino,
                result.st_dev,
                result.st_nlink,
                0,
                result.st_gid,
                result.st_size,
                result.st_atime,
                result.st_mtime,
                result.st_ctime,
            )
        )

    monkeypatch.setattr(deploy, "RELEASE_ROOT", release_root)
    monkeypatch.setattr(deploy, "_read_release_record", lambda _release_id: None)
    monkeypatch.setattr(Path, "lstat", root_owned_lstat)

    assert deploy._current_release(require_receipt=False) == (release_id, release_path)
    with pytest.raises(deploy.DeployError, match="no valid deployment receipt"):
        deploy._current_release()


def test_remote_verify_still_requires_a_valid_success_receipt(monkeypatch: pytest.MonkeyPatch) -> None:
    route = {
        "Web": {
            f"{deploy.TAILNET_DOMAIN}:443": {
                "Handlers": {"/": {"Proxy": "http://127.0.0.1:8787"}}
            }
        }
    }
    monkeypatch.setattr(deploy, "_runtime_checks", lambda _rid, _hashes: {"runtime_ok": True})
    monkeypatch.setattr(deploy, "_read_release_record", lambda _rid: None)
    monkeypatch.setattr(deploy, "_serve_status", lambda: (route, f"{deploy.TAILNET_DOMAIN} 127.0.0.1:8787"))
    monkeypatch.setattr(deploy, "_active_panel_identity", lambda: {"release_id": "a" * 64})

    result = deploy.remote_verify("a" * 64, "b" * 40, _hashes())

    assert result["status"] == "mismatch"
    assert result["checks"]["runtime_ok"] is True
    assert result["checks"]["deployment_receipt_valid"] is False
    assert result["checks"]["tailnet_acl_scope"] is True


def test_panel_readiness_waits_for_loopback_listener_before_page_probe(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    listener_responses = iter(("", "", "LISTEN 0 5 127.0.0.1:8787 0.0.0.0:*"))
    page_probe_count = 0

    def command_text(_args: list[str], *, timeout: float = 10) -> str:
        assert timeout == 2
        return next(listener_responses)

    def page_health(*, timeout: float = 4) -> bool:
        nonlocal page_probe_count
        assert timeout == 1
        page_probe_count += 1
        return True

    monkeypatch.setattr(deploy, "_command_text", command_text)
    monkeypatch.setattr(deploy, "_page_health", page_health)
    monkeypatch.setattr(deploy.time, "sleep", lambda _seconds: None)

    deploy._wait_for_local_panel_ready(timeout=2)

    assert page_probe_count == 1


def test_deployer_only_accepts_exact_release_artifact_set() -> None:
    hashes = _hashes()
    pairs = [f"{path}={hashes[path]}" for path in deploy.ARTIFACT_PATHS]

    assert deploy._parse_artifacts(pairs) == hashes
    with pytest.raises(deploy.DeployError, match="exact reviewed file set"):
        deploy._parse_artifacts(pairs[:-1])
    with pytest.raises(deploy.DeployError, match="unapproved panel artifact"):
        deploy._parse_artifacts([*pairs[:-1], f"../unsafe={hashes[deploy.UNIT_RELATIVE_PATH]}"])


def test_historical_panel_source_is_accepted_only_for_read_only_verification(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    commit = "a" * 40
    hashes = _hashes()
    monkeypatch.setattr(
        deploy,
        "_run",
        lambda args, **_kwargs: subprocess.CompletedProcess(
            args,
            0,
            stdout=("b" * 40).encode(),
            stderr=b"",
        ),
    )
    monkeypatch.setattr(deploy, "_git_blob", lambda _commit, path: f"artifact:{path}".encode())

    with pytest.raises(deploy.DeployError, match="not the checked-out commit"):
        deploy._assert_candidate_source(commit, hashes)
    deploy._assert_candidate_source(commit, hashes, require_head=False)

    monkeypatch.setattr(deploy, "_git_blob", lambda _commit, path: f"changed:{path}".encode())
    with pytest.raises(deploy.DeployError, match="committed artifact hash mismatch"):
        deploy._assert_candidate_source(commit, hashes, require_head=False)


def test_tailscale_serve_ownership_is_exact_and_never_accepts_funnel() -> None:
    managed = {
        "Web": {
            f"{deploy.TAILNET_DOMAIN}:443": {
                "Handlers": {"/": {"Proxy": "http://127.0.0.1:8787"}}
            }
        }
    }

    assert deploy._serve_kind({}) == "empty"
    assert deploy._serve_kind(managed) == "managed"
    https_status_shape = {
        **managed,
        "TCP": {"443": {"HTTPS": True}},
        "AllowFunnel": {f"{deploy.TAILNET_DOMAIN}:443": False},
    }
    assert deploy._serve_kind(https_status_shape) == "managed"
    assert deploy._serve_kind({**managed, "TCP": {"443": {"Proxy": "tcp://localhost:22"}}}) == "conflict"
    assert deploy._serve_kind({**managed, "AllowFunnel": {f"{deploy.TAILNET_DOMAIN}:443": True}}) == "conflict"
    second_route = {"Web": {**managed["Web"], "other.example:443": managed["Web"][f"{deploy.TAILNET_DOMAIN}:443"]}}
    assert deploy._serve_kind(second_route) == "conflict"
    wrong_backend = {
        "Web": {
            f"{deploy.TAILNET_DOMAIN}:443": {
                "Handlers": {"/": {"Proxy": "http://127.0.0.1:9999"}}
            }
        }
    }
    assert deploy._serve_kind(wrong_backend) == "conflict"


def test_archive_extraction_checks_all_hashes_before_accepting_artifacts(tmp_path: Path) -> None:
    hashes = _hashes()
    release_id = "a" * 64
    archive_path = Path("/tmp") / f"pan-tilt-gimbal-panel-{release_id}-{os.getpid()}{time.time_ns()}.tar"
    try:
        _write_test_archive(archive_path, duplicate_path=None)

        destination = tmp_path / "payload"
        deploy._extract_archive(str(archive_path), destination, hashes)

        assert {path for path in deploy.ARTIFACT_PATHS if (destination / path).is_file()} == set(deploy.ARTIFACT_PATHS)
        with pytest.raises(deploy.DeployError, match="transferred artifact hash mismatch"):
            deploy._extract_archive(
                str(archive_path), tmp_path / "second", hashes | {deploy.RUNTIME_PATHS[0]: "f" * 64}
            )
        assert not (tmp_path / "second").exists()
        _write_test_archive(archive_path, include_directories=False)
        with tarfile.open(archive_path, "a") as archive:
            extra_directory = tarfile.TarInfo("unapproved/")
            extra_directory.type = tarfile.DIRTYPE
            archive.addfile(extra_directory)
        with pytest.raises(deploy.DeployError, match="unapproved directory"):
            deploy._extract_archive(str(archive_path), tmp_path / "third", hashes)
    finally:
        archive_path.unlink(missing_ok=True)


@pytest.mark.parametrize(
    ("case", "omitted", "extra_member", "duplicate_path"),
    [
        ("traversal", set(), ("tools/../etc/passwd", tarfile.REGTYPE, None), None),
        ("absolute", set(), ("/etc/passwd", tarfile.REGTYPE, None), None),
        ("symlink", set(), ("tools/gimbal_panel.py", tarfile.SYMTYPE, "../../etc/passwd"), None),
        ("special", set(), ("tools/unapproved-device", tarfile.CHRTYPE, None), None),
        ("duplicate", set(), None, "tools/gimbal_panel.py"),
        ("missing", {deploy.RUNTIME_PATHS[0]}, None, None),
    ],
)
def test_archive_rejects_unsafe_or_incomplete_members_without_writing(
    tmp_path: Path,
    case: str,
    omitted: set[str],
    extra_member: tuple[str, bytes, bytes | None] | None,
    duplicate_path: str | None,
) -> None:
    release_id = "b" * 64
    archive_path = Path("/tmp") / f"pan-tilt-gimbal-panel-{release_id}-{os.getpid()}{time.time_ns()}.tar"
    destination = tmp_path / case
    try:
        _write_test_archive(
            archive_path,
            omitted=omitted,
            extra_member=extra_member,
            duplicate_path=duplicate_path,
        )
        with pytest.raises(deploy.DeployError):
            deploy._extract_archive(str(archive_path), destination, _hashes())
        assert not destination.exists()
    finally:
        archive_path.unlink(missing_ok=True)


def test_archive_size_limit_is_checked_before_parsing(tmp_path: Path) -> None:
    release_id = "9" * 64
    archive_path = Path("/tmp") / f"pan-tilt-gimbal-panel-{release_id}-{os.getpid()}{time.time_ns()}.tar"
    destination = tmp_path / "oversized"
    try:
        with archive_path.open("wb") as archive:
            archive.truncate(deploy.MAX_ARCHIVE_BYTES + 1)
        with pytest.raises(deploy.DeployError, match="transfer-size limit"):
            deploy._extract_archive(str(archive_path), destination, _hashes())
        assert not destination.exists()
    finally:
        archive_path.unlink(missing_ok=True)


def test_rollback_refuses_any_serve_change_even_when_release_did_not_add_route(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    fixture = _rollback_fixture(tmp_path, monkeypatch)
    record = fixture["record"]
    runtime = fixture["runtime"]
    assert isinstance(record, dict)
    assert isinstance(runtime, dict)
    record["serve_added_by_release"] = False
    record["previous_serve_config"] = fixture["managed_route"]
    conflict = {
        "Web": {
            f"{deploy.TAILNET_DOMAIN}:443": {
                "Handlers": {"/": {"Proxy": "http://127.0.0.1:9999"}}
            }
        }
    }
    runtime["serve"] = conflict
    monkeypatch.setattr(deploy, "_run", lambda *_args, **_kwargs: pytest.fail("rollback must not mutate runtime"))

    with pytest.raises(deploy.DeployError, match="Tailscale Serve configuration changed"):
        deploy.remote_rollback(str(fixture["release_id"]))

    assert runtime["release_id"] == fixture["release_id"]
    assert runtime["serve"] == conflict
    assert deploy.UNIT_PATH.read_bytes() == fixture["current_unit"]
    assert deploy.STATE_ROOT.joinpath(f"{fixture['release_id']}.json").read_bytes() == fixture["record_bytes"]


def test_rollback_failure_restores_current_release_and_tailnet_route(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    fixture = _rollback_fixture(tmp_path, monkeypatch)
    runtime = fixture["runtime"]
    assert isinstance(runtime, dict)
    restore_calls: list[str | None] = []

    def restore_release(
        release_path: Path | None,
        unit_bytes: bytes | None,
        enabled_state: str,
        active_state: str,
        *,
        restore_service_state: bool,
    ) -> None:
        assert restore_service_state is True
        restore_calls.append(release_path.name if release_path else None)
        runtime["release_id"] = release_path.name if release_path else None
        runtime["unit"] = unit_bytes
        runtime["enabled"] = enabled_state
        runtime["active"] = active_state

    def fail_after_serve_disable(command: list[str], **_kwargs: object) -> subprocess.CompletedProcess[bytes]:
        assert command == ["tailscale", "serve", "--bg", "8787", "off"]
        runtime["serve"] = {}
        return subprocess.CompletedProcess(command, 1, b"", b"simulated endpoint disable error")

    def restore_route() -> None:
        runtime["serve"] = fixture["managed_route"]

    monkeypatch.setattr(deploy, "_restore_panel_runtime", restore_release)
    monkeypatch.setattr(deploy, "_run", fail_after_serve_disable)
    monkeypatch.setattr(deploy, "_tailscale_serve_enable", restore_route)

    with pytest.raises(deploy.DeployError, match="current release restored and rollback remains retryable"):
        deploy.remote_rollback(str(fixture["release_id"]))

    assert restore_calls == [fixture["previous_release"].name, fixture["release_id"]]
    assert runtime["release_id"] == fixture["release_id"]
    assert runtime["unit"] == fixture["current_unit"]
    assert runtime["serve"] == fixture["managed_route"]
    assert deploy.STATE_ROOT.joinpath(f"{fixture['release_id']}.json").read_bytes() == fixture["record_bytes"]


def test_failed_apply_leaves_serve_untouched_when_post_publish_state_is_unknown(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    route = {
        "Web": {
            f"{deploy.TAILNET_DOMAIN}:443": {
                "Handlers": {"/": {"Proxy": "http://127.0.0.1:8787"}}
            }
        }
    }
    monkeypatch.setattr(deploy, "_serve_status", lambda: (route, "managed tailnet route"))
    monkeypatch.setattr(deploy, "_run", lambda *_args, **_kwargs: pytest.fail("unknown route must not be reset"))

    with pytest.raises(deploy.DeployError, match="exact result was not verified"):
        deploy._restore_serve_after_failed_apply(None, {})


def test_failed_apply_disables_only_its_exact_verified_endpoint(monkeypatch: pytest.MonkeyPatch) -> None:
    route = {
        "Web": {
            f"{deploy.TAILNET_DOMAIN}:443": {
                "Handlers": {"/": {"Proxy": "http://127.0.0.1:8787"}}
            }
        }
    }
    state = {"serve": route}

    def run(command: list[str], **_kwargs: object) -> subprocess.CompletedProcess[bytes]:
        assert command == ["tailscale", "serve", "--bg", "8787", "off"]
        assert state["serve"] == route
        state["serve"] = {}
        return subprocess.CompletedProcess(command, 0, b"", b"")

    monkeypatch.setattr(deploy, "_serve_status", lambda: (state["serve"], "live status"))
    monkeypatch.setattr(deploy, "_run", run)

    deploy._restore_serve_after_failed_apply(route, {})

    assert state["serve"] == {}


def test_failed_apply_endpoint_removal_preserves_concurrent_other_serve_route(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    route = {
        "Web": {
            f"{deploy.TAILNET_DOMAIN}:443": {
                "Handlers": {"/": {"Proxy": "http://127.0.0.1:8787"}}
            }
        }
    }
    state = {"serve": route}

    def run(command: list[str], **_kwargs: object) -> subprocess.CompletedProcess[bytes]:
        assert command == ["tailscale", "serve", "--bg", "8787", "off"]
        assert state["serve"] == route
        state["serve"] = {
            "Web": {
                f"{deploy.TAILNET_DOMAIN}:443": {
                    "Handlers": {"/other": {"Proxy": "http://127.0.0.1:9000"}}
                }
            }
        }
        return subprocess.CompletedProcess(command, 0, b"", b"")

    monkeypatch.setattr(deploy, "_serve_status", lambda: (state["serve"], "live status"))
    monkeypatch.setattr(deploy, "_run", run)

    with pytest.raises(deploy.DeployError, match="did not return to its pre-deployment configuration"):
        deploy._restore_serve_after_failed_apply(route, {})

    assert state["serve"] != {}
    assert state["serve"]["Web"][f"{deploy.TAILNET_DOMAIN}:443"]["Handlers"] == {
        "/other": {"Proxy": "http://127.0.0.1:9000"}
    }


def test_restoring_absent_panel_unit_stops_service_and_confirms_port_closed(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    release_root = tmp_path / "opt" / "panel"
    release_root.mkdir(parents=True)
    unit_path = tmp_path / "etc" / "systemd" / "panel.service"
    unit_path.parent.mkdir(parents=True)
    unit_path.write_bytes(b"new panel unit")
    monkeypatch.setattr(deploy, "RELEASE_ROOT", release_root)
    monkeypatch.setattr(deploy, "UNIT_PATH", unit_path)
    monkeypatch.setattr(deploy, "_current_release", lambda: (None, None))
    monkeypatch.setattr(deploy, "_safe_unit_property", lambda _name: "not-found")
    events: list[str] = []

    def run(command: list[str], **_kwargs: object) -> subprocess.CompletedProcess[bytes]:
        if command[:2] == ["systemctl", "disable"]:
            assert unit_path.exists()
            events.append("stop-service")
        elif command[:2] == ["systemctl", "daemon-reload"]:
            assert not unit_path.exists()
            events.append("reload-without-unit")
        elif command[0] == "ss":
            events.append("listener-check")
        else:
            pytest.fail(f"unexpected command: {command}")
        return subprocess.CompletedProcess(command, 0, b"", b"")

    monkeypatch.setattr(deploy, "_run", run)

    deploy._restore_panel_runtime(None, None, "not-found", "failed", restore_service_state=True)

    assert not unit_path.exists()
    assert events.index("stop-service") < events.index("reload-without-unit")
    assert events.count("listener-check") == 2


def test_restoring_absent_panel_unit_refuses_to_uninstall_while_port_is_open(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    release_root = tmp_path / "opt" / "panel"
    release_root.mkdir(parents=True)
    current_release = release_root / "releases" / ("f" * 64)
    current_release.mkdir(parents=True)
    current_link = release_root / "current"
    current_link.symlink_to(current_release)
    unit_path = tmp_path / "etc" / "systemd" / "panel.service"
    unit_path.parent.mkdir(parents=True)
    unit_path.write_bytes(b"new panel unit")
    monkeypatch.setattr(deploy, "RELEASE_ROOT", release_root)
    monkeypatch.setattr(deploy, "UNIT_PATH", unit_path)
    monkeypatch.setattr(deploy, "_safe_unit_property", lambda _name: "not-found")

    def run(command: list[str], **_kwargs: object) -> subprocess.CompletedProcess[bytes]:
        if command[0] == "ss":
            return subprocess.CompletedProcess(command, 0, b"LISTEN 127.0.0.1:8787", b"")
        if command[:2] == ["systemctl", "disable"]:
            return subprocess.CompletedProcess(command, 0, b"", b"")
        pytest.fail(f"unit/link must not be changed while the listener is open: {command}")

    monkeypatch.setattr(deploy, "_run", run)

    with pytest.raises(deploy.DeployError, match="panel stop was not confirmed.*listener is still open"):
        deploy._restore_panel_runtime(None, None, "not-found", "failed", restore_service_state=True)

    assert unit_path.read_bytes() == b"new panel unit"
    assert current_link.resolve() == current_release


def test_apply_preflight_refusal_never_runs_panel_recovery(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    lock_path = tmp_path / "lock" / "panel.lock"
    lock_path.parent.mkdir(parents=True)
    monkeypatch.setattr(deploy, "_acquire_lock", lambda: os.open(lock_path, os.O_CREAT | os.O_RDWR, 0o600))
    monkeypatch.setattr(deploy, "_base_preflight", lambda: ({"tailnet_ready": False}, {}))
    monkeypatch.setattr(
        deploy,
        "_restore_panel_runtime",
        lambda *_args, **_kwargs: pytest.fail("preflight refusal must not restore or alter runtime"),
    )
    monkeypatch.setattr(
        deploy,
        "_atomic_current",
        lambda *_args, **_kwargs: pytest.fail("preflight refusal must not switch the release link"),
    )

    with pytest.raises(deploy.DeployError, match="deployment rejected before changing panel runtime state"):
        deploy.remote_apply("8" * 64, "a" * 40, _hashes(), "/tmp/unread-archive.tar")
