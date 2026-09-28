from __future__ import annotations

import hashlib
import http.client
import io
import importlib.util
import json
import struct
import sys
import tarfile
import threading
import time
import zlib
from datetime import datetime, timedelta, timezone
from http.server import ThreadingHTTPServer
from pathlib import Path, PurePosixPath
from urllib.error import HTTPError
from urllib.request import urlopen

import pytest

ROOT = Path(__file__).parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from gimbal_panel import Handler  # noqa: E402
from tools import gimbal_tft_status_deploy as deploy  # noqa: E402
from tools import gimbal_release as release  # noqa: E402


_SPEC = importlib.util.spec_from_file_location("gimbal_tft_display_mirror_test", ROOT / "tools" / "gimbal_tft_display.py")
assert _SPEC is not None and _SPEC.loader is not None
display = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = display
_SPEC.loader.exec_module(display)


def _png_chunks(payload: bytes) -> list[tuple[bytes, bytes]]:
    assert payload.startswith(display.PNG_SIGNATURE)
    chunks = []
    offset = len(display.PNG_SIGNATURE)
    while offset < len(payload):
        length = struct.unpack(">I", payload[offset : offset + 4])[0]
        kind = payload[offset + 4 : offset + 8]
        data = payload[offset + 8 : offset + 8 + length]
        checksum = struct.unpack(">I", payload[offset + 8 + length : offset + 12 + length])[0]
        assert zlib.crc32(kind + data) & 0xFFFFFFFF == checksum
        chunks.append((kind, data))
        offset += length + 12
        if kind == b"IEND":
            break
    assert offset == len(payload)
    return chunks


def _write_pair(
    directory: Path,
    *,
    rendered_at: datetime | None = None,
    heartbeat_at: datetime | None = None,
    heartbeat_monotonic_ns: int | None = None,
) -> tuple[Path, Path, bytes]:
    status_path = directory / "status.json"
    frame_path = directory / "frame.png"
    rgb = bytes((12, 34, 56)) * (display.WIDTH * display.HEIGHT)
    frame_metadata = display.write_display_frame(frame_path, display.WIDTH, display.HEIGHT, rgb, 17)
    status = {
        "runtime_release": {"release_id": "release-for-test"},
        "display": {
            "state": "rendered",
            "width": display.WIDTH,
            "height": display.HEIGHT,
            "render_count": 17,
            "mirror": {
                **frame_metadata,
                "rendered_at": (rendered_at or datetime.now().astimezone()).isoformat(),
                "heartbeat_at": (heartbeat_at or datetime.now().astimezone()).isoformat(),
                **(
                    {"heartbeat_monotonic_ns": heartbeat_monotonic_ns}
                    if heartbeat_monotonic_ns is not None
                    else {}
                ),
            },
        },
    }
    status_path.write_text(json.dumps(status), encoding="utf-8")
    return status_path, frame_path, frame_path.read_bytes()


def test_rgb_png_has_valid_dimensions_crc_and_lossless_rgb_data() -> None:
    rgb = bytes((1, 2, 3, 250, 128, 10))
    payload = display.encode_rgb_png(2, 1, rgb)
    chunks = _png_chunks(payload)

    assert [kind for kind, _data in chunks] == [b"IHDR", b"IDAT", b"IEND"]
    assert struct.unpack(">IIBBBBB", chunks[0][1]) == (2, 1, 8, 2, 0, 0, 0)
    assert zlib.decompress(chunks[1][1]) == b"\x00" + rgb


def test_rgb_png_rejects_mismatched_dimensions() -> None:
    with pytest.raises(ValueError, match="dimensions"):
        display.encode_rgb_png(2, 2, bytes(11))


def test_display_frame_is_published_atomically_with_digest_and_sequence(tmp_path: Path) -> None:
    frame_path = tmp_path / "run" / "frame.png"
    rgb = bytes((8, 9, 10)) * (display.WIDTH * display.HEIGHT)

    metadata = display.write_display_frame(frame_path, display.WIDTH, display.HEIGHT, rgb, 42)

    payload = frame_path.read_bytes()
    assert metadata["sequence"] == 42
    assert metadata["sha256"] == hashlib.sha256(payload).hexdigest()
    assert metadata["bytes"] == len(payload)
    assert metadata["rendered_at"]
    assert metadata["heartbeat_at"] == metadata["rendered_at"]
    assert isinstance(metadata["heartbeat_monotonic_ns"], int)
    assert not list(frame_path.parent.glob("*.tmp"))


def test_mirror_caps_preview_work_at_four_hz_and_keeps_one_second_heartbeat() -> None:
    should_publish = display.should_publish_display_mirror

    assert should_publish(False, None, 1.0)
    assert not should_publish(True, 1.0, 1.1)
    assert not should_publish(True, 1.0, 1.24)
    assert should_publish(True, 1.0, 1.25)
    assert not should_publish(False, 1.25, 2.24)
    assert should_publish(False, 1.25, 2.25)


def test_unchanged_preview_refreshes_liveness_without_changing_image_identity() -> None:
    original = {
        "sequence": 17,
        "sha256": "a" * 64,
        "bytes": 123,
        "source": "renderer-output",
        "rendered_at": "2026-09-28T00:00:00+00:00",
        "heartbeat_at": "2026-09-28T00:00:00+00:00",
        "heartbeat_monotonic_ns": 10,
    }

    refreshed = display.refresh_display_frame_liveness(
        original,
        now=datetime(2026, 9, 28, 1, 2, 3, 456000, tzinfo=timezone.utc),
        now_monotonic_ns=20,
    )

    assert refreshed == {
        **original,
        "heartbeat_at": "2026-09-28T01:02:03.456+00:00",
        "heartbeat_monotonic_ns": 20,
    }
    assert refreshed["rendered_at"] == "2026-09-28T00:00:00+00:00"
    assert original["heartbeat_at"] == "2026-09-28T00:00:00+00:00"


def test_release_adapter_uses_monotonic_heartbeat_not_wall_clock_for_liveness() -> None:
    current = {
        "mirror": {
            "source": "renderer-output",
            "rendered_at": (datetime.now(timezone.utc) + timedelta(hours=1)).isoformat(),
            "heartbeat_at": (datetime.now(timezone.utc) + timedelta(hours=1)).isoformat(),
            "heartbeat_monotonic_ns": time.monotonic_ns(),
        }
    }

    assert deploy._frame_is_fresh(current)
    current["mirror"]["source"] = "framebuffer"
    assert not deploy._frame_is_fresh(current)


def test_tft_preflight_proves_frame_progress_without_wall_clock(monkeypatch: pytest.MonkeyPatch) -> None:
    baseline = {"state": "rendered", "width": 240, "height": 320, "render_count": 10}
    monkeypatch.setattr(deploy.time, "sleep", lambda _seconds: None)
    monkeypatch.setattr(
        deploy,
        "_status_snapshot",
        lambda: {"display": {**baseline, "render_count": 11, "last_rendered_at": "clock moved backwards"}},
    )

    assert deploy._frame_is_advancing(baseline)


def test_tft_preflight_rejects_a_stalled_frame_counter(monkeypatch: pytest.MonkeyPatch) -> None:
    baseline = {"state": "rendered", "width": 240, "height": 320, "render_count": 10}
    monkeypatch.setattr(deploy.time, "sleep", lambda _seconds: None)
    monkeypatch.setattr(deploy, "_status_snapshot", lambda: {"display": baseline})

    assert not deploy._frame_is_advancing(baseline, polls=2)


def test_release_adapter_retries_atomic_status_frame_replacement_race(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    old_frame = display.encode_rgb_png(240, 320, bytes((1, 2, 3)) * (240 * 320))
    new_frame = display.encode_rgb_png(240, 320, bytes((4, 5, 6)) * (240 * 320))

    def snapshot(frame: bytes, sequence: int) -> dict[str, object]:
        timestamp = datetime.now(timezone.utc).isoformat()
        return {
            "display": {
                "state": "rendered",
                "width": 240,
                "height": 320,
                "mirror": {
                    "sequence": sequence,
                    "sha256": hashlib.sha256(frame).hexdigest(),
                    "source": "renderer-output",
                    "rendered_at": timestamp,
                    "heartbeat_at": timestamp,
                    "heartbeat_monotonic_ns": time.monotonic_ns(),
                },
            }
        }

    old_status = snapshot(old_frame, 17)
    new_status = snapshot(new_frame, 18)
    statuses = iter((old_status, new_status, new_status, new_status))
    monkeypatch.setattr(deploy, "_status_snapshot", lambda: next(statuses))
    monkeypatch.setattr(deploy, "_read_runtime_file", lambda _path, _maximum: new_frame)
    monkeypatch.setattr(deploy.time, "sleep", lambda _seconds: None)

    result, frame = deploy._display_frame_snapshot()

    assert frame == new_frame
    assert result["display"]["mirror"]["sequence"] == 18


def test_release_adapter_rejects_missing_monotonic_heartbeat() -> None:
    current = {
        "mirror": {
            "source": "renderer-output",
            "rendered_at": datetime.now(timezone.utc).isoformat(),
            "heartbeat_at": datetime.now(timezone.utc).isoformat(),
        }
    }

    assert not deploy._frame_is_fresh(current)


def test_panel_mirror_reads_only_fresh_matching_frame(tmp_path: Path) -> None:
    status_path, frame_path, expected = _write_pair(tmp_path)

    image, metadata = __import__("gimbal_panel").load_display_mirror(status_path, frame_path)

    assert image == expected
    assert metadata["sequence"] == "17"
    assert metadata["release_id"] == "release-for-test"
    assert metadata["source"] == "renderer-output"


def test_panel_mirror_rejects_stale_or_mismatched_frame(tmp_path: Path) -> None:
    status_path, frame_path, _expected = _write_pair(
        tmp_path,
        rendered_at=datetime.now(timezone.utc) - timedelta(seconds=30),
        heartbeat_at=datetime.now(timezone.utc) - timedelta(seconds=30),
        heartbeat_monotonic_ns=time.monotonic_ns() - 30_000_000_000,
    )
    with pytest.raises(RuntimeError, match="螢幕影像"):
        __import__("gimbal_panel").load_display_mirror(status_path, frame_path)


def test_panel_accepts_fresh_renderer_after_wall_clock_steps_forward(tmp_path: Path) -> None:
    future = datetime.now(timezone.utc) + timedelta(hours=1)
    status_path, frame_path, expected = _write_pair(
        tmp_path,
        rendered_at=future,
        heartbeat_at=future,
    )

    image, _metadata = __import__("gimbal_panel").load_display_mirror(status_path, frame_path)

    assert image == expected


def test_panel_rejects_preview_with_unrecognized_source_metadata(tmp_path: Path) -> None:
    status_path, frame_path, _expected = _write_pair(tmp_path)
    status = json.loads(status_path.read_text(encoding="utf-8"))
    status["display"]["mirror"]["source"] = "framebuffer"
    status_path.write_text(json.dumps(status), encoding="utf-8")

    with pytest.raises(RuntimeError, match="螢幕影像"):
        __import__("gimbal_panel").load_display_mirror(status_path, frame_path)


def test_panel_mirror_rejects_png_dimensions_that_do_not_match_tft(tmp_path: Path) -> None:
    status_path, frame_path, _expected = _write_pair(tmp_path)
    wrong_frame = display.encode_rgb_png(1, 1, bytes((1, 2, 3)))
    frame_path.write_bytes(wrong_frame)
    status = json.loads(status_path.read_text(encoding="utf-8"))
    status["display"]["mirror"]["sha256"] = hashlib.sha256(wrong_frame).hexdigest()
    status_path.write_text(json.dumps(status), encoding="utf-8")

    with pytest.raises(RuntimeError, match="螢幕影像"):
        __import__("gimbal_panel").load_display_mirror(status_path, frame_path)


def _write_tft_archive(path: Path, files: dict[str, bytes]) -> dict[str, str]:
    with tarfile.open(path, "w") as archive:
        directories = {
            str(parent)
            for name in files
            for parent in PurePosixPath(name).parents
            if str(parent) != "."
        }
        for directory in sorted(directories):
            member = tarfile.TarInfo(f"{directory}/")
            member.type = tarfile.DIRTYPE
            member.mode = 0o755
            archive.addfile(member)
        for name, payload in files.items():
            member = tarfile.TarInfo(name)
            member.size = len(payload)
            member.mode = 0o644
            archive.addfile(member, io.BytesIO(payload))
    return {name: hashlib.sha256(payload).hexdigest() for name, payload in files.items()}


def test_tft_release_identity_and_artifact_allowlist_are_exact() -> None:
    hashes = {name: hashlib.sha256(name.encode()).hexdigest() for name in deploy.ARTIFACT_PATHS}
    release_id = deploy.release_identity("a" * 40, hashes, "b" * 64, "c" * 64)

    assert release_id == deploy.release_identity("a" * 40, hashes, "b" * 64, "c" * 64)
    assert release_id != deploy.release_identity("a" * 40, hashes, "b" * 64, "d" * 64)
    assert deploy._parse_artifacts([f"{name}={hashes[name]}" for name in deploy.ARTIFACT_PATHS]) == hashes
    with pytest.raises(deploy.DeployError, match="exact reviewed file set"):
        deploy._parse_artifacts([f"{name}={hashes[name]}" for name in deploy.ARTIFACT_PATHS[:-1]])


def test_tft_package_hash_covers_every_runtime_module() -> None:
    hashes = {name: hashlib.sha256(name.encode()).hexdigest() for name in deploy.ARTIFACT_PATHS}

    package_hash = deploy.display_package_sha256(hashes)

    expected = hashlib.sha256("".join(
        f"{path}={hashes[path]}\n" for path in deploy.DISPLAY_PACKAGE_ARTIFACTS
    ).encode("ascii")).hexdigest()
    assert package_hash == expected
    assert set(deploy.DISPLAY_PACKAGE_ARTIFACTS).issubset(deploy.ARTIFACT_PATHS)
    assert release.TFT_DISPLAY_PACKAGE_ARTIFACTS == deploy.DISPLAY_PACKAGE_ARTIFACTS


def test_renderer_reports_the_same_package_hash_as_the_release_adapter() -> None:
    root = ROOT
    hashes = {
        path: hashlib.sha256((root / path).read_bytes()).hexdigest()
        for path in deploy.DISPLAY_PACKAGE_ARTIFACTS
    }

    identity = display.runtime_release_identity()

    assert identity["package_artifact_sha256"] == deploy.display_package_sha256(hashes)


def test_tft_dropin_accepts_legacy_and_pins_package_import_path(monkeypatch: pytest.MonkeyPatch) -> None:
    rid = "a" * 64
    entry_hash = "b" * 64
    package_hash = "c" * 64
    monkeypatch.setattr(deploy, "RELEASES_ROOT", Path("/opt/gimbal/releases"))
    legacy = (
        f"[Service]\nEnvironment=GIMBAL_RELEASE_ID={rid}\n"
        f"Environment=GIMBAL_RELEASE_ARTIFACT_SHA256={entry_hash}\n"
    ).encode("ascii")
    current = (
        f"[Service]\nEnvironment=GIMBAL_RELEASE_ID={rid}\n"
        f"Environment=GIMBAL_RELEASE_ARTIFACT_SHA256={entry_hash}\n"
        f"Environment=GIMBAL_RELEASE_PACKAGE_SHA256={package_hash}\n"
        f"Environment=PYTHONPATH=/opt/gimbal/releases/{rid}/src\n"
    ).encode("ascii")

    assert deploy._dropin_identity(legacy) == (rid, entry_hash, None, None, True)
    assert deploy._dropin_identity(current) == (
        rid, entry_hash, package_hash, f"/opt/gimbal/releases/{rid}/src", True
    )
    assert not deploy._dropin_identity(current.replace(b"/src", b"/tmp"))[-1]
    assert not deploy._dropin_identity(current.replace(package_hash.encode(), b"bad"))[-1]


def test_tft_release_archive_is_staged_atomically(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    files = {name: f"source:{name}".encode() for name in deploy.ARTIFACT_PATHS}
    archive = tmp_path / "bundle.tar"
    hashes = _write_tft_archive(archive, files)
    release_root = tmp_path / "releases"
    monkeypatch.setattr(deploy, "RELEASES_ROOT", release_root)
    release_path = release_root / ("c" * 64)

    extracted = deploy._extract_archive(str(archive), release_path, hashes)

    assert extracted == files
    assert {name: (release_path / name).read_bytes() for name in files} == files
    assert not list(release_root.glob(".*"))
    assert (release_path / "src").stat().st_mode & 0o777 == 0o755
    assert (release_path / "src/gimbalctl/display").stat().st_mode & 0o777 == 0o755


def test_failed_tft_apply_restores_runtime_and_allows_same_release_retry(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    files = {name: f"source:{name}".encode() for name in deploy.ARTIFACT_PATHS}
    archive = tmp_path / "bundle.tar"
    hashes = _write_tft_archive(archive, files)
    previous_renderer_hash = "b" * 64
    previous_unit_hash = "c" * 64
    commit = "a" * 40
    release_id = deploy.release_identity(commit, hashes, previous_renderer_hash, previous_unit_hash)
    release_root = tmp_path / "opt" / "releases"
    program_path = tmp_path / "usr" / "local" / "sbin" / "renderer"
    unit_path = tmp_path / "etc" / "systemd" / "display.service"
    dropin_path = tmp_path / "etc" / "systemd" / "display.service.d" / "95-release.conf"
    program_path.parent.mkdir(parents=True)
    unit_path.parent.mkdir(parents=True)
    old_program = b"old renderer"
    old_unit = b"old unit"
    program_path.write_bytes(old_program)
    unit_path.write_bytes(old_unit)
    monkeypatch.setattr(deploy, "RELEASES_ROOT", release_root)
    monkeypatch.setattr(deploy, "BACKUP_ROOT", tmp_path / "backups")
    monkeypatch.setattr(deploy, "STATE_ROOT", tmp_path / "state")
    monkeypatch.setattr(deploy, "PROGRAM_PATH", program_path)
    monkeypatch.setattr(deploy, "UNIT_PATH", unit_path)
    monkeypatch.setattr(deploy, "DROPIN_PATH", dropin_path)
    monkeypatch.setattr(
        deploy,
        "_read_root_file",
        lambda path, maximum_bytes=deploy.MAX_ARTIFACT_BYTES: path.read_bytes() if path.is_file() else None,
    )
    monkeypatch.setattr(
        deploy,
        "_preflight_snapshot",
        lambda _unit_hash, _renderer_hash: {
            "checks": {"ready": True},
            "state": {"preserved_units": {}, "gpio17": "gpio unchanged"},
        },
    )
    monkeypatch.setattr(
        deploy,
        "_status_snapshot",
        lambda: {"display": {"state": "rendered", "mirror": {"sequence": 7}}},
    )
    candidate_restart_failed = False

    def fail_candidate_restart(args: list[str], *, timeout: float = 10) -> str:
        nonlocal candidate_restart_failed
        del timeout
        if args == ["systemctl", "restart", deploy.DISPLAY_UNIT] and not candidate_restart_failed:
            candidate_restart_failed = True
            raise deploy.DeployError("simulated candidate restart failure")
        return ""

    monkeypatch.setattr(deploy, "_run_checked", fail_candidate_restart)

    with pytest.raises(deploy.DeployError, match="simulated candidate restart failure"):
        deploy.remote_apply(
            release_id,
            commit,
            previous_renderer_hash,
            previous_unit_hash,
            hashes,
            str(archive),
        )

    assert candidate_restart_failed
    assert program_path.read_bytes() == old_program
    assert unit_path.read_bytes() == old_unit
    assert not (release_root / release_id).exists()

    retry_path = release_root / release_id
    deploy._extract_archive(str(archive), retry_path, hashes)
    assert retry_path.is_dir()


def test_tft_release_archive_accepts_the_named_ssh_upload_owner(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    files = {name: f"source:{name}".encode() for name in deploy.ARTIFACT_PATHS}
    archive = tmp_path / "bundle.tar"
    hashes = _write_tft_archive(archive, files)
    upload_uid = archive.stat().st_uid
    monkeypatch.setattr(deploy.os, "geteuid", lambda: 0)
    monkeypatch.setattr(deploy.pwd, "getpwnam", lambda _name: type("Account", (), {"pw_uid": upload_uid})())
    release_root = tmp_path / "releases"
    monkeypatch.setattr(deploy, "RELEASES_ROOT", release_root)

    extracted = deploy._extract_archive(str(archive), release_root / ("e" * 64), hashes)

    assert extracted == files


def test_tft_release_archive_rejects_symlinks(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    archive = tmp_path / "bundle.tar"
    _write_tft_archive(archive, {name: b"content" for name in deploy.ARTIFACT_PATHS})
    archive_link = tmp_path / "bundle-link.tar"
    archive_link.symlink_to(archive)
    release_root = tmp_path / "releases"
    monkeypatch.setattr(deploy, "RELEASES_ROOT", release_root)

    with pytest.raises(deploy.DeployError, match="safely readable"):
        deploy._extract_archive(str(archive_link), release_root / ("f" * 64), {})

    assert not release_root.exists()


def test_tft_release_archive_rejects_unapproved_directories(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    archive = tmp_path / "bundle.tar"
    files = {name: f"source:{name}".encode() for name in deploy.ARTIFACT_PATHS}
    _write_tft_archive(archive, files)
    with tarfile.open(archive, "a") as bundle:
        extra = tarfile.TarInfo("src/attacker/")
        extra.type = tarfile.DIRTYPE
        extra.mode = 0o755
        bundle.addfile(extra)
    release_root = tmp_path / "releases"
    monkeypatch.setattr(deploy, "RELEASES_ROOT", release_root)

    with pytest.raises(deploy.DeployError, match="unapproved or unsafe directory"):
        deploy._extract_archive(
            str(archive), release_root / ("a" * 64),
            {name: hashlib.sha256(payload).hexdigest() for name, payload in files.items()},
        )

    assert not release_root.exists()


def test_tft_release_archive_failure_leaves_no_partial_release(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    files = {name: f"source:{name}".encode() for name in deploy.ARTIFACT_PATHS}
    archive = tmp_path / "bundle.tar"
    hashes = _write_tft_archive(archive, files)
    release_root = tmp_path / "releases"
    monkeypatch.setattr(deploy, "RELEASES_ROOT", release_root)
    original_atomic_write = deploy._atomic_write
    calls = 0

    def fail_during_stage(path: Path, payload: bytes, mode: int) -> None:
        nonlocal calls
        calls += 1
        if calls == 2:
            raise OSError("simulated staging failure")
        original_atomic_write(path, payload, mode)

    monkeypatch.setattr(deploy, "_atomic_write", fail_during_stage)
    with pytest.raises(OSError, match="simulated staging failure"):
        deploy._extract_archive(str(archive), release_root / ("d" * 64), hashes)

    assert not list(release_root.iterdir())

    status_path, frame_path, _expected = _write_pair(tmp_path / "mismatch")
    frame_path.write_bytes(b"not the published frame")
    with pytest.raises(RuntimeError, match="螢幕影像"):
        __import__("gimbal_panel").load_display_mirror(status_path, frame_path)


@pytest.fixture
def panel_server(tmp_path: Path):
    status_path, frame_path, expected = _write_pair(tmp_path)
    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.display_status_path = status_path
    server.display_frame_path = frame_path
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield server, expected, status_path
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_panel_serves_frame_with_cache_busting_and_runtime_headers(panel_server) -> None:
    server, expected, _status_path = panel_server
    with urlopen(f"http://127.0.0.1:{server.server_port}/api/display/frame") as response:
        assert response.status == 200
        assert response.headers["Content-Type"] == "image/png"
        assert response.headers["Cache-Control"] == "no-store, no-cache, must-revalidate"
        assert response.headers["X-Display-Sequence"] == "17"
        assert response.headers["X-Display-Source"] == "renderer-output"
        assert response.headers["X-Display-Rendered-At"]
        assert response.headers["X-Display-Heartbeat-At"]
        assert response.headers["X-Display-Release-ID"] == "release-for-test"
        assert response.headers["ETag"] == f'"{hashlib.sha256(expected).hexdigest()}"'
        assert response.read() == expected


def test_panel_returns_not_modified_for_a_matching_frame_etag(panel_server) -> None:
    server, expected, _status_path = panel_server
    connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=2)
    connection.request("GET", "/api/display/frame")
    first = connection.getresponse()
    etag = first.getheader("ETag")
    first.read()
    assert first.status == 200
    assert etag == f'"{hashlib.sha256(expected).hexdigest()}"'

    connection.request("GET", "/api/display/frame", headers={"If-None-Match": etag})
    unchanged = connection.getresponse()
    try:
        assert unchanged.status == 304
        assert unchanged.getheader("ETag") == etag
        assert unchanged.getheader("X-Display-Sequence") == "17"
        assert unchanged.getheader("X-Display-Source") == "renderer-output"
        assert unchanged.getheader("X-Display-Rendered-At")
        assert unchanged.getheader("X-Display-Heartbeat-At")
        assert unchanged.read() == b""
    finally:
        connection.close()


def test_panel_uses_weak_comparison_for_get_if_none_match(panel_server) -> None:
    server, expected, _status_path = panel_server
    etag = f'"{hashlib.sha256(expected).hexdigest()}"'
    connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=2)

    connection.request("GET", "/api/display/frame", headers={"If-None-Match": f'"other", W/{etag}'})
    response = connection.getresponse()
    try:
        assert response.status == 304
        assert response.read() == b""
    finally:
        connection.close()


def test_panel_mirror_is_truthfully_labeled_and_polled_four_times_per_second() -> None:
    html = (ROOT / "web" / "gimbal_panel.html").read_text(encoding="utf-8")

    assert "螢幕輸出預覽" in html
    assert "這是顯示程式送出的畫面；螢幕本身不會回傳畫面。" in html
    assert "X-Display-Source" in html
    assert "response.headers.get('X-Display-Source') !== 'renderer-output'" in html
    assert "X-Display-Heartbeat-At" in html
    assert "即時預覽" in html
    assert "已同步" not in html
    assert "If-None-Match" in html
    assert "setTimeout(refreshTftMirror, 250)" in html
    assert "performance.now() - tftMirrorLastUpdate <= 5000" in html


def test_panel_refuses_to_serve_stale_framebuffer_snapshot(panel_server) -> None:
    server, _expected, status_path = panel_server
    payload = json.loads(status_path.read_text(encoding="utf-8"))
    payload["display"]["mirror"]["heartbeat_at"] = (
        datetime.now(timezone.utc) - timedelta(seconds=30)
    ).isoformat()
    payload["display"]["mirror"]["heartbeat_monotonic_ns"] = time.monotonic_ns() - 30_000_000_000
    status_path.write_text(json.dumps(payload), encoding="utf-8")

    with pytest.raises(HTTPError) as error:
        urlopen(f"http://127.0.0.1:{server.server_port}/api/display/frame")

    assert error.value.code == 503
    assert json.loads(error.value.read())["status"] == "unavailable"


def test_panel_rejects_unknown_methods_for_read_only_mirror(panel_server) -> None:
    server, _expected, _status_path = panel_server
    connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=2)
    connection.request("POST", "/api/display/frame", body=b"{}", headers={"Content-Type": "application/json"})
    response = connection.getresponse()
    try:
        assert response.status == 405
        assert response.headers["Allow"] == "GET"
    finally:
        response.read()
        connection.close()
