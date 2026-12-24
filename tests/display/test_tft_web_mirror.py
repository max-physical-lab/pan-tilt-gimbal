from __future__ import annotations

import hashlib
import http.client
import io
import importlib.util
import json
import os
import subprocess
import stat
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
from urllib.request import Request, urlopen

import pytest

ROOT = Path(__file__).parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from gimbal_panel import Handler  # noqa: E402
from tools.release import deploy_tft_status as deploy  # noqa: E402
from tools.release import release_paths  # noqa: E402
from waiting import LONGER_THAN_A_STOP, join  # noqa: E402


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


def test_tft_runtime_package_closure_imports_all_transitive_renderer_modules(tmp_path: Path) -> None:
    assert release_paths.TFT_DISPLAY_PACKAGE_ARTIFACTS == deploy.DISPLAY_PACKAGE_ARTIFACTS
    for artifact in deploy.DISPLAY_PACKAGE_ARTIFACTS:
        relative_path = PurePosixPath(artifact).relative_to("src")
        destination = tmp_path / relative_path
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes((ROOT / artifact).read_bytes())

    environment = {"PYTHONPATH": str(tmp_path), "PYTHONNOUSERSITE": "1"}
    subprocess.run(
        [sys.executable, "-c", "from gimbalctl.display.sources import ImuSseClient, PanRateTracker"],
        check=True,
        cwd=tmp_path,
        env=environment,
        capture_output=True,
        text=True,
    )


def test_shared_tft_operation_lock_is_normalized_and_rejects_symlinks(tmp_path: Path) -> None:
    lock_path = tmp_path / "operation.lock"
    descriptor = deploy._prepare_operation_lock_file(
        lock_path,
        owner_uid=os.geteuid(),
        operator_gid=os.getegid(),
    )
    try:
        info = os.fstat(descriptor)
        assert stat.S_ISREG(info.st_mode)
        assert info.st_nlink == 1
        assert stat.S_IMODE(info.st_mode) == 0o660
        assert info.st_uid == os.geteuid()
        assert info.st_gid == os.getegid()
    finally:
        os.close(descriptor)

    symlink = tmp_path / "unsafe.lock"
    symlink.symlink_to(lock_path)
    with pytest.raises(OSError):
        deploy._prepare_operation_lock_file(
            symlink,
            owner_uid=os.geteuid(),
            operator_gid=os.getegid(),
        )

    hard_link = tmp_path / "linked.lock"
    os.link(lock_path, hard_link)
    with pytest.raises(deploy.DeployError, match="safe regular file"):
        deploy._prepare_operation_lock_file(
            lock_path,
            owner_uid=os.geteuid(),
            operator_gid=os.getegid(),
        )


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


def test_mirror_caps_preview_work_at_ten_hz_and_keeps_one_second_heartbeat() -> None:
    should_publish = display.should_publish_display_mirror

    assert should_publish(False, None, 1.0)
    assert not should_publish(True, 1.0, 1.05)
    assert not should_publish(True, 1.0, 1.099)
    assert should_publish(True, 1.0, 1.1)
    assert not should_publish(False, 1.1, 2.099)
    assert should_publish(False, 1.1, 2.1)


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


def test_panel_retries_brief_atomic_frame_status_skew(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    status_path, frame_path, _old_frame = _write_pair(tmp_path)
    status = json.loads(status_path.read_text(encoding="utf-8"))
    new_rgb = bytes((90, 80, 70)) * (display.WIDTH * display.HEIGHT)
    new_mirror = display.write_display_frame(frame_path, display.WIDTH, display.HEIGHT, new_rgb, 18)
    status["display"]["mirror"].update(new_mirror)
    matching_status = json.dumps(status)
    sleep_calls: list[float] = []

    def finish_atomic_publish(delay: float) -> None:
        sleep_calls.append(delay)
        status_path.write_text(matching_status, encoding="utf-8")

    panel = sys.modules["gimbal_panel"]
    monkeypatch.setattr(panel.time, "sleep", finish_atomic_publish)

    image, metadata = panel.load_display_mirror(status_path, frame_path)

    assert image == frame_path.read_bytes()
    assert metadata["sequence"] == "18"
    assert sleep_calls == [panel.DISPLAY_MIRROR_RETRY_DELAY_SECONDS]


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


def test_fbcon_boot_argument_is_added_idempotently_without_changing_other_options() -> None:
    assert deploy._cmdline_with_fbcon_map(b"console=tty1 rootwait\n") == b"console=tty1 rootwait fbcon=map:1\n"
    assert deploy._cmdline_with_fbcon_map(b"console=tty1 fbcon=map:1\n") == b"console=tty1 fbcon=map:1\n"
    assert deploy._cmdline_with_fbcon_map(b"console=tty1 rootwait") == b"console=tty1 rootwait fbcon=map:1"


@pytest.mark.parametrize(
    "payload",
    [
        b"",
        b"console=tty1\nrootwait\n",
        b"console=tty1 fbcon=map:0\n",
        b"console=tty1 fbcon=map:1 fbcon=map:1\n",
        b"console=tty1 \xff\n",
    ],
)
def test_fbcon_boot_argument_rejects_ambiguous_or_conflicting_cmdline(payload: bytes) -> None:
    with pytest.raises(deploy.DeployError):
        deploy._cmdline_with_fbcon_map(payload)


def test_fbcon_map_one_requires_the_tft_to_be_the_only_registered_fb0(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    proc_fb = tmp_path / "fb"
    monkeypatch.setattr(deploy, "PROC_FB_PATH", proc_fb)
    proc_fb.write_text("0 panel-mipi-dbi-spi\n", encoding="ascii")
    assert deploy._fbcon_map_is_safe_for_tft("/dev/fb0") is True
    assert deploy._fbcon_map_is_safe_for_tft("/dev/fb1") is False

    proc_fb.write_text("0 vc4drmfb\n1 panel-mipi-dbi-spi\n", encoding="ascii")
    assert deploy._fbcon_map_is_safe_for_tft("/dev/fb1") is False


def test_cmdline_boot_state_distinguishes_persisted_from_effective_this_boot(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    cmdline_path = tmp_path / "cmdline.txt"
    active_cmdline = tmp_path / "proc-cmdline"
    cmdline_path.write_bytes(b"console=tty1 rootwait\n")
    active_cmdline.write_text("console=tty1 rootwait\n", encoding="ascii")
    monkeypatch.setattr(deploy, "CMDLINE_PATH", cmdline_path)
    monkeypatch.setattr(deploy, "PROC_CMDLINE_PATH", active_cmdline)
    monkeypatch.setattr(
        deploy,
        "_read_root_file",
        lambda path, maximum_bytes=deploy.MAX_CMDLINE_BYTES: path.read_bytes()
        if path == cmdline_path and path.stat().st_size <= maximum_bytes
        else None,
    )

    state = deploy._cmdline_boot_state()

    assert state["parameter_persisted"] is False
    assert state["parameter_effective"] is False
    assert state["reboot_required"] is True
    assert state["before_sha256"] != state["after_sha256"]


def test_framebuffer_console_state_reads_only_the_framebuffer_vt_binding(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / "vtconsole"
    dummy = root / "vtcon0"
    fb = root / "vtcon1"
    dummy.mkdir(parents=True)
    fb.mkdir()
    (dummy / "name").write_text("(S) dummy device\n", encoding="ascii")
    (dummy / "bind").write_text("1\n", encoding="ascii")
    (fb / "name").write_text("(M) frame buffer device\n", encoding="ascii")
    (fb / "bind").write_text("0\n", encoding="ascii")
    monkeypatch.setattr(deploy, "VTCONSOLE_ROOT", root)

    assert deploy._framebuffer_console_state() == {"path": str(fb), "bound": False}
    (fb / "bind").write_text("1\n", encoding="ascii")
    assert deploy._framebuffer_console_state()["bound"] is True


def test_framebuffer_console_absent_after_boot_exclusion_counts_as_unbound(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / "vtconsole"
    dummy = root / "vtcon0"
    dummy.mkdir(parents=True)
    (dummy / "name").write_text("(S) dummy device\n", encoding="ascii")
    (dummy / "bind").write_text("1\n", encoding="ascii")
    monkeypatch.setattr(deploy, "VTCONSOLE_ROOT", root)

    assert deploy._framebuffer_console_state() == {"path": None, "bound": False}

    for number in (1, 2):
        extra = root / f"vtcon{number}"
        extra.mkdir()
        (extra / "name").write_text("(M) frame buffer device\n", encoding="ascii")
        (extra / "bind").write_text("0\n", encoding="ascii")
    with pytest.raises(deploy.DeployError, match="at most one"):
        deploy._framebuffer_console_state()


@pytest.mark.parametrize(
    ("flags", "writable"),
    [("0100000", False), ("0100001", True), ("0100002", True)],
)
def test_framebuffer_fd_access_mode_is_parsed_as_octal(flags: str, writable: bool) -> None:
    assert deploy._fd_flags_are_writable(flags) is writable


def test_framebuffer_writer_scan_finds_only_writable_descriptors(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / "proc"
    process = root / "4242"
    (process / "fd").mkdir(parents=True)
    (process / "fdinfo").mkdir()
    (process / "fd" / "7").symlink_to("/dev/null")
    (process / "fdinfo" / "7").write_text("pos:\t0\nflags:\t0100002\n", encoding="ascii")
    monkeypatch.setattr(deploy, "PROC_ROOT", root)

    assert deploy._framebuffer_writer_pids("/dev/null") == ["4242"]
    (process / "fdinfo" / "7").write_text("pos:\t0\nflags:\t0100000\n", encoding="ascii")
    assert deploy._framebuffer_writer_pids("/dev/null") == []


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
    assert release_paths.TFT_DISPLAY_PACKAGE_ARTIFACTS == deploy.DISPLAY_PACKAGE_ARTIFACTS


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
    cmdline_path = tmp_path / "boot" / "firmware" / "cmdline.txt"
    proc_cmdline_path = tmp_path / "proc-cmdline"
    vtconsole_root = tmp_path / "sys" / "class" / "vtconsole"
    program_path.parent.mkdir(parents=True)
    unit_path.parent.mkdir(parents=True)
    cmdline_path.parent.mkdir(parents=True)
    cmdline_path.write_bytes(b"console=tty1 vt.global_cursor_default=0\n")
    proc_cmdline_path.write_text("console=tty1 vt.global_cursor_default=0\n", encoding="ascii")
    dummy_vt = vtconsole_root / "vtcon0"
    framebuffer_vt = vtconsole_root / "vtcon1"
    dummy_vt.mkdir(parents=True)
    framebuffer_vt.mkdir()
    (dummy_vt / "name").write_text("(S) dummy device\n", encoding="ascii")
    (dummy_vt / "bind").write_text("1\n", encoding="ascii")
    (framebuffer_vt / "name").write_text("(M) frame buffer device\n", encoding="ascii")
    (framebuffer_vt / "bind").write_text("0\n", encoding="ascii")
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
    monkeypatch.setattr(deploy, "CMDLINE_PATH", cmdline_path)
    monkeypatch.setattr(deploy, "PROC_CMDLINE_PATH", proc_cmdline_path)
    monkeypatch.setattr(deploy, "VTCONSOLE_ROOT", vtconsole_root)
    monkeypatch.setattr(deploy, "_fbcon_map_is_safe_for_tft", lambda _framebuffer: True)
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
            "state": {
                "preserved_units": {},
                "gpio17": "gpio unchanged",
                "framebuffer": "/dev/fb0",
                "cmdline_sha256": hashlib.sha256(cmdline_path.read_bytes()).hexdigest(),
            },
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
    assert cmdline_path.read_bytes() == b"console=tty1 vt.global_cursor_default=0\n"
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
        join(thread)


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
    connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=LONGER_THAN_A_STOP)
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
    connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=LONGER_THAN_A_STOP)

    connection.request("GET", "/api/display/frame", headers={"If-None-Match": f'"other", W/{etag}'})
    response = connection.getresponse()
    try:
        assert response.status == 304
        assert response.read() == b""
    finally:
        connection.close()


def test_panel_mirror_is_truthfully_labeled_and_module_is_present() -> None:
    display_card = (ROOT / "web" / "system" / "display-card.mjs").read_text(encoding="utf-8")

    assert "Pi 螢幕輸出" in display_card
    assert "alt: 'Pi TFT 顯示程式輸出的畫面預覽'" in display_card
    assert "螢幕本身不會回傳畫面" not in display_card
    assert "id: 'tft-mirror-state'" in display_card
    assert "id: 'tft-mirror-image'" in display_card
    assert (ROOT / "web" / "system" / "display-mirror.mjs").is_file()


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
    connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=LONGER_THAN_A_STOP)
    connection.request("POST", "/api/display/frame", body=b"{}", headers={"Content-Type": "application/json"})
    response = connection.getresponse()
    try:
        assert response.status == 405
        assert response.headers["Allow"] == "GET"
    finally:
        response.read()
        connection.close()


def test_panel_mirror_failures_carry_a_stable_reason_for_the_ui(tmp_path: Path) -> None:
    panel = __import__("gimbal_panel")
    stale_status, stale_frame, _expected = _write_pair(
        tmp_path / "stale",
        heartbeat_monotonic_ns=time.monotonic_ns() - 30_000_000_000,
    )
    with pytest.raises(panel.DisplayMirrorUnavailable) as stale:
        panel.load_display_mirror(stale_status, stale_frame)
    assert stale.value.reason == "stale"

    with pytest.raises(panel.DisplayMirrorUnavailable) as missing:
        panel.load_display_mirror(tmp_path / "missing.json", tmp_path / "missing.png")
    assert missing.value.reason == "not_ready"

    bad_status, bad_frame, _expected = _write_pair(tmp_path / "bad")
    payload = json.loads(bad_status.read_text(encoding="utf-8"))
    payload["display"]["mirror"]["source"] = "framebuffer"
    bad_status.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(panel.DisplayMirrorUnavailable) as invalid:
        panel.load_display_mirror(bad_status, bad_frame)
    assert invalid.value.reason == "invalid"

    skew_status, skew_frame, _expected = _write_pair(tmp_path / "skew")
    skew_frame.write_bytes(display.encode_rgb_png(display.WIDTH, display.HEIGHT, bytes(3) * (display.WIDTH * display.HEIGHT)))
    with pytest.raises(panel.DisplayMirrorUnavailable) as skew:
        panel.load_display_mirror(skew_status, skew_frame)
    assert skew.value.reason == "syncing"


def test_panel_http_failure_body_names_the_reason(panel_server) -> None:
    server, _expected, status_path = panel_server
    payload = json.loads(status_path.read_text(encoding="utf-8"))
    payload["display"]["mirror"]["heartbeat_monotonic_ns"] = time.monotonic_ns() - 30_000_000_000
    status_path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(HTTPError) as error:
        urlopen(f"http://127.0.0.1:{server.server_port}/api/display/frame")
    assert error.value.code == 503
    body = json.loads(error.value.read())
    error.value.close()
    assert body["reason"] == "stale"
    assert error.value.headers["Cache-Control"] == "no-store"


def test_panel_never_answers_not_modified_for_a_stale_frame(panel_server) -> None:
    server, expected, status_path = panel_server
    etag = f'"{hashlib.sha256(expected).hexdigest()}"'
    payload = json.loads(status_path.read_text(encoding="utf-8"))
    payload["display"]["mirror"]["heartbeat_monotonic_ns"] = time.monotonic_ns() - 30_000_000_000
    status_path.write_text(json.dumps(payload), encoding="utf-8")
    request = Request(f"http://127.0.0.1:{server.server_port}/api/display/frame", headers={"If-None-Match": etag})
    with pytest.raises(HTTPError) as error:
        urlopen(request)
    error.value.close()
    assert error.value.code == 503
