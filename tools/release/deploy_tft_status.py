#!/usr/bin/env python3
"""Release the TFT renderer with a narrow, backed-up Lyra-only service restart."""

from __future__ import annotations

import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import hashlib
import io
import json
import os
from pathlib import Path, PurePosixPath
import pwd
import re
import shutil
import stat
import subprocess
import sys
import tarfile
import tempfile
import time
from typing import Any, Iterator


TARGET = "chenliangyu@100.99.30.38"
HOST = "Lyra"
DISPLAY_UNIT = "pan-tilt-gimbal-tft-display.service"
BACKLIGHT_UNIT = "pan-tilt-gimbal-tft-backlight.service"
RELEASE_ROOT = Path("/opt/pan-tilt-gimbal-tft-display")
RELEASES_ROOT = RELEASE_ROOT / "releases"
BACKUP_ROOT = Path("/var/backups/pan-tilt-gimbal-tft-status")
STATE_ROOT = Path("/var/lib/pan-tilt-gimbal-tft-status")
DROPIN_PATH = Path("/etc/systemd/system/pan-tilt-gimbal-tft-display.service.d/95-release.conf")
PROGRAM_PATH = Path("/usr/local/sbin/pan-tilt-gimbal-tft-display")
UNIT_PATH = Path("/etc/systemd/system/pan-tilt-gimbal-tft-display.service")
STATUS_PATH = Path("/run/pan-tilt-gimbal-tft-display/status.json")
FRAME_PATH = Path("/run/pan-tilt-gimbal-tft-display/frame.png")
LOCK_PATH = Path("/run/lock/pan-tilt-gimbal-tft-operation.lock")
CMDLINE_PATH = Path("/boot/firmware/cmdline.txt")
PROC_CMDLINE_PATH = Path("/proc/cmdline")
PROC_FB_PATH = Path("/proc/fb")
PROC_ROOT = Path("/proc")
VTCONSOLE_ROOT = Path("/sys/class/vtconsole")
FBCON_MAP_ARGUMENT = "fbcon=map:1"
DISPLAY_PACKAGE_ARTIFACTS = (
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/telemetry/__init__.py",
    "src/gimbalctl/telemetry/imu_sse.py",
    "src/gimbalctl/display/__init__.py",
    "src/gimbalctl/display/attitude.py",
    "src/gimbalctl/display/canvas.py",
    "src/gimbalctl/display/history.py",
    "src/gimbalctl/display/layout.py",
    "src/gimbalctl/display/model.py",
    "src/gimbalctl/display/runtime.py",
    "src/gimbalctl/display/scaling.py",
    "src/gimbalctl/display/sources.py",
    "src/gimbalctl/display/widgets.py",
)
ARTIFACT_PATHS = (
    "tools/gimbal_tft_display.py",
    "tools/release/deploy_tft_status.py",
    "deploy/units/pan-tilt-gimbal-tft-display.service",
    *DISPLAY_PACKAGE_ARTIFACTS,
)
PRESERVED_UNITS = (
    "pan-tilt-gimbal-api.service",
    "pan-tilt-gimbal-control.service",
    "pan-tilt-gimbal-imu-observer.service",
    "p900-fan-api.service",
    "pan-tilt-gimbal-panel.service",
    BACKLIGHT_UNIT,
    "p900-gpio-safe-off.service",
)
MAX_ARCHIVE_BYTES = 4 * 1024 * 1024
MAX_ARTIFACT_BYTES = 2 * 1024 * 1024
MAX_FRAME_BYTES = 512 * 1024
MAX_CMDLINE_BYTES = 16 * 1024
APPROVED_ARCHIVE_DIRECTORIES = frozenset(
    str(parent)
    for artifact in ARTIFACT_PATHS
    for parent in PurePosixPath(artifact).parents
    if str(parent) != "."
)
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
COMMIT_RE = re.compile(r"^(?:[0-9a-f]{40}|[0-9a-f]{64})$")
RELEASE_RE = SHA256_RE
RECORD_SCHEMA = "pan-tilt-gimbal-tft-status-release.v1"


class DeployError(RuntimeError):
    """A fail-closed TFT release operation error."""


def _prepare_operation_lock_file(path: Path, *, owner_uid: int, operator_gid: int) -> int:
    flags = os.O_CREAT | os.O_RDWR | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    descriptor = os.open(path, flags, 0o660)
    try:
        info = os.fstat(descriptor)
        if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
            raise DeployError("TFT shared operation lock is not a safe regular file")
        os.fchown(descriptor, owner_uid, operator_gid)
        os.fchmod(descriptor, 0o660)
        info = os.fstat(descriptor)
        if (
            info.st_uid != owner_uid
            or info.st_gid != operator_gid
            or stat.S_IMODE(info.st_mode) != 0o660
        ):
            raise DeployError("TFT shared operation lock permissions could not be normalized")
        return descriptor
    except BaseException:
        os.close(descriptor)
        raise


@contextmanager
def _release_lock() -> Iterator[None]:
    if os.geteuid() != 0:
        raise DeployError("TFT release adapter must run as root to prepare the shared lock")
    LOCK_PATH.parent.mkdir(parents=True, exist_ok=True)
    try:
        operator_gid = pwd.getpwnam(TARGET.partition("@")[0]).pw_gid
    except KeyError as error:
        raise DeployError("TFT release operator account is missing") from error
    descriptor = _prepare_operation_lock_file(LOCK_PATH, owner_uid=0, operator_gid=operator_gid)
    try:
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as error:
            raise DeployError("another TFT display release is already running") from error
        yield
    finally:
        os.close(descriptor)


def _run(args: list[str], *, timeout: float = 10, input_bytes: bytes | None = None) -> subprocess.CompletedProcess[bytes]:
    try:
        return subprocess.run(args, input=input_bytes, capture_output=True, timeout=timeout, check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise DeployError(f"command failed to run: {args[0]}: {error}") from error


def _command_text(args: list[str], *, timeout: float = 10) -> str:
    result = _run(args, timeout=timeout)
    if result.returncode:
        raise DeployError(f"{args[0]} failed: {result.stderr.decode('utf-8', 'replace').strip()}")
    return result.stdout.decode("utf-8", "replace").strip()


def _json_bytes(value: Any) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")


def _seal_record(value: dict[str, Any]) -> dict[str, Any]:
    result = dict(value)
    result["record_sha256"] = hashlib.sha256(_json_bytes(result)).hexdigest()
    return result


def _verify_record(value: dict[str, Any]) -> bool:
    digest = value.get("record_sha256")
    if not isinstance(digest, str) or not SHA256_RE.fullmatch(digest):
        return False
    return hashlib.sha256(_json_bytes({key: item for key, item in value.items() if key != "record_sha256"})).hexdigest() == digest


def _parse_artifacts(values: list[str]) -> dict[str, str]:
    result: dict[str, str] = {}
    for value in values:
        path, separator, digest = value.partition("=")
        if not separator or path not in ARTIFACT_PATHS or not SHA256_RE.fullmatch(digest) or path in result:
            raise DeployError("invalid or unapproved TFT release artifact entry")
        result[path] = digest
    if set(result) != set(ARTIFACT_PATHS):
        raise DeployError("TFT artifact list differs from the exact reviewed file set")
    return result


def display_package_sha256(hashes: dict[str, str]) -> str:
    if not set(DISPLAY_PACKAGE_ARTIFACTS).issubset(hashes):
        raise DeployError("TFT display package artifact hashes are incomplete")
    digest = hashlib.sha256()
    for path in DISPLAY_PACKAGE_ARTIFACTS:
        digest.update(f"{path}={hashes[path]}\n".encode("ascii"))
    return digest.hexdigest()


def release_identity(
    commit: str,
    hashes: dict[str, str],
    expected_previous_hash: str,
    expected_previous_unit_hash: str,
) -> str:
    if not COMMIT_RE.fullmatch(commit) or set(hashes) != set(ARTIFACT_PATHS):
        raise DeployError("invalid TFT source commit or artifact set")
    if not SHA256_RE.fullmatch(expected_previous_hash):
        raise DeployError("invalid source-base TFT renderer hash")
    if not SHA256_RE.fullmatch(expected_previous_unit_hash):
        raise DeployError("invalid source-base TFT unit hash")
    digest = hashlib.sha256(f"source_commit={commit}\n".encode())
    digest.update(f"expected_current_renderer_sha256={expected_previous_hash}\n".encode())
    digest.update(f"expected_current_unit_sha256={expected_previous_unit_hash}\n".encode())
    for path in ARTIFACT_PATHS:
        digest.update(f"{path}={hashes[path]}\n".encode())
    return digest.hexdigest()


def _git_blob(commit: str, path: str) -> bytes:
    result = _run(["git", "show", f"{commit}:{path}"])
    if result.returncode:
        raise DeployError(f"cannot read committed TFT artifact: {path}")
    return result.stdout


def _assert_candidate_source(commit: str, hashes: dict[str, str]) -> None:
    head = _run(["git", "rev-parse", "HEAD"])
    if head.returncode or head.stdout.decode().strip() != commit:
        raise DeployError("TFT deploy source is not the checked-out commit")
    for path, expected in hashes.items():
        if hashlib.sha256(_git_blob(commit, path)).hexdigest() != expected:
            raise DeployError(f"committed TFT artifact hash mismatch: {path}")


def _ssh_remote(
    mode: str,
    rid: str,
    commit: str,
    expected_previous_hash: str,
    expected_previous_unit_hash: str,
    hashes: dict[str, str],
    archive: str = "-",
) -> dict[str, Any]:
    pairs = [f"{path}={hashes[path]}" for path in ARTIFACT_PATHS]
    result = _run(
        ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET,
         "sudo", "-n", "/usr/bin/python3", "-", "--remote", mode, rid, commit,
         expected_previous_hash, expected_previous_unit_hash, archive, *pairs],
        timeout=90,
        input_bytes=Path(__file__).read_bytes(),
    )
    return _json_result(result, "Lyra TFT release adapter", allow_unpassed=mode in {"preflight", "verify"})


def _ssh_rollback(rid: str) -> dict[str, Any]:
    result = _run(
        ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET,
         "sudo", "-n", "/usr/bin/python3", "-", "--remote", "rollback", rid],
        timeout=90,
        input_bytes=Path(__file__).read_bytes(),
    )
    return _json_result(result, "Lyra TFT rollback adapter")


def _json_result(
    result: subprocess.CompletedProcess[bytes],
    label: str,
    *,
    allow_unpassed: bool = False,
) -> dict[str, Any]:
    try:
        payload = json.loads(result.stdout.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        detail = result.stderr.decode("utf-8", "replace").strip()
        raise DeployError(f"{label} returned malformed JSON: {detail}") from error
    if not isinstance(payload, dict):
        raise DeployError(f"{label} returned a non-object result")
    if result.returncode and not (
        allow_unpassed and result.returncode == 1 and payload.get("passed") is False
    ):
        raise DeployError(str(payload.get("error") or result.stderr.decode("utf-8", "replace").strip()))
    return payload


def _apply_local(
    rid: str,
    commit: str,
    expected_previous_hash: str,
    expected_previous_unit_hash: str,
    hashes: dict[str, str],
) -> dict[str, Any]:
    _assert_candidate_source(commit, hashes)
    with tempfile.TemporaryDirectory(prefix="gimbal-tft-release-") as temporary:
        archive = Path(temporary) / "tft.tar"
        result = _run(["git", "archive", "--format=tar", "-o", str(archive), commit, *ARTIFACT_PATHS])
        if result.returncode or archive.stat().st_size > MAX_ARCHIVE_BYTES:
            raise DeployError("could not create a bounded, commit-pinned TFT bundle")
        remote_archive = f"/tmp/pan-tilt-gimbal-tft-{rid}-{os.getpid()}.tar"
        copied = _run(["scp", "-q", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", str(archive), f"{TARGET}:{remote_archive}"])
        if copied.returncode:
            raise DeployError("could not transfer the TFT release bundle to Lyra")
        try:
            return _ssh_remote(
                "apply", rid, commit, expected_previous_hash, expected_previous_unit_hash, hashes, remote_archive
            )
        finally:
            _run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET, "rm", "-f", "--", remote_archive])


def _output_json(value: dict[str, Any]) -> None:
    print(json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False))


def _read_root_file(path: Path, maximum_bytes: int = MAX_ARTIFACT_BYTES) -> bytes | None:
    try:
        info = path.lstat()
    except FileNotFoundError:
        return None
    if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_nlink != 1 or info.st_size > maximum_bytes:
        raise DeployError(f"unsafe installed TFT file: {path}")
    return path.read_bytes()


def _atomic_write(path: Path, payload: bytes, mode: int) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        descriptor = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL, mode)
        with os.fdopen(descriptor, "wb") as output:
            output.write(payload)
            output.flush()
            os.fsync(output.fileno())
        os.chmod(temporary, mode)
        os.replace(temporary, path)
        directory_fd = os.open(path.parent, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    finally:
        temporary.unlink(missing_ok=True)


def _remove_failed_release_tree(release_path: Path) -> None:
    """Remove only a release directory created by this adapter after rollback."""
    if release_path.parent != RELEASES_ROOT or not RELEASE_RE.fullmatch(release_path.name):
        raise DeployError("refusing to remove a release directory outside the managed release root")
    try:
        info = release_path.lstat()
    except FileNotFoundError:
        return
    if not stat.S_ISDIR(info.st_mode):
        raise DeployError("failed TFT release path is not a regular managed directory")
    for item in release_path.rglob("*"):
        item_info = item.lstat()
        if not (stat.S_ISREG(item_info.st_mode) or stat.S_ISDIR(item_info.st_mode)):
            raise DeployError("failed TFT release contains an unsafe path; preserving it for inspection")
    shutil.rmtree(release_path)


def _run_checked(args: list[str], *, timeout: float = 10) -> str:
    return _command_text(args, timeout=timeout)


def _unit_state(unit: str) -> dict[str, str]:
    return {
        "active": _run_checked(["systemctl", "show", unit, "-p", "ActiveState", "--value"]),
        "pid": _run_checked(["systemctl", "show", unit, "-p", "MainPID", "--value"]),
    }


def _gpio17() -> str:
    return _run_checked(["pinctrl", "get", "17"])


def _read_runtime_file(path: Path, maximum_bytes: int) -> bytes:
    flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_CLOEXEC", 0)
    try:
        descriptor = os.open(path, flags)
    except OSError as error:
        raise DeployError(f"cannot safely read TFT runtime file {path}: {error}") from error
    try:
        info = os.fstat(descriptor)
        if not stat.S_ISREG(info.st_mode) or info.st_size < 1 or info.st_size > maximum_bytes:
            raise DeployError(f"unsafe TFT runtime file: {path}")
        chunks: list[bytes] = []
        remaining = maximum_bytes + 1
        while remaining > 0 and (chunk := os.read(descriptor, min(65536, remaining))):
            chunks.append(chunk)
            remaining -= len(chunk)
        payload = b"".join(chunks)
        if len(payload) != info.st_size or len(payload) > maximum_bytes:
            raise DeployError(f"TFT runtime file changed while being read: {path}")
        return payload
    finally:
        os.close(descriptor)


def _framebuffer() -> tuple[str, str]:
    driver = os.path.realpath("/sys/bus/spi/devices/spi0.0/driver")
    if Path(driver).name != "panel-mipi-dbi-spi":
        raise DeployError("expected ST7789 panel-mipi-dbi-spi driver is not bound")
    for graphic in sorted(Path("/sys/class/graphics").glob("fb[0-9]*")):
        try:
            device = os.path.realpath(graphic / "device")
        except OSError:
            continue
        if "/spi0.0/" in f"{device.rstrip('/')}/" and Path("/dev", graphic.name).is_char_device():
            return f"/dev/{graphic.name}", driver
    raise DeployError("no framebuffer is connected to the TFT SPI device")


def _fbcon_map_is_safe_for_tft(framebuffer: str) -> bool:
    """fbcon=map:1 is safe only while the TFT is the sole registered fb0."""
    try:
        lines = [line.strip() for line in PROC_FB_PATH.read_text(encoding="ascii").splitlines() if line.strip()]
    except (OSError, UnicodeDecodeError) as error:
        raise DeployError("cannot inspect registered framebuffer devices") from error
    entries = [re.fullmatch(r"([0-9]+)\s+(.+)", line) for line in lines]
    return (
        Path(framebuffer).name == "fb0"
        and len(entries) == 1
        and entries[0] is not None
        and entries[0].group(1) == "0"
    )


def _cmdline_with_fbcon_map(payload: bytes) -> bytes:
    """Add the persistent no-framebuffer-console mapping without touching other boot options."""
    try:
        text = payload.decode("ascii")
    except UnicodeDecodeError as error:
        raise DeployError("kernel command line is not plain ASCII") from error
    lines = text.splitlines()
    if len(lines) != 1 or not lines[0].strip():
        raise DeployError("kernel command line must contain exactly one non-empty line")
    tokens = lines[0].split()
    fbcon_tokens = [token for token in tokens if token.startswith("fbcon=")]
    if len(fbcon_tokens) > 1 or any(token != FBCON_MAP_ARGUMENT for token in fbcon_tokens):
        raise DeployError("kernel command line has an unexpected or conflicting fbcon option")
    if fbcon_tokens:
        return payload
    newline = "\n" if text.endswith("\n") else ""
    return f"{lines[0]} {FBCON_MAP_ARGUMENT}{newline}".encode("ascii")


def _cmdline_boot_state() -> dict[str, Any]:
    payload = _read_root_file(CMDLINE_PATH, MAX_CMDLINE_BYTES)
    if payload is None:
        raise DeployError("kernel command line file is missing")
    updated = _cmdline_with_fbcon_map(payload)
    try:
        info = CMDLINE_PATH.lstat()
        mode = stat.S_IMODE(info.st_mode)
        active_tokens = PROC_CMDLINE_PATH.read_text(encoding="ascii").split()
    except (OSError, UnicodeDecodeError) as error:
        raise DeployError("cannot inspect persistent and active kernel command lines") from error
    active_fbcon_tokens = [token for token in active_tokens if token.startswith("fbcon=")]
    persistent_tokens = payload.decode("ascii").splitlines()[0].split()
    return {
        "before_sha256": hashlib.sha256(payload).hexdigest(),
        "after_sha256": hashlib.sha256(updated).hexdigest(),
        "mode": mode,
        "parameter_persisted": persistent_tokens.count(FBCON_MAP_ARGUMENT) == 1,
        "parameter_effective": active_fbcon_tokens == [FBCON_MAP_ARGUMENT],
        "reboot_required": active_fbcon_tokens != [FBCON_MAP_ARGUMENT],
        "payload": payload,
        "updated_payload": updated,
    }


def _framebuffer_console_state() -> dict[str, Any]:
    try:
        candidates = [
            path for path in sorted(VTCONSOLE_ROOT.glob("vtcon*"))
            if "frame buffer device" in (path / "name").read_text(encoding="ascii").lower()
        ]
    except OSError as error:
        raise DeployError("cannot identify the framebuffer console") from error
    if len(candidates) > 1:
        raise DeployError("expected at most one framebuffer virtual console")
    if not candidates:
        # With fbcon=map:1 effective and fb0 as the only framebuffer, the kernel
        # registers no framebuffer console at all: nothing can draw on the TFT.
        return {"path": None, "bound": False}
    try:
        binding = (candidates[0] / "bind").read_text(encoding="ascii").strip()
    except OSError as error:
        raise DeployError("cannot read framebuffer console binding") from error
    if binding not in {"0", "1"}:
        raise DeployError("framebuffer console binding has an unknown value")
    return {"path": str(candidates[0]), "bound": binding == "1"}


def _fd_flags_are_writable(value: str) -> bool:
    try:
        flags = int(value, 8)
    except ValueError as error:
        raise DeployError("framebuffer file descriptor has invalid access flags") from error
    return flags & os.O_ACCMODE != os.O_RDONLY


def _framebuffer_writer_pids(framebuffer: str) -> list[str]:
    try:
        device = os.stat(framebuffer)
        if not stat.S_ISCHR(device.st_mode):
            raise DeployError("TFT framebuffer is not a character device")
        processes = tuple(PROC_ROOT.iterdir())
    except OSError as error:
        raise DeployError("cannot inspect framebuffer writers") from error

    writers: set[str] = set()
    for process in processes:
        if not process.name.isdecimal():
            continue
        fd_directory = process / "fd"
        try:
            descriptors = tuple(fd_directory.iterdir())
        except FileNotFoundError:
            continue
        except OSError as error:
            raise DeployError("cannot inspect a process framebuffer descriptor table") from error
        for descriptor in descriptors:
            try:
                target = descriptor.stat()
            except FileNotFoundError:
                continue
            except OSError as error:
                raise DeployError("cannot identify a process framebuffer descriptor") from error
            if not stat.S_ISCHR(target.st_mode) or target.st_rdev != device.st_rdev:
                continue
            try:
                fdinfo = (process / "fdinfo" / descriptor.name).read_text(encoding="ascii")
            except FileNotFoundError:
                continue
            except OSError as error:
                raise DeployError("cannot read framebuffer descriptor access mode") from error
            flags = next((line.partition(":")[2].strip() for line in fdinfo.splitlines() if line.startswith("flags:")), None)
            if flags is None:
                raise DeployError("framebuffer descriptor is missing its access mode")
            if _fd_flags_are_writable(flags):
                writers.add(process.name)
    return sorted(writers, key=int)


def _persist_fbcon_map(expected_current_sha256: str, framebuffer: str) -> dict[str, Any]:
    if not _fbcon_map_is_safe_for_tft(framebuffer):
        raise DeployError("fbcon=map:1 is unsafe unless the TFT is the only registered fb0")
    state = _cmdline_boot_state()
    if state["before_sha256"] != expected_current_sha256:
        raise DeployError("kernel command line changed after TFT preflight")
    original = state["payload"]
    updated = state["updated_payload"]
    if original != updated:
        _atomic_write(CMDLINE_PATH, updated, state["mode"])
    return {
        "before_sha256": state["before_sha256"],
        "after_sha256": state["after_sha256"],
        "parameter_persisted": True,
        "parameter_effective": state["parameter_effective"],
        "reboot_required": state["reboot_required"],
    }


def _status_snapshot() -> dict[str, Any]:
    try:
        payload = json.loads(_read_runtime_file(STATUS_PATH, 256 * 1024).decode("utf-8"))
    except (DeployError, UnicodeDecodeError, json.JSONDecodeError) as error:
        raise DeployError(f"TFT status snapshot is unavailable: {error}") from error
    if not isinstance(payload, dict):
        raise DeployError("TFT status snapshot is malformed")
    return payload


def _frame_is_fresh(display: dict[str, Any]) -> bool:
    mirror = display.get("mirror") if isinstance(display.get("mirror"), dict) else {}
    if mirror.get("source") != "renderer-output":
        return False
    heartbeat_monotonic_ns = mirror.get("heartbeat_monotonic_ns")
    if type(heartbeat_monotonic_ns) is not int or heartbeat_monotonic_ns < 0:
        return False
    age_ns = time.monotonic_ns() - heartbeat_monotonic_ns
    return 0 <= age_ns <= 5_000_000_000


def _frame_is_advancing(display: dict[str, Any], *, polls: int = 5, interval: float = 0.2) -> bool:
    """Prove the installed renderer is producing frames without wall-clock assumptions."""
    previous = display.get("render_count")
    if (
        display.get("state") != "rendered"
        or (display.get("width"), display.get("height")) != (240, 320)
        or type(previous) is not int
        or previous < 1
    ):
        return False
    for _ in range(polls):
        time.sleep(interval)
        status = _status_snapshot()
        current = status.get("display") if isinstance(status.get("display"), dict) else {}
        render_count = current.get("render_count")
        if (
            current.get("state") != "rendered"
            or (current.get("width"), current.get("height")) != (240, 320)
            or type(render_count) is not int
        ):
            return False
        if render_count > previous:
            return True
        previous = render_count
    return False


def _display_frame_snapshot(*, attempts: int = 4) -> tuple[dict[str, Any], bytes]:
    """Read one consistent status/PNG pair despite atomic replacement races."""
    last_error = "TFT frame and status metadata do not match"
    for attempt in range(attempts):
        try:
            initial = _status_snapshot()
            display = initial.get("display") if isinstance(initial.get("display"), dict) else {}
            mirror = display.get("mirror") if isinstance(display.get("mirror"), dict) else {}
            sequence = mirror.get("sequence")
            digest = mirror.get("sha256")
            if (
                display.get("state") != "rendered"
                or (display.get("width"), display.get("height")) != (240, 320)
                or type(sequence) is not int
                or sequence < 1
                or not isinstance(digest, str)
                or not SHA256_RE.fullmatch(digest)
                or not _frame_is_fresh(display)
            ):
                raise DeployError("TFT frame metadata is missing, stale, or invalid")

            frame = _read_runtime_file(FRAME_PATH, MAX_FRAME_BYTES)
            if (
                len(frame) < 24
                or not frame.startswith(b"\x89PNG\r\n\x1a\n")
                or frame[12:16] != b"IHDR"
                or (int.from_bytes(frame[16:20], "big"), int.from_bytes(frame[20:24], "big")) != (240, 320)
                or hashlib.sha256(frame).hexdigest() != digest
            ):
                raise DeployError("TFT PNG no longer matches its status metadata")

            confirmed = _status_snapshot()
            confirmed_display = confirmed.get("display") if isinstance(confirmed.get("display"), dict) else {}
            confirmed_mirror = (
                confirmed_display.get("mirror")
                if isinstance(confirmed_display.get("mirror"), dict)
                else {}
            )
            if (
                confirmed_display.get("state") != "rendered"
                or (confirmed_display.get("width"), confirmed_display.get("height")) != (240, 320)
                or confirmed_mirror.get("sequence") != sequence
                or confirmed_mirror.get("sha256") != digest
                or not _frame_is_fresh(confirmed_display)
            ):
                raise DeployError("TFT frame changed while its status metadata was being read")
            return confirmed, frame
        except (DeployError, OSError, TypeError, ValueError) as error:
            last_error = str(error)
            if attempt + 1 < attempts:
                time.sleep(0.025)
    raise DeployError(f"Could not read a consistent TFT frame/status pair: {last_error}")


def _process_environment(pid: str) -> dict[str, str]:
    try:
        raw = Path(f"/proc/{int(pid)}/environ").read_bytes()
    except (OSError, ValueError) as error:
        raise DeployError("TFT renderer process environment is unavailable") from error
    return dict(item.split("=", 1) for entry in raw.split(b"\0") if b"=" in entry for item in [entry.decode("utf-8", "replace")])


def _dropin_identity(
    payload: bytes | None,
) -> tuple[str | None, str | None, str | None, str | None, bool]:
    if payload is None:
        return None, None, None, None, False
    try:
        lines = [line.strip() for line in payload.decode("ascii").splitlines() if line.strip() and not line.lstrip().startswith("#")]
    except UnicodeDecodeError:
        return None, None, None, None, False
    if len(lines) not in {3, 5} or lines[0] != "[Service]":
        return None, None, None, None, False
    values: dict[str, str] = {}
    for line in lines[1:]:
        key, separator, value = line.partition("=")
        if not separator or key != "Environment" or "=" not in value:
            return None, None, None, None, False
        name, item = value.split("=", 1)
        if name not in {
            "GIMBAL_RELEASE_ID",
            "GIMBAL_RELEASE_ARTIFACT_SHA256",
            "GIMBAL_RELEASE_PACKAGE_SHA256",
            "PYTHONPATH",
        } or name in values:
            return None, None, None, None, False
        values[name] = item
    release_id = values.get("GIMBAL_RELEASE_ID")
    artifact_hash = values.get("GIMBAL_RELEASE_ARTIFACT_SHA256")
    package_hash = values.get("GIMBAL_RELEASE_PACKAGE_SHA256")
    pythonpath = values.get("PYTHONPATH")
    valid = bool(
        release_id
        and RELEASE_RE.fullmatch(release_id)
        and artifact_hash
        and SHA256_RE.fullmatch(artifact_hash)
        and (
            (package_hash is None and pythonpath is None and len(lines) == 3)
            or (
                package_hash is not None
                and SHA256_RE.fullmatch(package_hash)
                and pythonpath == str(RELEASES_ROOT / release_id / "src")
                and len(lines) == 5
            )
        )
    )
    return release_id, artifact_hash, package_hash, pythonpath, valid


def _preflight_snapshot(expected_unit_hash: str, expected_previous_hash: str) -> dict[str, Any]:
    hostname = _run_checked(["hostname", "-s"])
    model = Path("/proc/device-tree/model").read_bytes().decode("utf-8", "replace").replace("\0", "").strip()
    display_unit = _unit_state(DISPLAY_UNIT)
    backlight_unit = _unit_state(BACKLIGHT_UNIT)
    display_enabled = _run_checked(["systemctl", "show", DISPLAY_UNIT, "-p", "UnitFileState", "--value"])
    backlight_enabled = _run_checked(["systemctl", "show", BACKLIGHT_UNIT, "-p", "UnitFileState", "--value"])
    framebuffer, driver = _framebuffer()
    gpio = _gpio17()
    cmdline = _cmdline_boot_state()
    framebuffer_console = _framebuffer_console_state()
    preserved = {unit: _unit_state(unit) for unit in PRESERVED_UNITS}
    installed_program = _read_root_file(PROGRAM_PATH)
    installed_unit = _read_root_file(UNIT_PATH)
    if installed_program is None or installed_unit is None:
        raise DeployError("the installed TFT renderer or systemd unit is missing")
    current_program_hash = hashlib.sha256(installed_program).hexdigest()
    status = _status_snapshot()
    display = status.get("display") if isinstance(status.get("display"), dict) else {}
    runtime = status.get("runtime_release") if isinstance(status.get("runtime_release"), dict) else {}
    pid = display_unit["pid"]
    framebuffer_writer_pids = _framebuffer_writer_pids(framebuffer)
    environment = _process_environment(pid) if pid not in {"", "0"} else {}
    dropin = _read_root_file(DROPIN_PATH)
    (
        dropin_release_id,
        dropin_artifact_hash,
        dropin_package_hash,
        dropin_pythonpath,
        dropin_valid,
    ) = _dropin_identity(dropin)
    try:
        dropin_entries = {item.name for item in DROPIN_PATH.parent.iterdir() if item.name.endswith(".conf")}
    except OSError:
        dropin_entries = set()
    frame_advancing = _frame_is_advancing(display)
    checks = {
        "host_is_lyra": hostname == HOST,
        "target_is_pi4": "Raspberry Pi 4" in model,
        "display_service_active_and_enabled": (
            display_unit["active"] == "active"
            and pid not in {"", "0"}
            and display_enabled == "enabled"
        ),
        "backlight_service_active": backlight_unit["active"] == "active",
        "backlight_service_enabled": backlight_enabled == "enabled",
        "tft_driver_and_framebuffer_ready": Path(framebuffer).is_char_device() and Path(driver).exists(),
        "framebuffer_console_unbound": framebuffer_console["bound"] is False,
        "framebuffer_writer_is_renderer": framebuffer_writer_pids == [pid],
        "kernel_fbcon_boot_argument_is_safe": _fbcon_map_is_safe_for_tft(framebuffer),
        "installed_unit_matches_source_base": hashlib.sha256(installed_unit).hexdigest() == expected_unit_hash,
        "installed_renderer_matches_source_base": current_program_hash == expected_previous_hash,
        "current_process_matches_installed_renderer": (
            runtime.get("artifact_sha256") == current_program_hash
            and environment.get("GIMBAL_RELEASE_ARTIFACT_SHA256") == current_program_hash
            and environment.get("GIMBAL_RELEASE_ID") == runtime.get("release_id")
            and dropin_release_id == runtime.get("release_id")
            and dropin_artifact_hash == current_program_hash
            and runtime.get("package_artifact_sha256") == dropin_package_hash
            and runtime.get("expected_package_artifact_sha256") == dropin_package_hash
            and environment.get("GIMBAL_RELEASE_PACKAGE_SHA256") == dropin_package_hash
            and (dropin_pythonpath is None or environment.get("PYTHONPATH") == dropin_pythonpath)
        ),
        "current_screen_frame_is_fresh": (
            frame_advancing
        ),
        "release_dropin_is_managed": dropin_valid and dropin_entries == {DROPIN_PATH.name},
        "preserved_services_readable": len(preserved) == len(PRESERVED_UNITS),
        "gpio17_readable": bool(gpio),
    }
    return {
        "checks": checks,
        "state": {
            "model": model,
            "framebuffer": framebuffer,
            "driver": driver,
            "framebuffer_console": framebuffer_console,
            "framebuffer_writer_pids": framebuffer_writer_pids,
            "cmdline_sha256": cmdline["before_sha256"],
            "fbcon_parameter_persisted": cmdline["parameter_persisted"],
            "fbcon_parameter_effective": cmdline["parameter_effective"],
            "fbcon_reboot_required": cmdline["reboot_required"],
            "gpio17": gpio,
            "renderer_sha256": current_program_hash,
            "renderer_release_id": runtime.get("release_id"),
            "renderer_package_sha256": runtime.get("package_artifact_sha256"),
            "display_pid": pid,
            "display_unit_sha256": hashlib.sha256(installed_unit).hexdigest(),
            "preserved_units": preserved,
            "dropin_sha256": hashlib.sha256(dropin or b"").hexdigest(),
            "dropin_release_id": dropin_release_id,
            "dropin_artifact_sha256": dropin_artifact_hash,
            "dropin_package_sha256": dropin_package_hash,
        },
    }


def remote_preflight(expected_previous_hash: str, expected_previous_unit_hash: str) -> dict[str, Any]:
    snapshot = _preflight_snapshot(expected_previous_unit_hash, expected_previous_hash)
    checks = snapshot["checks"]
    return {"status": "ready" if all(checks.values()) else "refused", "passed": all(checks.values()), "checks": checks, "state": snapshot["state"]}


def _extract_archive(archive_path: str, release_path: Path, hashes: dict[str, str]) -> dict[str, bytes]:
    archive = Path(archive_path)
    try:
        descriptor = os.open(
            archive,
            os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0),
        )
    except OSError as error:
        raise DeployError("TFT bundle is not a safely readable regular file") from error
    try:
        info = os.fstat(descriptor)
        try:
            upload_uid = pwd.getpwnam(TARGET.partition("@")[0]).pw_uid
        except KeyError:
            upload_uid = -1
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_nlink != 1
            or info.st_uid not in {os.geteuid(), upload_uid}
            or info.st_size < 1
            or info.st_size > MAX_ARCHIVE_BYTES
        ):
            raise DeployError("TFT bundle is unsafe or exceeds its size limit")
        archive_bytes = bytearray()
        while len(archive_bytes) <= MAX_ARCHIVE_BYTES:
            chunk = os.read(descriptor, min(65536, MAX_ARCHIVE_BYTES + 1 - len(archive_bytes)))
            if not chunk:
                break
            archive_bytes.extend(chunk)
        if len(archive_bytes) != info.st_size or len(archive_bytes) > MAX_ARCHIVE_BYTES:
            raise DeployError("TFT bundle changed while being read")
    finally:
        os.close(descriptor)
    if len(archive_bytes) < 1:
        raise DeployError("TFT bundle is unsafe or exceeds its size limit")
    extracted: dict[str, bytes] = {}
    with tarfile.open(fileobj=io.BytesIO(archive_bytes), mode="r:") as bundle:
        for member in bundle.getmembers():
            name = member.name.removeprefix("./").rstrip("/")
            if member.isdir():
                if name not in APPROVED_ARCHIVE_DIRECTORIES or member.size != 0:
                    raise DeployError("TFT bundle contains an unapproved or unsafe directory")
                continue
            if not member.isfile() or name not in ARTIFACT_PATHS or name in extracted or member.size > MAX_ARTIFACT_BYTES:
                raise DeployError("TFT bundle contains an unapproved or unsafe member")
            source = bundle.extractfile(member)
            if source is None:
                raise DeployError("TFT bundle member could not be read")
            payload = source.read(MAX_ARTIFACT_BYTES + 1)
            if len(payload) != member.size or hashlib.sha256(payload).hexdigest() != hashes[name]:
                raise DeployError(f"TFT bundle artifact hash mismatch: {name}")
            extracted[name] = payload
    if set(extracted) != set(ARTIFACT_PATHS):
        raise DeployError("TFT bundle does not contain the exact expected artifact set")
    if release_path.exists() or release_path.is_symlink():
        raise DeployError("TFT release destination already exists")
    RELEASES_ROOT.mkdir(parents=True, exist_ok=True, mode=0o755)
    staging = Path(tempfile.mkdtemp(prefix=f".{release_path.name}.", dir=RELEASES_ROOT))
    published = False
    try:
        for name, payload in extracted.items():
            destination = staging / name
            mode = 0o755 if name.endswith(".py") else 0o644
            _atomic_write(destination, payload, mode)
        for directory in sorted((item for item in staging.rglob("*") if item.is_dir()), reverse=True):
            os.chmod(directory, 0o755)
        os.chmod(staging, 0o755)
        os.rename(staging, release_path)
        published = True
        directory_fd = os.open(RELEASES_ROOT, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    except BaseException:
        if published:
            _remove_failed_release_tree(release_path)
        raise
    finally:
        if staging.exists():
            shutil.rmtree(staging)
    return extracted


def _record_path(rid: str) -> Path:
    if not RELEASE_RE.fullmatch(rid):
        raise DeployError("invalid TFT release id")
    return STATE_ROOT / f"{rid}.json"


def _load_record(rid: str) -> dict[str, Any]:
    path = _record_path(rid)
    try:
        info = path.lstat()
        record = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise DeployError("TFT deployment record is unavailable") from error
    if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or not isinstance(record, dict) or not _verify_record(record):
        raise DeployError("TFT deployment record failed integrity checks")
    if record.get("release_id") != rid or record.get("schema") != RECORD_SCHEMA:
        raise DeployError("TFT deployment record does not match this release")
    return record


def _save_record(record: dict[str, Any]) -> None:
    STATE_ROOT.mkdir(parents=True, exist_ok=True, mode=0o700)
    path = _record_path(record["release_id"])
    if path.exists() or path.is_symlink():
        raise DeployError("TFT release record already exists")
    _atomic_write(path, json.dumps(_seal_record(record), sort_keys=True, indent=2).encode() + b"\n", 0o600)


def _backup_current(rid: str, state: dict[str, Any]) -> tuple[Path, dict[str, Any]]:
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    backup = BACKUP_ROOT / f"{timestamp}-{rid[:12]}"
    backup.mkdir(parents=True, mode=0o700)
    old_program = _read_root_file(PROGRAM_PATH)
    old_unit = _read_root_file(UNIT_PATH)
    old_dropin = _read_root_file(DROPIN_PATH)
    old_cmdline = _read_root_file(CMDLINE_PATH, MAX_CMDLINE_BYTES)
    assert old_program is not None and old_unit is not None and old_cmdline is not None
    _atomic_write(backup / "renderer", old_program, 0o700)
    _atomic_write(backup / "unit", old_unit, 0o600)
    _atomic_write(backup / "cmdline.txt", old_cmdline, 0o600)
    if old_dropin is not None:
        _atomic_write(backup / "dropin", old_dropin, 0o600)
    metadata = {
        "backup_directory": str(backup),
        "had_dropin": old_dropin is not None,
        "renderer_sha256": hashlib.sha256(old_program).hexdigest(),
        "unit_sha256": hashlib.sha256(old_unit).hexdigest(),
        "cmdline_before_sha256": hashlib.sha256(old_cmdline).hexdigest(),
        "cmdline_after_sha256": hashlib.sha256(old_cmdline).hexdigest(),
        "cmdline_mode": stat.S_IMODE(CMDLINE_PATH.stat().st_mode),
        "dropin_sha256": hashlib.sha256(old_dropin or b"").hexdigest(),
        "previous_release_id": state.get("renderer_release_id"),
        "previous_package_sha256": state.get("renderer_package_sha256"),
    }
    _atomic_write(backup / "metadata.json", json.dumps(metadata, sort_keys=True, indent=2).encode() + b"\n", 0o600)
    return backup, metadata


def _restore_backup(metadata: dict[str, Any], *, restore_boot_config: bool = False) -> None:
    backup = Path(str(metadata.get("backup_directory", "")))
    expected_prefix = f"{BACKUP_ROOT}/"
    if not str(backup).startswith(expected_prefix) or backup.is_symlink() or not backup.is_dir():
        raise DeployError("TFT rollback backup path is unsafe")
    renderer = _read_root_file(backup / "renderer")
    unit = _read_root_file(backup / "unit")
    if renderer is None or unit is None:
        raise DeployError("TFT rollback backup is incomplete")
    if hashlib.sha256(renderer).hexdigest() != metadata.get("renderer_sha256") or hashlib.sha256(unit).hexdigest() != metadata.get("unit_sha256"):
        raise DeployError("TFT rollback backup hash mismatch")
    _atomic_write(PROGRAM_PATH, renderer, 0o755)
    _atomic_write(UNIT_PATH, unit, 0o644)
    dropin = _read_root_file(backup / "dropin")
    if metadata.get("had_dropin") is True:
        if dropin is None or hashlib.sha256(dropin).hexdigest() != metadata.get("dropin_sha256"):
            raise DeployError("TFT rollback environment backup hash mismatch")
        _atomic_write(DROPIN_PATH, dropin, 0o644)
    elif DROPIN_PATH.exists() or DROPIN_PATH.is_symlink():
        if DROPIN_PATH.is_symlink() or not DROPIN_PATH.is_file():
            raise DeployError("TFT release drop-in is not a regular managed file")
        DROPIN_PATH.unlink()
    boot_restore_error: str | None = None
    if restore_boot_config:
        try:
            current_cmdline = _read_root_file(CMDLINE_PATH, MAX_CMDLINE_BYTES)
            backup_cmdline = _read_root_file(backup / "cmdline.txt", MAX_CMDLINE_BYTES)
            if backup_cmdline is None or hashlib.sha256(backup_cmdline).hexdigest() != metadata.get("cmdline_before_sha256"):
                raise DeployError("TFT rollback kernel command-line backup hash mismatch")
            current_hash = hashlib.sha256(current_cmdline or b"").hexdigest()
            if current_hash == metadata.get("cmdline_after_sha256"):
                _atomic_write(CMDLINE_PATH, backup_cmdline, int(metadata.get("cmdline_mode", 0o644)))
            elif current_hash != metadata.get("cmdline_before_sha256"):
                raise DeployError("kernel command line changed after TFT release; preserving concurrent settings")
        except (DeployError, OSError, ValueError) as error:
            boot_restore_error = str(error)
    _run_checked(["systemctl", "daemon-reload"])
    _run_checked(["systemctl", "restart", DISPLAY_UNIT], timeout=15)
    if boot_restore_error is not None:
        raise DeployError(boot_restore_error)


def _wait_runtime(
    rid: str,
    expected_hash: str,
    expected_package_hash: str,
    previous_sequence: int,
) -> dict[str, Any]:
    deadline = time.monotonic() + 15
    last_error = "TFT renderer has not published a new frame"
    while time.monotonic() < deadline:
        try:
            if _unit_state(DISPLAY_UNIT)["active"] != "active":
                raise DeployError("TFT display service is not active")
            payload, frame_bytes = _display_frame_snapshot()
            runtime = payload.get("runtime_release") if isinstance(payload.get("runtime_release"), dict) else {}
            display = payload.get("display") if isinstance(payload.get("display"), dict) else {}
            mirror = display.get("mirror") if isinstance(display.get("mirror"), dict) else {}
            frame_hash = hashlib.sha256(frame_bytes).hexdigest()
            if (
                runtime.get("release_id") == rid
                and runtime.get("artifact_sha256") == expected_hash
                and runtime.get("expected_artifact_sha256") == expected_hash
                and runtime.get("package_artifact_sha256") == expected_package_hash
                and runtime.get("expected_package_artifact_sha256") == expected_package_hash
                and display.get("state") == "rendered"
                and (display.get("width"), display.get("height")) == (240, 320)
                and type(mirror.get("sequence")) is int
                and mirror.get("sequence", 0) > previous_sequence
                and mirror.get("sha256") == frame_hash
            ):
                return payload
        except (DeployError, OSError, ValueError) as error:
            last_error = str(error)
        time.sleep(0.25)
    raise DeployError(f"TFT runtime did not verify the new release: {last_error}")


def _verify_preserved(snapshot: dict[str, Any]) -> bool:
    return all(_unit_state(unit) == value for unit, value in snapshot.items())


def remote_apply(
    rid: str,
    commit: str,
    expected_previous_hash: str,
    expected_previous_unit_hash: str,
    hashes: dict[str, str],
    archive_path: str,
) -> dict[str, Any]:
    if release_identity(commit, hashes, expected_previous_hash, expected_previous_unit_hash) != rid:
        raise DeployError("TFT release identity mismatch")
    before = _preflight_snapshot(expected_previous_unit_hash, expected_previous_hash)
    if not all(before["checks"].values()):
        raise DeployError("TFT preflight failed; no runtime files were changed")
    release_path = RELEASES_ROOT / rid
    release_created = False
    backup_metadata: dict[str, Any] | None = None
    installed = False
    try:
        extracted = _extract_archive(archive_path, release_path, hashes)
        release_created = True
        release_hash = hashes["tools/gimbal_tft_display.py"]
        package_hash = display_package_sha256(hashes)
        before_display = _status_snapshot().get("display")
        before_display = before_display if isinstance(before_display, dict) else {}
        before_mirror = before_display.get("mirror") if isinstance(before_display.get("mirror"), dict) else {}
        previous_sequence = before_mirror.get("sequence")
        if not isinstance(previous_sequence, int):
            previous_sequence = int(before_display.get("render_count") or 0)
        backup, backup_metadata = _backup_current(rid, before["state"])
        cmdline_plan = _cmdline_boot_state()
        if cmdline_plan["before_sha256"] != before["state"].get("cmdline_sha256"):
            raise DeployError("kernel command line changed after TFT preflight")
        backup_metadata["cmdline_after_sha256"] = cmdline_plan["after_sha256"]
        _atomic_write(
            backup / "metadata.json",
            json.dumps(backup_metadata, sort_keys=True, indent=2).encode() + b"\n",
            0o600,
        )
        installed = True
        cmdline_result = _persist_fbcon_map(
            before["state"]["cmdline_sha256"], before["state"]["framebuffer"]
        )
        _atomic_write(PROGRAM_PATH, extracted["tools/gimbal_tft_display.py"], 0o755)
        _atomic_write(UNIT_PATH, extracted["deploy/units/pan-tilt-gimbal-tft-display.service"], 0o644)
        dropin = (
            "# Managed by the manifest-bound TFT status release adapter.\n"
            f"[Service]\nEnvironment=GIMBAL_RELEASE_ID={rid}\n"
            f"Environment=GIMBAL_RELEASE_ARTIFACT_SHA256={release_hash}\n"
            f"Environment=GIMBAL_RELEASE_PACKAGE_SHA256={package_hash}\n"
            f"Environment=PYTHONPATH={release_path / 'src'}\n"
        ).encode("ascii")
        _atomic_write(DROPIN_PATH, dropin, 0o644)
        _run_checked(["systemctl", "daemon-reload"])
        _run_checked(["systemctl", "restart", DISPLAY_UNIT], timeout=20)
        _wait_runtime(rid, release_hash, package_hash, previous_sequence)
        preserved_ok = _verify_preserved(before["state"]["preserved_units"])
        gpio_unchanged = _gpio17() == before["state"]["gpio17"]
        post_status, frame_bytes = _display_frame_snapshot()
        post_display = post_status.get("display") if isinstance(post_status.get("display"), dict) else {}
        post_mirror = post_display.get("mirror") if isinstance(post_display.get("mirror"), dict) else {}
        post_console = _framebuffer_console_state()
        post_cmdline = _cmdline_boot_state()
        post_display_pid = _unit_state(DISPLAY_UNIT)["pid"]
        post_framebuffer_writer_pids = _framebuffer_writer_pids(before["state"]["framebuffer"])
        fresh_frame = _frame_is_fresh(post_display)
        checks = {
            "service_active": _unit_state(DISPLAY_UNIT)["active"] == "active",
            "service_enabled": _run_checked(["systemctl", "show", DISPLAY_UNIT, "-p", "UnitFileState", "--value"]) == "enabled",
            "process_release_matches": _process_environment(_unit_state(DISPLAY_UNIT)["pid"]).get("GIMBAL_RELEASE_ID") == rid,
            "loaded_renderer_hash_matches": (
                hashlib.sha256(PROGRAM_PATH.read_bytes()).hexdigest() == release_hash
                and post_status.get("runtime_release", {}).get("artifact_sha256") == release_hash
            ),
            "unit_matches_candidate": hashlib.sha256(UNIT_PATH.read_bytes()).hexdigest()
            == hashes["deploy/units/pan-tilt-gimbal-tft-display.service"],
            "loaded_display_package_hash_matches": (
                post_status.get("runtime_release", {}).get("package_artifact_sha256") == package_hash
                and post_status.get("runtime_release", {}).get("expected_package_artifact_sha256") == package_hash
                and _process_environment(_unit_state(DISPLAY_UNIT)["pid"]).get("GIMBAL_RELEASE_PACKAGE_SHA256")
                == package_hash
            ),
            "status_release_matches": (
                post_status.get("runtime_release", {}).get("release_id") == rid
                and post_status.get("runtime_release", {}).get("expected_artifact_sha256") == release_hash
            ),
            "frame_is_fresh_and_hashed": (
                fresh_frame
                and post_mirror.get("sha256") == hashlib.sha256(frame_bytes).hexdigest()
            ),
            "frame_mode_is_240x320": (post_display.get("width"), post_display.get("height")) == (240, 320),
            "frame_sequence_advanced": (
                isinstance(post_mirror.get("sequence"), int)
                and post_mirror.get("sequence", 0) > previous_sequence
            ),
            "preserved_services_unchanged_at_apply": preserved_ok,
            "gpio17_unchanged_at_apply": gpio_unchanged,
            "fbcon_boot_argument_persisted": (
                post_cmdline["parameter_persisted"] is True
                and post_cmdline["before_sha256"] == cmdline_result["after_sha256"]
            ),
            "fbcon_mapping_is_safe": _fbcon_map_is_safe_for_tft(before["state"]["framebuffer"]),
            "framebuffer_console_unbound": post_console["bound"] is False,
            "framebuffer_writer_is_renderer": post_framebuffer_writer_pids == [post_display_pid],
        }
        if not all(checks.values()):
            raise DeployError("TFT post-deploy verification failed")
        _save_record({
            "schema": RECORD_SCHEMA,
            "release_id": rid,
            "commit": commit,
            "artifact_hashes": hashes,
            "display_package_sha256": package_hash,
            "backup": backup_metadata,
            "fbcon_parameter": FBCON_MAP_ARGUMENT,
            "fbcon_parameter_persisted": True,
            "fbcon_parameter_effective": cmdline_result["parameter_effective"],
            "reboot_required": cmdline_result["reboot_required"],
            "framebuffer_writer_pids": post_framebuffer_writer_pids,
            "checks": checks,
            "preserved_services": before["state"]["preserved_units"],
            "gpio17_before": before["state"]["gpio17"],
            "gpio17_after": _gpio17(),
            "can_or_motor_commands_sent": False,
            "created_at_utc": datetime.now(timezone.utc).isoformat(),
        })
        return {
            "status": "success",
            "passed": True,
            "release_id": rid,
            "rollback_supported": True,
            "backup_directory": str(backup),
            "checks": checks,
            "preserved_services": before["state"]["preserved_units"],
            "gpio17_unchanged": gpio_unchanged,
            "framebuffer_writer_pids": post_framebuffer_writer_pids,
            "fbcon_parameter_persisted": True,
            "fbcon_parameter_effective": cmdline_result["parameter_effective"],
            "reboot_required": cmdline_result["reboot_required"],
            "boot_console_isolation": {
                "parameter": FBCON_MAP_ARGUMENT,
                "persisted": True,
                "effective_this_boot": cmdline_result["parameter_effective"],
                "reboot_required": cmdline_result["reboot_required"],
                "cmdline_before_sha256": cmdline_result["before_sha256"],
                "cmdline_after_sha256": cmdline_result["after_sha256"],
            },
            "can_or_motor_commands_sent": False,
            "restart_set": [DISPLAY_UNIT],
        }
    except BaseException as error:
        if installed and backup_metadata is not None:
            try:
                _restore_backup(backup_metadata, restore_boot_config=True)
            except BaseException as rollback_error:
                raise DeployError(f"TFT publish failed and automatic recovery was incomplete: {error}; {rollback_error}") from error
        if release_created and not _record_path(rid).exists():
            try:
                _remove_failed_release_tree(release_path)
            except BaseException as cleanup_error:
                raise DeployError(
                    f"TFT publish failed; runtime was restored but failed release cleanup was incomplete: "
                    f"{error}; {cleanup_error}"
                ) from error
        raise


def remote_verify(
    rid: str,
    commit: str,
    expected_previous_hash: str,
    expected_previous_unit_hash: str,
    hashes: dict[str, str],
) -> dict[str, Any]:
    if release_identity(commit, hashes, expected_previous_hash, expected_previous_unit_hash) != rid:
        raise DeployError("TFT verify identity mismatch")
    record = _load_record(rid)
    frame_snapshot_valid = True
    try:
        display_state, frame_bytes = _display_frame_snapshot()
    except DeployError:
        frame_snapshot_valid = False
        display_state = _status_snapshot()
        frame_bytes = b""
    runtime = display_state.get("runtime_release") if isinstance(display_state.get("runtime_release"), dict) else {}
    display = display_state.get("display") if isinstance(display_state.get("display"), dict) else {}
    mirror = display.get("mirror") if isinstance(display.get("mirror"), dict) else {}
    pid = _unit_state(DISPLAY_UNIT)["pid"]
    environment = _process_environment(pid)
    recorded_checks = record.get("checks") if isinstance(record.get("checks"), dict) else {}
    cmdline = _cmdline_boot_state()
    framebuffer_console = _framebuffer_console_state()
    framebuffer, _driver = _framebuffer()
    display_pid = _unit_state(DISPLAY_UNIT)["pid"]
    framebuffer_writer_pids = _framebuffer_writer_pids(framebuffer)
    checks = {
        "service_active": _unit_state(DISPLAY_UNIT)["active"] == "active",
        "service_enabled": _run_checked(["systemctl", "show", DISPLAY_UNIT, "-p", "UnitFileState", "--value"]) == "enabled",
        "process_release_matches": environment.get("GIMBAL_RELEASE_ID") == rid,
        "status_release_matches": runtime.get("release_id") == rid,
        "loaded_renderer_hash_matches": (
            record.get("release_id") == rid
            and record.get("artifact_hashes") == hashes
            and environment.get("GIMBAL_RELEASE_ARTIFACT_SHA256") == hashes["tools/gimbal_tft_display.py"]
            and runtime.get("artifact_sha256") == hashes["tools/gimbal_tft_display.py"]
            == hashlib.sha256(PROGRAM_PATH.read_bytes()).hexdigest()
        ),
        "unit_matches_candidate": (
            hashlib.sha256(UNIT_PATH.read_bytes()).hexdigest() == hashes["deploy/units/pan-tilt-gimbal-tft-display.service"]
        ),
        "loaded_display_package_hash_matches": (
            record.get("display_package_sha256") == runtime.get("package_artifact_sha256")
            == runtime.get("expected_package_artifact_sha256")
            == environment.get("GIMBAL_RELEASE_PACKAGE_SHA256")
            == display_package_sha256(hashes)
        ),
        "frame_is_fresh_and_hashed": (
            frame_snapshot_valid
            and mirror.get("sha256") == hashlib.sha256(frame_bytes).hexdigest()
        ),
        "frame_mode_is_240x320": (display.get("width"), display.get("height")) == (240, 320),
        "frame_sequence_advanced": recorded_checks.get("frame_sequence_advanced") is True,
        "preserved_services_unchanged_at_apply": recorded_checks.get("preserved_services_unchanged_at_apply") is True,
        "gpio17_unchanged_at_apply": recorded_checks.get("gpio17_unchanged_at_apply") is True,
        "fbcon_boot_argument_persisted": (
            cmdline["parameter_persisted"] is True
            and record.get("fbcon_parameter") == FBCON_MAP_ARGUMENT
            and recorded_checks.get("fbcon_boot_argument_persisted") is True
        ),
        "fbcon_mapping_is_safe": (
            _fbcon_map_is_safe_for_tft(framebuffer)
            and recorded_checks.get("fbcon_mapping_is_safe") is True
        ),
        "framebuffer_console_unbound": (
            framebuffer_console["bound"] is False
            and recorded_checks.get("framebuffer_console_unbound") is True
        ),
        "framebuffer_writer_is_renderer": (
            framebuffer_writer_pids == [display_pid]
            and recorded_checks.get("framebuffer_writer_is_renderer") is True
        ),
    }
    return {
        "status": "verified" if all(checks.values()) else "mismatch",
        "passed": all(checks.values()),
        "release_id": rid,
        "checks": checks,
        "runtime_release": runtime,
        "preserved_services": record.get("preserved_services", {}),
        "backup_directory": record.get("backup", {}).get("backup_directory"),
        "rollback_supported": True,
        "gpio17_unchanged": recorded_checks.get("gpio17_unchanged_at_apply") is True,
        "framebuffer_writer_pids": framebuffer_writer_pids,
        "fbcon_parameter_effective": cmdline["parameter_effective"],
        "reboot_required": cmdline["reboot_required"],
    }


def remote_rollback(rid: str) -> dict[str, Any]:
    record = _load_record(rid)
    current = _read_root_file(DROPIN_PATH)
    if current is None or f"Environment=GIMBAL_RELEASE_ID={rid}\n".encode() not in current:
        raise DeployError("TFT current release changed; refusing stale rollback")
    expected_renderer_hash = record.get("artifact_hashes", {}).get("tools/gimbal_tft_display.py")
    if hashlib.sha256(PROGRAM_PATH.read_bytes()).hexdigest() != expected_renderer_hash:
        raise DeployError("TFT installed renderer changed; refusing stale rollback")
    preserved_before = {unit: _unit_state(unit) for unit in PRESERVED_UNITS}
    gpio_before = _gpio17()
    cmdline_before_rollback = _cmdline_boot_state()
    backup_metadata = record.get("backup")
    if not isinstance(backup_metadata, dict):
        raise DeployError("TFT release has no valid rollback backup")
    _restore_backup(backup_metadata)
    restored_status = _status_snapshot()
    restored_runtime = restored_status.get("runtime_release", {})
    preserved_unchanged = _verify_preserved(preserved_before)
    gpio_unchanged = _gpio17() == gpio_before
    cmdline_after_rollback = _cmdline_boot_state()
    framebuffer_console_after_rollback = _framebuffer_console_state()
    framebuffer, _driver = _framebuffer()
    fbcon_mapping_is_safe = _fbcon_map_is_safe_for_tft(framebuffer)
    framebuffer_writer_pids = _framebuffer_writer_pids(framebuffer)
    display_pid = _unit_state(DISPLAY_UNIT)["pid"]
    renderer_restored = hashlib.sha256(PROGRAM_PATH.read_bytes()).hexdigest() == backup_metadata.get("renderer_sha256")
    service_active = _unit_state(DISPLAY_UNIT)["active"] == "active"
    identity_restored = (
        restored_runtime.get("release_id") == backup_metadata.get("previous_release_id")
        and restored_runtime.get("artifact_sha256") == backup_metadata.get("renderer_sha256")
        and restored_runtime.get("package_artifact_sha256") == backup_metadata.get("previous_package_sha256")
    )
    return {
        "status": "rolled_back" if all((renderer_restored, service_active, identity_restored, preserved_unchanged,
                                           gpio_unchanged, cmdline_after_rollback["parameter_persisted"],
                                           fbcon_mapping_is_safe,
                                           framebuffer_console_after_rollback["bound"] is False,
                                           framebuffer_writer_pids == [display_pid])) else "rollback_incomplete",
        "passed": all((renderer_restored, service_active, identity_restored, preserved_unchanged,
                       gpio_unchanged, cmdline_after_rollback["parameter_persisted"],
                       fbcon_mapping_is_safe,
                       framebuffer_console_after_rollback["bound"] is False,
                       framebuffer_writer_pids == [display_pid])),
        "release_id": rid,
        "renderer_restored": renderer_restored,
        "identity_restored": identity_restored,
        "service_active": service_active,
        "preserved_services_unchanged": preserved_unchanged,
        "gpio17_unchanged": gpio_unchanged,
        "fbcon_boot_argument_preserved": (
            cmdline_after_rollback["parameter_persisted"] is True
            and cmdline_after_rollback["before_sha256"] == cmdline_before_rollback["before_sha256"]
        ),
        "fbcon_mapping_is_safe": fbcon_mapping_is_safe,
        "framebuffer_console_unbound": framebuffer_console_after_rollback["bound"] is False,
        "framebuffer_writer_is_renderer": framebuffer_writer_pids == [display_pid],
        "framebuffer_writer_pids": framebuffer_writer_pids,
        "previous_release_id": restored_runtime.get("release_id"),
        "gpio17_or_can_commands_sent": False,
        "restart_set": [DISPLAY_UNIT],
    }


def _remote_command(args: argparse.Namespace) -> int:
    try:
        if args.mode == "rollback":
            if not RELEASE_RE.fullmatch(args.release_id):
                raise DeployError("invalid TFT release id")
            with _release_lock():
                payload = remote_rollback(args.release_id)
        else:
            hashes = _parse_artifacts(args.artifacts)
            if release_identity(
                args.commit,
                hashes,
                args.expected_previous_hash,
                args.expected_previous_unit_hash,
            ) != args.release_id:
                raise DeployError("TFT remote request has a mismatched release id")
            if args.mode == "preflight":
                payload = remote_preflight(
                    args.expected_previous_hash,
                    args.expected_previous_unit_hash,
                )
            elif args.mode == "apply":
                if args.archive == "-":
                    raise DeployError("TFT apply requires a release bundle")
                with _release_lock():
                    payload = remote_apply(
                        args.release_id,
                        args.commit,
                        args.expected_previous_hash,
                        args.expected_previous_unit_hash,
                        hashes,
                        args.archive,
                    )
            else:
                payload = remote_verify(
                    args.release_id,
                    args.commit,
                    args.expected_previous_hash,
                    args.expected_previous_unit_hash,
                    hashes,
                )
    except (DeployError, OSError, ValueError, KeyError, TypeError) as error:
        _output_json({"status": "error", "passed": False, "error": str(error)})
        return 2
    _output_json(payload)
    return 0 if payload.get("passed") is True or payload.get("status") == "rolled_back" else 1


def main(argv: list[str] | None = None) -> int:
    values = list(sys.argv[1:] if argv is None else argv)
    if values and values[0] == "--remote":
        parser = argparse.ArgumentParser()
        parser.add_argument("--remote", dest="mode", choices=("preflight", "apply", "verify", "rollback"), required=True)
        parser.add_argument("release_id")
        parser.add_argument("commit", nargs="?")
        parser.add_argument("expected_previous_hash", nargs="?")
        parser.add_argument("expected_previous_unit_hash", nargs="?")
        parser.add_argument("archive", nargs="?", default="-")
        parser.add_argument("artifacts", nargs="*")
        return _remote_command(parser.parse_args(values))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("preflight", "apply", "verify", "rollback"))
    parser.add_argument("release_id")
    parser.add_argument("commit", nargs="?")
    parser.add_argument("expected_previous_hash", nargs="?")
    parser.add_argument("expected_previous_unit_hash", nargs="?")
    parser.add_argument("artifacts", nargs="*")
    args = parser.parse_args(values)
    try:
        if args.mode == "rollback":
            if args.commit or args.expected_previous_hash or args.expected_previous_unit_hash or args.artifacts:
                raise DeployError("rollback takes only a release id")
            payload = _ssh_rollback(args.release_id)
        else:
            if not args.commit:
                raise DeployError("TFT release operation requires a source commit")
            if not args.expected_previous_hash:
                raise DeployError("TFT release operation requires the source-base renderer hash")
            if not args.expected_previous_unit_hash:
                raise DeployError("TFT release operation requires the source-base unit hash")
            hashes = _parse_artifacts(args.artifacts)
            if release_identity(
                args.commit,
                hashes,
                args.expected_previous_hash,
                args.expected_previous_unit_hash,
            ) != args.release_id:
                raise DeployError("TFT release id does not match the committed artifacts")
            _assert_candidate_source(args.commit, hashes)
            if args.mode == "apply":
                payload = _apply_local(
                    args.release_id,
                    args.commit,
                    args.expected_previous_hash,
                    args.expected_previous_unit_hash,
                    hashes,
                )
            else:
                payload = _ssh_remote(
                    args.mode,
                    args.release_id,
                    args.commit,
                    args.expected_previous_hash,
                    args.expected_previous_unit_hash,
                    hashes,
                )
        _output_json(payload)
        return 0 if payload.get("passed", payload.get("status") in {"success", "rolled_back"}) else 1
    except DeployError as error:
        _output_json({"status": "error", "passed": False, "error": str(error)})
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
