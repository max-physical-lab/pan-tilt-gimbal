#!/usr/bin/env python3
"""Manifest-bound deployment adapter for the Lyra tailnet operator panel."""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import socket
import stat
import struct
import subprocess
import sys
import tarfile
import tempfile
import time
from typing import Any
from urllib.error import URLError
from urllib.request import Request, urlopen


ADAPTER_VERSION = "2"
TARGET = "chenliangyu@100.99.30.38"
HOST_NAME = "lyra-monitor"
TAILNET_DOMAIN = "lyra-monitor.tail8c391d.ts.net"
TAILNET_ORIGIN = f"https://{TAILNET_DOMAIN}"
RELEASE_ROOT = Path("/opt/pan-tilt-gimbal-panel")
UNIT_PATH = Path("/etc/systemd/system/pan-tilt-gimbal-panel.service")
STATE_ROOT = Path("/var/lib/pan-tilt-gimbal-panel/releases")
BACKUP_ROOT = Path("/var/backups/pan-tilt-gimbal-panel")
LOCK_PATH = Path("/run/lock/pan-tilt-gimbal-panel.lock")
UNIT_RELATIVE_PATH = "deploy/units/pan-tilt-gimbal-panel.service"
MAX_ARCHIVE_BYTES = 8 * 1024 * 1024
MAX_ARTIFACT_BYTES = 2 * 1024 * 1024
MAX_ARTIFACT_BUNDLE_BYTES = 4 * 1024 * 1024
PANEL_READY_TIMEOUT_SECONDS = 15.0
PANEL_READY_POLL_SECONDS = 0.2
DISPLAY_STATUS_PATH = Path("/run/pan-tilt-gimbal-tft-display/status.json")
DISPLAY_FRAME_PATH = Path("/run/pan-tilt-gimbal-tft-display/frame.png")
DISPLAY_FRAME_MAX_BYTES = 512 * 1024
DISPLAY_STATUS_MAX_BYTES = 256 * 1024
DISPLAY_FRAME_MAX_AGE_NS = 5_000_000_000
RUNTIME_PATHS = (
    "tools/gimbal_panel.py",
    "web/cooling/control.mjs",
    "web/cooling/curve.mjs",
    "web/cooling/live.mjs",
    "web/cooling/model.mjs",
    "web/cooling/page.mjs",
    "web/cooling/readouts.mjs",
    "web/core/api.mjs",
    "web/core/control-api.mjs",
    "web/core/control-client.mjs",
    "web/core/poll.mjs",
    "web/core/store.mjs",
    "web/core/stream.mjs",
    "web/host-cooling.html",
    "web/motor-cooling.html",
    "web/motor.html",
    "web/motor/axis-card.mjs",
    "web/motor/camera.mjs",
    "web/motor/can-health.mjs",
    "web/motor/can-panel.mjs",
    "web/motor/derive.mjs",
    "web/motor/diagnose.mjs",
    "web/motor/interlocks.mjs",
    "web/motor/limits-panel.mjs",
    "web/motor/mode.mjs",
    "web/motor/model.mjs",
    "web/motor/motor.css",
    "web/motor/page.mjs",
    "web/motor/pose-controls.mjs",
    "web/motor/pose-gates.mjs",
    "web/motor/pose-panel.mjs",
    "web/motor/pose.mjs",
    "web/motor/power-bar.mjs",
    "web/motor/snapshot.mjs",
    "web/motor/speed-math.mjs",
    "web/motor/speed.mjs",
    "web/motor/stop-requests.mjs",
    "web/motor/stop.mjs",
    "web/motor/trajectory-charts.mjs",
    "web/motor/trajectory-model.mjs",
    "web/sensors.html",
    "web/sensors/clock.mjs",
    "web/sensors/imu-panel.mjs",
    "web/sensors/page.mjs",
    "web/sensors/power-panel.mjs",
    "web/sensors/rate-controls.mjs",
    "web/sensors/sensors.css",
    "web/sensors/source.mjs",
    "web/shell.css",
    "web/shell.mjs",
    "web/system.html",
    "web/system/display-card.mjs",
    "web/system/display-mirror.mjs",
    "web/system/events-card.mjs",
    "web/system/health-card.mjs",
    "web/system/labels.mjs",
    "web/system/link-card.mjs",
    "web/system/model.mjs",
    "web/system/power-card.mjs",
    "web/system/page.mjs",
    "web/system/releases-card.mjs",
    "web/system/system.css",
    "web/system/verdict.mjs",
    "web/ui/chart.mjs",
    "web/ui/controls.mjs",
    "web/ui/decimate.mjs",
    "web/ui/dom.mjs",
    "web/ui/format.mjs",
    "web/ui/legend.mjs",
    "web/ui/live-chart.mjs",
    "web/ui/ring.mjs",
    "web/ui/tile.mjs",
    "src/gimbalctl/panel/imu_stream.py",
    "src/gimbalctl/panel/web_assets.py",
    "src/gimbalctl/service/release_identity.py",
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/panel/__init__.py",
    "src/gimbalctl/service/__init__.py",
    "tools/release/deploy_tailnet_panel.py",
)
ARTIFACT_PATHS = (*RUNTIME_PATHS, UNIT_RELATIVE_PATH)
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
COMMIT_RE = re.compile(r"^(?:[0-9a-f]{40}|[0-9a-f]{64})$")
RID_RE = SHA256_RE
SERVICE_UNITS_TO_PRESERVE = (
    "pan-tilt-gimbal-api.service",
    "p900-fan-api.service",
    "pan-tilt-gimbal-imu-observer.service",
    "pan-tilt-gimbal-tft-display.service",
)


class DeployError(RuntimeError):
    pass


def _run(args: list[str], *, timeout: float = 10, input_bytes: bytes | None = None) -> subprocess.CompletedProcess[bytes]:
    try:
        result = subprocess.run(args, input=input_bytes, capture_output=True, timeout=timeout, check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise DeployError(f"command failed to run: {args[0]}: {error}") from error
    return result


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
    unsigned = {key: item for key, item in value.items() if key != "record_sha256"}
    return hashlib.sha256(_json_bytes(unsigned)).hexdigest() == digest


def _parse_artifacts(values: list[str]) -> dict[str, str]:
    result: dict[str, str] = {}
    for value in values:
        path, separator, digest = value.partition("=")
        if not separator or path not in ARTIFACT_PATHS or not SHA256_RE.fullmatch(digest):
            raise DeployError("invalid or unapproved panel artifact entry")
        if path in result:
            raise DeployError("duplicate panel artifact entry")
        result[path] = digest
    if set(result) != set(ARTIFACT_PATHS):
        raise DeployError("panel artifact list does not match the exact reviewed file set")
    return result


def release_identity(commit: str, hashes: dict[str, str]) -> str:
    if not COMMIT_RE.fullmatch(commit):
        raise DeployError("invalid source commit")
    if set(hashes) != set(ARTIFACT_PATHS):
        raise DeployError("artifact hashes do not match the exact reviewed file set")
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    for path in ARTIFACT_PATHS:
        digest.update(f"{path}={hashes[path]}\n".encode())
    return digest.hexdigest()


def _git_blob(commit: str, path: str) -> bytes:
    result = _run(["git", "show", f"{commit}:{path}"], timeout=10)
    if result.returncode:
        raise DeployError(f"cannot read {path} from committed release source")
    return result.stdout


def _assert_candidate_source(commit: str, hashes: dict[str, str], *, require_head: bool = True) -> None:
    if require_head:
        head = _run(["git", "rev-parse", "HEAD"])
        if head.returncode or head.stdout.decode().strip() != commit:
            raise DeployError("deployment source is not the checked-out commit")
    for path, expected in hashes.items():
        if hashlib.sha256(_git_blob(commit, path)).hexdigest() != expected:
            raise DeployError(f"committed artifact hash mismatch: {path}")


def _ssh_remote(mode: str, rid: str, commit: str, hashes: dict[str, str], archive: str = "-") -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify"}:
        raise DeployError("unsupported remote operation")
    pairs = [f"{path}={hashes[path]}" for path in ARTIFACT_PATHS]
    command = [
        "ssh",
        "-o",
        "BatchMode=yes",
        "-o",
        "ConnectTimeout=8",
        TARGET,
        "sudo",
        "-n",
        "/usr/bin/python3",
        "-",
        "--remote",
        mode,
        rid,
        commit,
        archive,
        *pairs,
    ]
    result = _run(command, timeout=90, input_bytes=Path(__file__).read_bytes())
    try:
        payload = json.loads(result.stdout.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        detail = result.stderr.decode("utf-8", "replace").strip()
        raise DeployError(f"Lyra returned malformed panel deployment JSON: {detail}") from error
    if not isinstance(payload, dict):
        raise DeployError("Lyra panel deployment result is not an object")
    if result.returncode:
        raise DeployError(str(payload.get("error") or result.stderr.decode("utf-8", "replace").strip()))
    return payload


def _apply_local(rid: str, commit: str, hashes: dict[str, str]) -> dict[str, Any]:
    _assert_candidate_source(commit, hashes)
    with tempfile.TemporaryDirectory(prefix="gimbal-panel-release-") as temporary:
        archive = Path(temporary) / "panel.tar"
        result = _run(["git", "archive", "--format=tar", "-o", str(archive), commit, *ARTIFACT_PATHS])
        if result.returncode:
            raise DeployError("could not create commit-pinned panel bundle")
        remote_archive = f"/tmp/pan-tilt-gimbal-panel-{rid}-{os.getpid()}.tar"
        try:
            copied = _run(
                ["scp", "-q", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", str(archive), f"{TARGET}:{remote_archive}"],
                timeout=60,
            )
            if copied.returncode:
                raise DeployError("could not transfer the panel release bundle to Lyra")
            return _ssh_remote("apply", rid, commit, hashes, remote_archive)
        finally:
            try:
                _run(
                    ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET, "rm", "-f", "--", remote_archive],
                    timeout=20,
                )
            except DeployError:
                # Preserve the primary transfer/deploy outcome. The destination
                # is a unique, exact /tmp filename and is harmless to retry.
                pass


def _output_json(value: dict[str, Any]) -> None:
    print(json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False))


def _command(args: argparse.Namespace) -> int:
    rid = args.release_id
    if not RID_RE.fullmatch(rid):
        raise DeployError("invalid release id")
    if args.mode == "rollback":
        if args.artifacts or args.commit:
            raise DeployError("rollback takes only a release id")
        _output_json(_ssh_remote_rollback(rid))
        return 0
    hashes = _parse_artifacts(args.artifacts)
    if not COMMIT_RE.fullmatch(args.commit or "") or release_identity(args.commit, hashes) != rid:
        raise DeployError("release id does not match the supplied commit and artifact hashes")
    _assert_candidate_source(args.commit, hashes, require_head=args.mode != "verify")
    if args.mode == "apply":
        payload = _apply_local(rid, args.commit, hashes)
    else:
        payload = _ssh_remote(args.mode, rid, args.commit, hashes)
    _output_json(payload)
    return 0 if payload.get("passed", payload.get("status") == "success") else 1


def _ssh_remote_rollback(rid: str) -> dict[str, Any]:
    command = [
        "ssh",
        "-o",
        "BatchMode=yes",
        "-o",
        "ConnectTimeout=8",
        TARGET,
        "sudo",
        "-n",
        "/usr/bin/python3",
        str(RELEASE_ROOT / "releases" / rid / "tools" / "release" / "deploy_tailnet_panel.py"),
        "--remote",
        "rollback",
        rid,
    ]
    result = _run(command, timeout=90)
    try:
        payload = json.loads(result.stdout.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise DeployError("Lyra returned malformed rollback JSON") from error
    if result.returncode:
        raise DeployError(str(payload.get("error") or result.stderr.decode("utf-8", "replace").strip()))
    if not isinstance(payload, dict):
        raise DeployError("Lyra rollback result is not an object")
    return payload


def _remote_command(args: argparse.Namespace) -> int:
    mode = args.remote_mode
    if mode == "rollback":
        try:
            payload = remote_rollback(args.release_id)
        except DeployError as error:
            _output_json({"status": "error", "error": str(error)})
            return 2
        _output_json(payload)
        return 0
    try:
        hashes = _parse_artifacts(args.artifacts)
        if release_identity(args.commit, hashes) != args.release_id:
            raise DeployError("release identity does not match the request")
        if mode == "preflight":
            payload = remote_preflight()
        elif mode == "apply":
            payload = remote_apply(args.release_id, args.commit, hashes, args.archive)
        elif mode == "verify":
            payload = remote_verify(args.release_id, args.commit, hashes)
        else:
            raise DeployError("unsupported remote operation")
    except DeployError as error:
        _output_json({"status": "error", "error": str(error)})
        return 2
    _output_json(payload)
    return 0


def _command_text(args: list[str], *, timeout: float = 10) -> str:
    result = _run(args, timeout=timeout)
    if result.returncode:
        raise DeployError(f"{args[0]} failed: {result.stderr.decode('utf-8', 'replace').strip()}")
    return result.stdout.decode("utf-8", "replace").strip()


def _unit_value(unit: str, property_name: str) -> str:
    return _command_text(["systemctl", "show", unit, "-p", property_name, "--value"])


def _service_snapshot() -> dict[str, dict[str, str]]:
    result: dict[str, dict[str, str]] = {}
    for unit in SERVICE_UNITS_TO_PRESERVE:
        result[unit] = {
            "active": _unit_value(unit, "ActiveState"),
            "pid": _unit_value(unit, "MainPID"),
        }
    return result


def _serve_status() -> tuple[dict[str, Any], str]:
    raw = _command_text(["tailscale", "serve", "status", "--json"])
    try:
        data = json.loads(raw)
    except json.JSONDecodeError as error:
        raise DeployError("Tailscale Serve status is not valid JSON") from error
    if not isinstance(data, dict):
        raise DeployError("Tailscale Serve status is not an object")
    return data, raw


def _serve_kind(data: dict[str, Any]) -> str:
    if not data:
        return "empty"
    web = data.get("Web")
    if not isinstance(web, dict) or len(web) != 1:
        return "conflict"
    endpoint, config = next(iter(web.items()))
    if endpoint not in {TAILNET_DOMAIN, f"{TAILNET_DOMAIN}:443"} or not isinstance(config, dict):
        return "conflict"
    handlers = config.get("Handlers")
    if not isinstance(handlers, dict) or set(handlers) != {"/"}:
        return "conflict"
    if handlers.get("/") != {"Proxy": "http://127.0.0.1:8787"}:
        return "conflict"
    if set(data) - {"Web", "AllowFunnel", "TCP", "Foreground"}:
        return "conflict"
    tcp = data.get("TCP", {})
    if tcp not in ({}, {"443": {"HTTPS": True}}) or data.get("Foreground") not in (None, {}):
        return "conflict"
    top_funnel = data.get("AllowFunnel", {})
    top_funnel_disabled = top_funnel is None or top_funnel is False or (
        isinstance(top_funnel, dict) and all(value is False for value in top_funnel.values())
    )
    if not top_funnel_disabled:
        return "conflict"
    if set(config) - {"Handlers", "AllowFunnel"}:
        return "conflict"
    endpoint_funnel = config.get("AllowFunnel", {})
    endpoint_funnel_disabled = endpoint_funnel is None or endpoint_funnel is False or (
        isinstance(endpoint_funnel, dict) and all(value is False for value in endpoint_funnel.values())
    )
    if not endpoint_funnel_disabled:
        return "conflict"
    return "managed"


def _systemd_installed_unit_hash() -> str | None:
    try:
        info = UNIT_PATH.lstat()
    except FileNotFoundError:
        return None
    if not UNIT_PATH.is_file() or UNIT_PATH.is_symlink():
        return "unsafe"
    if info.st_uid != 0:
        return "unsafe"
    return hashlib.sha256(UNIT_PATH.read_bytes()).hexdigest()


def _managed_directory_chain_safe(path: Path) -> bool:
    for candidate in (path, *path.parents):
        if candidate == Path("/"):
            break
        try:
            info = candidate.lstat()
        except FileNotFoundError:
            continue
        except OSError:
            return False
        mode = stat.S_IMODE(info.st_mode)
        if (
            not candidate.is_dir()
            or candidate.is_symlink()
            or info.st_uid != 0
            or not mode & 0o200
            or mode & 0o022
        ):
            return False
    return True


def _read_release_record(release_id: str) -> dict[str, Any] | None:
    path = STATE_ROOT / f"{release_id}.json"
    try:
        info = path.lstat()
        value = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None
    except (OSError, json.JSONDecodeError):
        return None
    if not path.is_file() or path.is_symlink() or info.st_uid != 0:
        return None
    if not isinstance(value, dict) or value.get("release_id") != release_id or not _verify_record(value):
        return None
    return value


def _current_release(*, require_receipt: bool = True) -> tuple[str | None, Path | None]:
    current = RELEASE_ROOT / "current"
    try:
        info = current.lstat()
    except FileNotFoundError:
        return None, None
    if not current.is_symlink() or info.st_uid != 0:
        raise DeployError("current panel path is not a root-owned managed symlink")
    target = current.resolve(strict=True)
    releases = (RELEASE_ROOT / "releases").resolve()
    if target.parent != releases or not RID_RE.fullmatch(target.name):
        raise DeployError("current panel symlink escapes the managed release directory")
    if require_receipt and _read_release_record(target.name) is None:
        raise DeployError("current panel release has no valid deployment receipt")
    return target.name, target


def _active_panel_identity() -> dict[str, Any] | None:
    request = Request("http://127.0.0.1:8787/api/diagnostics/local-release", headers={"Host": "127.0.0.1:8787"})
    try:
        with urlopen(request, timeout=2) as response:
            value = json.load(response)
    except (OSError, URLError, TimeoutError, json.JSONDecodeError):
        return None
    identity = value.get("release") if isinstance(value, dict) else None
    return identity if isinstance(identity, dict) else None


def _read_bounded_regular_file(path: Path, maximum_bytes: int) -> bytes:
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    descriptor = os.open(path, flags)
    try:
        info = os.fstat(descriptor)
        if not stat.S_ISREG(info.st_mode) or info.st_size < 1 or info.st_size > maximum_bytes:
            raise ValueError("file is not a bounded regular file")
        content = bytearray()
        while len(content) <= maximum_bytes:
            chunk = os.read(descriptor, min(65536, maximum_bytes + 1 - len(content)))
            if not chunk:
                break
            content.extend(chunk)
        if len(content) != info.st_size or len(content) > maximum_bytes:
            raise ValueError("file changed while being read")
        return bytes(content)
    finally:
        os.close(descriptor)


def _tft_renderer_preview_ready(*, attempts: int = 3) -> bool:
    """Require a fresh, internally consistent renderer frame before panel release."""
    for _attempt in range(attempts):
        try:
            initial = json.loads(_read_bounded_regular_file(DISPLAY_STATUS_PATH, DISPLAY_STATUS_MAX_BYTES))
            display = initial.get("display") if isinstance(initial, dict) else None
            mirror = display.get("mirror") if isinstance(display, dict) else None
            runtime = initial.get("runtime_release") if isinstance(initial, dict) else None
            sequence = mirror.get("sequence") if isinstance(mirror, dict) else None
            digest = mirror.get("sha256") if isinstance(mirror, dict) else None
            heartbeat = mirror.get("heartbeat_monotonic_ns") if isinstance(mirror, dict) else None
            if (
                not isinstance(display, dict)
                or display.get("state") != "rendered"
                or (display.get("width"), display.get("height")) != (240, 320)
                or not isinstance(mirror, dict)
                or mirror.get("source") != "renderer-output"
                or type(sequence) is not int
                or sequence < 1
                or not isinstance(digest, str)
                or re.fullmatch(r"[0-9a-f]{64}", digest) is None
                or type(heartbeat) is not int
                or not isinstance(runtime, dict)
                or not isinstance(runtime.get("release_id"), str)
            ):
                return False
            age = time.monotonic_ns() - heartbeat
            if not 0 <= age <= DISPLAY_FRAME_MAX_AGE_NS:
                return False
            image = _read_bounded_regular_file(DISPLAY_FRAME_PATH, DISPLAY_FRAME_MAX_BYTES)
            if (
                len(image) < 24
                or not image.startswith(b"\x89PNG\r\n\x1a\n")
                or image[12:16] != b"IHDR"
                or struct.unpack(">II", image[16:24]) != (240, 320)
                or hashlib.sha256(image).hexdigest() != digest
            ):
                continue
            confirmed = json.loads(_read_bounded_regular_file(DISPLAY_STATUS_PATH, DISPLAY_STATUS_MAX_BYTES))
            confirmed_display = confirmed.get("display") if isinstance(confirmed, dict) else None
            confirmed_mirror = confirmed_display.get("mirror") if isinstance(confirmed_display, dict) else None
            confirmed_runtime = confirmed.get("runtime_release") if isinstance(confirmed, dict) else None
            if (
                isinstance(confirmed_display, dict)
                and confirmed_display.get("state") == "rendered"
                and (confirmed_display.get("width"), confirmed_display.get("height")) == (240, 320)
                and isinstance(confirmed_mirror, dict)
                and confirmed_mirror.get("source") == "renderer-output"
                and confirmed_mirror.get("sequence") == sequence
                and confirmed_mirror.get("sha256") == digest
                and isinstance(confirmed_runtime, dict)
                and isinstance(confirmed_runtime.get("release_id"), str)
                and confirmed_runtime.get("release_id") == runtime.get("release_id")
                and type(confirmed_mirror.get("heartbeat_monotonic_ns")) is int
                and 0 <= time.monotonic_ns() - confirmed_mirror["heartbeat_monotonic_ns"] <= DISPLAY_FRAME_MAX_AGE_NS
            ):
                return True
        except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError):
            return False
    return False


def _display_preview_endpoint_healthy() -> bool:
    request = Request("http://127.0.0.1:8787/api/display/frame", headers={"Host": "127.0.0.1:8787"})
    try:
        with urlopen(request, timeout=3) as response:
            image = response.read(DISPLAY_FRAME_MAX_BYTES + 1)
            etag = f'"{hashlib.sha256(image).hexdigest()}"'
            return (
                response.status == 200
                and response.headers.get_content_type() == "image/png"
                and response.headers.get("X-Display-Source") == "renderer-output"
                and response.headers.get("ETag") == etag
                and len(image) <= DISPLAY_FRAME_MAX_BYTES
                and len(image) >= 24
                and image.startswith(b"\x89PNG\r\n\x1a\n")
                and image[12:16] == b"IHDR"
                and struct.unpack(">II", image[16:24]) == (240, 320)
            )
    except (OSError, URLError, TimeoutError, ValueError):
        return False


def _base_preflight() -> tuple[dict[str, bool], dict[str, Any]]:
    try:
        model = Path("/proc/device-tree/model").read_bytes().decode("utf-8", "replace").replace("\0", "").strip()
    except OSError:
        model = ""
    try:
        tailscale = json.loads(_command_text(["tailscale", "status", "--json"]))
        tailscale_running = tailscale.get("BackendState") == "Running"
        cert_ready = TAILNET_DOMAIN in tailscale.get("CertDomains", [])
    except (DeployError, json.JSONDecodeError, AttributeError):
        tailscale = {}
        tailscale_running = cert_ready = False

    try:
        motor_req = Request("http://100.99.30.38:8765/api/status")
        with urlopen(motor_req, timeout=3) as response:
            motor = json.load(response)
        motor_healthy = response.status == 200 and motor.get("status") == "ok"
    except (OSError, URLError, TimeoutError, json.JSONDecodeError, AttributeError):
        motor = {}
        motor_healthy = False
    try:
        fan_req = Request("http://100.99.30.38:8766/api/fan/status")
        with urlopen(fan_req, timeout=3) as response:
            fan = json.load(response)
        fan_healthy = response.status == 200 and fan.get("status") == "ok"
    except (OSError, URLError, TimeoutError, json.JSONDecodeError, AttributeError):
        fan = {}
        fan_healthy = False

    managed_paths_safe = all(
        _managed_directory_chain_safe(path)
        for path in (RELEASE_ROOT, RELEASE_ROOT / "releases", STATE_ROOT, BACKUP_ROOT, UNIT_PATH.parent)
    )

    try:
        unit_state = _unit_value("pan-tilt-gimbal-panel.service", "LoadState")
        previous_enable_state = _unit_value("pan-tilt-gimbal-panel.service", "UnitFileState")
        previous_active_state = _unit_value("pan-tilt-gimbal-panel.service", "ActiveState")
        previous_id, previous_path = _current_release()
        installed_unit_hash = _systemd_installed_unit_hash()
        record = _read_release_record(previous_id) if previous_id else None
        unit_managed = unit_state == "not-found" and previous_id is None and installed_unit_hash is None
        if unit_state != "not-found" and record is not None:
            unit_managed = (
                installed_unit_hash == record.get("installed_unit_sha256")
                and previous_enable_state in {"enabled", "disabled"}
                and previous_active_state in {"active", "inactive", "failed"}
            )
            identity = _active_panel_identity()
            if _unit_value("pan-tilt-gimbal-panel.service", "ActiveState") == "active":
                unit_managed = unit_managed and identity is not None and identity.get("component") == "tailnet-panel"
        port_open = False
        try:
            with socket.create_connection(("127.0.0.1", 8787), timeout=0.25):
                port_open = True
        except OSError:
            pass
        port_ok = (not port_open and (previous_id is None or unit_managed)) or (
            port_open and previous_id is not None and unit_managed
        )
        serve_json, serve_text = _serve_status()
        serve_ok = _serve_kind(serve_json) in {"empty", "managed"}
        sudo_ok = _run(["sudo", "-n", "true"]).returncode == 0
    except (DeployError, OSError):
        previous_id = previous_path = installed_unit_hash = record = None
        unit_state = "unknown"
        unit_managed = port_ok = serve_ok = sudo_ok = False
        serve_json = {}

    checks = {
        "host_is_lyra": os.uname().nodename.split(".")[0].lower() == "lyra",
        "target_is_pi4": "Raspberry Pi 4 Model B" in model,
        "tailscale_running": tailscale_running,
        "tailnet_https_ready": cert_ready,
        "motor_api_healthy": motor_healthy,
        "fan_api_healthy": fan_healthy,
        "tft_renderer_preview_ready": _tft_renderer_preview_ready(),
        "panel_port_available_or_managed": port_ok,
        "serve_config_empty_or_managed": serve_ok,
        "managed_unit_or_absent": unit_managed,
        "managed_paths_safe": managed_paths_safe,
        "sudo_noninteractive_available": sudo_ok,
    }
    state = {
        "previous_release_id": previous_id,
        "previous_release_path": str(previous_path) if previous_path else None,
        "previous_unit_hash": installed_unit_hash if installed_unit_hash != "unsafe" else None,
        "previous_unit_state": unit_state,
        "previous_unit_active": _safe_unit_property("ActiveState"),
        "previous_unit_enabled": _safe_unit_property("UnitFileState"),
        "serve_config": serve_json,
        "serve_kind": _serve_kind(serve_json),
        "preserved_services": _service_snapshot_safe(),
        "motor_api_status": motor.get("status"),
        "fan_api_status": fan.get("status"),
    }
    return checks, state


def _safe_unit_property(name: str) -> str:
    try:
        return _unit_value("pan-tilt-gimbal-panel.service", name)
    except DeployError:
        return "not-found"


def _panel_listener_released() -> bool:
    result = _run(["ss", "-H", "-ltn", "sport", "=", ":8787"], timeout=5)
    if result.returncode:
        raise DeployError("could not verify that the panel listener has stopped")
    return not result.stdout.strip()


def _service_snapshot_safe() -> dict[str, dict[str, str]]:
    try:
        return _service_snapshot()
    except DeployError:
        return {}


def remote_preflight() -> dict[str, Any]:
    checks, state = _base_preflight()
    return {
        "status": "ok" if all(checks.values()) else "blocked",
        "passed": all(checks.values()),
        "checks": checks,
        "state": state,
        "host": os.uname().nodename,
        "tailnet_url": TAILNET_ORIGIN,
    }


def _acquire_lock() -> int:
    LOCK_PATH.parent.mkdir(parents=True, exist_ok=True)
    descriptor = os.open(LOCK_PATH, os.O_CREAT | os.O_RDWR, 0o600)
    try:
        fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as error:
        os.close(descriptor)
        raise DeployError("another panel deployment is in progress") from error
    return descriptor


def _write_atomic(path: Path, data: bytes, mode: int = 0o644) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
    try:
        os.fchmod(fd, mode)
        with os.fdopen(fd, "wb") as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        directory_fd = os.open(path.parent, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    finally:
        try:
            os.unlink(temporary)
        except FileNotFoundError:
            pass


def _extract_archive(archive_path: str, destination: Path, hashes: dict[str, str]) -> None:
    if not re.fullmatch(r"/tmp/pan-tilt-gimbal-panel-[0-9a-f]{64}-[0-9]+[.]tar", archive_path):
        raise DeployError("release archive path is outside the approved temporary location")
    archive = Path(archive_path)
    if not archive.is_file() or archive.is_symlink():
        raise DeployError("release archive is missing or unsafe")
    if archive.stat().st_size > MAX_ARCHIVE_BYTES:
        raise DeployError("release archive exceeds the transfer-size limit")
    with tarfile.open(archive, "r:") as tar:
        allowed_directories = {
            parent.as_posix()
            for relative in ARTIFACT_PATHS
            for parent in PurePosixPath(relative).parents
            if parent.as_posix() != "."
        }
        maximum_member_count = len(ARTIFACT_PATHS) + len(allowed_directories)
        members = []
        for member in tar:
            members.append(member)
            if len(members) > maximum_member_count:
                raise DeployError("release archive contains too many members")
        seen_names: set[str] = set()
        file_members: dict[str, tarfile.TarInfo] = {}
        declared_bundle_bytes = 0
        for member in members:
            name = member.name.rstrip("/") if member.isdir() else member.name
            pure = PurePosixPath(name)
            if (
                pure.is_absolute()
                or pure.as_posix() != name
                or (member.isdir() and member.name not in {name, name + "/"})
                or any(part in {"", ".", ".."} for part in pure.parts)
                or name in seen_names
            ):
                raise DeployError("release archive contains a duplicate or unsafe path")
            seen_names.add(name)
            if member.isdir():
                if name not in allowed_directories or member.size != 0:
                    raise DeployError("release archive contains an unapproved directory")
                continue
            if not member.isfile() or name not in ARTIFACT_PATHS:
                raise DeployError("release archive contains a non-regular or unapproved path")
            if member.size < 0 or member.size > MAX_ARTIFACT_BYTES:
                raise DeployError("release archive contains an artifact over the per-file size limit")
            declared_bundle_bytes += member.size
            if declared_bundle_bytes > MAX_ARTIFACT_BUNDLE_BYTES:
                raise DeployError("release archive exceeds the artifact bundle size limit")
            file_members[name] = member
        if set(file_members) != set(ARTIFACT_PATHS):
            raise DeployError("release archive files differ from the exact allowlist")

        verified_files: dict[str, bytes] = {}
        for name, member in file_members.items():
            source = tar.extractfile(member)
            if source is None:
                raise DeployError("release archive contains an unreadable file")
            content = source.read()
            if hashlib.sha256(content).hexdigest() != hashes[name]:
                raise DeployError(f"transferred artifact hash mismatch: {name}")
            verified_files[name] = content

    destination.mkdir(mode=0o700, parents=True)
    for name, content in verified_files.items():
        target = destination.joinpath(*PurePosixPath(name).parts)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(content)


def _json_health(url: str) -> dict[str, Any]:
    try:
        request = Request(url, headers={"Host": "127.0.0.1:8787"})
        with urlopen(request, timeout=4) as response:
            value = json.load(response)
            if response.status != 200 or not isinstance(value, dict):
                return {}
            return value
    except (OSError, URLError, TimeoutError, json.JSONDecodeError):
        return {}


def _page_health(*, timeout: float = 4) -> bool:
    request = Request("http://127.0.0.1:8787/", headers={"Host": "127.0.0.1:8787"})
    try:
        with urlopen(request, timeout=timeout) as response:
            body = response.read(1_048_576)
            return (
                response.status == 200
                and response.headers.get_content_type() == "text/html"
                and "系統總覽".encode("utf-8") in body
            )
    except (OSError, URLError, TimeoutError):
        return False


def _loopback_listener_ready() -> bool:
    try:
        listeners = _command_text(["ss", "-H", "-ltn", "sport", "=", ":8787"], timeout=2)
    except DeployError:
        return False
    return bool(listeners) and all(
        "127.0.0.1:8787" in line or "[::1]:8787" in line for line in listeners.splitlines()
    )


def _wait_for_local_panel_ready(timeout: float = PANEL_READY_TIMEOUT_SECONDS) -> None:
    deadline = time.monotonic() + timeout
    while True:
        if _loopback_listener_ready() and _page_health(timeout=1):
            return
        if time.monotonic() >= deadline:
            raise DeployError(f"panel loopback page did not become ready within {timeout:g} seconds")
        time.sleep(PANEL_READY_POLL_SECONDS)


def _runtime_checks(rid: str, hashes: dict[str, str]) -> dict[str, bool]:
    root = RELEASE_ROOT / "releases" / rid
    identity_response = _json_health("http://127.0.0.1:8787/api/diagnostics/local-release")
    identity = identity_response.get("release") if isinstance(identity_response, dict) else None
    if not isinstance(identity, dict):
        identity = {}
    expected_paths = {
        str((root / path).resolve()): hashes[path]
        for path in RUNTIME_PATHS
    }
    artifacts = identity.get("artifacts") if isinstance(identity.get("artifacts"), dict) else {}
    api_status = _json_health("http://127.0.0.1:8787/api/status")
    fan_status = _json_health("http://127.0.0.1:8787/api/fan/status")
    try:
        unit_ok = (
            _unit_value("pan-tilt-gimbal-panel.service", "ActiveState") == "active"
            and _unit_value("pan-tilt-gimbal-panel.service", "User") == "chenliangyu"
            and hashlib.sha256(UNIT_PATH.read_bytes()).hexdigest() == hashes[UNIT_RELATIVE_PATH]
        )
        enabled = _unit_value("pan-tilt-gimbal-panel.service", "UnitFileState") == "enabled"
    except (DeployError, OSError):
        unit_ok = enabled = False
    try:
        serve_json, serve_text = _serve_status()
        serve_ok = _serve_kind(serve_json) == "managed" and TAILNET_DOMAIN in serve_text and "127.0.0.1:8787" in serve_text
    except DeployError:
        serve_ok = False
    bind_ok = _loopback_listener_ready()
    try:
        current_id, _current_path = _current_release(require_receipt=False)
    except DeployError:
        current_id = None
    return {
        "service_active": unit_ok,
        "service_enabled": enabled,
        "current_release_matches": current_id == rid,
        "process_release_matches": identity.get("component") == "tailnet-panel" and identity.get("release_id") == rid,
        "loaded_artifact_hashes_match": all(artifacts.get(path) == digest for path, digest in expected_paths.items()),
        "page_served": _page_health(),
        "display_preview_endpoint_healthy": _display_preview_endpoint_healthy(),
        "motor_api_proxy_healthy": api_status.get("status") == "ok",
        "fan_api_proxy_healthy": fan_status.get("status") == "ok",
        "tailscale_https_route_ready": serve_ok,
        "listener_is_loopback_only": bind_ok,
    }


def _atomic_current(release_path: Path | None) -> None:
    current = RELEASE_ROOT / "current"
    if release_path is None:
        try:
            current.unlink()
        except FileNotFoundError:
            pass
        return
    temporary = RELEASE_ROOT / f".current-{os.getpid()}"
    try:
        temporary.unlink()
    except FileNotFoundError:
        pass
    temporary.symlink_to(release_path)
    os.replace(temporary, current)


def _restore_panel_runtime(
    release_path: Path | None,
    unit_bytes: bytes | None,
    enabled_state: str,
    active_state: str,
    *,
    restore_service_state: bool,
) -> None:
    errors: list[str] = []
    if unit_bytes is None and restore_service_state:
        result = _run(["systemctl", "disable", "--now", "pan-tilt-gimbal-panel.service"], timeout=30)
        load_state = _safe_unit_property("LoadState")
        main_pid = _safe_unit_property("MainPID")
        active_state_now = _safe_unit_property("ActiveState")
        if result.returncode and load_state != "not-found":
            errors.append("new panel service could not be stopped")
        if active_state_now == "active" or main_pid not in {"0", "", "not-found"}:
            errors.append("new panel service still has a running process")
        try:
            if not _panel_listener_released():
                errors.append("new panel listener is still open")
        except DeployError as error:
            errors.append(str(error))
        if errors:
            raise DeployError("panel stop was not confirmed: " + "; ".join(errors))

    _atomic_current(release_path)
    if unit_bytes is None:
        try:
            UNIT_PATH.unlink()
        except FileNotFoundError:
            pass
    else:
        _write_atomic(UNIT_PATH, unit_bytes)

    result = _run(["systemctl", "daemon-reload"], timeout=30)
    if result.returncode:
        errors.append("systemd daemon-reload failed")

    if restore_service_state:
        if unit_bytes is not None:
            if enabled_state == "enabled":
                command = ["systemctl", "enable", "pan-tilt-gimbal-panel.service"]
            elif enabled_state == "disabled":
                command = ["systemctl", "disable", "pan-tilt-gimbal-panel.service"]
            else:
                errors.append(f"unsupported previous unit enablement state: {enabled_state!r}")
                command = []
            if command:
                result = _run(command, timeout=30)
                if result.returncode:
                    errors.append("previous panel unit enablement could not be restored")

            if active_state == "active":
                command = ["systemctl", "restart", "pan-tilt-gimbal-panel.service"]
            elif active_state in {"inactive", "failed", "deactivating"}:
                command = ["systemctl", "stop", "pan-tilt-gimbal-panel.service"]
            else:
                errors.append(f"unsupported previous panel active state: {active_state!r}")
                command = []
            if command:
                result = _run(command, timeout=30)
                if result.returncode:
                    errors.append("previous panel service state could not be restored")

    try:
        actual_id, _ = _current_release()
        expected_id = release_path.name if release_path is not None else None
        if actual_id != expected_id:
            errors.append("previous panel release link was not restored")
        if unit_bytes is None:
            if _safe_unit_property("LoadState") != "not-found":
                errors.append("panel unit remains installed unexpectedly")
            if restore_service_state and not _panel_listener_released():
                errors.append("panel listener remains open after unit removal")
        elif _systemd_installed_unit_hash() != hashlib.sha256(unit_bytes).hexdigest():
            errors.append("previous panel unit bytes were not restored")
        if restore_service_state and unit_bytes is not None:
            if _safe_unit_property("UnitFileState") != enabled_state:
                errors.append("previous panel unit enablement does not match its snapshot")
            actual_active = _safe_unit_property("ActiveState")
            if (active_state == "active") != (actual_active == "active"):
                errors.append("previous panel active state does not match its snapshot")
    except DeployError as error:
        errors.append(str(error))

    if errors:
        raise DeployError("panel runtime recovery incomplete: " + "; ".join(errors))


def _tailscale_serve_enable() -> None:
    result = _run(["tailscale", "serve", "--bg", "8787"], timeout=20)
    if result.returncode:
        raise DeployError("Tailscale Serve could not publish the local panel: " + result.stderr.decode("utf-8", "replace"))


def _tailscale_serve_disable() -> None:
    result = _run(["tailscale", "serve", "--bg", "8787", "off"], timeout=20)
    if result.returncode:
        raise DeployError("Tailscale Serve could not remove the panel endpoint")


def _restore_serve_after_failed_apply(
    observed_after: dict[str, Any] | None,
    previous_config: dict[str, Any],
) -> None:
    if observed_after is None:
        raise DeployError(
            "Tailscale Serve publication was attempted but its exact result was not verified; "
            "leaving the route untouched for manual reconciliation"
        )
    current_serve, _ = _serve_status()
    if current_serve != observed_after or _serve_kind(current_serve) != "managed":
        raise DeployError("Tailscale Serve changed during recovery; refusing to reset an unverified route")
    _tailscale_serve_disable()
    restored_serve, _ = _serve_status()
    if restored_serve != previous_config:
        raise DeployError("Tailscale Serve did not return to its pre-deployment configuration")


def remote_apply(rid: str, commit: str, hashes: dict[str, str], archive_path: str) -> dict[str, Any]:
    lock_fd = _acquire_lock()
    backup_dir: Path | None = None
    release_path = RELEASE_ROOT / "releases" / rid
    serve_added = False
    serve_attempted = False
    serve_config_after: dict[str, Any] | None = None
    transaction_started = False
    release_created = False
    runtime_state_changed = False
    activation_started = False
    unit_was_present = UNIT_PATH.exists()
    previous_path: Path | None = None
    previous_unit: bytes | None = None
    previous_active = "not-found"
    previous_enabled = "not-found"
    try:
        checks, state = _base_preflight()
        if not all(checks.values()):
            failures = ", ".join(key for key, passed in checks.items() if not passed)
            raise DeployError("live preflight rejected panel deployment: " + failures)
        if release_path.exists() or release_path.is_symlink():
            raise DeployError("release directory already exists; refusing to overwrite it")
        previous_id = state["previous_release_id"]
        previous_path = Path(state["previous_release_path"]) if state["previous_release_path"] else None
        previous_unit = UNIT_PATH.read_bytes() if unit_was_present else None
        previous_active = state["previous_unit_active"]
        previous_enabled = state["previous_unit_enabled"]
        old_serve = state["serve_config"]
        serve_added = state["serve_kind"] == "empty"
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        backup_dir = BACKUP_ROOT / f"{stamp}-{rid[:12]}"
        backup_dir.mkdir(mode=0o700, parents=True, exist_ok=False)
        if previous_unit is not None:
            (backup_dir / "pan-tilt-gimbal-panel.service").write_bytes(previous_unit)
        (backup_dir / "previous-state.json").write_text(
            json.dumps(
                {
                    "release_id": rid,
                    "previous_release_id": previous_id,
                    "previous_release_path": str(previous_path) if previous_path else None,
                    "previous_unit_active": previous_active,
                    "previous_unit_enabled": previous_enabled,
                    "previous_unit_present": unit_was_present,
                    "previous_serve_config": old_serve,
                },
                indent=2,
                sort_keys=True,
            )
            + "\n",
            encoding="utf-8",
        )
        transaction_started = True
        with tempfile.TemporaryDirectory(prefix=f"panel-{rid[:12]}-") as temporary:
            staged = Path(temporary) / "payload"
            _extract_archive(archive_path, staged, hashes)
            release_path.mkdir(mode=0o755, parents=True)
            release_created = True
            for relative in ARTIFACT_PATHS:
                source = staged / relative
                destination = release_path / relative
                destination.parent.mkdir(mode=0o755, parents=True, exist_ok=True)
                shutil.copyfile(source, destination)
                destination.chmod(0o644)
            artifacts = {
                str((release_path / path).resolve()): hashes[path]
                for path in RUNTIME_PATHS
            }
            artifact_record = {
                "schema": "pan-tilt-gimbal.runtime-artifacts.v1",
                "component": "tailnet-panel",
                "release_id": rid,
                "source_commit": commit,
                "adapter_version": ADAPTER_VERSION,
                "published_at_utc": datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z"),
                "artifacts": artifacts,
            }
            artifact_record["manifest_sha256"] = hashlib.sha256(_json_bytes(artifact_record)).hexdigest()
            (release_path / "runtime-artifacts.json").write_text(
                json.dumps(artifact_record, indent=2, sort_keys=True) + "\n", encoding="utf-8"
            )
            (release_path / "release.env").write_text(
                f"GIMBAL_RELEASE_ID={rid}\nGIMBAL_RELEASE_ARTIFACTS_FILE={release_path}/runtime-artifacts.json\n",
                encoding="ascii",
            )
        os.chmod(release_path / "runtime-artifacts.json", 0o644)
        os.chmod(release_path / "release.env", 0o644)
        unit_source = release_path / UNIT_RELATIVE_PATH
        runtime_state_changed = True
        _write_atomic(UNIT_PATH, unit_source.read_bytes())
        _atomic_current(release_path)
        activation_started = True
        for command in (
            ["systemctl", "daemon-reload"],
            ["systemctl", "enable", "pan-tilt-gimbal-panel.service"],
            ["systemctl", "restart", "pan-tilt-gimbal-panel.service"],
        ):
            result = _run(command, timeout=30)
            if result.returncode:
                raise DeployError(f"service activation failed: {' '.join(command)}")
        _wait_for_local_panel_ready()
        checks_now = _runtime_checks(rid, hashes)
        local_checks = {key: value for key, value in checks_now.items() if key != "tailscale_https_route_ready"}
        if not all(local_checks.values()):
            failures = ", ".join(sorted(key for key, passed in local_checks.items() if not passed))
            raise DeployError(f"local panel health check failed before Tailscale publication: {failures}")
        if serve_added:
            serve_attempted = True
            _tailscale_serve_enable()
            serve_config_after, _ = _serve_status()
        checks_now = _runtime_checks(rid, hashes)
        if not all(checks_now.values()):
            raise DeployError("post-publication runtime verification failed")
        preserved_after = _service_snapshot()
        preserved_before = state["preserved_services"]
        if preserved_after != preserved_before:
            raise DeployError("a non-panel service changed state during panel deployment")
        record = _seal_record(
            {
                "schema": "pan-tilt-gimbal.tailnet-panel-deployment.v1",
                "status": "success",
                "release_id": rid,
                "source_commit": commit,
                "artifact_hashes": hashes,
                "adapter_version": ADAPTER_VERSION,
                "backup_directory": str(backup_dir),
                "previous_release_id": previous_id,
                "previous_release_path": str(previous_path) if previous_path else None,
                "previous_unit_present": unit_was_present,
                "previous_unit_sha256": hashlib.sha256(previous_unit).hexdigest() if previous_unit is not None else None,
                "previous_unit_active": previous_active,
                "previous_unit_enabled": previous_enabled,
                "previous_serve_config": old_serve,
                "serve_added_by_release": serve_added,
                "serve_config_after": serve_config_after or old_serve,
                "installed_unit_sha256": hashes[UNIT_RELATIVE_PATH],
                "preserved_services_before": preserved_before,
                "preserved_services_after": preserved_after,
                "created_at_utc": datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z"),
                "published_at_utc": datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z"),
            }
        )
        STATE_ROOT.mkdir(mode=0o700, parents=True, exist_ok=True)
        _write_atomic(STATE_ROOT / f"{rid}.json", (json.dumps(record, indent=2, sort_keys=True) + "\n").encode(), 0o600)
        return {
            "status": "success",
            "release_id": rid,
            "backup_directory": str(backup_dir),
            "rollback_supported": True,
            "checks": checks_now,
            "preserved_services": preserved_after,
            "tailnet_url": TAILNET_ORIGIN,
        }
    except BaseException as error:
        if not transaction_started:
            raise DeployError(f"deployment rejected before changing panel runtime state: {error}") from error
        try:
            if runtime_state_changed:
                _restore_panel_runtime(
                    previous_path,
                    previous_unit,
                    previous_enabled,
                    previous_active,
                    restore_service_state=activation_started,
            )
            if serve_attempted:
                _restore_serve_after_failed_apply(serve_config_after, state["serve_config"])
            if release_created:
                current_id, _ = _current_release()
                if current_id == rid:
                    raise DeployError("failed release is still the current panel release; preserving its files")
                shutil.rmtree(release_path)
        except BaseException as recovery_error:
            raise DeployError(f"deployment failed and automatic rollback was incomplete: {error}; {recovery_error}") from error
        if isinstance(error, DeployError):
            raise DeployError(f"deployment rejected; previous panel state restored: {error}") from error
        raise DeployError(f"deployment failed; previous panel state restored: {error}") from error
    finally:
        os.close(lock_fd)


def remote_verify(rid: str, commit: str, hashes: dict[str, str]) -> dict[str, Any]:
    checks = _runtime_checks(rid, hashes)
    try:
        record = _read_release_record(rid)
        checks["deployment_receipt_valid"] = record is not None and record.get("source_commit") == commit
        checks["tailnet_acl_scope"] = _serve_kind(_serve_status()[0]) == "managed"
    except DeployError:
        checks["deployment_receipt_valid"] = False
        checks["tailnet_acl_scope"] = False
    return {
        "status": "ok" if all(checks.values()) else "mismatch",
        "passed": all(checks.values()),
        "checks": checks,
        "release_id": rid,
        "tailnet_url": TAILNET_ORIGIN,
        "process": _active_panel_identity(),
    }


def remote_rollback(rid: str) -> dict[str, Any]:
    if not RID_RE.fullmatch(rid):
        raise DeployError("invalid release id")
    lock_fd = _acquire_lock()
    try:
        record = _read_release_record(rid)
        if record is None or record.get("status") != "success":
            raise DeployError("deployment receipt integrity check failed")
        record_path = STATE_ROOT / f"{rid}.json"
        record_bytes = record_path.read_bytes()
        current_id, _ = _current_release()
        if current_id != rid:
            raise DeployError("current panel release changed; refusing stale rollback")
        expected_script = (RELEASE_ROOT / "releases" / rid / "tools" / "release" / "deploy_tailnet_panel.py").resolve(
            strict=True
        )
        running_script = Path(__file__).resolve(strict=True)
        expected_script_hash = record.get("artifact_hashes", {}).get("tools/release/deploy_tailnet_panel.py")
        if (
            running_script != expected_script
            or hashlib.sha256(running_script.read_bytes()).hexdigest() != expected_script_hash
        ):
            raise DeployError("rollback adapter is not the exact script from this release")
        if _systemd_installed_unit_hash() != record.get("installed_unit_sha256"):
            raise DeployError("installed panel unit changed since release; refusing rollback")
        serve_now, _ = _serve_status()
        expected_serve = record.get("serve_config_after")
        previous_serve = record.get("previous_serve_config")
        if not isinstance(expected_serve, dict) or serve_now != expected_serve:
            raise DeployError("Tailscale Serve configuration changed; refusing to alter it during rollback")
        expected_serve_kind = "managed" if expected_serve else "empty"
        if _serve_kind(serve_now) != expected_serve_kind:
            raise DeployError("Tailscale Serve is not the exact tailnet-only route recorded by this release")
        if not isinstance(previous_serve, dict) or _serve_kind(previous_serve) not in {"empty", "managed"}:
            raise DeployError("saved previous Tailscale Serve configuration is invalid")
        previous_path_text = record.get("previous_release_path")
        previous_path = Path(previous_path_text) if isinstance(previous_path_text, str) else None
        if previous_path is not None:
            if not previous_path.is_dir() or previous_path.parent != (RELEASE_ROOT / "releases").resolve():
                raise DeployError("previous panel release path is invalid")
        backup_dir = Path(record["backup_directory"])
        if backup_dir.parent != BACKUP_ROOT or not backup_dir.is_dir():
            raise DeployError("rollback backup is unavailable")
        current_path = RELEASE_ROOT / "releases" / rid
        current_unit = UNIT_PATH.read_bytes()
        current_enabled = _unit_value("pan-tilt-gimbal-panel.service", "UnitFileState")
        current_active = _unit_value("pan-tilt-gimbal-panel.service", "ActiveState")
        if current_enabled not in {"enabled", "disabled"} or current_active not in {"active", "inactive", "failed"}:
            raise DeployError("current panel service state is not safe to snapshot for rollback")
        if record.get("previous_unit_present") is True:
            previous_unit_file = backup_dir / "pan-tilt-gimbal-panel.service"
            previous_bytes = previous_unit_file.read_bytes()
            if hashlib.sha256(previous_bytes).hexdigest() != record.get("previous_unit_sha256"):
                raise DeployError("saved previous panel unit failed its hash check")
        else:
            previous_bytes = None
        previous_enabled = record.get("previous_unit_enabled", "disabled")
        previous_active = record.get("previous_unit_active", "inactive")
        if record.get("previous_unit_present") is True and previous_enabled not in {"enabled", "disabled"}:
            raise DeployError("saved previous panel enablement is invalid")
        if record.get("previous_unit_present") is True and previous_active not in {"active", "inactive", "failed"}:
            raise DeployError("saved previous panel active state is invalid")
        serve_disable_attempted = False
        try:
            _restore_panel_runtime(
                previous_path,
                previous_bytes,
                previous_enabled,
                previous_active,
                restore_service_state=True,
            )
            if record.get("serve_added_by_release") is True:
                serve_before_reset, _ = _serve_status()
                if serve_before_reset != expected_serve or _serve_kind(serve_before_reset) != "managed":
                    raise DeployError("Tailscale Serve changed during rollback; refusing to reset it")
                serve_disable_attempted = True
                _tailscale_serve_disable()
            restored_serve, _ = _serve_status()
            if restored_serve != previous_serve:
                raise DeployError("Tailscale Serve did not return to its recorded previous configuration")
            record["status"] = "rolled_back"
            record["rolled_back_at_utc"] = datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")
            updated = _seal_record({key: value for key, value in record.items() if key != "record_sha256"})
            _write_atomic(record_path, (json.dumps(updated, indent=2, sort_keys=True) + "\n").encode(), 0o600)
        except BaseException as error:
            try:
                _restore_panel_runtime(
                    current_path,
                    current_unit,
                    current_enabled,
                    current_active,
                    restore_service_state=True,
                )
                serve_after_error, _ = _serve_status()
                if serve_after_error != expected_serve:
                    if serve_disable_attempted and not serve_after_error and _serve_kind(expected_serve) == "managed":
                        _tailscale_serve_enable()
                        serve_after_error, _ = _serve_status()
                    if serve_after_error != expected_serve:
                        raise DeployError("Tailscale Serve could not be restored to the current release route")
                _write_atomic(record_path, record_bytes, 0o600)
            except BaseException as recovery_error:
                raise DeployError(f"rollback failed and current release recovery was incomplete: {error}; {recovery_error}") from error
            raise DeployError(f"rollback failed; current release restored and rollback remains retryable: {error}") from error
        return {
            "status": "rolled_back",
            "release_id": rid,
            "previous_release_id": record.get("previous_release_id"),
            "serve_restored": True,
        }
    finally:
        os.close(lock_fd)


def _parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("preflight", "apply", "verify", "rollback"))
    parser.add_argument("release_id")
    parser.add_argument("commit", nargs="?")
    parser.add_argument("artifacts", nargs="*")
    parser.add_argument("--archive", default="-")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    values = sys.argv[1:] if argv is None else argv
    if values and values[0] == "--remote":
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("--remote", dest="remote_mode", choices=("preflight", "apply", "verify", "rollback"))
        parser.add_argument("release_id")
        parser.add_argument("commit", nargs="?")
        parser.add_argument("archive", nargs="?")
        parser.add_argument("artifacts", nargs="*")
        args = parser.parse_args(values)
        return _remote_command(args)
    try:
        args = _parse_args(values)
        return _command(args)
    except DeployError as error:
        print(f"Tailnet panel deployment refused: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
