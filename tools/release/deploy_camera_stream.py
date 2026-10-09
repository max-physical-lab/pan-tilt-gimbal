#!/usr/bin/env python3
"""Manifest-bound installer for Lyra's Tailnet-only, on-demand camera stream."""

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
import grp
import re
import shlex
import shutil
import socket
import stat
import subprocess
import tarfile
import tempfile
from typing import Any


TARGET = "chenliangyu@100.99.30.38"
ADAPTER_VERSION = "2"
TAILSCALE_IPV4 = "100.99.30.38"
UNIT = "pan-tilt-gimbal-camera.service"
UNIT_ARTIFACT = "deploy/units/pan-tilt-gimbal-camera.service"
CONFIG_ARTIFACT = "deploy/config/pan-tilt-gimbal-camera-mediamtx.yml"
SUPERVISOR_ARTIFACT = "tools/gimbal_camera_stream_supervisor.py"
ARTIFACT_PATHS = (UNIT_ARTIFACT, CONFIG_ARTIFACT, SUPERVISOR_ARTIFACT)
APPROVED_ARTIFACT_SHA256 = {
    UNIT_ARTIFACT: "75067761645fdbb8d8bb98a9e1f7585d07673329cf8513554bfd6a9fed33cf9d",
    CONFIG_ARTIFACT: "11883365060f6c073555a60f3e0cc531a37dd3701d2d4946353ec9743c7de1af",
    SUPERVISOR_ARTIFACT: "40a33ea992e738e29f4095035e338cafc141efee500f567e8147fadd589f5e9d",
}
UNIT_PATH = Path("/etc/systemd/system") / UNIT
UNIT_DROPIN_DIR = Path("/etc/systemd/system") / f"{UNIT}.d"
CONFIG_DIR = Path("/etc/pan-tilt-gimbal")
CONFIG_PATH = CONFIG_DIR / "mediamtx-camera.yml"
SUPERVISOR_PATH = Path("/usr/local/libexec/pan-tilt-gimbal-camera-stream-supervisor.py")
SUPERVISOR_DIR = SUPERVISOR_PATH.parent
ARTIFACT_TARGETS = {
    UNIT_ARTIFACT: UNIT_PATH,
    CONFIG_ARTIFACT: CONFIG_PATH,
    SUPERVISOR_ARTIFACT: SUPERVISOR_PATH,
}
RUNTIME_PATHS = tuple(ARTIFACT_TARGETS.values())
MEDIAMTX = Path("/usr/local/bin/mediamtx")
CAMERA_LIST_COMMAND = "rpicam-hello"
MEDIA_VERSION = "v1.21.0"
BACKUP_ROOT = Path("/var/backups/pan-tilt-gimbal-camera-stream")
LOCK_PATH = Path("/run/lock/pan-tilt-gimbal-camera-stream-release.lock")
REMOTE_SERVICES = (
    "pan-tilt-gimbal-api.service",
    "pan-tilt-gimbal-control.service",
    "pan-tilt-gimbal-panel.service",
    "pan-tilt-gimbal-imu-observer.service",
    "pan-tilt-gimbal-fan-api.service",
    "pan-tilt-gimbal-tft-display.service",
    "p900-gpio-safe-off.service",
)
PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_pi4",
        "tailscale_running",
        "tailnet_ipv4_matches",
        "camera_detected",
        "mediamtx_version_supported",
        "service_account_ready",
        "unit_owned_or_absent",
        "unit_dropins_absent",
        "config_parent_safe",
        "config_owned_or_absent",
        "supervisor_parent_safe",
        "supervisor_owned_or_absent",
        "backup_root_safe",
        "release_lock_path_safe",
        "camera_ports_available",
        "tailnet_serve_route_ready",
        "candidate_config_is_tailnet_only",
        "candidate_supervisor_is_loopback_probe_only",
        "candidate_unit_is_off_at_boot",
        "privileged_execution_available",
    }
)
RUNTIME_CHECKS = frozenset(
    {
        "unit_installed",
        "config_installed",
        "supervisor_installed",
        "service_inactive",
        "service_disabled",
        "unit_dropins_absent",
        "unit_hash_matches",
        "config_hash_matches",
        "supervisor_hash_matches",
        "runtime_file_ownership_and_modes",
        "tailnet_bindings_exact",
        "readiness_probe_loopback_only",
        "recording_disabled",
        "mediamtx_version_supported",
        "camera_detected",
        "tailnet_serve_route_preserved",
        "preserved_services_unchanged",
        "camera_ports_unbound",
    }
)
MANAGED_MARKER = b"Managed by the manifest-bound camera-stream release adapter."
RUNTIME_SCHEMA = "pan-tilt-gimbal-camera-stream-backup.v1"
RECORD_SHA_RE = re.compile(r"^[0-9a-f]{64}$")
COMMIT_RE = re.compile(r"^(?:[0-9a-f]{40}|[0-9a-f]{64})$")
PORT_RE = re.compile(r":(8889|8189)(?:\s|$)")
BACKUP_DIRECTORY_RE = re.compile(
    r"^/var/backups/pan-tilt-gimbal-camera-stream/[0-9]{8}T[0-9]{6}Z-[0-9a-f]{12}$"
)


class DeployError(RuntimeError):
    """Fail-closed camera release validation or deployment error."""


def _run(args: list[str], *, timeout: float = 12.0, input_bytes: bytes | None = None) -> subprocess.CompletedProcess[bytes]:
    try:
        return subprocess.run(args, input=input_bytes, capture_output=True, timeout=timeout, check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise DeployError(f"command could not complete: {args[0]}") from error


def _text(args: list[str], *, timeout: float = 12.0, required: bool = True) -> str:
    result = _run(args, timeout=timeout)
    if required and result.returncode:
        raise DeployError(f"{args[0]} failed")
    return result.stdout.decode("utf-8", "replace").strip()


def _digest(value: Any) -> str:
    payload = json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def _seal(value: dict[str, Any]) -> dict[str, Any]:
    result = dict(value)
    result["record_sha256"] = _digest(result)
    return result


def _verify_seal(value: dict[str, Any]) -> bool:
    supplied = value.get("record_sha256")
    if not isinstance(supplied, str) or not RECORD_SHA_RE.fullmatch(supplied):
        return False
    return _digest({key: item for key, item in value.items() if key != "record_sha256"}) == supplied


def _parse_artifacts(values: list[str]) -> dict[str, str]:
    hashes: dict[str, str] = {}
    for item in values:
        path, separator, sha256 = item.partition("=")
        if not separator or path not in ARTIFACT_PATHS or not RECORD_SHA_RE.fullmatch(sha256):
            raise DeployError("invalid or unapproved camera-stream artifact")
        if path in hashes:
            raise DeployError("duplicate camera-stream artifact")
        hashes[path] = sha256
    if set(hashes) != set(ARTIFACT_PATHS):
        raise DeployError("camera-stream artifacts differ from the exact reviewed file set")
    return hashes


def release_identity(commit: str, hashes: dict[str, str]) -> str:
    if not COMMIT_RE.fullmatch(commit) or set(hashes) != set(ARTIFACT_PATHS):
        raise DeployError("invalid camera-stream source identity")
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    for path in ARTIFACT_PATHS:
        if not RECORD_SHA_RE.fullmatch(hashes[path]):
            raise DeployError("invalid camera-stream artifact hash")
        digest.update(f"{path}={hashes[path]}\n".encode())
    return digest.hexdigest()


def _candidate_config_valid(config: bytes) -> bool:
    if hashlib.sha256(config).hexdigest() != APPROVED_ARTIFACT_SHA256[CONFIG_ARTIFACT]:
        return False
    text = config.decode("utf-8", "replace")
    expected = {
        "webrtcAddress": f"{TAILSCALE_IPV4}:8889",
        "webrtcLocalUDPAddress": f"{TAILSCALE_IPV4}:8189",
        "webrtcLocalTCPAddress": f"{TAILSCALE_IPV4}:8189",
        "webrtcIPsFromInterfaces": "false",
    }
    for key, value in expected.items():
        matches = re.findall(rf"(?m)^\s*{re.escape(key)}:\s*([^#\n]+?)\s*$", text)
        if len(matches) != 1 or matches[0].strip().strip("\"'") != value:
            return False
    for key in ("rtsp", "rtmp", "hls", "srt", "moq", "api", "metrics", "pprof", "playback"):
        matches = re.findall(rf"(?m)^\s*{key}:\s*([^#\n]+?)\s*$", text)
        if len(matches) != 1 or matches[0].strip().lower() != "false":
            return False
    hosts = re.findall(r"(?m)^\s*webrtcAdditionalHosts:\s*([^#\n]+?)\s*$", text)
    webrtc = re.findall(r"(?m)^\s*webrtc:\s*([^#\n]+?)\s*$", text)
    if (
        MANAGED_MARKER.decode() not in text
        or webrtc != ["true"]
        or hosts != [f"[{TAILSCALE_IPV4}]"]
    ):
        return False
    configured_addresses = set(re.findall(r"(?m)^([A-Za-z][A-Za-z0-9]*Address):", text))
    if configured_addresses != {"webrtcAddress", "webrtcLocalUDPAddress", "webrtcLocalTCPAddress"}:
        return False
    if len(re.findall(r"(?m)^  [A-Za-z0-9_.-]+:\s*$", text)) != 1 or not re.search(r"(?m)^  cam:\s*$", text):
        return False
    if re.findall(r"(?m)^\s*source:\s*([^#\n]+?)\s*$", text) != ["rpiCamera"]:
        return False
    if re.search(r"(?mi)^\s*(?:record|recordPath|recordFormat|recordDeleteAfter)\s*:", text):
        return False
    if "0.0.0.0" in text or "::" in text:
        return False
    return True


def _candidate_supervisor_valid(supervisor: bytes) -> bool:
    if hashlib.sha256(supervisor).hexdigest() != APPROVED_ARTIFACT_SHA256[SUPERVISOR_ARTIFACT]:
        return False
    text = supervisor.decode("utf-8", "replace")
    required = (
        MANAGED_MARKER.decode(),
        'LoopbackReadinessServer(("127.0.0.1", READINESS_PORT), ReadinessHandler)',
        'HTTPConnection(TAILSCALE_IPV4, READINESS_PORT, timeout=0.8)',
        'TAILSCALE_IPV4 = "100.99.30.38"',
        'READY_PATH = "/cam/"',
        'MEDIAMTX = "/usr/local/bin/mediamtx"',
    )
    return all(item in text for item in required) and "0.0.0.0" not in text and "::" not in text


def _candidate_unit_valid(unit: bytes) -> bool:
    if hashlib.sha256(unit).hexdigest() != APPROVED_ARTIFACT_SHA256[UNIT_ARTIFACT]:
        return False
    text = unit.decode("utf-8", "replace")
    required_settings = {
        "Type": "simple",
        "User": "mediamtx",
        "Group": "video",
        "ExecStart": "/usr/bin/python3 /usr/local/libexec/pan-tilt-gimbal-camera-stream-supervisor.py",
        "Restart": "on-failure",
        "ConditionPathExists": "/etc/pan-tilt-gimbal/mediamtx-camera.yml",
    }
    for key, value in required_settings.items():
        matches = re.findall(rf"(?m)^\s*{re.escape(key)}=([^#\n]+?)\s*$", text)
        if len(matches) != 1 or matches[0] != value:
            return False
    return all(
        token in text
        for token in (
            MANAGED_MARKER.decode(),
            "User=mediamtx",
            "Group=video",
            "ExecStart=/usr/bin/python3 /usr/local/libexec/pan-tilt-gimbal-camera-stream-supervisor.py",
            "ConditionPathExists=/etc/pan-tilt-gimbal/mediamtx-camera.yml",
            "[Install]",
            "WantedBy=multi-user.target",
        )
    )


def _git_blob(commit: str, path: str) -> bytes:
    result = _run(["git", "show", f"{commit}:{path}"])
    if result.returncode:
        raise DeployError(f"cannot read committed camera artifact: {path}")
    return result.stdout


def _assert_candidate_source(
    commit: str,
    hashes: dict[str, str],
    *,
    require_head: bool = True,
) -> tuple[bytes, bytes, bytes]:
    if require_head and _text(["git", "rev-parse", "HEAD"]) != commit:
        raise DeployError("deployment source is not the checked-out commit")
    files: dict[str, bytes] = {}
    for path, expected in hashes.items():
        content = _git_blob(commit, path)
        if hashlib.sha256(content).hexdigest() != expected:
            raise DeployError(f"committed camera artifact hash mismatch: {path}")
        files[path] = content
    unit, config, supervisor = files[UNIT_ARTIFACT], files[CONFIG_ARTIFACT], files[SUPERVISOR_ARTIFACT]
    if (
        not _candidate_unit_valid(unit)
        or not _candidate_config_valid(config)
        or not _candidate_supervisor_valid(supervisor)
    ):
        raise DeployError("candidate camera unit, Tailnet-only config, or loopback readiness probe is unsafe")
    return unit, config, supervisor


def _ssh_remote(mode: str, rid: str, commit: str, hashes: dict[str, str], archive: str = "-") -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify"}:
        raise DeployError("unsupported remote camera-stream operation")
    command = [
        "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET,
        "sudo", "-n", "/usr/bin/python3", "-", "--remote", mode, rid, commit,
        "--archive", archive, *(f"{path}={hashes[path]}" for path in ARTIFACT_PATHS),
    ]
    result = _run(command, timeout=90, input_bytes=Path(__file__).read_bytes())
    return _decode_result(result, mode)


def _decode_result(result: subprocess.CompletedProcess[bytes], mode: str) -> dict[str, Any]:
    stdout = result.stdout.decode("utf-8", "replace")
    stderr = result.stderr.decode("utf-8", "replace").strip()
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise DeployError(f"Lyra returned malformed camera release JSON: {stderr or stdout.strip()}") from error
    if not isinstance(payload, dict):
        raise DeployError("Lyra camera release result is not an object")
    allowed = {0, 1} if mode in {"preflight", "verify"} else {0}
    if result.returncode not in allowed:
        raise DeployError(str(payload.get("error") or stderr or "camera-stream adapter failed"))
    return payload


def _apply_local(rid: str, commit: str, hashes: dict[str, str]) -> dict[str, Any]:
    candidate_unit, candidate_config, candidate_supervisor = _assert_candidate_source(commit, hashes)
    with tempfile.TemporaryDirectory(prefix="gimbal-camera-release-") as temporary:
        archive = Path(temporary) / "camera.tar"
        _write_artifact_archive(
            archive,
            dict(zip(ARTIFACT_PATHS, (candidate_unit, candidate_config, candidate_supervisor), strict=True)),
        )
        remote_archive = f"/tmp/pan-tilt-gimbal-camera-{rid}-{os.getpid()}.tar"
        try:
            copied = _run(["scp", "-q", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", str(archive), f"{TARGET}:{remote_archive}"])
            if copied.returncode:
                raise DeployError("could not transfer the camera release bundle to Lyra")
            return _ssh_remote("apply", rid, commit, hashes, remote_archive)
        finally:
            _run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET, "rm", "-f", "--", remote_archive])


def _ssh_rollback(rid: str, backup: str) -> dict[str, Any]:
    if (
        not RECORD_SHA_RE.fullmatch(rid)
        or not BACKUP_DIRECTORY_RE.fullmatch(backup)
        or not Path(backup).name.endswith(rid[:12])
    ):
        raise DeployError("rollback requires the exact release-scoped camera backup path")
    remote_arguments = [
        "sudo", "-n", "/usr/bin/python3", "-", "--remote", "rollback", rid, "--backup", backup,
    ]
    command = [
        "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET,
        shlex.join(remote_arguments),
    ]
    result = _run(command, timeout=90, input_bytes=Path(__file__).read_bytes())
    return _decode_result(result, "rollback")


def _output(value: dict[str, Any]) -> None:
    print(json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":")))


def _command(args: argparse.Namespace) -> int:
    if not RECORD_SHA_RE.fullmatch(args.release_id):
        raise DeployError("invalid camera-stream release id")
    if args.mode == "rollback":
        if args.artifacts or args.commit or not args.backup:
            raise DeployError("rollback requires only --backup")
        payload = _ssh_rollback(args.release_id, args.backup)
    else:
        hashes = _parse_artifacts(args.artifacts)
        if not COMMIT_RE.fullmatch(args.commit or "") or release_identity(args.commit, hashes) != args.release_id:
            raise DeployError("camera-stream release identity does not match its files")
        if args.mode == "apply":
            payload = _apply_local(args.release_id, args.commit, hashes)
        else:
            candidate_unit, candidate_config, candidate_supervisor = _assert_candidate_source(
                args.commit,
                hashes,
                require_head=args.mode != "verify",
            )
            payload = _ssh_remote(args.mode, args.release_id, args.commit, hashes)
            if args.mode == "preflight":
                checks = payload.get("checks")
                if isinstance(checks, dict):
                    checks["candidate_config_is_tailnet_only"] = _candidate_config_valid(candidate_config)
                    checks["candidate_supervisor_is_loopback_probe_only"] = _candidate_supervisor_valid(candidate_supervisor)
                    checks["candidate_unit_is_off_at_boot"] = _candidate_unit_valid(candidate_unit)
                    payload["passed"] = set(checks) == PREFLIGHT_CHECKS and all(value is True for value in checks.values())
    _output(payload)
    return 0 if payload.get("passed", payload.get("status") in {"success", "rolled_back"}) else 1


def _remote_service_state(unit: str) -> dict[str, str]:
    props = ("LoadState", "ActiveState", "MainPID", "UnitFileState", "FragmentPath")
    result = _run(["/usr/bin/systemctl", "show", unit, *(part for name in props for part in ("-p", name)), "--no-pager"])
    values: dict[str, str] = {}
    if result.returncode:
        return {"load": "not-found", "active": "inactive", "pid": "0", "enabled": "not-found", "fragment": ""}
    for line in result.stdout.decode("utf-8", "replace").splitlines():
        key, separator, value = line.partition("=")
        if separator:
            values[key] = value
    return {
        "load": values.get("LoadState", "unknown"),
        "active": values.get("ActiveState", "unknown"),
        "pid": values.get("MainPID", "unknown"),
        "enabled": values.get("UnitFileState", "unknown"),
        "fragment": values.get("FragmentPath", ""),
    }


def _is_enabled(unit: str) -> str:
    result = _run(["/usr/bin/systemctl", "is-enabled", unit], timeout=5)
    return (result.stdout or result.stderr).decode("utf-8", "replace").strip() or "unknown"


def _preserved_snapshot() -> dict[str, dict[str, str]]:
    return {unit: _remote_service_state(unit) for unit in REMOTE_SERVICES}


def _camera_unit_status() -> dict[str, str]:
    state = _remote_service_state(UNIT)
    state["enabled"] = _is_enabled(UNIT)
    return state


def _unit_source_is_managed_or_absent(state: dict[str, str]) -> bool:
    if state.get("load") == "not-found":
        return True
    return state.get("load") == "loaded" and state.get("fragment") == str(UNIT_PATH)


def _unit_state_restorable(state: dict[str, str]) -> bool:
    if not _unit_source_is_managed_or_absent(state):
        return False
    if state.get("load") == "not-found":
        return state.get("active") == "inactive" and state.get("pid") == "0" and state.get("enabled") == "not-found"
    if state.get("load") != "loaded" or state.get("active") not in {"active", "inactive"}:
        return False
    if state.get("enabled") not in {"enabled", "enabled-runtime", "linked", "linked-runtime", "alias", "disabled", "static", "indirect"}:
        return False
    try:
        pid = int(state.get("pid", "unknown"))
    except ValueError:
        return False
    return pid > 0 if state.get("active") == "active" else pid == 0


def _mediamtx_version() -> str:
    if not MEDIAMTX.is_file():
        return "missing"
    result = _run([str(MEDIAMTX), "--version"], timeout=5)
    return (result.stdout or result.stderr).decode("utf-8", "replace").strip()


def _safe_directory(path: Path, *, mode_mask: int = 0) -> bool:
    try:
        info = path.lstat()
    except FileNotFoundError:
        return True
    return stat.S_ISDIR(info.st_mode) and info.st_uid == 0 and stat.S_IMODE(info.st_mode) & mode_mask == 0


def _runtime_directory_safe(path: Path, *, may_create: bool = False) -> bool:
    try:
        info = path.lstat()
    except FileNotFoundError:
        return may_create and _runtime_directory_safe(path.parent)
    return (
        stat.S_ISDIR(info.st_mode)
        and not stat.S_ISLNK(info.st_mode)
        and info.st_uid == 0
        and stat.S_IMODE(info.st_mode) == 0o755
    )


def _unit_parent_safe() -> bool:
    return _runtime_directory_safe(UNIT_PATH.parent)


def _config_parent_safe() -> bool:
    return _runtime_directory_safe(CONFIG_DIR, may_create=True)


def _supervisor_parent_safe() -> bool:
    return _runtime_directory_safe(SUPERVISOR_DIR, may_create=True)


def _systemd_unit_search_paths() -> list[Path] | None:
    if os.environ.get("SYSTEMD_UNIT_PATH"):
        return None
    result = _run(["/usr/bin/systemd-analyze", "unit-paths"], timeout=5)
    if result.returncode:
        return None
    paths = [
        Path(line.strip())
        for line in result.stdout.decode("utf-8", "replace").splitlines()
        if line.strip().startswith("/")
    ]
    return list(dict.fromkeys(paths)) or None


def _unit_dropin_directory_names() -> set[str]:
    stem, unit_type = UNIT.rsplit(".", 1)
    parts = stem.split("-")
    names = {f"{UNIT}.d", f"{unit_type}.d", f"-.{unit_type}.d"}
    names.update(f"{'-'.join(parts[:end])}-.{unit_type}.d" for end in range(1, len(parts)))
    return names


def _unit_dropins_absent() -> bool:
    search_paths = _systemd_unit_search_paths()
    if search_paths is None:
        return False
    service = _camera_unit_status()
    if service["load"] == "loaded":
        result = _run(["/usr/bin/systemctl", "show", UNIT, "-p", "DropInPaths", "--no-pager"], timeout=5)
        if result.returncode:
            return False
        values = {
            key: value
            for line in result.stdout.decode("utf-8", "replace").splitlines()
            for key, separator, value in [line.partition("=")]
            if separator
        }
        if "DropInPaths" not in values or values["DropInPaths"].strip():
            return False
    names = _unit_dropin_directory_names()
    for root in search_paths:
        for name in names:
            path = root / name
            try:
                info = path.lstat()
            except FileNotFoundError:
                continue
            except OSError:
                return False
            if (
                not stat.S_ISDIR(info.st_mode)
                or stat.S_ISLNK(info.st_mode)
                or info.st_uid != 0
                or stat.S_IMODE(info.st_mode) & 0o022
            ):
                return False
            try:
                if any(path.iterdir()):
                    return False
            except OSError:
                return False
    return True


def _backup_root_safe() -> bool:
    return _safe_directory(BACKUP_ROOT.parent, mode_mask=0o022) and _safe_directory(BACKUP_ROOT, mode_mask=0o077)


def _release_lock_path_safe() -> bool:
    if LOCK_PATH.is_symlink():
        return False
    try:
        info = LOCK_PATH.lstat()
    except FileNotFoundError:
        return _safe_directory(LOCK_PATH.parent)
    return (
        stat.S_ISREG(info.st_mode)
        and info.st_uid == 0
        and info.st_nlink == 1
        and stat.S_IMODE(info.st_mode) & 0o077 == 0
    )


def _camera_detected() -> bool:
    command = shutil.which(CAMERA_LIST_COMMAND)
    if not command:
        return False
    result = _run([command, "--list-cameras"], timeout=12)
    output = result.stdout.decode("utf-8", "replace").lower()
    return result.returncode == 0 and "imx708" in output


def _tailscale_ipv4() -> str:
    command = shutil.which("tailscale")
    if not command:
        return ""
    result = _run([command, "ip", "-4"], timeout=5)
    values = result.stdout.decode("utf-8", "replace").split()
    return values[0] if result.returncode == 0 and len(values) == 1 else ""


def _serve_route_ready() -> bool:
    command = shutil.which("tailscale")
    if not command:
        return False
    result = _run([command, "serve", "status"], timeout=8)
    output = result.stdout.decode("utf-8", "replace")
    return (
        result.returncode == 0
        and "lyra-monitor.tail8c391d.ts.net" in output
        and "127.0.0.1:8787" in output
    )


def _camera_ports() -> tuple[list[str], bool]:
    result = _run(["/usr/bin/ss", "-H", "-lntupe"], timeout=5)
    if result.returncode:
        return [], False
    lines = [line for line in result.stdout.decode("utf-8", "replace").splitlines() if PORT_RE.search(line)]
    return lines, not lines


def _managed_or_absent(path: Path) -> bool:
    try:
        info = path.lstat()
    except FileNotFoundError:
        return True
    if (
        not stat.S_ISREG(info.st_mode)
        or info.st_uid != 0
        or info.st_nlink != 1
        or stat.S_IMODE(info.st_mode) & 0o022
    ):
        return False
    try:
        return MANAGED_MARKER in path.read_bytes()[:1024]
    except OSError:
        return False


def _privileged_execution_available() -> bool:
    return os.geteuid() == 0


def _host_is_lyra() -> bool:
    return socket.gethostname().split(".", 1)[0].lower() == "lyra"


def _target_is_pi4() -> bool:
    try:
        model = Path("/proc/device-tree/model").read_bytes().decode("utf-8", "replace").replace("\x00", "")
    except OSError:
        return False
    return "Raspberry Pi 4 Model B" in model


def _preflight_checks(
    candidate_unit: bytes,
    candidate_config: bytes,
    candidate_supervisor: bytes,
) -> tuple[dict[str, bool], dict[str, Any]]:
    ports, ports_ok = _camera_ports()
    service_account_ready = False
    try:
        account = pwd.getpwnam("mediamtx")
        group = grp.getgrnam("video")
        groups = set(_text(["/usr/bin/id", "-Gn", "mediamtx"]).split())
        service_account_ready = account.pw_uid >= 0 and (group.gr_name in groups or account.pw_gid == group.gr_gid)
    except (KeyError, DeployError):
        pass
    privileged = _privileged_execution_available()
    model_ok = _target_is_pi4()
    tailscale_ok = bool(shutil.which("tailscale"))
    checks = {
        "host_is_lyra": _host_is_lyra(),
        "target_is_pi4": model_ok,
        "tailscale_running": tailscale_ok and bool(_tailscale_ipv4()),
        "tailnet_ipv4_matches": _tailscale_ipv4() == TAILSCALE_IPV4,
        "camera_detected": _camera_detected(),
        "mediamtx_version_supported": _mediamtx_version() == MEDIA_VERSION,
        "service_account_ready": service_account_ready,
        "unit_owned_or_absent": _unit_parent_safe()
        and _managed_or_absent(UNIT_PATH)
        and _unit_state_restorable(_camera_unit_status()),
        "unit_dropins_absent": _unit_dropins_absent(),
        "config_parent_safe": _config_parent_safe(),
        "config_owned_or_absent": _managed_or_absent(CONFIG_PATH),
        "supervisor_parent_safe": _supervisor_parent_safe(),
        "supervisor_owned_or_absent": _managed_or_absent(SUPERVISOR_PATH),
        "backup_root_safe": _backup_root_safe(),
        "release_lock_path_safe": _release_lock_path_safe(),
        "camera_ports_available": ports_ok,
        "tailnet_serve_route_ready": _serve_route_ready(),
        "candidate_config_is_tailnet_only": _candidate_config_valid(candidate_config),
        "candidate_supervisor_is_loopback_probe_only": _candidate_supervisor_valid(candidate_supervisor),
        "candidate_unit_is_off_at_boot": _candidate_unit_valid(candidate_unit),
        "privileged_execution_available": privileged,
    }
    state = {
        "camera_service": _camera_unit_status(),
        "mediamtx_version": _mediamtx_version(),
        "tailscale_ipv4": _tailscale_ipv4(),
        "camera_ports": ports,
        "tailnet_serve_route_ready": checks["tailnet_serve_route_ready"],
        "preserved_services": _preserved_snapshot(),
    }
    return checks, state


def _find_archive(archive_path: str, expected: dict[str, str]) -> dict[str, bytes]:
    if archive_path == "-":
        raise DeployError("apply requires a staged camera artifact archive")
    path = Path(archive_path)
    if path.is_symlink() or not path.is_file() or path.stat().st_size > 2 * 1024 * 1024:
        raise DeployError("camera artifact archive is absent or too large")
    result: dict[str, bytes] = {}
    try:
        with tarfile.open(path, "r:") as archive:
            members = archive.getmembers()
            files = [item for item in members if item.isfile()]
            directories = [item for item in members if item.isdir()]
            file_names = [item.name for item in files]
            directory_names = [item.name.rstrip("/") for item in directories]
            expected_directories = {
                parent.as_posix()
                for name in ARTIFACT_PATHS
                for parent in PurePosixPath(name).parents
                if parent.as_posix() != "."
            }
            expected_directory_entries = {
                entry for name in expected_directories for entry in (name, name + "/")
            }
            if (
                len(files) != len(ARTIFACT_PATHS)
                or set(file_names) != set(ARTIFACT_PATHS)
                or len(file_names) != len(set(file_names))
                or len(directories) + len(files) != len(members)
                or (directory_names and set(directory_names) != expected_directories)
                or len(directory_names) != len(set(directory_names))
                or any(item.name not in expected_directory_entries for item in directories)
            ):
                raise DeployError("camera archive member list differs from the exact reviewed file set")
            for member in members:
                pure = PurePosixPath(member.name)
                if pure.is_absolute() or any(part in {"", ".", ".."} for part in pure.parts):
                    raise DeployError("unsafe camera archive path")
            for member in files:
                if stat.S_IMODE(member.mode) != 0o644:
                    raise DeployError(f"camera archive file mode is not approved: {member.name}")
                stream = archive.extractfile(member)
                if stream is None:
                    raise DeployError("camera archive contains an unreadable artifact")
                content = stream.read(512 * 1024 + 1)
                if len(content) > 512 * 1024 or hashlib.sha256(content).hexdigest() != expected[member.name]:
                    raise DeployError(f"camera archive hash mismatch: {member.name}")
                result[member.name] = content
    except (OSError, tarfile.TarError) as error:
        raise DeployError("camera artifact archive could not be read") from error
    return result


def _write_artifact_archive(path: Path, files: dict[str, bytes]) -> None:
    if set(files) != set(ARTIFACT_PATHS):
        raise DeployError("camera bundle differs from the exact reviewed file set")
    with tarfile.open(path, "w:") as archive:
        for name in ARTIFACT_PATHS:
            content = files[name]
            info = tarfile.TarInfo(name)
            info.size = len(content)
            info.mode = 0o644
            info.uid = 0
            info.gid = 0
            info.uname = "root"
            info.gname = "root"
            info.mtime = 0
            archive.addfile(info, io.BytesIO(content))


def _atomic_install(path: Path, content: bytes, mode: int = 0o644) -> None:
    try:
        parent_info = path.parent.lstat()
    except OSError as error:
        raise DeployError(f"destination parent directory is unavailable: {path.parent}") from error
    if (
        not stat.S_ISDIR(parent_info.st_mode)
        or stat.S_ISLNK(parent_info.st_mode)
        or parent_info.st_uid != os.geteuid()
        or stat.S_IMODE(parent_info.st_mode) & 0o022
    ):
        raise DeployError(f"destination parent directory is unsafe: {path.parent}")
    descriptor, temporary = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
    try:
        os.fchmod(descriptor, mode)
        if os.geteuid() == 0:
            os.fchown(descriptor, 0, 0)
        with os.fdopen(descriptor, "wb") as stream:
            descriptor = -1
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        temporary = ""
        directory_fd = os.open(path.parent, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    finally:
        if descriptor >= 0:
            os.close(descriptor)
        if temporary:
            try:
                os.unlink(temporary)
            except FileNotFoundError:
                pass


def _ensure_runtime_parent(path: Path) -> None:
    parent = path.parent
    try:
        parent.lstat()
    except FileNotFoundError:
        if not _runtime_directory_safe(parent.parent):
            raise DeployError(f"parent of runtime directory is unsafe: {parent.parent}")
        try:
            parent.mkdir(mode=0o755)
        except FileExistsError:
            pass
        if os.geteuid() == 0:
            os.chown(parent, 0, 0)
        os.chmod(parent, 0o755)
    if not _runtime_directory_safe(parent):
        raise DeployError(f"runtime directory has unsafe ownership or mode: {parent}")


def _backup_file(path: Path, directory: Path) -> dict[str, Any]:
    try:
        info = path.lstat()
    except FileNotFoundError:
        return {"present": False}
    if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
        raise DeployError(f"refusing to back up non-regular managed path: {path}")
    relative = path.as_posix().lstrip("/")
    destination = directory / "files" / relative
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(path, destination)
    os.chmod(destination, 0o600)
    content = destination.read_bytes()
    return {
        "present": True,
        "backup_path": str(destination),
        "sha256": hashlib.sha256(content).hexdigest(),
        "mode": stat.S_IMODE(info.st_mode),
        "uid": info.st_uid,
        "gid": info.st_gid,
    }


def _make_backup(rid: str, commit: str, hashes: dict[str, str]) -> tuple[Path, dict[str, Any]]:
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    directory = BACKUP_ROOT / f"{timestamp}-{rid[:12]}"
    BACKUP_ROOT.mkdir(parents=True, exist_ok=True, mode=0o700)
    os.chmod(BACKUP_ROOT, 0o700)
    directory.mkdir(mode=0o700)
    try:
        files = {str(path): _backup_file(path, directory) for path in RUNTIME_PATHS}
        value = {
            "schema": RUNTIME_SCHEMA,
            "release_id": rid,
            "source_commit": commit,
            "adapter_version": ADAPTER_VERSION,
            "published_at_utc": datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z"),
            "artifact_hashes": hashes,
            "created_at_utc": datetime.now(timezone.utc).isoformat().replace("+00:00", "Z"),
            "files": files,
            "deployed_hashes": {
                path.as_posix(): hashes[artifact]
                for artifact, path in ARTIFACT_TARGETS.items()
            },
            "config_directory_existed": CONFIG_DIR.exists(),
            "supervisor_directory_existed": SUPERVISOR_DIR.exists(),
            "camera_service_before": _camera_unit_status(),
            "preserved_services_before": _preserved_snapshot(),
        }
        sealed = _seal(value)
        state_bytes = (json.dumps(sealed, ensure_ascii=False, sort_keys=True, indent=2) + "\n").encode("utf-8")
        _atomic_install(directory / "state.json", state_bytes, 0o600)
        return directory, sealed
    except Exception:
        shutil.rmtree(directory, ignore_errors=True)
        raise


@contextmanager
def _release_lock():
    """Take a root-owned, no-follow lock in the shared system lock directory."""
    LOCK_PATH.parent.mkdir(parents=True, exist_ok=True, mode=0o755)
    flags = os.O_CREAT | os.O_RDWR | getattr(os, "O_NOFOLLOW", 0)
    descriptor = os.open(LOCK_PATH, flags, 0o600)
    try:
        info = os.fstat(descriptor)
        if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or info.st_uid != os.geteuid():
            raise DeployError("camera release lock is not a private regular file owned by this operator")
        os.fchmod(descriptor, 0o600)
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise DeployError("another camera-stream operation is in progress") from error
        yield
    finally:
        try:
            fcntl.flock(descriptor, fcntl.LOCK_UN)
        finally:
            os.close(descriptor)


def _load_backup(directory: Path, rid: str) -> dict[str, Any]:
    state_path = directory / "state.json"
    if (
        BACKUP_ROOT.is_symlink()
        or directory.is_symlink()
        or state_path.is_symlink()
        or not directory.is_dir()
        or directory.parent != BACKUP_ROOT
    ):
        raise DeployError("rollback backup path is not an approved camera backup")
    match = re.fullmatch(r"[0-9]{8}T[0-9]{6}Z-[0-9a-f]{12}", directory.name)
    if not match or not directory.name.endswith(rid[:12]):
        raise DeployError("rollback backup does not match the camera release id")
    try:
        directory_info = directory.lstat()
        state_info = state_path.lstat()
        if (
            not stat.S_ISDIR(directory_info.st_mode)
            or directory_info.st_uid != os.geteuid()
            or stat.S_IMODE(directory_info.st_mode) & 0o077
            or not stat.S_ISREG(state_info.st_mode)
            or state_info.st_uid != os.geteuid()
            or state_info.st_nlink != 1
            or stat.S_IMODE(state_info.st_mode) & 0o077
        ):
            raise DeployError("camera rollback backup permissions are unsafe")
        state = json.loads(state_path.read_text(encoding="utf-8"))
    except DeployError:
        raise
    except (OSError, json.JSONDecodeError) as error:
        raise DeployError("camera rollback backup metadata is unavailable") from error
    if not isinstance(state, dict) or not _verify_seal(state) or state.get("schema") != RUNTIME_SCHEMA or state.get("release_id") != rid:
        raise DeployError("camera rollback backup integrity check failed")
    return state


def _systemctl(action: str, unit: str, *, required: bool = True) -> None:
    result = _run(["/usr/bin/systemctl", action, unit], timeout=20)
    if required and result.returncode:
        detail = (result.stderr or result.stdout).decode("utf-8", "replace").strip()
        raise DeployError(f"systemctl {action} {unit} failed: {detail or result.returncode}")


def _restore_service_state(before: dict[str, str]) -> None:
    current = _camera_unit_status()
    if current["load"] == "loaded":
        _stop_camera_service()
        if before.get("enabled") in {"enabled", "enabled-runtime", "linked", "linked-runtime", "alias"}:
            _systemctl("enable", UNIT)
        else:
            result = _run(["/usr/bin/systemctl", "disable", UNIT], timeout=20)
            if result.returncode and _is_enabled(UNIT) not in {"disabled", "static", "indirect", "generated", "not-found"}:
                raise DeployError("could not restore the camera service's previous disabled state")
        if before.get("active") == "active":
            _systemctl("start", UNIT)


def _validated_restore_entries(directory: Path, state: dict[str, Any]) -> list[tuple[Path, dict[str, Any], bytes | None]]:
    snapshots = state.get("files")
    expected_paths = {path.as_posix() for path in RUNTIME_PATHS}
    if not isinstance(snapshots, dict) or set(snapshots) != expected_paths:
        raise DeployError("camera rollback backup does not contain the exact previous file set")
    entries: list[tuple[Path, dict[str, Any], bytes | None]] = []
    for raw_path, snapshot in snapshots.items():
        path = Path(raw_path)
        if path not in set(RUNTIME_PATHS):
            raise DeployError("camera backup names an unapproved restore path")
        if not isinstance(snapshot, dict) or type(snapshot.get("present")) is not bool:
            raise DeployError("camera backup metadata is invalid")
        if snapshot.get("present") is not True:
            entries.append((path, snapshot, None))
            continue
        raw_backup_path = snapshot.get("backup_path")
        if not isinstance(raw_backup_path, str):
            raise DeployError("camera backup file is missing")
        backup_path = Path(raw_backup_path)
        expected_backup_path = directory / "files" / raw_path.lstrip("/")
        try:
            backup_info = backup_path.lstat()
        except OSError as error:
            raise DeployError("camera backup file is missing") from error
        if (
            backup_path != expected_backup_path
            or not stat.S_ISREG(backup_info.st_mode)
            or backup_info.st_uid != os.geteuid()
            or backup_info.st_nlink != 1
            or stat.S_IMODE(backup_info.st_mode) & 0o077
        ):
            raise DeployError("camera backup file is missing")
        content = backup_path.read_bytes()
        if (
            not isinstance(snapshot.get("sha256"), str)
            or not RECORD_SHA_RE.fullmatch(snapshot["sha256"])
            or hashlib.sha256(content).hexdigest() != snapshot.get("sha256")
        ):
            raise DeployError("camera backup file hash mismatch")
        if (
            type(snapshot.get("mode")) is not int
            or not 0 <= snapshot["mode"] <= 0o7777
            or type(snapshot.get("uid")) is not int
            or snapshot["uid"] < 0
            or type(snapshot.get("gid")) is not int
            or snapshot["gid"] < 0
        ):
            raise DeployError("camera backup metadata is invalid")
        entries.append((path, snapshot, content))
    return entries


def _restore_files(directory: Path, state: dict[str, Any]) -> None:
    # Check the complete backup before touching any live file.
    entries = _validated_restore_entries(directory, state)
    for path, snapshot, content in entries:
        if content is None:
            path.unlink(missing_ok=True)
            continue
        _atomic_install(path, content, int(snapshot["mode"]))
        os.chown(path, int(snapshot["uid"]), int(snapshot["gid"]))
    if state.get("config_directory_existed") is False:
        try:
            CONFIG_DIR.rmdir()
        except OSError:
            pass
    if state.get("supervisor_directory_existed") is False:
        try:
            SUPERVISOR_DIR.rmdir()
        except OSError:
            pass


def _stop_camera_service() -> None:
    current = _camera_unit_status()
    if current["load"] == "not-found":
        if current["active"] != "inactive" or current["pid"] != "0":
            raise DeployError("camera service state is unknown; refusing to modify managed files")
        return
    if current["load"] != "loaded":
        raise DeployError("camera service is not loaded safely; refusing to modify managed files")
    if current["active"] != "inactive":
        _systemctl("stop", UNIT)
    after = _camera_unit_status()
    if after["load"] != "loaded" or after["active"] != "inactive" or after["pid"] != "0":
        raise DeployError("camera service did not stop; refusing to modify managed files")


def _files_still_belong_to_release(state: dict[str, Any]) -> bool:
    deployed_hashes = state.get("deployed_hashes")
    snapshots = state.get("files")
    if not isinstance(deployed_hashes, dict) or not isinstance(snapshots, dict):
        return False
    expected_modes = {UNIT_PATH: 0o644, CONFIG_PATH: 0o644, SUPERVISOR_PATH: 0o755}
    for path in RUNTIME_PATHS:
        raw_path = path.as_posix()
        snapshot = snapshots.get(raw_path)
        if not isinstance(snapshot, dict):
            return False
        try:
            info = path.lstat()
        except FileNotFoundError:
            if snapshot.get("present") is True:
                return False
            continue
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_uid != os.geteuid()
            or info.st_nlink != 1
            or stat.S_IMODE(info.st_mode) != expected_modes[path]
        ):
            return False
        try:
            current_hash = hashlib.sha256(path.read_bytes()).hexdigest()
        except OSError:
            return False
        original_hash = snapshot.get("sha256") if snapshot.get("present") is True else None
        if current_hash not in {deployed_hashes.get(raw_path), original_hash}:
            return False
    return True


def _files_match_backup_state(state: dict[str, Any]) -> bool:
    snapshots = state.get("files")
    if not isinstance(snapshots, dict):
        return False
    for path in RUNTIME_PATHS:
        snapshot = snapshots.get(path.as_posix())
        if not isinstance(snapshot, dict):
            return False
        try:
            info = path.lstat()
        except FileNotFoundError:
            if snapshot.get("present") is True:
                return False
            continue
        if snapshot.get("present") is not True:
            return False
        try:
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
        except OSError:
            return False
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_uid != snapshot.get("uid")
            or info.st_gid != snapshot.get("gid")
            or info.st_nlink != 1
            or stat.S_IMODE(info.st_mode) != snapshot.get("mode")
            or digest != snapshot.get("sha256")
        ):
            return False
    return True


def _runtime_directories_match_backup(state: dict[str, Any]) -> bool:
    for key, path in (
        ("config_directory_existed", CONFIG_DIR),
        ("supervisor_directory_existed", SUPERVISOR_DIR),
    ):
        expected = state.get(key)
        if type(expected) is not bool:
            return False
        try:
            path.lstat()
        except FileNotFoundError:
            if expected:
                return False
            continue
        except OSError:
            return False
        if not expected or not _runtime_directory_safe(path):
            return False
    return True


def _camera_service_matches_backup(expected: dict[str, str]) -> bool:
    current = _camera_unit_status()
    for key in ("load", "active", "enabled", "fragment"):
        if current.get(key) != expected.get(key):
            return False
    try:
        pid = int(current.get("pid", "unknown"))
    except ValueError:
        return False
    return pid > 0 if expected.get("active") == "active" else pid == 0


def _capture_active_release_files(expected_hashes: dict[str, str]) -> dict[Path, dict[str, Any]]:
    expected_paths = {path.as_posix() for path in RUNTIME_PATHS}
    if set(expected_hashes) != expected_paths:
        raise DeployError("active camera release does not name the exact managed file set")
    expected_modes = {UNIT_PATH: 0o644, CONFIG_PATH: 0o644, SUPERVISOR_PATH: 0o755}
    snapshot: dict[Path, dict[str, Any]] = {}
    for path in RUNTIME_PATHS:
        try:
            info = path.lstat()
            content = path.read_bytes()
        except OSError as error:
            raise DeployError(f"active camera release file is unavailable: {path}") from error
        digest = hashlib.sha256(content).hexdigest()
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_uid != os.geteuid()
            or info.st_nlink != 1
            or stat.S_IMODE(info.st_mode) != expected_modes[path]
            or digest != expected_hashes[path.as_posix()]
        ):
            raise DeployError("active camera files changed after deployment; refusing rollback")
        snapshot[path] = {
            "content": content,
            "sha256": digest,
            "mode": stat.S_IMODE(info.st_mode),
            "uid": info.st_uid,
            "gid": info.st_gid,
        }
    return snapshot


def _preserved_services_operational_state_matches(
    expected: dict[str, dict[str, str]], actual: dict[str, dict[str, str]]
) -> bool:
    if set(expected) != set(actual):
        return False
    stable_fields = ("load", "active", "enabled", "fragment")
    for name in expected:
        if not isinstance(expected[name], dict) or not isinstance(actual[name], dict):
            return False
        if any(expected[name].get(field) != actual[name].get(field) for field in stable_fields):
            return False
    return True


def _active_release_matches_snapshot(snapshot: dict[Path, dict[str, Any]]) -> bool:
    if set(snapshot) != set(RUNTIME_PATHS):
        return False
    for path, expected in snapshot.items():
        try:
            info = path.lstat()
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
        except OSError:
            return False
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_uid != expected["uid"]
            or info.st_gid != expected["gid"]
            or info.st_nlink != 1
            or stat.S_IMODE(info.st_mode) != expected["mode"]
            or digest != expected["sha256"]
        ):
            return False
    return True


def _recover_active_release(
    snapshot: dict[Path, dict[str, Any]],
    service_before: dict[str, str],
    preserved_before: dict[str, dict[str, str]],
) -> None:
    if not _active_release_matches_snapshot(snapshot):
        _stop_camera_service()
        for path in RUNTIME_PATHS:
            entry = snapshot[path]
            _ensure_runtime_parent(path)
            _atomic_install(path, entry["content"], int(entry["mode"]))
            os.chown(path, int(entry["uid"]), int(entry["gid"]))
        result = _run(["/usr/bin/systemctl", "daemon-reload"], timeout=20)
        if result.returncode:
            raise DeployError("systemd daemon-reload failed while restoring the active camera release")
    if not _camera_service_matches_backup(service_before):
        _restore_service_state(service_before)
    if not _active_release_matches_snapshot(snapshot):
        raise DeployError("active camera files did not pass recovery read-back")
    if not _camera_service_matches_backup(service_before):
        raise DeployError("camera service did not return to its pre-rollback state")
    if preserved_before != _preserved_snapshot():
        raise DeployError("another service changed during camera rollback recovery")


def _ports_unbound() -> bool:
    lines, free = _camera_ports()
    return free and not lines


def _runtime_checks(rid: str, hashes: dict[str, str]) -> tuple[dict[str, bool], dict[str, Any], str | None]:
    unit_state = _camera_unit_status()
    try:
        unit_bytes = UNIT_PATH.read_bytes()
    except OSError:
        unit_bytes = b""
    try:
        config_bytes = CONFIG_PATH.read_bytes()
    except OSError:
        config_bytes = b""
    try:
        supervisor_bytes = SUPERVISOR_PATH.read_bytes()
    except OSError:
        supervisor_bytes = b""
    preserved = _preserved_snapshot()
    backup_directories = list(BACKUP_ROOT.glob(f"*-{rid[:12]}")) if BACKUP_ROOT.exists() else []
    backup_dir = str(backup_directories[0]) if len(backup_directories) == 1 else None
    preserved_ok = False
    if backup_dir:
        try:
            baseline = _load_backup(Path(backup_dir), rid).get("preserved_services_before")
            preserved_ok = (
                isinstance(baseline, dict)
                and _preserved_services_operational_state_matches(baseline, preserved)
            )
        except DeployError:
            preserved_ok = False
    candidate_config = _candidate_config_valid(config_bytes)
    candidate_supervisor = _candidate_supervisor_valid(supervisor_bytes)
    expected_modes = {UNIT_PATH: 0o644, CONFIG_PATH: 0o644, SUPERVISOR_PATH: 0o755}
    file_modes_safe = True
    for path, mode in expected_modes.items():
        try:
            info = path.lstat()
        except OSError:
            file_modes_safe = False
            continue
        file_modes_safe = (
            file_modes_safe
            and stat.S_ISREG(info.st_mode)
            and info.st_uid == os.geteuid()
            and info.st_nlink == 1
            and stat.S_IMODE(info.st_mode) == mode
        )
    file_modes_safe = (
        file_modes_safe
        and _unit_parent_safe()
        and _config_parent_safe()
        and _supervisor_parent_safe()
    )
    check = {
        "unit_installed": (
            unit_state["load"] == "loaded"
            and UNIT_PATH.is_file()
            and _unit_source_is_managed_or_absent(unit_state)
        ),
        "config_installed": CONFIG_PATH.is_file(),
        "supervisor_installed": SUPERVISOR_PATH.is_file(),
        "service_inactive": unit_state["active"] == "inactive",
        "service_disabled": unit_state["enabled"] not in {"enabled", "enabled-runtime", "linked", "linked-runtime", "alias"},
        "unit_dropins_absent": _unit_dropins_absent(),
        "unit_hash_matches": hashlib.sha256(unit_bytes).hexdigest() == hashes[UNIT_ARTIFACT],
        "config_hash_matches": hashlib.sha256(config_bytes).hexdigest() == hashes[CONFIG_ARTIFACT],
        "supervisor_hash_matches": hashlib.sha256(supervisor_bytes).hexdigest() == hashes[SUPERVISOR_ARTIFACT],
        "runtime_file_ownership_and_modes": file_modes_safe,
        "tailnet_bindings_exact": candidate_config,
        "readiness_probe_loopback_only": candidate_supervisor,
        "recording_disabled": not re.search(rb"(?mi)^\s*(?:record|recordPath|recordFormat|recordDeleteAfter)\s*:", config_bytes),
        "mediamtx_version_supported": _mediamtx_version() == MEDIA_VERSION,
        "camera_detected": _camera_detected(),
        "tailnet_serve_route_preserved": _serve_route_ready(),
        "preserved_services_unchanged": preserved_ok,
        "camera_ports_unbound": _ports_unbound(),
    }
    state = {
        "camera_service": unit_state,
        "mediamtx_version": _mediamtx_version(),
        "tailscale_ipv4": _tailscale_ipv4(),
        "tailnet_serve_route_ready": check["tailnet_serve_route_preserved"],
        "preserved_services": preserved,
        "camera_ports": _camera_ports()[0],
    }
    return check, state, backup_dir


def _run_preflight(
    rid: str,
    hashes: dict[str, str],
    candidate_unit: bytes,
    candidate_config: bytes,
    candidate_supervisor: bytes,
) -> dict[str, Any]:
    checks, state = _preflight_checks(candidate_unit, candidate_config, candidate_supervisor)
    passed = set(checks) == PREFLIGHT_CHECKS and all(value is True for value in checks.values())
    return {"status": "preflight", "release_id": rid, "passed": passed, "checks": checks, "state": state}


def _run_apply(rid: str, commit: str, hashes: dict[str, str], archive_path: str) -> dict[str, Any]:
    artifacts = _find_archive(archive_path, hashes)
    candidate_unit, candidate_config, candidate_supervisor = (
        artifacts[UNIT_ARTIFACT],
        artifacts[CONFIG_ARTIFACT],
        artifacts[SUPERVISOR_ARTIFACT],
    )
    if (
        not _candidate_unit_valid(candidate_unit)
        or not _candidate_config_valid(candidate_config)
        or not _candidate_supervisor_valid(candidate_supervisor)
    ):
        raise DeployError("staged camera artifacts failed Tailnet-only, loopback-readiness, or off-at-boot policy")
    with _release_lock():
        checks, _state = _preflight_checks(candidate_unit, candidate_config, candidate_supervisor)
        if not all(checks.values()):
            raise DeployError("camera-stream preflight failed: " + ", ".join(key for key, value in checks.items() if not value))
        before_services = _preserved_snapshot()
        backup_dir, backup_state = _make_backup(rid, commit, hashes)
        original_camera_state = backup_state["camera_service_before"]
        try:
            if original_camera_state["load"] == "loaded":
                _stop_camera_service()
                result = _run(["/usr/bin/systemctl", "disable", UNIT], timeout=20)
                if result.returncode and _is_enabled(UNIT) not in {"disabled", "static", "indirect", "generated", "not-found"}:
                    raise DeployError("could not disable the previous camera service")
            for path in RUNTIME_PATHS:
                _ensure_runtime_parent(path)
            _atomic_install(UNIT_PATH, candidate_unit)
            _atomic_install(CONFIG_PATH, candidate_config)
            _atomic_install(SUPERVISOR_PATH, candidate_supervisor, 0o755)
            result = _run(["/usr/bin/systemctl", "daemon-reload"], timeout=20)
            if result.returncode:
                raise DeployError("systemd daemon-reload failed")
            _stop_camera_service()
            result = _run(["/usr/bin/systemctl", "disable", UNIT], timeout=20)
            if result.returncode and _is_enabled(UNIT) not in {"disabled", "static", "indirect", "generated", "not-found"}:
                raise DeployError("camera service could not be left disabled")
            checks, state, _ = _runtime_checks(rid, hashes)
            if set(checks) != RUNTIME_CHECKS or not all(checks.values()):
                raise DeployError("camera-stream post-install verification failed: " + ", ".join(key for key, value in checks.items() if not value))
            if before_services != _preserved_snapshot():
                raise DeployError("a preserved service changed state during camera installation")
            return {
                "status": "success",
                "release_id": rid,
                "backup_directory": str(backup_dir),
                "rollback_supported": True,
                "reboot_performed": False,
                "recording_enabled": False,
                "can_or_motor_commands_sent": False,
                "checks": checks,
                "preserved_services": state["preserved_services"],
            }
        except Exception as error:
            if (
                _files_match_backup_state(backup_state)
                and _runtime_directories_match_backup(backup_state)
                and _camera_unit_status() == original_camera_state
                and before_services == _preserved_snapshot()
            ):
                raise DeployError(
                    f"camera install failed before changing managed state; previous files and service state remain: {error}"
                ) from error
            try:
                if not _files_still_belong_to_release(backup_state):
                    raise DeployError("managed camera files changed concurrently; automatic restore refused")
                current = _camera_unit_status()
                if current["load"] == "loaded":
                    _stop_camera_service()
                    result = _run(["/usr/bin/systemctl", "disable", UNIT], timeout=20)
                    if result.returncode and _is_enabled(UNIT) not in {"disabled", "static", "indirect", "generated", "not-found"}:
                        raise DeployError("failed to disable camera service during automatic recovery")
                _restore_files(backup_dir, backup_state)
                result = _run(["/usr/bin/systemctl", "daemon-reload"], timeout=20)
                if result.returncode:
                    raise DeployError("systemd daemon-reload failed during automatic recovery")
                _restore_service_state(original_camera_state)
                if before_services != _preserved_snapshot():
                    raise DeployError("preserved service state changed during automatic recovery")
                if (
                    not _files_match_backup_state(backup_state)
                    or not _runtime_directories_match_backup(backup_state)
                    or not _camera_service_matches_backup(original_camera_state)
                ):
                    raise DeployError("automatic recovery did not restore the previous camera state")
            except Exception as rollback_error:
                raise DeployError(f"camera install failed ({error}); automatic rollback incomplete ({rollback_error})") from error
            raise DeployError(f"camera install failed and previous files/service state were restored: {error}") from error


def _run_rollback(rid: str, backup_path: str) -> dict[str, Any]:
    directory = Path(backup_path)
    state = _load_backup(directory, rid)
    expected_hashes = state.get("deployed_hashes")
    expected_paths = {path.as_posix() for path in RUNTIME_PATHS}
    if not isinstance(expected_hashes, dict) or set(expected_hashes) != expected_paths:
        raise DeployError("camera backup does not name the exact deployed file set")
    snapshots = state.get("files")
    if not isinstance(snapshots, dict) or set(snapshots) != expected_paths:
        raise DeployError("camera backup does not contain the exact previous file set")
    with _release_lock():
        preserved_before_rollback = _preserved_snapshot()
        if not _unit_dropins_absent():
            raise DeployError("camera systemd drop-ins changed after deployment; refusing rollback")
        _validated_restore_entries(directory, state)
        active_snapshot = _capture_active_release_files(expected_hashes)
        service_before_rollback = _camera_unit_status()
        if not _unit_state_restorable(service_before_rollback):
            raise DeployError("camera service state is not safe to preserve across rollback")
        try:
            _stop_camera_service()
            result = _run(["/usr/bin/systemctl", "disable", UNIT], timeout=20)
            if result.returncode and _is_enabled(UNIT) not in {"disabled", "static", "indirect", "generated", "not-found"}:
                raise DeployError("camera service could not be stopped before rollback")
            _restore_files(directory, state)
            result = _run(["/usr/bin/systemctl", "daemon-reload"], timeout=20)
            if result.returncode:
                raise DeployError("systemd daemon-reload failed during camera rollback")
            _restore_service_state(state["camera_service_before"])
            checks = {
                "restored_files_match_backup": _files_match_backup_state(state),
                "runtime_directories_match_backup": _runtime_directories_match_backup(state),
                "camera_service_state_matches_backup": _camera_service_matches_backup(state["camera_service_before"]),
                "preserved_services_unchanged": preserved_before_rollback == _preserved_snapshot(),
            }
            if not all(checks.values()):
                failed = ", ".join(key for key, value in checks.items() if not value)
                raise DeployError(f"camera rollback post-restore verification failed: {failed}")
            return {
                "status": "rolled_back",
                "release_id": rid,
                "backup_directory": str(directory),
                "camera_files_restored": checks["restored_files_match_backup"],
                "camera_service_state_restored": checks["camera_service_state_matches_backup"],
                "checks": checks,
                "can_or_motor_commands_sent": False,
            }
        except Exception as error:
            try:
                _recover_active_release(active_snapshot, service_before_rollback, preserved_before_rollback)
            except Exception as recovery_error:
                raise DeployError(
                    f"camera rollback failed ({error}); recovery to the active release was incomplete ({recovery_error})"
                ) from error
            raise DeployError(
                f"camera rollback did not complete; the active release and pre-rollback service state were restored: {error}"
            ) from error


def _remote_command(args: argparse.Namespace) -> int:
    mode, rid = args.mode, args.release_id
    try:
        if not RECORD_SHA_RE.fullmatch(rid):
            raise DeployError("invalid remote camera release id")
        if mode == "rollback":
            if not args.backup:
                raise DeployError("rollback requires an approved backup path")
            payload = _run_rollback(rid, args.backup)
        else:
            hashes = _parse_artifacts(args.artifacts)
            if release_identity(args.commit, hashes) != rid:
                raise DeployError("remote camera release identity mismatch")
            if mode == "preflight":
                # The repository-pinned local adapter validates the candidate
                # files before calling this host preflight.
                payload = _run_preflight(rid, hashes, b"", b"", b"")
            elif mode == "apply":
                payload = _run_apply(rid, args.commit, hashes, args.archive)
            elif mode == "verify":
                checks, state, backup_dir = _runtime_checks(rid, hashes)
                payload = {
                    "status": "verified" if all(checks.values()) else "failed",
                    "release_id": rid,
                    "passed": set(checks) == RUNTIME_CHECKS and all(checks.values()),
                    "checks": checks,
                    "state": state,
                    "backup_directory": backup_dir,
                    "rollback_supported": backup_dir is not None,
                }
            else:
                raise DeployError("unsupported remote camera operation")
        _output(payload)
        return 0 if payload.get("passed", payload.get("status") in {"success", "rolled_back"}) else 1
    except Exception as error:
        _output({"status": "error", "passed": False, "error": str(error)})
        return 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("preflight", "apply", "verify", "rollback"))
    parser.add_argument("release_id")
    parser.add_argument("commit", nargs="?")
    parser.add_argument("artifacts", nargs="*")
    parser.add_argument("--backup")
    parser.add_argument("--remote", action="store_true")
    parser.add_argument("--archive", default="-")
    args = parser.parse_args(argv)
    if args.remote:
        return _remote_command(args)
    try:
        if args.mode == "rollback":
            if not args.backup:
                raise DeployError("rollback requires --backup")
            payload = _ssh_rollback(args.release_id, args.backup)
            _output(payload)
            return 0 if payload.get("status") == "rolled_back" else 1
        if not args.commit:
            raise DeployError("preflight, apply, and verify require a source commit")
        return _command(args)
    except DeployError as error:
        _output({"status": "error", "passed": False, "error": str(error)})
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
