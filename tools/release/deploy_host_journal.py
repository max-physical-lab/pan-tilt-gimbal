#!/usr/bin/env python3
"""Manifest-bound installer for Lyra's persistent systemd-journald drop-in."""

from __future__ import annotations

import argparse
import base64
import binascii
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import socket
import stat
import subprocess
from typing import Any


TARGET = "chenliangyu@100.99.30.38"
ADAPTER_VERSION = "1"
CONF_ARTIFACT = "deploy/config/pan-tilt-gimbal-journald.conf"
ARTIFACT_PATHS = (CONF_ARTIFACT,)
CONF_DIR = Path("/etc/systemd/journald.conf.d")
CONF_NAME = "50-pan-tilt-gimbal.conf"
CONF_PATH = CONF_DIR / CONF_NAME
VENDOR_VOLATILE_PATH = Path("/usr/lib/systemd/journald.conf.d/40-rpi-volatile-storage.conf")
JOURNAL_DIR = Path("/var/log/journal")
MACHINE_ID_PATH = Path("/etc/machine-id")
BACKUP_ROOT = Path("/var/backups/pan-tilt-gimbal-host-journal")
LOCK_PATH = Path("/run/lock/pan-tilt-gimbal-host-journal-release.lock")
JOURNALD = "systemd-journald.service"
SYSTEMCTL = "/usr/bin/systemctl"
JOURNALCTL = "/usr/bin/journalctl"
ANALYZE = "/usr/bin/systemd-analyze"
TMPFILES = "/usr/bin/systemd-tmpfiles"
PINCTRL = "/usr/bin/pinctrl"
TMPFILES_COMMAND = [TMPFILES, "--create", "--prefix", "/var/log/journal"]
MANAGED_KEYS = ("Storage", "SystemMaxUse", "SystemKeepFree", "SystemMaxFileSize", "MaxRetentionSec", "Compress")
# Every pan-tilt service whose state and PID must survive the journald restart (its stdout/stderr
# streams are held by the journald file-descriptor store, so none of them should notice).
PRESERVED_SERVICES = (
    "pan-tilt-gimbal-api.service",
    "pan-tilt-gimbal-control.service",
    "pan-tilt-gimbal-panel.service",
    "pan-tilt-gimbal-imu-observer.service",
    "pan-tilt-gimbal-fan-api.service",
    "pan-tilt-gimbal-tft-display.service",
    "pan-tilt-gimbal-tft-backlight.service",
    "pan-tilt-gimbal-camera.service",
    "p900-gpio-safe-off.service",
    "p900-network-watchdog.timer",
    "p900-tailscale-watchdog.timer",
)
PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_pi4",
        "privileged_execution_available",
        "journal_tools_available",
        "journald_active",
        "journald_keeps_stdout_streams",
        "gpio17_state_is_readable",
        "candidate_policy_is_valid",
        "config_search_is_readable",
        "vendor_volatile_file_as_expected",
        "config_dir_is_safe",
        "config_is_absent_or_from_a_release",
        "no_later_dropin_overrides_policy",
        "journal_directory_is_safe",
        "free_space_covers_policy",
        "backup_root_is_safe",
        "release_lock_path_is_safe",
        "preserved_services_are_readable",
    }
)
RUNTIME_CHECKS = frozenset(
    {
        "journald_active",
        "config_installed",
        "config_hash_matches",
        "config_ownership_and_mode",
        "config_listed_by_systemd_cat_config",
        "effective_storage_is_persistent",
        "effective_policy_matches_config",
        "no_later_dropin_overrides_policy",
        "persistent_journal_directory_present",
        "persistent_journal_file_written",
        "journal_disk_usage_readable",
        "preserved_services_unchanged",
        "gpio17_state_is_readable",
    }
)
RUNTIME_SCHEMA = "pan-tilt-gimbal-host-journal-backup.v1"
RECORD_SHA_RE = re.compile(r"^[0-9a-f]{64}$")
COMMIT_RE = re.compile(r"^(?:[0-9a-f]{40}|[0-9a-f]{64})$")
MACHINE_ID_RE = re.compile(r"^[0-9a-f]{32}$")
HEADER_RE = re.compile(r"^# (/[^\s]+\.conf)$")
SIZE_RE = re.compile(r"^([0-9]+)([KMG])$")
DISK_USAGE_RE = re.compile(r"take up [0-9][0-9.]*[BKMGT]\b")
DAYS_RE = re.compile(r"^([0-9]+)(?:d|day|days)$")
BACKUP_DIRECTORY_RE = re.compile(
    r"^/var/backups/pan-tilt-gimbal-host-journal/[0-9]{8}T[0-9]{6}Z-[0-9a-f]{12}$"
)
SIZE_UNITS = {"K": 1 << 10, "M": 1 << 20, "G": 1 << 30}
MAX_FILE_BYTES = 64 * 1024
STABLE_SERVICE_FIELDS = ("load", "active", "enabled", "fragment")


class DeployError(RuntimeError):
    """Fail-closed host-journal release validation or deployment error."""


def _run(args: list[str], *, timeout: float = 15.0, input_bytes: bytes | None = None) -> subprocess.CompletedProcess[bytes]:
    try:
        return subprocess.run(
            args,
            input=input_bytes,
            stdin=None if input_bytes is not None else subprocess.DEVNULL,
            capture_output=True,
            timeout=timeout,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        raise DeployError(f"command could not complete: {args[0]}") from error


def _text(result: subprocess.CompletedProcess[bytes]) -> str:
    return (result.stdout or result.stderr).decode("utf-8", "replace").strip()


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
            raise DeployError("invalid or unapproved host-journal artifact")
        if path in hashes:
            raise DeployError("duplicate host-journal artifact")
        hashes[path] = sha256
    if set(hashes) != set(ARTIFACT_PATHS):
        raise DeployError("host-journal artifacts differ from the exact reviewed file set")
    return hashes


def release_identity(commit: str, hashes: dict[str, str]) -> str:
    if not COMMIT_RE.fullmatch(commit) or set(hashes) != set(ARTIFACT_PATHS):
        raise DeployError("invalid host-journal source identity")
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    for path in ARTIFACT_PATHS:
        if not RECORD_SHA_RE.fullmatch(hashes[path]):
            raise DeployError("invalid host-journal artifact hash")
        digest.update(f"{path}={hashes[path]}\n".encode())
    return digest.hexdigest()


def _parse_directives(content: bytes) -> dict[str, str] | None:
    """The six managed directives of a drop-in that holds nothing else, else None."""
    try:
        text = content.decode("utf-8")
    except UnicodeDecodeError:
        return None
    section = ""
    values: dict[str, str] = {}
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line[0] in "#;":
            continue
        if line.startswith("["):
            if line != "[Journal]":
                return None
            section = line
            continue
        key, separator, value = line.partition("=")
        key = key.strip()
        if section != "[Journal]" or not separator or key not in MANAGED_KEYS or key in values:
            return None
        values[key] = value.strip()
    return values if set(values) == set(MANAGED_KEYS) else None


def _size(value: str) -> int | None:
    match = SIZE_RE.fullmatch(value)
    return int(match[1]) * SIZE_UNITS[match[2]] if match else None


def _candidate_policy(content: bytes) -> dict[str, int] | None:
    """Byte limits of a drop-in that is persistent and bounded safely for a 29 GB SD card, else None."""
    values = _parse_directives(content)
    if values is None or values["Storage"] != "persistent" or values["Compress"] != "yes":
        return None
    max_use, keep_free, max_file = (_size(values[key]) for key in ("SystemMaxUse", "SystemKeepFree", "SystemMaxFileSize"))
    days = DAYS_RE.fullmatch(values["MaxRetentionSec"])
    if max_use is None or keep_free is None or max_file is None or days is None:
        return None
    retention = int(days[1]) * 86400
    if not (
        16 << 20 <= max_use <= 2 << 30
        and 1 << 30 <= keep_free <= 8 << 30
        and 1 << 20 <= max_file <= max_use
        and 86400 <= retention <= 90 * 86400
    ):
        return None
    return {"max_use": max_use, "keep_free": keep_free, "max_file": max_file, "retention": retention}


def _git_blob(commit: str, path: str) -> bytes:
    result = _run(["git", "show", f"{commit}:{path}"])
    if result.returncode:
        raise DeployError(f"cannot read committed host-journal artifact: {path}")
    return result.stdout


def _assert_candidate_source(commit: str, hashes: dict[str, str], *, require_head: bool = True) -> bytes:
    if require_head and _text(_run(["git", "rev-parse", "HEAD"])) != commit:
        raise DeployError("deployment source is not the checked-out commit")
    content = _git_blob(commit, CONF_ARTIFACT)
    if hashlib.sha256(content).hexdigest() != hashes[CONF_ARTIFACT]:
        raise DeployError(f"committed host-journal artifact hash mismatch: {CONF_ARTIFACT}")
    if _candidate_policy(content) is None:
        raise DeployError("candidate journald drop-in is not the bounded persistent-storage policy")
    return content


def _ssh_remote(mode: str, rid: str, commit: str, hashes: dict[str, str], conf: bytes | None) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify"}:
        raise DeployError("unsupported remote host-journal operation")
    arguments = ["sudo", "-n", "/usr/bin/python3", "-", "--remote"]
    if conf is not None:
        arguments += ["--conf-b64", base64.b64encode(conf).decode("ascii")]
    arguments += [mode, rid, commit, *(f"{path}={hashes[path]}" for path in ARTIFACT_PATHS)]
    command = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET, shlex.join(arguments)]
    result = _run(command, timeout=150, input_bytes=Path(__file__).read_bytes())
    return _decode_result(result, mode)


def _ssh_rollback(rid: str, backup: str) -> dict[str, Any]:
    if (
        not RECORD_SHA_RE.fullmatch(rid)
        or not BACKUP_DIRECTORY_RE.fullmatch(backup)
        or not Path(backup).name.endswith(rid[:12])
    ):
        raise DeployError("rollback requires the exact release-scoped host-journal backup path")
    arguments = ["sudo", "-n", "/usr/bin/python3", "-", "--remote", "rollback", rid, "--backup", backup]
    command = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET, shlex.join(arguments)]
    result = _run(command, timeout=150, input_bytes=Path(__file__).read_bytes())
    return _decode_result(result, "rollback")


def _decode_result(result: subprocess.CompletedProcess[bytes], mode: str) -> dict[str, Any]:
    stdout = result.stdout.decode("utf-8", "replace")
    stderr = result.stderr.decode("utf-8", "replace").strip()
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise DeployError(f"Lyra returned malformed host-journal release JSON: {stderr or stdout.strip()}") from error
    if not isinstance(payload, dict):
        raise DeployError("Lyra host-journal release result is not an object")
    allowed = {0, 1} if mode in {"preflight", "verify"} else {0}
    if result.returncode not in allowed:
        raise DeployError(str(payload.get("error") or stderr or "host-journal adapter failed"))
    return payload


def _output(value: dict[str, Any]) -> None:
    print(json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":")))


def _command(args: argparse.Namespace) -> int:
    if not RECORD_SHA_RE.fullmatch(args.release_id):
        raise DeployError("invalid host-journal release id")
    hashes = _parse_artifacts(args.artifacts)
    if not COMMIT_RE.fullmatch(args.commit or "") or release_identity(args.commit, hashes) != args.release_id:
        raise DeployError("host-journal release identity does not match its files")
    conf = None if args.mode == "verify" else _assert_candidate_source(args.commit, hashes)
    payload = _ssh_remote(args.mode, args.release_id, args.commit, hashes, conf)
    _output(payload)
    return 0 if payload.get("passed", payload.get("status") == "success") else 1


def _show(unit: str, *properties: str) -> dict[str, str]:
    result = _run([SYSTEMCTL, "show", unit, *(part for name in properties for part in ("-p", name)), "--no-pager"])
    values: dict[str, str] = {}
    if result.returncode:
        return values
    for line in result.stdout.decode("utf-8", "replace").splitlines():
        key, separator, value = line.partition("=")
        if separator:
            values[key] = value
    return values


def _unit_state(unit: str) -> dict[str, str]:
    values = _show(unit, "LoadState", "ActiveState", "MainPID", "UnitFileState", "FragmentPath")
    return {
        "load": values.get("LoadState", "unknown"),
        "active": values.get("ActiveState", "unknown"),
        "pid": values.get("MainPID", "unknown"),
        "enabled": values.get("UnitFileState", "unknown"),
        "fragment": values.get("FragmentPath", ""),
    }


def _preserved_snapshot() -> dict[str, dict[str, str]]:
    return {unit: _unit_state(unit) for unit in PRESERVED_SERVICES}


def _stable_services_match(expected: Any, actual: dict[str, dict[str, str]]) -> bool:
    """Operational state only: PIDs may legitimately change after the release, so verify ignores them."""
    if not isinstance(expected, dict) or set(expected) != set(actual):
        return False
    return all(
        isinstance(expected[name], dict)
        and all(expected[name].get(field) == actual[name].get(field) for field in STABLE_SERVICE_FIELDS)
        for name in actual
    )


def _journald_running(state: dict[str, str]) -> bool:
    return state["load"] == "loaded" and state["active"] == "active" and state["pid"].isdigit() and state["pid"] != "0"


def _gpio17() -> str | None:
    result = _run([PINCTRL, "get", "17"], timeout=5)
    text = result.stdout.decode("utf-8", "replace").strip()
    return text if result.returncode == 0 and "GPIO17" in text else None


def _parse_cat_config(output: str) -> list[tuple[str, dict[str, str]]]:
    """Ordered (path, [Journal] assignments) pairs from `systemd-analyze cat-config` output."""
    files: list[tuple[str, dict[str, str]]] = []
    in_journal, after_blank = False, True
    for raw in output.splitlines():
        header = HEADER_RE.fullmatch(raw) if after_blank else None
        after_blank = not raw.strip()
        line = raw.strip()
        if header:
            files.append((header[1], {}))
            in_journal = False
        elif files and line and line[0] not in "#;":
            if line.startswith("["):
                in_journal = line == "[Journal]"
            elif in_journal and "=" in line:
                key, _separator, value = line.partition("=")
                files[-1][1][key.strip()] = value.strip()
    return files


def _config_search() -> list[tuple[str, dict[str, str]]] | None:
    result = _run([ANALYZE, "cat-config", "systemd/journald.conf", "--no-pager"], timeout=20)
    files = _parse_cat_config(result.stdout.decode("utf-8", "replace")) if result.returncode == 0 else []
    return files or None


def _effective(files: list[tuple[str, dict[str, str]]], key: str) -> tuple[str | None, str | None]:
    """The effective value of a key and the file that sets it (later files win)."""
    value = setter = None
    for path, values in files:
        if key in values:
            value, setter = values[key], path
    return value, setter


def _no_later_override(files: list[tuple[str, dict[str, str]]]) -> bool:
    """No drop-in sorting after ours sets a managed key, and no twin of our file name lives in another directory.

    Later files for other keys (the vendor syslog.conf sorts after 50-) are fine.
    """
    return not any(
        Path(path).parent.name.endswith(".d")
        and (
            (Path(path).name > CONF_NAME and any(key in values for key in MANAGED_KEYS))
            or (Path(path).name == CONF_NAME and path != str(CONF_PATH))
        )
        for path, values in files
    )


def _safe_directory(path: Path, *, may_be_absent: bool = True, mode_mask: int = 0o022) -> bool:
    try:
        info = path.lstat()
    except FileNotFoundError:
        return may_be_absent
    except OSError:
        return False
    return (
        stat.S_ISDIR(info.st_mode)
        and not stat.S_ISLNK(info.st_mode)
        and info.st_uid == os.geteuid()
        and stat.S_IMODE(info.st_mode) & mode_mask == 0
    )


def _read_regular(path: Path) -> tuple[bytes, os.stat_result] | None:
    """Read a small regular single-link file through a no-follow descriptor; None when it is absent."""
    try:
        descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except FileNotFoundError:
        return None
    except OSError as error:
        raise DeployError(f"cannot open {path} without following links: {error}") from error
    try:
        info = os.fstat(descriptor)
        if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or info.st_size > MAX_FILE_BYTES:
            raise DeployError(f"{path} is not a small regular single-link file")
        chunks: list[bytes] = []
        while chunk := os.read(descriptor, 65536):
            chunks.append(chunk)
        return b"".join(chunks), info
    finally:
        os.close(descriptor)


def _plain_file_attributes(info: os.stat_result, mode: int) -> bool:
    return (
        stat.S_ISREG(info.st_mode)
        and info.st_nlink == 1
        and info.st_uid == os.geteuid()
        and (os.geteuid() != 0 or info.st_gid == 0)
        and stat.S_IMODE(info.st_mode) == mode
    )


def _read_conf() -> tuple[bytes, os.stat_result] | None:
    try:
        return _read_regular(CONF_PATH)
    except DeployError:
        return None


def _conf_dir_safe() -> bool:
    return _safe_directory(CONF_DIR.parent, may_be_absent=False) and _safe_directory(CONF_DIR)


def _state_record(path: Path) -> dict[str, Any] | None:
    """A sealed backup record of this component, or None when it is absent, unsafe or altered."""
    try:
        snapshot = _read_regular(path)
        value = json.loads(snapshot[0]) if snapshot else None
    except (DeployError, ValueError):
        return None
    if (
        snapshot is None
        or stat.S_IMODE(snapshot[1].st_mode) & 0o077
        or snapshot[1].st_uid != os.geteuid()
        or not isinstance(value, dict)
        or value.get("schema") != RUNTIME_SCHEMA
        or not _verify_seal(value)
    ):
        return None
    return value


def _history_hashes() -> set[str]:
    """Digests of the drop-ins that earlier releases of this component wrote."""
    try:
        directories = sorted(BACKUP_ROOT.iterdir())
    except OSError:
        return set()
    records = (_state_record(directory / "state.json") for directory in directories if not directory.is_symlink())
    return {record["deployed_sha256"] for record in records if record and isinstance(record.get("deployed_sha256"), str)}


def _conf_absent_or_from_a_release(candidate: bytes) -> bool:
    """The target is absent, or byte-identical to the candidate or to a drop-in an earlier release wrote."""
    try:
        snapshot = _read_regular(CONF_PATH)
    except DeployError:
        return False
    if snapshot is None:
        return True
    digest = hashlib.sha256(snapshot[0]).hexdigest()
    return _plain_file_attributes(snapshot[1], 0o644) and (
        digest == hashlib.sha256(candidate).hexdigest() or digest in _history_hashes()
    )


def _vendor_file_as_expected() -> bool:
    """Absent, or exactly the vendor's Storage=volatile drop-in; anything else needs a human look."""
    try:
        text = VENDOR_VOLATILE_PATH.read_text(encoding="utf-8")
    except FileNotFoundError:
        return True
    except (OSError, UnicodeDecodeError):
        return False
    lines = [line.strip() for line in text.splitlines()]
    return [line for line in lines if line and line[0] not in "#;"] == ["[Journal]", "Storage=volatile"]


def _free_bytes() -> int:
    stats = os.statvfs(JOURNAL_DIR if JOURNAL_DIR.exists() else JOURNAL_DIR.parent)
    return stats.f_bavail * stats.f_frsize


def _journal_directory_safe() -> bool:
    """A real root-owned /var/log/journal, or an absent one that journald may create below a safe /var/log."""
    return _safe_directory(JOURNAL_DIR) and (JOURNAL_DIR.exists() or _safe_directory(JOURNAL_DIR.parent, may_be_absent=False))


def _machine_directory() -> Path | None:
    try:
        machine_id = MACHINE_ID_PATH.read_text(encoding="ascii").strip()
        directory = JOURNAL_DIR / machine_id
        info = directory.lstat()
    except (OSError, UnicodeDecodeError):
        return None
    return directory if MACHINE_ID_RE.fullmatch(machine_id) and stat.S_ISDIR(info.st_mode) else None


def _backup_root_safe() -> bool:
    return _safe_directory(BACKUP_ROOT.parent, may_be_absent=False) and _safe_directory(BACKUP_ROOT)


def _release_lock_path_safe() -> bool:
    try:
        info = LOCK_PATH.lstat()
    except FileNotFoundError:
        return _safe_directory(LOCK_PATH.parent, may_be_absent=False, mode_mask=0)
    except OSError:
        return False
    return (
        stat.S_ISREG(info.st_mode)
        and info.st_uid == os.geteuid()
        and info.st_nlink == 1
        and stat.S_IMODE(info.st_mode) & 0o077 == 0
    )


def _privileged_execution_available() -> bool:
    return os.geteuid() == 0


def _journal_tools_available() -> bool:
    return all(os.access(tool, os.X_OK) for tool in (SYSTEMCTL, JOURNALCTL, ANALYZE, TMPFILES))


def _host_is_lyra() -> bool:
    return socket.gethostname().split(".", 1)[0].lower() == "lyra"


def _target_is_pi4() -> bool:
    try:
        model = Path("/proc/device-tree/model").read_bytes().decode("utf-8", "replace").replace("\x00", "")
    except OSError:
        return False
    return "Raspberry Pi 4 Model B" in model


def _preflight_checks(candidate: bytes) -> tuple[dict[str, bool], dict[str, Any]]:
    policy = _candidate_policy(candidate)
    files = _config_search()
    journald = _unit_state(JOURNALD)
    preserved = _preserved_snapshot()
    free = _free_bytes()
    required = policy["keep_free"] + policy["max_use"] if policy else None
    checks = {
        "host_is_lyra": _host_is_lyra(),
        "target_is_pi4": _target_is_pi4(),
        "privileged_execution_available": _privileged_execution_available(),
        "journal_tools_available": _journal_tools_available(),
        "journald_active": _journald_running(journald),
        "journald_keeps_stdout_streams": _show(JOURNALD, "FileDescriptorStoreMax").get("FileDescriptorStoreMax", "0") != "0",
        "gpio17_state_is_readable": _gpio17() is not None,
        "candidate_policy_is_valid": policy is not None,
        "config_search_is_readable": files is not None,
        "vendor_volatile_file_as_expected": _vendor_file_as_expected(),
        "config_dir_is_safe": _conf_dir_safe(),
        "config_is_absent_or_from_a_release": _conf_absent_or_from_a_release(candidate),
        "no_later_dropin_overrides_policy": files is not None and _no_later_override(files),
        "journal_directory_is_safe": _journal_directory_safe(),
        "free_space_covers_policy": required is not None and free >= required,
        "backup_root_is_safe": _backup_root_safe(),
        "release_lock_path_is_safe": _release_lock_path_safe(),
        "preserved_services_are_readable": all(item["load"] in {"loaded", "not-found"} for item in preserved.values()),
    }
    state = {
        "journald": journald,
        "free_bytes": free,
        "required_free_bytes": required,
        "effective_storage_before": _effective(files, "Storage") if files else None,
        "preserved_services": preserved,
        "gpio17": _gpio17(),
    }
    return checks, state


def _atomic_install(path: Path, content: bytes, mode: int = 0o644) -> None:
    """Write beside the target through a no-follow directory descriptor, fsync, then rename over it."""
    try:
        directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    except OSError as error:
        raise DeployError(f"destination parent directory is unavailable: {path.parent}") from error
    temporary = f".{path.name}.{os.getpid()}.tmp"
    try:
        info = os.fstat(directory)
        if info.st_uid != os.geteuid() or stat.S_IMODE(info.st_mode) & 0o022:
            raise DeployError(f"destination parent directory is unsafe: {path.parent}")
        descriptor = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600, dir_fd=directory)
        try:
            os.fchmod(descriptor, mode)
            if os.geteuid() == 0:
                os.fchown(descriptor, 0, 0)
            with os.fdopen(descriptor, "wb") as stream:
                descriptor = -1
                stream.write(content)
                stream.flush()
                os.fsync(stream.fileno())
            os.rename(temporary, path.name, src_dir_fd=directory, dst_dir_fd=directory)
            temporary = ""
            os.fsync(directory)
        finally:
            if descriptor >= 0:
                os.close(descriptor)
            if temporary:
                try:
                    os.unlink(temporary, dir_fd=directory)
                except FileNotFoundError:
                    pass
    finally:
        os.close(directory)


def _ensure_conf_dir() -> None:
    if not _safe_directory(CONF_DIR.parent, may_be_absent=False):
        raise DeployError(f"parent of the journald drop-in directory is unsafe: {CONF_DIR.parent}")
    try:
        CONF_DIR.mkdir(mode=0o755)
    except FileExistsError:
        pass
    else:
        if os.geteuid() == 0:
            os.chown(CONF_DIR, 0, 0)
        os.chmod(CONF_DIR, 0o755)
    if not _safe_directory(CONF_DIR, may_be_absent=False):
        raise DeployError(f"journald drop-in directory has unsafe ownership or mode: {CONF_DIR}")


@contextmanager
def _release_lock():
    """Take a root-owned, no-follow lock in the shared system lock directory."""
    LOCK_PATH.parent.mkdir(parents=True, exist_ok=True, mode=0o755)
    try:
        descriptor = os.open(LOCK_PATH, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    except OSError as error:
        raise DeployError(f"host-journal release lock cannot be opened without following links: {error}") from error
    try:
        info = os.fstat(descriptor)
        if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or info.st_uid != os.geteuid():
            raise DeployError("host-journal release lock is not a private regular file owned by this operator")
        os.fchmod(descriptor, 0o600)
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise DeployError("another host-journal operation is in progress") from error
        yield
    finally:
        try:
            fcntl.flock(descriptor, fcntl.LOCK_UN)
        finally:
            os.close(descriptor)


def _make_backup(
    rid: str,
    commit: str,
    hashes: dict[str, str],
    services: dict[str, dict[str, str]],
    gpio17: str | None,
) -> tuple[Path, dict[str, Any]]:
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    directory = BACKUP_ROOT / f"{timestamp}-{rid[:12]}"
    BACKUP_ROOT.mkdir(parents=True, exist_ok=True, mode=0o700)
    os.chmod(BACKUP_ROOT, 0o700)
    try:
        directory.mkdir(mode=0o700)
    except FileExistsError as error:
        raise DeployError("a backup of this release was already taken in the same second; retry shortly") from error
    try:
        previous: dict[str, Any] = {"present": False}
        snapshot = _read_regular(CONF_PATH)
        if snapshot is not None:
            _atomic_install(directory / "conf-before", snapshot[0], 0o600)
            previous = {"present": True, "sha256": hashlib.sha256(snapshot[0]).hexdigest()}
        sealed = _seal(
            {
                "schema": RUNTIME_SCHEMA,
                "release_id": rid,
                "source_commit": commit,
                "adapter_version": ADAPTER_VERSION,
                "created_at_utc": datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z"),
                "artifact_hashes": hashes,
                "conf_path": str(CONF_PATH),
                "deployed_sha256": hashes[CONF_ARTIFACT],
                "conf_before": previous,
                "conf_dir_existed": CONF_DIR.exists(),
                "journald_before": _unit_state(JOURNALD),
                "preserved_services_before": services,
                "gpio17_before": gpio17,
            }
        )
        _atomic_install(directory / "state.json", (json.dumps(sealed, sort_keys=True, indent=2) + "\n").encode(), 0o600)
        return directory, sealed
    except Exception:
        shutil.rmtree(directory, ignore_errors=True)
        raise


def _load_backup(directory: Path, rid: str) -> dict[str, Any]:
    try:
        info = directory.lstat()
    except OSError as error:
        raise DeployError("host-journal rollback backup is unavailable") from error
    if (
        directory.parent != BACKUP_ROOT
        or not re.fullmatch(r"[0-9]{8}T[0-9]{6}Z-[0-9a-f]{12}", directory.name)
        or not directory.name.endswith(rid[:12])
        or not stat.S_ISDIR(info.st_mode)
        or info.st_uid != os.geteuid()
        or stat.S_IMODE(info.st_mode) & 0o077
    ):
        raise DeployError("rollback backup path is not an approved host-journal backup for this release")
    state = _state_record(directory / "state.json")
    if state is None or state.get("release_id") != rid or state.get("conf_path") != str(CONF_PATH):
        raise DeployError("host-journal rollback backup integrity check failed")
    return state


def _latest_backup(rid: str) -> tuple[Path, dict[str, Any]] | None:
    """The newest valid backup of this release id (a re-applied release has several)."""
    try:
        directories = sorted(BACKUP_ROOT.glob(f"*-{rid[:12]}"), reverse=True)
    except OSError:
        return None
    for directory in directories:
        record = None if directory.is_symlink() else _state_record(directory / "state.json")
        if record is not None and record.get("release_id") == rid:
            return directory, record
    return None


def _previous_content(directory: Path, state: dict[str, Any]) -> bytes | None:
    """The validated pre-release drop-in bytes, or None when the file did not exist."""
    previous = state.get("conf_before")
    if not isinstance(previous, dict) or type(previous.get("present")) is not bool:
        raise DeployError("host-journal backup metadata is invalid")
    if not previous["present"]:
        return None
    snapshot = _read_regular(directory / "conf-before")
    if snapshot is None or hashlib.sha256(snapshot[0]).hexdigest() != previous.get("sha256"):
        raise DeployError("host-journal backup file is missing or does not match its recorded hash")
    return snapshot[0]


def _checked(command: list[str], what: str) -> None:
    result = _run(command, timeout=60)
    if result.returncode:
        raise DeployError(f"journald {what} failed: {_text(result) or result.returncode}")


def _restart_journald() -> str:
    """Restart journald (never the pan-tilt services) and return its new MainPID once it runs again."""
    result = _run([SYSTEMCTL, "restart", JOURNALD], timeout=60)
    state = _unit_state(JOURNALD)
    if result.returncode or not _journald_running(state):
        raise DeployError(f"systemd-journald did not restart cleanly: {_text(result) or state}")
    return state["pid"]


def _activate() -> str:
    """tmpfiles, restart (no reboot), flush the runtime journal to disk, tmpfiles again for the new machine directory."""
    _checked(TMPFILES_COMMAND, "tmpfiles")
    new_pid = _restart_journald()
    _checked([JOURNALCTL, "--flush"], "flush")
    _checked(TMPFILES_COMMAND, "tmpfiles")
    return new_pid


def _conf_digest() -> str | None:
    """sha256 of the drop-in, None when absent, "unsafe" when it is not a small regular file."""
    try:
        snapshot = _read_regular(CONF_PATH)
    except DeployError:
        return "unsafe"
    return hashlib.sha256(snapshot[0]).hexdigest() if snapshot is not None else None


def _put_conf(content: bytes | None, owned: set[str], *, restart: bool = False) -> bool:
    """Make the drop-in exactly ``content`` (absent when None) and restart journald when it changed.

    A file whose bytes are not in ``owned`` is never touched, so a concurrent edit survives.
    """
    wanted = hashlib.sha256(content).hexdigest() if content is not None else None
    current = _conf_digest()
    if current != wanted and current is not None and current not in owned:
        raise DeployError("the journald drop-in changed concurrently; automatic restore refused")
    if current != wanted:
        if content is None:
            CONF_PATH.unlink()
        else:
            _atomic_install(CONF_PATH, content)
    if current == wanted and not restart:
        return False
    _restart_journald()
    if _conf_digest() != wanted:
        raise DeployError("journald drop-in did not pass restore read-back")
    return True


def _restore_previous(directory: Path, state: dict[str, Any], owned: set[str]) -> bool:
    """Back to the pre-release file state (delete the drop-in when it did not exist); True if journald restarted."""
    previous = _previous_content(directory, state)
    restarted = _put_conf(previous, owned)
    if previous is None and state.get("conf_dir_existed") is False:
        try:
            CONF_DIR.rmdir()
        except OSError:
            pass
    return restarted


def _runtime_checks(rid: str, hashes: dict[str, str]) -> tuple[dict[str, bool], dict[str, Any]]:
    try:
        snapshot = _read_regular(CONF_PATH)
    except DeployError:
        snapshot = None
    content, info = snapshot if snapshot is not None else (b"", None)
    values = _parse_directives(content) or {}
    files = _config_search() or []
    journald = _unit_state(JOURNALD)
    machine = _machine_directory()
    try:
        journal_file = (machine / "system.journal").lstat() if machine else None
    except OSError:
        journal_file = None
    usage = _run([JOURNALCTL, "--disk-usage"])
    boots = _run([JOURNALCTL, "--list-boots", "--no-pager"], timeout=30)
    preserved = _preserved_snapshot()
    backup = _latest_backup(rid)
    checks = {
        "journald_active": _journald_running(journald),
        "config_installed": snapshot is not None,
        "config_hash_matches": hashlib.sha256(content).hexdigest() == hashes[CONF_ARTIFACT],
        "config_ownership_and_mode": info is not None and _plain_file_attributes(info, 0o644) and _conf_dir_safe(),
        "config_listed_by_systemd_cat_config": any(path == str(CONF_PATH) for path, _values in files),
        "effective_storage_is_persistent": _effective(files, "Storage")[0] == "persistent",
        "effective_policy_matches_config": bool(values)
        and all(_effective(files, key) == (values[key], str(CONF_PATH)) for key in MANAGED_KEYS),
        "no_later_dropin_overrides_policy": bool(files) and _no_later_override(files),
        "persistent_journal_directory_present": machine is not None,
        "persistent_journal_file_written": journal_file is not None
        and stat.S_ISREG(journal_file.st_mode)
        and journal_file.st_size > 0,
        "journal_disk_usage_readable": usage.returncode == 0 and DISK_USAGE_RE.search(_text(usage)) is not None,
        "preserved_services_unchanged": backup is not None
        and _stable_services_match(backup[1].get("preserved_services_before"), preserved),
        "gpio17_state_is_readable": _gpio17() is not None,
    }
    state = {
        "journald": journald,
        "effective_storage": _effective(files, "Storage")[0],
        "machine_directory": str(machine) if machine else None,
        "disk_usage": _text(usage),
        "boots_listed": len(boots.stdout.splitlines()) - 1 if boots.returncode == 0 else None,
        "preserved_services": preserved,
        "gpio17": _gpio17(),
        "backup_directory": str(backup[0]) if backup else None,
    }
    return checks, state


def _failed(checks: dict[str, bool]) -> str:
    return ", ".join(key for key, value in checks.items() if not value)


def _run_apply(rid: str, commit: str, hashes: dict[str, str], candidate: bytes) -> dict[str, Any]:
    with _release_lock():
        checks, _state = _preflight_checks(candidate)
        if not all(checks.values()):
            raise DeployError("host-journal preflight failed: " + _failed(checks))
        services_before, gpio_before = _preserved_snapshot(), _gpio17()
        journald_pid = _unit_state(JOURNALD)["pid"]
        backup_dir, backup_state = _make_backup(rid, commit, hashes, services_before, gpio_before)
        owned = {hashes[CONF_ARTIFACT], backup_state["conf_before"].get("sha256", "")}
        try:
            _ensure_conf_dir()
            _atomic_install(CONF_PATH, candidate)
            new_pid = _activate()
            checks, state = _runtime_checks(rid, hashes)
            if set(checks) != RUNTIME_CHECKS or not all(checks.values()):
                raise DeployError("host-journal post-install verification failed: " + _failed(checks))
            if services_before != _preserved_snapshot() or gpio_before != _gpio17():
                raise DeployError("a pan-tilt service or GPIO17 changed state during the journald restart")
        except Exception as error:
            try:
                _restore_previous(backup_dir, backup_state, owned)
            except Exception as rollback_error:
                raise DeployError(f"host-journal install failed ({error}); automatic rollback incomplete ({rollback_error})") from error
            raise DeployError(f"host-journal install failed and the previous drop-in state was restored: {error}") from error
        return {
            "status": "success",
            "release_id": rid,
            "backup_directory": str(backup_dir),
            "rollback_supported": True,
            "reboot_performed": False,
            "journald_restarted": new_pid != journald_pid,
            "gpio17_or_can_commands_sent": False,
            "checks": checks,
            "preserved_services": state["preserved_services"],
            "state": state,
        }


def _run_rollback(rid: str, backup_path: str) -> dict[str, Any]:
    directory = Path(backup_path)
    state = _load_backup(directory, rid)
    previous = _previous_content(directory, state)  # the whole backup is validated before any live change
    with _release_lock():
        current = _read_conf()
        if (
            current is None
            or hashlib.sha256(current[0]).hexdigest() != state["deployed_sha256"]
            or not _plain_file_attributes(current[1], 0o644)
        ):
            raise DeployError("the journald drop-in is no longer byte-identical to the one this release wrote; refusing rollback")
        services_before, gpio_before = _preserved_snapshot(), _gpio17()
        try:
            restarted = _restore_previous(directory, state, {state["deployed_sha256"]})
            files = _config_search()
            checks = {
                "previous_file_state_restored": _conf_digest() == (hashlib.sha256(previous).hexdigest() if previous is not None else None),
                "journald_active": _journald_running(_unit_state(JOURNALD)),
                "config_search_matches_previous_state": files is not None
                and any(path == str(CONF_PATH) for path, _values in files) == (previous is not None),
                "preserved_services_unchanged": services_before == _preserved_snapshot(),
                "gpio17_unchanged": gpio_before is not None and gpio_before == _gpio17(),
            }
            if not all(checks.values()):
                raise DeployError("host-journal rollback post-restore verification failed: " + _failed(checks))
        except Exception as error:
            try:
                _ensure_conf_dir()
                _put_conf(current[0], {state["deployed_sha256"], hashlib.sha256(previous or b"").hexdigest()}, restart=True)
            except Exception as recovery_error:
                raise DeployError(f"host-journal rollback failed ({error}); recovery to the active release was incomplete ({recovery_error})") from error
            raise DeployError(f"host-journal rollback did not complete; the active drop-in was restored: {error}") from error
        return {
            "status": "rolled_back",
            "release_id": rid,
            "backup_directory": str(directory),
            "config_restored": True,
            "journald_restarted": restarted,
            "persistent_journal_files_left_in_place": True,
            "pan_tilt_services_unchanged": True,
            "gpio17_or_can_commands_sent": False,
            "checks": checks,
        }


def _run_preflight(candidate: bytes) -> dict[str, Any]:
    checks, state = _preflight_checks(candidate)
    passed = set(checks) == PREFLIGHT_CHECKS and all(value is True for value in checks.values())
    return {"status": "preflight", "passed": passed, "checks": checks, "state": state}


def _remote_command(args: argparse.Namespace) -> int:
    mode, rid = args.mode, args.release_id
    try:
        if not RECORD_SHA_RE.fullmatch(rid):
            raise DeployError("invalid remote host-journal release id")
        if mode == "rollback":
            if not args.backup:
                raise DeployError("rollback requires an approved backup path")
            payload = _run_rollback(rid, args.backup)
        else:
            hashes = _parse_artifacts(args.artifacts)
            if not COMMIT_RE.fullmatch(args.commit or "") or release_identity(args.commit, hashes) != rid:
                raise DeployError("remote host-journal release identity mismatch")
            if mode == "verify":
                checks, state = _runtime_checks(rid, hashes)
                payload = {
                    "status": "verified" if all(checks.values()) else "failed",
                    "release_id": rid,
                    "passed": set(checks) == RUNTIME_CHECKS and all(checks.values()),
                    "checks": checks,
                    "state": state,
                    "backup_directory": state["backup_directory"],
                    "rollback_supported": state["backup_directory"] is not None,
                }
            else:
                try:
                    candidate = base64.b64decode(args.conf_b64, validate=True)
                except binascii.Error as error:
                    raise DeployError("candidate journald drop-in is not valid base64") from error
                if hashlib.sha256(candidate).hexdigest() != hashes[CONF_ARTIFACT] or _candidate_policy(candidate) is None:
                    raise DeployError("candidate journald drop-in differs from the sealed artifact or its persistent-storage policy")
                payload = _run_preflight(candidate) if mode == "preflight" else _run_apply(rid, args.commit, hashes, candidate)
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
    parser.add_argument("--conf-b64", default="")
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
