#!/usr/bin/env python3
"""Manifest-bound, observer-only Lyra deployment adapter.

The adapter changes only the IMU observer release link and its dedicated
systemd drop-in. It never accesses CAN, sends motor commands, or controls GPIO.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import fcntl
import hashlib
import http.client
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import socket
import subprocess
import sys
import tarfile
import tempfile
import time
from typing import Any
from urllib.error import URLError
from urllib.request import Request, urlopen


TARGET = "chenliangyu@100.99.30.38"
ADAPTER_VERSION = "2"
TAILSCALE_IPV4 = "100.99.30.38"
API_STATUS_URL = f"http://{TAILSCALE_IPV4}:8765/api/status"
OBSERVER_UNIT = "pan-tilt-gimbal-imu-observer.service"
FAN_API_UNIT = "pan-tilt-gimbal-fan-api.service"  # co-owns /dev/i2c-1 for the INA3221 power monitor
RELEASE_ROOT = Path("/opt/pan-tilt-gimbal-imu-observer")
RELEASES_ROOT = RELEASE_ROOT / "releases"
CURRENT_LINK = RELEASE_ROOT / "current"
DROPIN_PATH = Path("/etc/systemd/system/pan-tilt-gimbal-imu-observer.service.d/90-release.conf")
DROPIN_ARTIFACT_NAME = "pan-tilt-gimbal-imu-observer-release.conf"
BACKUP_ROOT = Path("/var/backups/pan-tilt-gimbal-imu-observer")
LOCK_PATH = Path("/run/lock/pan-tilt-gimbal-imu-observer-release.lock")
STREAM_HEALTH_URL = "http://127.0.0.1:8767/healthz"
STREAM_URL = "http://127.0.0.1:8767/stream"
MAX_ARCHIVE_BYTES = 8 * 1024 * 1024
MAX_ARTIFACT_BYTES = 2 * 1024 * 1024
MAX_BUNDLE_BYTES = 6 * 1024 * 1024
MIN_SAMPLE_RATE_HZ = 45.0  # the 52 Hz stream band; faster streams derive theirs in `_stream_gate`
MAX_SAMPLE_RATE_HZ = 58.0
MAX_ALLOWED_SAMPLE_GAP_SECONDS = 1.5 / 52.0
MIN_SSE_SAMPLES_PER_CHANNEL = 20
STREAM_HZ_CHOICES = (52, 104, 208, 416)  # mirrors gimbalctl.hardware.imu_fifo.STREAM_HZ_CHOICES (tested)
STREAM_NOMINAL_HZ = {52: 52.0833, 104: 104.1667, 208: 208.3333, 416: 416.6667}
STREAM_CLOCK_RATIO = 1.0133
STREAM_GATE_TOLERANCE = 0.15
SSE_PROBE_TIMEOUT_SECONDS = 4.0
HEALTH_TIMEOUT_SECONDS = 18.0
HEALTH_POLL_SECONDS = 0.25
RUNTIME_STATUS_PATH = Path("/run/pan-tilt-gimbal-imu-observer/status.json")
CAPTURE_REQUEST_PATH = Path("/run/pan-tilt-gimbal-imu-observer/experiment-capture-request.json")
CAPTURE_STATUS_PATH = Path("/run/pan-tilt-gimbal-imu-observer/experiment-capture-status.json")
UNIT_PATH = Path("/etc/systemd/system/pan-tilt-gimbal-imu-observer.service")
DROPIN_MARKER = b"# Managed by the manifest-bound IMU observer release adapter.\n"
RUNTIME_ARTIFACT_SCHEMA = "pan-tilt-gimbal.runtime-artifacts.v1"
RECEIPT_SCHEMA = "pan-tilt-gimbal-imu-observer-backup.v1"
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
COMMIT_RE = re.compile(r"^(?:[0-9a-f]{40}|[0-9a-f]{64})$")

ARTIFACT_PATHS = (
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/hardware/__init__.py",
    "src/gimbalctl/service/__init__.py",
    "src/gimbalctl/hardware/i2c_budget.py",
    "src/gimbalctl/hardware/imu.py",
    "src/gimbalctl/hardware/imu_fifo.py",
    "src/gimbalctl/hardware/imu_stream.py",
    "src/gimbalctl/hardware/imu_timing.py",
    "src/gimbalctl/hardware/sensor_history.py",
    "src/gimbalctl/service/release_identity.py",
    "tools/gimbal_imu_observer.py",
    "tools/imu_observer/__init__.py",
    "tools/imu_observer/config.py",
    "tools/imu_observer/i2c_driver.py",
    "tools/imu_observer/observation_support.py",
    "tools/imu_observer/capture.py",
    "tools/imu_observer/sampling.py",
    "tools/release/deploy_imu_observer.py",
    "deploy/units/pan-tilt-gimbal-imu-observer-release.conf",
)

PRESERVED_UNITS = (
    "pan-tilt-gimbal-api.service",
    "pan-tilt-gimbal-control.service",
    "p900-fan-api.service",
    "pan-tilt-gimbal-panel.service",
    "pan-tilt-gimbal-tft-display.service",
    "p900-gpio-safe-off.service",
    "p900-imu-observer.service",
)

PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_pi4",
        "tailscale_running",
        "observer_active_and_enabled",
        "sensor_is_fresh_at_52hz",
        "i2c_device_owned_only_by_known_sensor_services",
        "motor_api_healthy",
        "motor_power_state_readable",
        "no_active_imu_capture",
        "experiment_runtime_is_idle",
        "observer_runtime_policy_is_expected",
        "release_tree_accessible_by_service",
        "release_root_and_current_managed",
        "dropin_is_absent_or_managed",
        "stream_port_free_or_owned_by_observer",
        "release_destination_unused",
        "privileged_execution_available",
    }
)

RUNTIME_CHECKS = frozenset(
    {
        "service_active",
        "service_enabled",
        "current_release_matches",
        "process_release_matches",
        "loaded_artifact_hashes_match",
        "sensor_state_ready",
        "gyro_sample_rate_is_52hz",
        "accel_sample_rate_is_52hz",
        "sensor_gap_within_one_period_tolerance",
        "sensor_gap_estimates_are_zero",
        "gyro_sse_stream_is_52hz",
        "accel_sse_stream_is_52hz",
        "gyro_sse_arrival_is_52hz",
        "accel_sse_arrival_is_52hz",
        "sse_stream_has_no_drops",
        "stream_listener_is_loopback_only",
        "i2c_device_owned_only_by_known_sensor_services",
        "observer_runtime_policy_is_expected",
        "release_tree_accessible_by_service",
        "other_service_processes_unchanged",
        "motor_power_state_unchanged",
    }
)


class DeployError(RuntimeError):
    """A fail-closed validation, deployment, or recovery error."""


def _json_bytes(value: Any) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")


def _seal(value: dict[str, Any], key: str) -> dict[str, Any]:
    result = dict(value)
    result[key] = hashlib.sha256(_json_bytes(result)).hexdigest()
    return result


def _verify_seal(value: dict[str, Any], key: str) -> bool:
    supplied = value.get(key)
    if not isinstance(supplied, str) or not SHA256_RE.fullmatch(supplied):
        return False
    unsigned = {name: item for name, item in value.items() if name != key}
    return hashlib.sha256(_json_bytes(unsigned)).hexdigest() == supplied


def parse_artifacts(values: list[str]) -> dict[str, str]:
    result: dict[str, str] = {}
    for value in values:
        path, separator, digest = value.partition("=")
        if not separator or path not in ARTIFACT_PATHS or not SHA256_RE.fullmatch(digest):
            raise DeployError("invalid or unapproved IMU observer artifact entry")
        if path in result:
            raise DeployError("duplicate IMU observer artifact entry")
        result[path] = digest
    if set(result) != set(ARTIFACT_PATHS):
        raise DeployError("IMU observer artifacts differ from the exact reviewed file set")
    return result


def release_identity(commit: str, hashes: dict[str, str]) -> str:
    if not COMMIT_RE.fullmatch(commit) or set(hashes) != set(ARTIFACT_PATHS):
        raise DeployError("invalid source commit or IMU observer artifact set")
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    for path in ARTIFACT_PATHS:
        if not SHA256_RE.fullmatch(hashes[path]):
            raise DeployError("invalid IMU observer artifact SHA-256")
        digest.update(f"{path}={hashes[path]}\n".encode())
    return digest.hexdigest()


def _run(args: list[str], *, timeout: float = 10.0, input_bytes: bytes | None = None) -> subprocess.CompletedProcess[bytes]:
    try:
        return subprocess.run(args, input=input_bytes, capture_output=True, timeout=timeout, check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise DeployError(f"command failed to run: {args[0]}: {error}") from error


def _command_text(args: list[str], *, timeout: float = 10.0, required: bool = True) -> str:
    result = _run(args, timeout=timeout)
    if result.returncode and required:
        raise DeployError(f"{args[0]} failed: {result.stderr.decode('utf-8', 'replace').strip()}")
    return result.stdout.decode("utf-8", "replace").strip()


def _unit_properties(unit: str) -> dict[str, str]:
    properties = (
        "LoadState", "ActiveState", "MainPID", "UnitFileState", "ExecStart",
        "User", "Group", "SupplementaryGroups", "DevicePolicy", "DeviceAllow",
        "NoNewPrivileges", "ProtectSystem", "WorkingDirectory",
    )
    result = _run(["systemctl", "show", unit, *(part for name in properties for part in ("-p", name))])
    if result.returncode:
        return {"LoadState": "not-found", "ActiveState": "inactive", "MainPID": "0", "UnitFileState": "not-found", "ExecStart": ""}
    values: dict[str, str] = {}
    for line in result.stdout.decode("utf-8", "replace").splitlines():
        key, separator, value = line.partition("=")
        if separator:
            values[key] = value
    return values


def _service_snapshot() -> dict[str, dict[str, str]]:
    return {
        unit: {
            "active": values.get("ActiveState", "unknown"),
            "pid": values.get("MainPID", "unknown"),
            "load": values.get("LoadState", "unknown"),
        }
        for unit in PRESERVED_UNITS
        for values in [_unit_properties(unit)]
    }


def _http_json(url: str, *, timeout: float = 2.0) -> dict[str, Any]:
    try:
        request = Request(url, headers={"Cache-Control": "no-cache"})
        with urlopen(request, timeout=timeout) as response:
            value = json.load(response)
            return value if response.status == 200 and isinstance(value, dict) else {}
    except (OSError, URLError, TimeoutError, json.JSONDecodeError):
        return {}


def _api_motor_power_state() -> Any:
    payload = _http_json(API_STATUS_URL)
    gimbal = payload.get("gimbal")
    motor_power = gimbal.get("motor_power") if isinstance(gimbal, dict) else None
    return motor_power.get("enabled") if isinstance(motor_power, dict) else None


def _experiment_runtime_state(api: dict[str, Any]) -> str | None:
    gimbal = api.get("gimbal")
    experiment = gimbal.get("experiment") if isinstance(gimbal, dict) else None
    state = experiment.get("state") if isinstance(experiment, dict) else None
    return state if isinstance(state, str) else None


def _experiment_runtime_is_idle(api: dict[str, Any]) -> bool:
    # A capture can only be requested by an active experiment owner. Fail
    # closed when the API state is missing or unknown.
    return _experiment_runtime_state(api) in {"idle", "completed", "cancelled", "failed"}


def _observer_runtime_policy_is_expected(observer: dict[str, str]) -> bool:
    device_allow = observer.get("DeviceAllow", "").split()
    device_path_allowed = False
    for index, token in enumerate(device_allow):
        if token == "/dev/i2c-1" and "rw" in device_allow[index + 1:]:
            device_path_allowed = True
            break
    return (
        observer.get("User") == "chenliangyu"
        and observer.get("Group") == "chenliangyu"
        and "i2c" in observer.get("SupplementaryGroups", "").split()
        and observer.get("DevicePolicy") == "closed"
        and device_path_allowed
        and observer.get("NoNewPrivileges") == "yes"
        and observer.get("ProtectSystem") == "strict"
        and observer.get("WorkingDirectory") in {
            "/home/chenliangyu/pan-tilt-gimbal/current",
            "/opt/pan-tilt-gimbal-imu-observer/current",
        }
    )


def _run_as_observer_user(user: str, flag: str, path: Path) -> bool:
    if user != "chenliangyu" or flag not in {"-r", "-x"}:
        return False
    result = _run(["runuser", "--user", user, "--", "test", flag, str(path)], timeout=3.0)
    return result.returncode == 0


def _recorded_artifacts(root: Path) -> dict[str, str]:
    """Artifacts a published release recorded in its own manifest, keyed by absolute path.

    Source paths move between releases, so an installed release is judged by what it was
    published with, not by the candidate's artifact list.
    """
    try:
        manifest = json.loads((root / "runtime-artifacts.json").read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    artifacts = manifest.get("artifacts") if isinstance(manifest, dict) else None
    if not isinstance(artifacts, dict):
        return {}
    base = root.resolve()
    return {
        path: digest
        for path, digest in artifacts.items()
        if isinstance(path, str) and isinstance(digest, str) and base in Path(path).resolve().parents
    }


def _release_dropin(root: Path) -> Path:
    """Locate the managed drop-in inside a release, wherever that release laid it out."""
    for recorded in _recorded_artifacts(root):
        if Path(recorded).name == DROPIN_ARTIFACT_NAME:
            return Path(recorded)
    return root / "deploy" / "units" / DROPIN_ARTIFACT_NAME


def _release_tree_accessible_by_service(root: Path, user: str) -> bool:
    """Check real DAC access as the systemd account, including ancestors."""
    if user != "chenliangyu" or root.is_symlink() or not root.is_dir():
        return False
    directories = [Path("/opt"), RELEASE_ROOT, RELEASES_ROOT, root]
    directories.extend(path for path in root.rglob("*") if path.is_dir())
    files = [Path(path) for path in _recorded_artifacts(root)] or [
        root.joinpath(*PurePosixPath(path).parts) for path in ARTIFACT_PATHS
    ]
    files.extend((root / "runtime-artifacts.json", root / "release.env"))
    return (
        all(_run_as_observer_user(user, "-x", directory) for directory in directories)
        and all(_run_as_observer_user(user, "-r", path) for path in files)
    )


def _sensor_status() -> dict[str, Any]:
    try:
        value = json.loads(RUNTIME_STATUS_PATH.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    return value if isinstance(value, dict) else {}


def _sensor_rates(status: dict[str, Any]) -> tuple[float | None, float | None]:
    latest = status.get("latest")
    metrics = latest.get("metrics") if isinstance(latest, dict) else None
    if not isinstance(metrics, dict):
        return None, None
    gyro = metrics.get("gyro_sample_rate_hz")
    accel = metrics.get("accel_sample_rate_hz")
    return (
        float(gyro) if isinstance(gyro, (int, float)) else None,
        float(accel) if isinstance(accel, (int, float)) else None,
    )


def _stream_gate(status: dict[str, Any]) -> tuple[float, float, float, int]:
    """Rate band, largest sample gap and probe length for the stream rate the observer reports.

    The observer publishes `rate.stream_hz`; a release that predates it (or a status without a valid
    value) is judged at the historical 52 Hz contract. Mirrors `gimbalctl.hardware.imu_timing`.
    """
    rate = status.get("rate")
    reported = rate.get("stream_hz") if isinstance(rate, dict) else None
    hz = reported if reported in STREAM_HZ_CHOICES and not isinstance(reported, bool) else 52
    if hz == 52:
        return MIN_SAMPLE_RATE_HZ, MAX_SAMPLE_RATE_HZ, MAX_ALLOWED_SAMPLE_GAP_SECONDS, MIN_SSE_SAMPLES_PER_CHANNEL
    effective = STREAM_NOMINAL_HZ[hz] * STREAM_CLOCK_RATIO
    return (
        effective * (1.0 - STREAM_GATE_TOLERANCE),
        effective * (1.0 + STREAM_GATE_TOLERANCE),
        1.5 / effective,
        hz,
    )


def _sensor_is_fresh_at_52hz(status: dict[str, Any]) -> bool:
    low, high, _gap, _probe = _stream_gate(status)
    gyro_rate, accel_rate = _sensor_rates(status)
    sample_age = status.get("sample_age_seconds")
    status_age = time.monotonic() - status.get("status_monotonic", -1) if isinstance(status.get("status_monotonic"), (int, float)) else float("inf")
    return (
        status.get("state") == "sampling_52hz"
        and isinstance(sample_age, (int, float))
        and 0 <= sample_age <= 0.15
        and status_age <= 2.5
        and gyro_rate is not None
        and accel_rate is not None
        and low <= gyro_rate <= high
        and low <= accel_rate <= high
    )


def _i2c_device_owners() -> set[int] | None:
    """Return processes holding the shared sensor bus, or None if unreadable."""
    try:
        processes = list(Path("/proc").iterdir())
    except OSError:
        return None
    owners: set[int] = set()
    for process in processes:
        if not process.name.isdecimal():
            continue
        try:
            descriptors = list((process / "fd").iterdir())
        except OSError:
            continue
        for descriptor in descriptors:
            try:
                target = os.readlink(descriptor)
            except OSError:
                continue
            if target == "/dev/i2c-1":
                owners.add(int(process.name))
                break
    return owners


def _i2c_owned_by_known_sensor_services(owners: set[int] | None, observer_pid: str | None) -> bool:
    """The observer must hold the bus; the only other allowed holder is the fan API's power monitor.

    A non-root caller cannot read the fan API's descriptors, so seeing only the observer is also
    valid; any other process holding the bus fails the check either way.
    """
    if owners is None or not observer_pid or not observer_pid.isdecimal() or int(observer_pid) not in owners:
        return False
    fan_pid = _unit_properties(FAN_API_UNIT).get("MainPID", "0")
    allowed = {int(observer_pid)} | ({int(fan_pid)} if fan_pid.isdecimal() and int(fan_pid) > 0 else set())
    return owners <= allowed


def _capture_is_idle() -> bool:
    try:
        request = json.loads(CAPTURE_REQUEST_PATH.read_text(encoding="utf-8"))
    except FileNotFoundError:
        request = None
    except (OSError, json.JSONDecodeError):
        return False
    if request is not None and (
        not isinstance(request, dict)
        or not isinstance(request.get("request_id"), str)
        or request.get("action") not in {"start", "stop"}
    ):
        return False
    try:
        status = json.loads(CAPTURE_STATUS_PATH.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return request is None
    except (OSError, json.JSONDecodeError):
        return False
    if not isinstance(status, dict):
        return False
    state = status.get("state")
    if state in {"starting", "capturing", "finalizing", "waiting_for_api_status"}:
        return False
    if request is not None and status.get("request_id") != request.get("request_id"):
        return False
    if state in {"complete", "interrupted", "orphaned"}:
        return True
    if state == "error":
        # A rejected second request can report an error while an earlier
        # capture still owns an open file. Such a status has no end marker.
        return (
            isinstance(status.get("ended_at_utc"), str)
            or (status.get("run_id") is None and status.get("path") is None)
        )
    return request is None and state is None


def _current_target() -> Path | None:
    if not CURRENT_LINK.exists() and not CURRENT_LINK.is_symlink():
        return None
    if not CURRENT_LINK.is_symlink():
        raise DeployError("observer current path exists but is not a managed symlink")
    try:
        target = CURRENT_LINK.resolve(strict=True)
        target.relative_to(RELEASES_ROOT.resolve(strict=True))
    except (OSError, ValueError) as error:
        raise DeployError("observer current symlink escapes its managed release root") from error
    if not target.is_dir():
        raise DeployError("observer current target is not a release directory")
    return target


def _stream_listener_state(observer_pid: str | None = None) -> tuple[bool, str]:
    result = _run(["ss", "-H", "-ltnp", "sport", "=", ":8767"], timeout=2.0)
    if result.returncode:
        return False, ""
    lines = result.stdout.decode("utf-8", "replace").splitlines()
    if not lines:
        return True, "free"
    allowed_address = all("127.0.0.1:8767" in line or "[::1]:8767" in line for line in lines)
    owned_by_observer = observer_pid is not None and all(f"pid={observer_pid}," in line for line in lines)
    return allowed_address and owned_by_observer, "managed" if allowed_address and owned_by_observer else "conflict"


def _base_preflight(release_id: str) -> tuple[dict[str, bool], dict[str, Any]]:
    host = socket.gethostname().split(".", 1)[0].lower()
    model_path = Path("/proc/device-tree/model")
    try:
        model = model_path.read_bytes().decode("utf-8", "replace").strip("\x00\n")
    except OSError:
        model = ""
    tailscale_ip = _command_text(["tailscale", "ip", "-4"], timeout=4.0, required=False).splitlines()
    observer = _unit_properties(OBSERVER_UNIT)
    target = _current_target()
    try:
        release_root_safe = not RELEASE_ROOT.is_symlink() and (not RELEASE_ROOT.exists() or RELEASE_ROOT.is_dir())
    except OSError:
        release_root_safe = False
    dropin_present = DROPIN_PATH.exists() or DROPIN_PATH.is_symlink()
    dropin_bytes = b""
    if dropin_present and not DROPIN_PATH.is_symlink():
        try:
            dropin_bytes = DROPIN_PATH.read_bytes()
        except OSError:
            dropin_bytes = b""
    managed_dropin = not dropin_present or (DROPIN_MARKER in dropin_bytes and b"/opt/pan-tilt-gimbal-imu-observer/current" in dropin_bytes)
    if target is None:
        managed_current = release_root_safe and not dropin_present and "/home/chenliangyu/pan-tilt-gimbal/current/tools/gimbal_imu_observer.py" in observer.get("ExecStart", "")
    else:
        managed_current = release_root_safe and managed_dropin and "/opt/pan-tilt-gimbal-imu-observer/current/tools/gimbal_imu_observer.py" in observer.get("ExecStart", "")
    status = _sensor_status()
    observer_pid = observer.get("MainPID")
    i2c_owners = _i2c_device_owners()
    listener_ok, listener_state = _stream_listener_state(observer_pid)
    api = _http_json(API_STATUS_URL)
    gimbal = api.get("gimbal")
    motor_power = gimbal.get("motor_power") if isinstance(gimbal, dict) else None
    motor_power_enabled = motor_power.get("enabled") if isinstance(motor_power, dict) else None
    experiment_state = _experiment_runtime_state(api)
    observer_policy_ok = _observer_runtime_policy_is_expected(observer)
    tree_accessible = target is None or _release_tree_accessible_by_service(
        target,
        observer.get("User", ""),
    )
    target_release = RELEASES_ROOT / release_id
    checks = {
        "host_is_lyra": host == "lyra" and TAILSCALE_IPV4 in tailscale_ip,
        "target_is_pi4": "Raspberry Pi 4" in model,
        "tailscale_running": bool(tailscale_ip) and TAILSCALE_IPV4 in tailscale_ip,
        "observer_active_and_enabled": observer.get("ActiveState") == "active" and observer.get("UnitFileState") == "enabled",
        "sensor_is_fresh_at_52hz": _sensor_is_fresh_at_52hz(status),
        "i2c_device_owned_only_by_known_sensor_services": _i2c_owned_by_known_sensor_services(i2c_owners, observer_pid),
        "motor_api_healthy": api.get("status") == "ok",
        "motor_power_state_readable": isinstance(motor_power_enabled, bool),
        "no_active_imu_capture": _capture_is_idle(),
        "experiment_runtime_is_idle": _experiment_runtime_is_idle(api),
        "observer_runtime_policy_is_expected": observer_policy_ok,
        "release_tree_accessible_by_service": tree_accessible,
        "release_root_and_current_managed": managed_current,
        "dropin_is_absent_or_managed": managed_dropin and not DROPIN_PATH.is_symlink(),
        "stream_port_free_or_owned_by_observer": listener_ok,
        "release_destination_unused": not target_release.exists() and not target_release.is_symlink(),
        "privileged_execution_available": os.geteuid() == 0,
    }
    state = {
        "host": host,
        "model": model,
        "observer": observer,
        "current_release_id": target.name if target else None,
        "stream_listener": listener_state,
        "sensor": status,
        "i2c_device_owners": sorted(i2c_owners) if i2c_owners is not None else None,
        "preserved_services": _service_snapshot(),
        "motor_power_enabled": motor_power_enabled,
        "experiment_runtime_state": experiment_state,
        "capture_idle": checks["no_active_imu_capture"],
    }
    return checks, state


def _runtime_manifest(release_path: Path, rid: str, commit: str, hashes: dict[str, str]) -> dict[str, Any]:
    return _seal({
        "schema": RUNTIME_ARTIFACT_SCHEMA,
        "component": "imu-observer",
        "release_id": rid,
        "source_commit": commit,
        "adapter_version": ADAPTER_VERSION,
        "published_at_utc": datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z"),
        "artifact_hashes": hashes,
        "artifacts": {str(release_path.joinpath(*PurePosixPath(path).parts)): hashes[path] for path in ARTIFACT_PATHS},
    }, "manifest_sha256")


def _write_atomic(path: Path, data: bytes, mode: int = 0o644) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
    try:
        os.fchmod(descriptor, mode)
        with os.fdopen(descriptor, "wb") as stream:
            descriptor = -1
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        parent_fd = os.open(path.parent, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
        try:
            os.fsync(parent_fd)
        finally:
            os.close(parent_fd)
    finally:
        if descriptor >= 0:
            os.close(descriptor)
        try:
            os.unlink(temporary)
        except FileNotFoundError:
            pass


def _parse_archive(archive_path: str, hashes: dict[str, str]) -> dict[str, bytes]:
    if not re.fullmatch(r"/tmp/pan-tilt-gimbal-imu-observer-[0-9a-f]{64}-[0-9]+[.]tar", archive_path):
        raise DeployError("release archive path is outside the approved temporary location")
    archive = Path(archive_path)
    if not archive.is_file() or archive.is_symlink() or archive.stat().st_size > MAX_ARCHIVE_BYTES:
        raise DeployError("release archive is missing, unsafe, or too large")
    allowed_directories = {
        parent.as_posix()
        for path in ARTIFACT_PATHS
        for parent in PurePosixPath(path).parents
        if parent.as_posix() != "."
    }
    with tarfile.open(archive, "r:") as tar:
        members = list(tar)
        if len(members) > len(ARTIFACT_PATHS) + len(allowed_directories):
            raise DeployError("release archive contains too many entries")
        files: dict[str, tarfile.TarInfo] = {}
        seen: set[str] = set()
        total_size = 0
        for member in members:
            name = member.name.rstrip("/") if member.isdir() else member.name
            pure = PurePosixPath(name)
            if (
                pure.is_absolute()
                or pure.as_posix() != name
                or any(part in {"", ".", ".."} for part in pure.parts)
                or name in seen
            ):
                raise DeployError("release archive contains a duplicate or unsafe path")
            seen.add(name)
            if member.isdir():
                if name not in allowed_directories or member.size != 0:
                    raise DeployError("release archive contains an unapproved directory")
                continue
            if not member.isfile() or name not in ARTIFACT_PATHS or member.size > MAX_ARTIFACT_BYTES:
                raise DeployError("release archive contains a non-regular or unapproved artifact")
            total_size += member.size
            if total_size > MAX_BUNDLE_BYTES:
                raise DeployError("release archive exceeds the total artifact-size limit")
            files[name] = member
        if set(files) != set(ARTIFACT_PATHS):
            raise DeployError("release archive is missing or contains extra artifacts")
        result: dict[str, bytes] = {}
        for name, member in files.items():
            source = tar.extractfile(member)
            if source is None:
                raise DeployError("release archive contains an unreadable artifact")
            content = source.read(MAX_ARTIFACT_BYTES + 1)
            if len(content) != member.size or hashlib.sha256(content).hexdigest() != hashes[name]:
                raise DeployError(f"transferred artifact hash mismatch: {name}")
            result[name] = content
    return result


def _make_release_tree_traversable(root: Path) -> None:
    """Allow the unprivileged systemd service to read the staged release."""
    if root.is_symlink() or not root.is_dir():
        raise DeployError("observer release staging path is not a real directory")
    directories = [root]
    for path in root.rglob("*"):
        if path.is_symlink():
            raise DeployError("observer release staging tree contains a symlink")
        if path.is_dir():
            directories.append(path)
    for directory in directories:
        directory.chmod(0o755)


def _active_dropin_matches_release(current: Path) -> bool:
    """Verify the active managed unit drop-in is byte-identical to its release."""
    dropin = _release_dropin(current)
    try:
        content = dropin.read_bytes()
    except OSError:
        return False
    expected_digest = _recorded_artifacts(current).get(str(dropin))
    return (
        isinstance(expected_digest, str)
        and SHA256_RE.fullmatch(expected_digest) is not None
        and hashlib.sha256(content).hexdigest() == expected_digest
    )


def _atomic_current(release_id: str | None) -> None:
    if release_id is None:
        try:
            CURRENT_LINK.unlink()
        except FileNotFoundError:
            pass
        return
    if not SHA256_RE.fullmatch(release_id):
        raise DeployError("invalid previous IMU observer release identity")
    target = RELEASES_ROOT / release_id
    if not target.is_dir() or target.is_symlink():
        raise DeployError("previous IMU observer release directory is missing or unsafe")
    temporary = RELEASE_ROOT / f".current-{os.getpid()}-{time.monotonic_ns()}"
    temporary.symlink_to(Path("releases") / release_id)
    os.replace(temporary, CURRENT_LINK)


def _acquire_lock() -> int:
    LOCK_PATH.parent.mkdir(parents=True, exist_ok=True)
    descriptor = os.open(LOCK_PATH, os.O_CREAT | os.O_RDWR, 0o600)
    try:
        fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as error:
        os.close(descriptor)
        raise DeployError("another IMU observer release operation is in progress") from error
    return descriptor


def _listener_is_loopback() -> bool:
    ok, state = _stream_listener_state(_unit_properties(OBSERVER_UNIT).get("MainPID"))
    return ok and state == "managed"


def _probe_sse_rates(min_samples: int = MIN_SSE_SAMPLES_PER_CHANNEL) -> dict[str, Any]:
    connection = http.client.HTTPConnection("127.0.0.1", 8767, timeout=SSE_PROBE_TIMEOUT_SECONDS)
    gyro_times: list[float] = []
    accel_times: list[float] = []
    gyro_arrivals: list[float] = []
    accel_arrivals: list[float] = []
    sequences: list[int] = []
    dropped = 0
    gyro_gap_estimate: int | None = None
    accel_gap_estimate: int | None = None
    try:
        connection.request("GET", "/stream", headers={"Accept": "text/event-stream"})
        response = connection.getresponse()
        if response.status != 200 or not response.getheader("Content-Type", "").startswith("text/event-stream"):
            return {
                "gyro_rate_hz": None,
                "accel_rate_hz": None,
                "gyro_arrival_rate_hz": None,
                "accel_arrival_rate_hz": None,
                "sequences_contiguous": False,
                "dropped": None,
                "gyro_gap_estimate": None,
                "accel_gap_estimate": None,
                "gyro_max_gap_seconds": None,
                "accel_max_gap_seconds": None,
            }
        deadline = time.monotonic() + SSE_PROBE_TIMEOUT_SECONDS
        while time.monotonic() < deadline and (
            len(gyro_times) < min_samples
            or len(accel_times) < min_samples
        ):
            line = response.readline()
            if not line:
                break
            if not line.startswith(b"data: "):
                continue
            try:
                event = json.loads(line[6:])
            except json.JSONDecodeError:
                continue
            if not isinstance(event, dict):
                continue
            sequence = event.get("sequence")
            if isinstance(sequence, int):
                sequences.append(sequence)
            if isinstance(event.get("dropped_before"), int):
                dropped = max(dropped, event["dropped_before"])
            event_gyro_gap = event.get("gyro_gap_estimate")
            event_accel_gap = event.get("accel_gap_estimate")
            if isinstance(event_gyro_gap, int) and not isinstance(event_gyro_gap, bool):
                gyro_gap_estimate = max(gyro_gap_estimate or 0, event_gyro_gap)
            if isinstance(event_accel_gap, int) and not isinstance(event_accel_gap, bool):
                accel_gap_estimate = max(accel_gap_estimate or 0, event_accel_gap)
            received_at = time.monotonic()
            gyro_at = event.get("gyro_monotonic")
            accel_at = event.get("accel_monotonic")
            if isinstance(gyro_at, (int, float)) and event.get("gyro_dps") is not None:
                gyro_times.append(float(gyro_at))
                gyro_arrivals.append(received_at)
            if isinstance(accel_at, (int, float)) and event.get("accel_g") is not None:
                accel_times.append(float(accel_at))
                accel_arrivals.append(received_at)
        def rate(values: list[float]) -> float | None:
            span = values[-1] - values[0] if len(values) > 1 else 0.0
            return round((len(values) - 1) / span, 2) if span > 0 else None
        def max_gap(values: list[float]) -> float | None:
            intervals = [values[index] - values[index - 1] for index in range(1, len(values))]
            return round(max(intervals), 6) if intervals else None
        return {
            "gyro_rate_hz": rate(gyro_times),
            "accel_rate_hz": rate(accel_times),
            "gyro_arrival_rate_hz": rate(gyro_arrivals),
            "accel_arrival_rate_hz": rate(accel_arrivals),
            "gyro_samples": len(gyro_times),
            "accel_samples": len(accel_times),
            "sequences_contiguous": len(sequences) > 1 and all(
                sequences[index] == sequences[index - 1] + 1 for index in range(1, len(sequences))
            ),
            "dropped": dropped,
            "gyro_gap_estimate": gyro_gap_estimate,
            "accel_gap_estimate": accel_gap_estimate,
            "gyro_max_gap_seconds": max_gap(gyro_times),
            "accel_max_gap_seconds": max_gap(accel_times),
        }
    except (OSError, TimeoutError, json.JSONDecodeError):
        return {
            "gyro_rate_hz": None,
            "accel_rate_hz": None,
            "gyro_arrival_rate_hz": None,
            "accel_arrival_rate_hz": None,
            "sequences_contiguous": False,
            "dropped": None,
            "gyro_gap_estimate": None,
            "accel_gap_estimate": None,
            "gyro_max_gap_seconds": None,
            "accel_max_gap_seconds": None,
        }
    finally:
        connection.close()


def _sensor_gap_estimates_are_zero(
    stream_health: dict[str, Any],
    sse_probe: dict[str, Any],
) -> bool:
    """Require timing-derived sensor gap counters to be present and zero."""
    return all(
        isinstance(source.get(channel), int)
        and not isinstance(source.get(channel), bool)
        and source.get(channel) == 0
        for source in (stream_health, sse_probe)
        for channel in ("gyro_gap_estimate", "accel_gap_estimate")
    )


def _runtime_checks(
    rid: str,
    hashes: dict[str, str],
    *,
    preserved_before: dict[str, dict[str, str]] | None = None,
    motor_power_before: Any = None,
) -> tuple[dict[str, bool], dict[str, Any]]:
    deadline = time.monotonic() + HEALTH_TIMEOUT_SECONDS
    status: dict[str, Any] = {}
    stream_health: dict[str, Any] = {}
    while time.monotonic() < deadline:
        status = _sensor_status()
        stream_health = _http_json(STREAM_HEALTH_URL, timeout=1.0)
        identity = status.get("runtime_release") if isinstance(status.get("runtime_release"), dict) else {}
        if status.get("state") == "sampling_52hz" and identity.get("release_id") == rid:
            break
        time.sleep(HEALTH_POLL_SECONDS)
    observer = _unit_properties(OBSERVER_UNIT)
    release_path = RELEASES_ROOT / rid
    identity = status.get("runtime_release") if isinstance(status.get("runtime_release"), dict) else {}
    expected_artifacts = {
        str(release_path.joinpath(*PurePosixPath(path).parts).resolve()): digest
        for path, digest in hashes.items()
    }
    loaded = identity.get("artifacts") if isinstance(identity.get("artifacts"), dict) else {}
    gyro_rate, accel_rate = _sensor_rates(status)
    if not stream_health:
        stream_health = _http_json(STREAM_HEALTH_URL, timeout=1.0)
    low, high, max_gap_allowed, probe_samples = _stream_gate(status)
    sse = _probe_sse_rates(probe_samples)
    preserved_after = _service_snapshot()
    motor_power_after = _api_motor_power_state()
    current = _current_target()
    listener_ok = _listener_is_loopback()
    i2c_owners = _i2c_device_owners()
    main_pid = observer.get("MainPID", "0")
    latest = status.get("latest") if isinstance(status.get("latest"), dict) else {}
    metrics = latest.get("metrics") if isinstance(latest.get("metrics"), dict) else {}
    gyro_max_gap = metrics.get("gyro_max_sample_gap_seconds")
    accel_max_gap = metrics.get("accel_max_sample_gap_seconds")
    sensor_gap_estimates_zero = _sensor_gap_estimates_are_zero(stream_health, sse)
    checks = {
        "service_active": observer.get("ActiveState") == "active",
        "service_enabled": observer.get("UnitFileState") == "enabled",
        "current_release_matches": current is not None and current.name == rid,
        "process_release_matches": identity.get("component") == "imu-observer" and identity.get("release_id") == rid and identity.get("process_id") == int(observer.get("MainPID", "0") or 0),
        "loaded_artifact_hashes_match": all(loaded.get(path) == digest for path, digest in expected_artifacts.items()),
        "sensor_state_ready": status.get("state") == "sampling_52hz" and _sensor_is_fresh_at_52hz(status),
        "gyro_sample_rate_is_52hz": gyro_rate is not None and low <= gyro_rate <= high,
        "accel_sample_rate_is_52hz": accel_rate is not None and low <= accel_rate <= high,
        "sensor_gap_within_one_period_tolerance": (
            isinstance(gyro_max_gap, (int, float))
            and isinstance(accel_max_gap, (int, float))
            and 0 < gyro_max_gap <= max_gap_allowed
            and 0 < accel_max_gap <= max_gap_allowed
            and isinstance(sse.get("gyro_max_gap_seconds"), (int, float))
            and 0 < sse["gyro_max_gap_seconds"] <= max_gap_allowed
            and isinstance(sse.get("accel_max_gap_seconds"), (int, float))
            and 0 < sse["accel_max_gap_seconds"] <= max_gap_allowed
        ),
        "sensor_gap_estimates_are_zero": sensor_gap_estimates_zero,
        "gyro_sse_stream_is_52hz": sse.get("gyro_rate_hz") is not None and low <= sse["gyro_rate_hz"] <= high and sse.get("gyro_samples", 0) >= probe_samples,
        "accel_sse_stream_is_52hz": sse.get("accel_rate_hz") is not None and low <= sse["accel_rate_hz"] <= high and sse.get("accel_samples", 0) >= probe_samples,
        "gyro_sse_arrival_is_52hz": sse.get("gyro_arrival_rate_hz") is not None and low <= sse["gyro_arrival_rate_hz"] <= high,
        "accel_sse_arrival_is_52hz": sse.get("accel_arrival_rate_hz") is not None and low <= sse["accel_arrival_rate_hz"] <= high,
        "sse_stream_has_no_drops": sse.get("dropped") == 0 and sse.get("sequences_contiguous") is True,
        "stream_listener_is_loopback_only": listener_ok,
        "i2c_device_owned_only_by_known_sensor_services": _i2c_owned_by_known_sensor_services(i2c_owners, main_pid),
        "observer_runtime_policy_is_expected": _observer_runtime_policy_is_expected(observer),
        "release_tree_accessible_by_service": (
            current is not None
            and _release_tree_accessible_by_service(current, observer.get("User", ""))
        ),
        "other_service_processes_unchanged": preserved_before is not None and preserved_after == preserved_before,
        "motor_power_state_unchanged": isinstance(motor_power_before, bool) and motor_power_after == motor_power_before,
    }
    evidence = {
        "observer": observer,
        "runtime_status": status,
        "stream_health": stream_health,
        "sse_probe": sse,
        "i2c_device_owners": sorted(i2c_owners) if i2c_owners is not None else None,
        "preserved_services": preserved_after,
        "motor_power_enabled": motor_power_after,
    }
    return checks, evidence


def remote_preflight(rid: str) -> dict[str, Any]:
    checks, state = _base_preflight(rid)
    return {
        "status": "ok" if all(checks.values()) else "blocked",
        "passed": all(checks.values()),
        "checks": checks,
        "state": state,
        "host": state.get("host"),
        "release_id": rid,
    }


def _backup_directory(rid: str) -> Path:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return BACKUP_ROOT / f"{stamp}-{rid[:12]}"


def _read_previous_state(backup: Path, rid: str) -> dict[str, Any]:
    try:
        record = json.loads((backup / "previous-state.json").read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise DeployError("observer rollback snapshot is missing or invalid") from error
    if not isinstance(record, dict) or not _verify_seal(record, "record_sha256"):
        raise DeployError("observer rollback snapshot integrity check failed")
    if record.get("schema") != RECEIPT_SCHEMA or record.get("release_id") != rid:
        raise DeployError("observer rollback snapshot identifies a different release")
    return record


def _restore_runtime(previous_id: str | None, previous_dropin: bytes | None) -> None:
    _atomic_current(previous_id)
    if previous_dropin is None:
        try:
            DROPIN_PATH.unlink()
        except FileNotFoundError:
            pass
    else:
        _write_atomic(DROPIN_PATH, previous_dropin)
    result = _run(["systemctl", "daemon-reload"], timeout=20.0)
    if result.returncode:
        raise DeployError("systemd daemon-reload failed during observer recovery")
    result = _run(["systemctl", "restart", OBSERVER_UNIT], timeout=35.0)
    if result.returncode:
        raise DeployError("previous IMU observer could not be restarted during recovery")
    deadline = time.monotonic() + HEALTH_TIMEOUT_SECONDS
    while time.monotonic() < deadline:
        restored = _unit_properties(OBSERVER_UNIT)
        status = _sensor_status()
        identity = status.get("runtime_release") if isinstance(status.get("runtime_release"), dict) else {}
        identity_matches = previous_id is None or identity.get("release_id") == previous_id
        if restored.get("ActiveState") == "active" and identity_matches and _sensor_is_fresh_at_52hz(status):
            return
        time.sleep(HEALTH_POLL_SECONDS)
    raise DeployError("previous IMU observer restart returned but 52 Hz sampling did not recover")


def remote_apply(rid: str, commit: str, hashes: dict[str, str], archive_path: str) -> dict[str, Any]:
    lock_fd = _acquire_lock()
    backup: Path | None = None
    release_path = RELEASES_ROOT / rid
    previous_dropin: bytes | None = None
    previous_id: str | None = None
    activation_started = False
    release_created = False
    try:
        if release_identity(commit, hashes) != rid:
            raise DeployError("release identity does not match the supplied commit and hashes")
        checks, state = _base_preflight(rid)
        if not all(checks.values()):
            failed = ", ".join(name for name, passed in checks.items() if not passed)
            raise DeployError("live observer preflight rejected deployment: " + failed)
        previous_id = state.get("current_release_id")
        if DROPIN_PATH.exists():
            previous_dropin = DROPIN_PATH.read_bytes()
        artifacts = _parse_archive(archive_path, hashes)
        RELEASES_ROOT.mkdir(parents=True, exist_ok=True, mode=0o755)
        stamp_dir = _backup_directory(rid)
        stamp_dir.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        stamp_dir.mkdir(mode=0o700, exist_ok=False)
        backup = stamp_dir
        if previous_dropin is not None:
            _write_atomic(backup / "previous-release.conf", previous_dropin, mode=0o600)
        state_record = _seal(
            {
                "schema": RECEIPT_SCHEMA,
                "release_id": rid,
                "previous_release_id": previous_id,
                "previous_dropin_sha256": hashlib.sha256(previous_dropin).hexdigest() if previous_dropin is not None else None,
                "previous_dropin_present": previous_dropin is not None,
                "service_snapshot": state["preserved_services"],
                "motor_power_enabled": state["motor_power_enabled"],
                "gpio_or_can_commands_sent_by_release": False,
                "created_at_utc": datetime.now(timezone.utc).isoformat().replace("+00:00", "Z"),
            },
            "record_sha256",
        )
        _write_atomic(backup / "previous-state.json", (json.dumps(state_record, sort_keys=True) + "\n").encode(), mode=0o600)

        staging = Path(tempfile.mkdtemp(prefix=f".{rid[:12]}-", dir=RELEASES_ROOT))
        try:
            for relative, content in artifacts.items():
                path = staging.joinpath(*PurePosixPath(relative).parts)
                path.parent.mkdir(parents=True, exist_ok=True)
                _write_atomic(path, content, mode=0o644)
            runtime_artifacts = _runtime_manifest(release_path, rid, commit, hashes)
            _write_atomic(staging / "runtime-artifacts.json", (json.dumps(runtime_artifacts, sort_keys=True) + "\n").encode())
            release_env = (
                f"GIMBAL_RELEASE_ID={rid}\n"
                f"GIMBAL_RELEASE_ARTIFACTS_FILE={RELEASES_ROOT / rid / 'runtime-artifacts.json'}\n"
            ).encode("ascii")
            _write_atomic(staging / "release.env", release_env)
            # mkdtemp creates the top-level directory as 0700. Publish only
            # after each directory is traversable by the service account, or
            # systemd fails at WorkingDirectory= with EACCES.
            _make_release_tree_traversable(staging)
            if not _release_tree_accessible_by_service(staging, "chenliangyu"):
                raise DeployError("staged observer release is not readable by the systemd account")
            if release_path.exists() or release_path.is_symlink():
                raise DeployError("observer release destination appeared during apply")
            os.replace(staging, release_path)
            release_created = True
        finally:
            if staging.exists():
                shutil.rmtree(staging)

        dropin_content = artifacts["deploy/units/pan-tilt-gimbal-imu-observer-release.conf"]
        if DROPIN_MARKER not in dropin_content:
            raise DeployError("release drop-in lacks the reviewed ownership marker")
        # Capture requests require an active experiment owner. Recheck after
        # staging and immediately before switching the observer. The API does
        # not share this deployer's lock, so a narrow check-to-restart race
        # remains until an API-side maintenance lease is implemented.
        live_api = _http_json(API_STATUS_URL)
        if not _capture_is_idle() or not _experiment_runtime_is_idle(live_api):
            raise DeployError("an IMU capture or experiment became active while the release was staged")
        activation_started = True
        _atomic_current(rid)
        _write_atomic(DROPIN_PATH, dropin_content)
        reload_result = _run(["systemctl", "daemon-reload"], timeout=20.0)
        if reload_result.returncode:
            raise DeployError("systemd daemon-reload failed")
        restart_result = _run(["systemctl", "restart", OBSERVER_UNIT], timeout=35.0)
        if restart_result.returncode:
            raise DeployError("IMU observer restart failed: " + restart_result.stderr.decode("utf-8", "replace").strip())
        runtime_checks, evidence = _runtime_checks(
            rid,
            hashes,
            preserved_before=state["preserved_services"],
            motor_power_before=state["motor_power_enabled"],
        )
        if not all(runtime_checks.values()):
            failed = ", ".join(name for name, passed in runtime_checks.items() if not passed)
            raise DeployError("post-deploy IMU observer verification failed: " + failed)
        return {
            "status": "success",
            "release_id": rid,
            "backup_directory": str(backup),
            "rollback_supported": True,
            "checks": runtime_checks,
            "evidence": evidence,
            "preserved_services": evidence["preserved_services"],
            "gpio17_or_can_commands_sent": False,
        }
    except Exception as error:
        if activation_started:
            try:
                _restore_runtime(previous_id, previous_dropin)
            except Exception as recovery_error:
                raise DeployError(f"deployment failed ({error}); automatic observer recovery also failed ({recovery_error})") from recovery_error
        if release_created and release_path.exists() and not release_path.is_symlink():
            shutil.rmtree(release_path)
        if isinstance(error, DeployError):
            raise
        raise DeployError(f"observer apply failed: {type(error).__name__}: {error}") from error
    finally:
        if re.fullmatch(r"/tmp/pan-tilt-gimbal-imu-observer-[0-9a-f]{64}-[0-9]+[.]tar", archive_path):
            try:
                Path(archive_path).unlink(missing_ok=True)
            except OSError:
                pass
        os.close(lock_fd)


def remote_verify(rid: str, hashes: dict[str, str]) -> dict[str, Any]:
    observer = _unit_properties(OBSERVER_UNIT)
    current = _current_target()
    previous_services = _service_snapshot()
    motor_power = _api_motor_power_state()
    checks, evidence = _runtime_checks(
        rid,
        hashes,
        preserved_before=previous_services,
        motor_power_before=motor_power,
    )
    checks["service_active"] = observer.get("ActiveState") == "active"
    checks["service_enabled"] = observer.get("UnitFileState") == "enabled"
    checks["current_release_matches"] = current is not None and current.name == rid
    return {
        "status": "ok" if all(checks.values()) else "mismatch",
        "passed": all(checks.values()),
        "release_id": rid,
        "checks": checks,
        "evidence": evidence,
    }


def remote_rollback(rid: str, backup_path: str) -> dict[str, Any]:
    lock_fd = _acquire_lock()
    try:
        if not SHA256_RE.fullmatch(rid) or not re.fullmatch(
            rf"/var/backups/pan-tilt-gimbal-imu-observer/[0-9]{{8}}T[0-9]{{6}}Z-{rid[:12]}", backup_path
        ):
            raise DeployError("rollback identity or backup path is invalid")
        backup = Path(backup_path)
        if backup.is_symlink() or not backup.is_dir():
            raise DeployError("observer rollback backup is missing or unsafe")
        record = _read_previous_state(backup, rid)
        current = _current_target()
        if current is None or current.name != rid:
            raise DeployError("active observer release does not match the requested rollback")
        active_dropin = _release_dropin(current)
        if (
            DROPIN_PATH.is_symlink()
            or not DROPIN_PATH.is_file()
            or DROPIN_MARKER not in DROPIN_PATH.read_bytes()
            or not _active_dropin_matches_release(current)
            or DROPIN_PATH.read_bytes() != active_dropin.read_bytes()
        ):
            raise DeployError("managed observer drop-in changed; refusing rollback")
        previous_id = record.get("previous_release_id")
        if previous_id is not None and not isinstance(previous_id, str):
            raise DeployError("rollback snapshot contains an invalid previous release identity")
        if record.get("previous_dropin_present"):
            previous_dropin = (backup / "previous-release.conf").read_bytes()
            if hashlib.sha256(previous_dropin).hexdigest() != record.get("previous_dropin_sha256"):
                raise DeployError("previous observer drop-in backup failed integrity validation")
        else:
            previous_dropin = None
            if record.get("previous_dropin_sha256") is not None:
                raise DeployError("rollback snapshot drop-in state is inconsistent")
        _restore_runtime(previous_id, previous_dropin)
        restored = _unit_properties(OBSERVER_UNIT)
        status = _sensor_status()
        passed = restored.get("ActiveState") == "active" and _sensor_is_fresh_at_52hz(status)
        if previous_id is None:
            passed = passed and not CURRENT_LINK.exists() and not DROPIN_PATH.exists()
        else:
            previous_current = _current_target()
            passed = passed and previous_current is not None and previous_current.name == previous_id
        if not passed:
            raise DeployError("previous observer did not return to its verified state")
        return {
            "status": "rolled_back",
            "release_id": rid,
            "observer_restored": True,
            "previous_release_id": previous_id,
            "service": restored,
            "sensor": status,
            "gpio17_or_can_commands_sent": False,
        }
    finally:
        os.close(lock_fd)


def _git_blob(commit: str, path: str) -> bytes:
    result = _run(["git", "show", f"{commit}:{path}"], timeout=10.0)
    if result.returncode:
        raise DeployError(f"cannot read committed artifact: {path}")
    return result.stdout


def _assert_candidate(commit: str, hashes: dict[str, str]) -> None:
    result = _run(["git", "rev-parse", "HEAD"])
    if result.returncode or result.stdout.decode().strip() != commit:
        raise DeployError("deployment source must be the checked-out commit")
    for path, digest in hashes.items():
        if hashlib.sha256(_git_blob(commit, path)).hexdigest() != digest:
            raise DeployError(f"committed artifact hash mismatch: {path}")


def _ssh_remote(mode: str, rid: str, commit: str, hashes: dict[str, str], archive_path: str = "-") -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify"}:
        raise DeployError("unsupported remote observer operation")
    pairs = [f"{path}={hashes[path]}" for path in ARTIFACT_PATHS]
    command = [
        "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET,
        "sudo", "-n", "/usr/bin/python3", "-", "--remote", mode, rid, commit, archive_path, *pairs,
    ]
    result = _run(command, timeout=120.0, input_bytes=Path(__file__).read_bytes())
    try:
        payload = json.loads(result.stdout.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        detail = result.stderr.decode("utf-8", "replace").strip()
        raise DeployError(f"Lyra returned malformed IMU observer JSON: {detail}") from error
    if not isinstance(payload, dict):
        raise DeployError("Lyra IMU observer result is not a JSON object")
    if result.returncode not in ({0, 1} if mode in {"preflight", "verify"} else {0}):
        raise DeployError(str(payload.get("error") or result.stderr.decode("utf-8", "replace").strip()))
    return payload


def _apply_local(rid: str, commit: str, hashes: dict[str, str]) -> dict[str, Any]:
    _assert_candidate(commit, hashes)
    with tempfile.TemporaryDirectory(prefix="gimbal-imu-release-") as temporary:
        archive = Path(temporary) / "observer.tar"
        created = _run(["git", "archive", "--format=tar", "-o", str(archive), commit, *ARTIFACT_PATHS])
        if created.returncode:
            raise DeployError("could not create a commit-pinned IMU observer archive")
        remote_archive = f"/tmp/pan-tilt-gimbal-imu-observer-{rid}-{os.getpid()}.tar"
        copied = _run(["scp", "-q", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", str(archive), f"{TARGET}:{remote_archive}"])
        if copied.returncode:
            raise DeployError("could not transfer IMU observer release archive to Lyra")
        return _ssh_remote("apply", rid, commit, hashes, remote_archive)


def _output(value: dict[str, Any]) -> None:
    print(json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False))


def _local_command(args: argparse.Namespace) -> int:
    if args.mode == "rollback":
        if args.commit or args.artifacts or not SHA256_RE.fullmatch(args.release_id):
            raise DeployError("rollback requires only a valid release ID and backup directory")
        return _local_rollback(args.release_id, args.backup)
    hashes = parse_artifacts(args.artifacts)
    if not COMMIT_RE.fullmatch(args.commit or "") or release_identity(args.commit, hashes) != args.release_id:
        raise DeployError("release ID does not match the supplied commit and artifact hashes")
    _assert_candidate(args.commit, hashes)
    if args.mode == "apply":
        result = _apply_local(args.release_id, args.commit, hashes)
    else:
        result = _ssh_remote(args.mode, args.release_id, args.commit, hashes)
    _output(result)
    return 0 if result.get("passed", result.get("status") == "success") else 1


def _local_rollback(rid: str, backup: str) -> int:
    command = [
        "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET,
        "sudo", "-n", "/usr/bin/python3", str(RELEASES_ROOT / rid / "tools" / "release" / "deploy_imu_observer.py"),
        "--remote", "rollback", rid, "--backup", backup,
    ]
    result = _run(command, timeout=120.0)
    try:
        payload = json.loads(result.stdout.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise DeployError("Lyra returned malformed IMU observer rollback JSON") from error
    if result.returncode or not isinstance(payload, dict):
        raise DeployError(str(payload.get("error") if isinstance(payload, dict) else result.stderr.decode("utf-8", "replace")))
    _output(payload)
    return 0


def _remote_command(args: argparse.Namespace) -> int:
    try:
        if args.remote_mode == "rollback":
            payload = remote_rollback(args.release_id, args.backup)
            passed = payload.get("status") == "rolled_back" and payload.get("observer_restored") is True
        else:
            hashes = parse_artifacts(args.artifacts)
            if release_identity(args.commit, hashes) != args.release_id:
                raise DeployError("remote IMU observer release identity mismatch")
            if args.remote_mode == "preflight":
                payload = remote_preflight(args.release_id)
            elif args.remote_mode == "verify":
                payload = remote_verify(args.release_id, hashes)
            elif args.remote_mode == "apply":
                payload = remote_apply(args.release_id, args.commit, hashes, args.archive)
            else:
                raise DeployError("unsupported remote observer operation")
            passed = payload.get("passed", payload.get("status") == "success")
    except DeployError as error:
        _output({"status": "error", "error": str(error)})
        return 2
    _output(payload)
    return 0 if passed else 1


def main(argv: list[str] | None = None) -> int:
    values = sys.argv[1:] if argv is None else argv
    if values and values[0] == "--remote":
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("--remote", dest="remote_mode", choices=("preflight", "apply", "verify", "rollback"), required=True)
        parser.add_argument("release_id")
        parser.add_argument("commit", nargs="?")
        parser.add_argument("archive", nargs="?")
        parser.add_argument("artifacts", nargs="*")
        parser.add_argument("--backup")
        args = parser.parse_args(values)
        if args.remote_mode == "rollback":
            if args.commit or args.archive or args.artifacts or not args.backup:
                _output({"status": "error", "error": "remote rollback requires only release id and --backup"})
                return 2
        elif not args.commit or args.backup:
            _output({"status": "error", "error": "remote operation requires commit and artifact hashes"})
            return 2
        args.archive = args.archive or "-"
        return _remote_command(args)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("preflight", "apply", "verify", "rollback"))
    parser.add_argument("release_id")
    parser.add_argument("commit", nargs="?")
    parser.add_argument("artifacts", nargs="*")
    parser.add_argument("--backup")
    parser.add_argument("--archive", default="-")
    args = parser.parse_args(values)
    try:
        if args.mode == "rollback" and not args.backup:
            raise DeployError("rollback requires the recorded backup directory")
        return _local_command(args)
    except DeployError as error:
        print(f"Refusing IMU observer release: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
