#!/usr/bin/env python3
"""Manifest-bound, reversible Lyra release adapter for shared fan control."""

from __future__ import annotations

import argparse
import errno
from datetime import datetime, timezone
import fcntl
import hashlib
import importlib.util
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
from urllib.error import HTTPError, URLError
from urllib.request import urlopen


TARGET = "chenliangyu@100.99.30.38"
HOST_NAME = "Lyra"
TAILNET_IP = "100.99.30.38"
API_PORT = 8766
MOTOR_API_URL = "http://100.99.30.38:8765/api/status"
FAN_API_URL = f"http://{TAILNET_IP}:{API_PORT}"
RELEASE_ROOT = Path("/opt/pan-tilt-gimbal-fan-api")
UNIT_PATH = Path("/etc/systemd/system/pan-tilt-gimbal-fan-api.service")
STATE_ROOT = Path("/var/lib/pan-tilt-gimbal-fan-api")
BACKUP_ROOT = Path("/var/backups/pan-tilt-gimbal-fan-api")
LOCK_PATH = Path("/run/lock/pan-tilt-gimbal-fan-api-release.lock")
BOOT_CONFIG_CANDIDATES = (Path("/boot/firmware/config.txt"), Path("/boot/config.txt"))
OVERLAY_NAME = "gimbal-nidec-pwm"
W1_OVERLAY_NAME = "w1-gpio"
HARDWARE_PWM_OVERLAY_NAMES = ("pwm", "pwm-2chan")
HARDWARE_PWM_DRIVER = "bcm2835-pwm"
LEGACY_PWM_PERIOD_NS = 40_000  # releases before fan_pins.NIDEC_PWM_PERIOD_NS ran the PWM at 25 kHz
OPEN_DRAIN_FLAGS = 0x6
CONFIG_BEGIN = "# BEGIN Pan-Tilt Gimbal fan-control overlays"
CONFIG_END = "# END Pan-Tilt Gimbal fan-control overlays"
RUNTIME_ARTIFACTS_SCHEMA = "pan-tilt-gimbal.runtime-artifacts.v1"
MAX_ARCHIVE_BYTES = 16 * 1024 * 1024
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
COMMIT_RE = re.compile(r"^(?:[0-9a-f]{40}|[0-9a-f]{64})$")

ARTIFACT_PATHS = (
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/cooling_api.py",
    "src/gimbalctl/fan.py",
    "src/gimbalctl/fan_pins.py",
    "src/gimbalctl/gpio.py",
    "src/gimbalctl/release_identity.py",
    "tools/gimbal_fan_api.py",
    "tools/gimbal_fan_failsafe.py",
    "tools/gimbal_fan_api_deploy.py",
    "deploy/pan-tilt-gimbal-fan-api.service",
    "deploy/gimbal-nidec-pwm-overlay.dts",
    "deploy/fan-pins.json",
)
PINS_RELATIVE_PATH = "deploy/fan-pins.json"
PINS_MODULE_RELATIVE_PATH = "src/gimbalctl/fan_pins.py"
UNIT_RELATIVE_PATH = "deploy/pan-tilt-gimbal-fan-api.service"
OVERLAY_RELATIVE_PATH = "deploy/gimbal-nidec-pwm-overlay.dts"
PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_raspberry_pi_4",
        "privileged_tools_available",
        "boot_config_is_regular_and_safe",
        "boot_overlay_directory_is_safe",
        "candidate_archive_and_unit_validate",
        "fan_api_is_healthy_and_cpu_settings_are_readable",
        "cpu_fan_settings_are_valid_for_migration",
        "motor_api_is_healthy_and_can_owner_is_ready",
        "motor_api_pid_is_readable",
        "gpio17_state_is_readable",
        "fan_service_paths_are_absent_or_managed",
        "fan_pwm_pin_is_absent_or_open_drain",
        "service_port_is_available_or_owned_by_fan_api",
        "preserved_service_states_are_readable",
        "release_lock_is_available",
    }
)
RUNTIME_CHECKS = frozenset(
    {
        "fan_service_active",
        "fan_service_enabled",
        "active_release_link_matches",
        "runtime_release_id_matches",
        "runtime_artifact_hashes_match",
        "cpu_fan_api_healthy",
        "cpu_fan_profile_preserved",
        "nidec_fan_api_healthy",
        "nidec_pwm_period_is_10hz",
        "nidec_pwm_gpio_is_open_drain",
        "nidec_auto_control_is_safe",
        "q3_tracks_required_cooling_output",
        "legacy_p900_fan_service_is_inactive",
        "motor_api_service_unchanged",
        "motor_api_pid_unchanged",
        "motor_can_owner_is_healthy",
        "gpio17_physical_state_unchanged",
        "preserved_service_states_unchanged",
        "nidec_pwm_overlay_is_loaded_and_persistent",
        "one_wire_overlay_is_persistent",
        "hardware_pwm_overlay_is_loaded_and_persistent",
        "reboot_was_not_performed",
    }
)
PRESERVED_UNITS = (
    "pan-tilt-gimbal-api.service",
    "pan-tilt-gimbal-control.service",
    "pan-tilt-gimbal-panel.service",
    "pan-tilt-gimbal-imu-observer.service",
    "pan-tilt-gimbal-tft-display.service",
    "pan-tilt-gimbal-tft-backlight.service",
)
SNAPSHOT_KEYS = frozenset(
    {
        "unit",
        "boot_config",
        "release_env",
        "board_settings",
        "nidec_settings",
        "nidec_overlay",
        "current_link",
        "fan_service_before",
        "legacy_fan_service_before",
        "preserved_services_before",
        "motor_api_pid_before",
        "gpio17_before",
        "cpu_settings_before",
        "nidec_fan_status_before",
        "nidec_overlay_loaded_before",
        "w1_overlay_loaded_before",
        "hardware_pwm_overlay_loaded_before",
    }
)
SNAPSHOT_FILES = {
    "unit": UNIT_PATH,
    "boot_config": None,
    "release_env": STATE_ROOT / "release.env",
    "board_settings": STATE_ROOT / "settings.json",
    "nidec_settings": STATE_ROOT / "nidec-settings.json",
    "nidec_overlay": None,
}


class DeployError(RuntimeError):
    """Fail-closed fan release or rollback error."""


_PINS: Any = None
_PINS_MODULE: Any = None


def _set_pins(directory: Path) -> Any:
    """Load the release's fan pin map through its own, hash-verified validator."""

    global _PINS, _PINS_MODULE
    module_path = directory / PINS_MODULE_RELATIVE_PATH
    spec = importlib.util.spec_from_file_location("gimbal_release_fan_pins", module_path)
    if spec is None or spec.loader is None:
        raise DeployError("the release's fan pin module cannot be loaded")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    try:
        spec.loader.exec_module(module)
        _PINS = module.load_fan_pins(directory / PINS_RELATIVE_PATH)
        _PINS_MODULE = module
    except (OSError, ValueError, SyntaxError) as error:
        raise DeployError(f"invalid fan pin map in the release: {error}") from error
    return _PINS


def _pins() -> Any:
    if _PINS is None:
        raise DeployError("fan pin map has not been loaded for this operation")
    return _PINS


def _expected_pwm_period_ns() -> int:
    """The PWM period the loaded release configures; older releases predate the shared constant."""

    _pins()
    return int(getattr(_PINS_MODULE, "NIDEC_PWM_PERIOD_NS", LEGACY_PWM_PERIOD_NS))


def _hardware_pwm_overlay() -> tuple[str, dict[str, int]] | None:
    """Stock overlay that routes the fan pins to the PWM0 peripheral, or None without hardware pins."""

    _pins()
    return _PINS_MODULE.hardware_pwm_overlay(_PINS)


def _overlay_line(name: str, params: dict[str, int]) -> str:
    return "dtoverlay=" + ",".join([name, *(f"{key}={value}" for key, value in params.items())])


def _run(
    args: list[str],
    *,
    timeout: float = 12,
    input_bytes: bytes | None = None,
    cwd: Path | None = None,
) -> subprocess.CompletedProcess[bytes]:
    try:
        return subprocess.run(args, input=input_bytes, capture_output=True, timeout=timeout, check=False, cwd=cwd)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise DeployError(f"command failed to run: {args[0]}: {error}") from error


def _json_bytes(value: Any) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")


def _seal(value: dict[str, Any], field: str) -> dict[str, Any]:
    result = dict(value)
    result.pop(field, None)
    result[field] = hashlib.sha256(_json_bytes(result)).hexdigest()
    return result


def _is_sealed(value: object, field: str) -> bool:
    if not isinstance(value, dict):
        return False
    supplied = value.get(field)
    return isinstance(supplied, str) and SHA256_RE.fullmatch(supplied) is not None and _seal(value, field)[field] == supplied


def _parse_artifacts(values: list[str]) -> dict[str, str]:
    result: dict[str, str] = {}
    for value in values:
        path, separator, digest = value.partition("=")
        if not separator or path not in ARTIFACT_PATHS or SHA256_RE.fullmatch(digest) is None or path in result:
            raise DeployError("invalid, duplicate, or unapproved fan artifact entry")
        result[path] = digest
    if tuple(result) != ARTIFACT_PATHS:
        raise DeployError("fan artifact list differs from the reviewed exact artifact closure")
    return result


def release_identity(commit: str, hashes: dict[str, str]) -> str:
    if not COMMIT_RE.fullmatch(commit) or tuple(hashes) != ARTIFACT_PATHS:
        raise DeployError("invalid source commit or fan release artifact closure")
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    for path in ARTIFACT_PATHS:
        if not SHA256_RE.fullmatch(hashes[path]):
            raise DeployError("invalid fan artifact hash")
        digest.update(f"{path}={hashes[path]}\n".encode())
    return digest.hexdigest()


def _git_blob(commit: str, path: str) -> bytes:
    result = _run(["git", "show", f"{commit}:{path}"], timeout=10)
    if result.returncode:
        raise DeployError(f"cannot read committed release artifact: {path}")
    return result.stdout


def _assert_source(commit: str, hashes: dict[str, str], *, require_head: bool) -> None:
    if require_head:
        head = _run(["git", "rev-parse", "HEAD"])
        if head.returncode or head.stdout.decode().strip() != commit:
            raise DeployError("fan deployment source must be the checked-out commit")
    for path in ARTIFACT_PATHS:
        if hashlib.sha256(_git_blob(commit, path)).hexdigest() != hashes[path]:
            raise DeployError(f"committed fan artifact hash mismatch: {path}")


def _make_archive(commit: str, path: Path) -> None:
    result = _run(["git", "archive", "--format=tar", "-o", str(path), commit, *ARTIFACT_PATHS], timeout=30)
    if result.returncode or not path.is_file() or path.stat().st_size > MAX_ARCHIVE_BYTES:
        raise DeployError("could not create the bounded commit-pinned fan bundle")


def _remote_command(
    mode: str,
    release_id: str,
    commit: str,
    hashes: dict[str, str],
    *,
    archive: str = "-",
    backup: str = "-",
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify", "rollback"}:
        raise DeployError("unsupported remote fan release operation")
    script = Path(__file__).read_bytes()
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
        release_id,
        commit or "-",
        archive,
        backup,
        *((f"{path}={hashes[path]}" for path in ARTIFACT_PATHS) if hashes else ()),
    ]
    completed = _run(command, timeout=150, input_bytes=script)
    try:
        payload = json.loads(completed.stdout.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        detail = completed.stderr.decode("utf-8", "replace").strip()
        raise DeployError(f"Lyra returned malformed fan-release JSON: {detail}") from error
    if not isinstance(payload, dict):
        raise DeployError("Lyra fan-release response is not a JSON object")
    allowed_codes = {0, 1} if mode in {"preflight", "verify"} else {0}
    if completed.returncode not in allowed_codes:
        raise DeployError(str(payload.get("error") or completed.stderr.decode("utf-8", "replace").strip()))
    return payload


def _local_call(mode: str, release_id: str, commit: str, hashes: dict[str, str], backup: str = "-") -> dict[str, Any]:
    if mode == "rollback":
        if not backup.startswith(str(BACKUP_ROOT) + "/"):
            raise DeployError("rollback requires the exact recorded fan backup directory")
        return _remote_command(mode, release_id, "-", {}, backup=backup)
    _assert_source(commit, hashes, require_head=mode in {"preflight", "apply"})
    if release_identity(commit, hashes) != release_id:
        raise DeployError("fan release identity does not match the commit and artifacts")
    if mode == "verify":
        return _remote_command(mode, release_id, commit, hashes)
    with tempfile.TemporaryDirectory(prefix="gimbal-fan-release-") as temporary:
        archive_path = Path(temporary) / "fan.tar"
        _make_archive(commit, archive_path)
        remote_archive = f"/tmp/gimbal-fan-control-{release_id[:12]}-{os.getpid()}.tar"
        copy = _run(
            ["scp", "-q", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", str(archive_path), f"{TARGET}:{remote_archive}"],
            timeout=60,
        )
        if copy.returncode:
            raise DeployError("could not transfer the pinned fan artifact bundle to Lyra")
        try:
            return _remote_command(mode, release_id, commit, hashes, archive=remote_archive)
        finally:
            _run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", TARGET, "rm", "-f", "--", remote_archive])


def _parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--remote", action="store_true")
    parser.add_argument("mode", choices=("preflight", "apply", "verify", "rollback"))
    parser.add_argument("release_id")
    parser.add_argument("commit")
    parser.add_argument("archive")
    parser.add_argument("backup")
    parser.add_argument("artifacts", nargs="*")
    return parser.parse_args(argv)


def _output(value: dict[str, Any]) -> None:
    print(json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False))


def main(argv: list[str] | None = None) -> int:
    try:
        args = _parse_args(sys.argv[1:] if argv is None else argv)
        if args.remote:
            payload = _remote_main(args)
        else:
            hashes = _parse_artifacts(args.artifacts) if args.mode != "rollback" else {}
            payload = _local_call(args.mode, args.release_id, args.commit, hashes, args.backup)
        _output(payload)
        return 0 if payload.get("passed", payload.get("status") == "success") else 1
    except (DeployError, OSError, ValueError, json.JSONDecodeError, tarfile.TarError) as error:
        _output({"status": "error", "passed": False, "error": str(error)})
        return 1


def _remote_main(args: argparse.Namespace) -> dict[str, Any]:
    if os.geteuid() != 0:
        raise DeployError("remote fan adapter must run as root")
    if args.mode == "rollback":
        return _remote_rollback(args.release_id, args.backup)
    if not COMMIT_RE.fullmatch(args.commit):
        raise DeployError("invalid fan release source commit")
    hashes = _parse_artifacts(args.artifacts)
    if release_identity(args.commit, hashes) != args.release_id:
        raise DeployError("remote fan release identity mismatch")
    if args.mode in {"preflight", "apply"}:
        if args.archive == "-":
            raise DeployError("preflight/apply requires the pinned artifact bundle")
        temporary = Path(tempfile.mkdtemp(prefix="gimbal-fan-bundle-"))
        try:
            _extract_and_verify_archive(Path(args.archive), temporary, hashes)
            if args.mode == "preflight":
                return _remote_preflight(args.release_id, args.commit, hashes, temporary)
            return _remote_apply(args.release_id, args.commit, hashes, temporary)
        finally:
            shutil.rmtree(temporary, ignore_errors=True)
    return _remote_verify(args.release_id, args.commit, hashes)


def _extract_and_verify_archive(archive_path: Path, destination: Path, hashes: dict[str, str]) -> None:
    if not archive_path.is_file() or archive_path.stat().st_size > MAX_ARCHIVE_BYTES:
        raise DeployError("fan bundle is missing or exceeds its size limit")
    with tarfile.open(archive_path, "r:") as archive:
        seen: set[str] = set()
        for member in archive.getmembers():
            pure = PurePosixPath(member.name)
            if pure.is_absolute() or any(part in {"", ".", ".."} for part in pure.parts):
                raise DeployError("fan bundle contains an unsafe path")
            if member.isdir():
                continue
            if not member.isfile() or member.name not in hashes or member.name in seen:
                raise DeployError("fan bundle contains an unapproved, duplicate, or non-regular artifact")
            if member.size > 4 * 1024 * 1024:
                raise DeployError("fan artifact exceeds the per-file size limit")
            source = archive.extractfile(member)
            if source is None:
                raise DeployError("fan bundle contains an unreadable artifact")
            target = destination.joinpath(*pure.parts)
            target.parent.mkdir(parents=True, exist_ok=True)
            content = source.read(member.size + 1)
            if len(content) != member.size or hashlib.sha256(content).hexdigest() != hashes[member.name]:
                raise DeployError(f"fan artifact hash differs from its release manifest: {member.name}")
            target.write_bytes(content)
            target.chmod(0o755 if member.name.endswith(".sh") else 0o644)
            seen.add(member.name)
    if seen != set(hashes):
        raise DeployError("fan bundle does not contain the exact reviewed artifact closure")


def _command_ok(args: list[str], *, timeout: float = 8) -> tuple[bool, str]:
    result = _run(args, timeout=timeout)
    return result.returncode == 0, result.stdout.decode("utf-8", "replace").strip()


def _unit_state(unit: str) -> dict[str, Any]:
    active_ok, active = _command_ok(["systemctl", "is-active", unit])
    enabled_ok, enabled = _command_ok(["systemctl", "is-enabled", unit])
    pid_ok, pid = _command_ok(["systemctl", "show", "--property=MainPID", "--value", unit])
    if not pid_ok:
        pid = "0"
    return {
        "active": active if active_ok else "inactive" if active in {"", "inactive", "failed", "unknown"} else active,
        "enabled": enabled if enabled_ok else "disabled" if enabled in {"", "disabled", "not-found", "static"} else enabled,
        "pid": int(pid) if pid.isdigit() else None,
    }


def _http_json(url: str, *, timeout: float = 2.0, allow_http_error: bool = False) -> tuple[int, dict[str, Any] | None]:
    try:
        with urlopen(url, timeout=timeout) as response:
            payload = json.loads(response.read(1024 * 1024).decode("utf-8"))
            return response.status, payload if isinstance(payload, dict) else None
    except HTTPError as error:
        if allow_http_error:
            return error.code, None
        return error.code, None
    except (URLError, TimeoutError, OSError, UnicodeDecodeError, json.JSONDecodeError):
        return 0, None


def _api_status(url: str = f"{FAN_API_URL}/api/fan/status") -> dict[str, Any] | None:
    code, payload = _http_json(url)
    if code != 200 or not isinstance(payload, dict) or payload.get("status") != "ok":
        return None
    fan = payload.get("fan")
    return fan if isinstance(fan, dict) else None


def _motor_status() -> dict[str, Any] | None:
    code, payload = _http_json(MOTOR_API_URL)
    if code != 200 or not isinstance(payload, dict) or payload.get("status") != "ok":
        return None
    gimbal = payload.get("gimbal")
    return gimbal if isinstance(gimbal, dict) else None


def _motor_can_owner_is_safe(motor: dict[str, Any] | None) -> bool:
    """Accept a ready CAN owner or a positively confirmed motor-power-off state."""

    if motor is None or not isinstance(motor.get("can_transport"), dict):
        return False
    transport = motor["can_transport"]
    if transport.get("state") == "ready":
        return True
    if transport.get("state") != "not_required":
        return False
    motor_power = motor.get("motor_power")
    readiness = motor.get("readiness")
    safety = motor.get("safety")
    if not isinstance(motor_power, dict) or motor_power.get("enabled") is not False:
        return False
    if not isinstance(readiness, dict) or readiness.get("state") != "off":
        return False
    if readiness.get("reason") != "motor_power_gpio17_is_off":
        return False
    power_evidence = readiness.get("power_evidence")
    if (
        not isinstance(power_evidence, dict)
        or power_evidence.get("state") != "off"
        or power_evidence.get("gpio17_high") is not False
    ):
        return False
    if not isinstance(safety, dict) or safety.get("watchdog") != "armed":
        return False
    axes = safety.get("axes")
    return (
        isinstance(axes, dict)
        and set(axes) == {"1", "2"}
        and all(isinstance(axis, dict) and axis.get("active") is False for axis in axes.values())
    )


def _cpu_settings(fan: dict[str, Any] | None) -> dict[str, Any] | None:
    if not isinstance(fan, dict):
        return None
    settings = fan.get("settings")
    if not isinstance(settings, dict):
        return None
    required = {"start_temperature_c", "target_temperature_c", "minimum_duty_percent", "hysteresis_c"}
    # failsafe_duty_percent arrived after the curve; it is a separate preference, not part of the curve
    # a release must preserve, so releases with and without it compare equal.
    if not required <= set(settings) <= required | {"failsafe_duty_percent"}:
        return None
    try:
        start = float(settings["start_temperature_c"])
        target = float(settings["target_temperature_c"])
        hysteresis = float(settings["hysteresis_c"])
        minimum = settings["minimum_duty_percent"]
    except (TypeError, ValueError, OverflowError):
        return None
    if (
        not 30 <= start <= 65
        or not 35 <= target <= 75
        or target < start + 2
        or isinstance(minimum, bool)
        or not isinstance(minimum, int)
        or not 20 <= minimum <= 90
        or not 0.5 <= hysteresis <= 5
    ):
        return None
    return {
        "start_temperature_c": start,
        "target_temperature_c": target,
        "minimum_duty_percent": minimum,
        "hysteresis_c": hysteresis,
    }


def _gpio17_state(motor: dict[str, Any] | None) -> dict[str, Any] | None:
    power = motor.get("motor_power") if isinstance(motor, dict) else None
    if not isinstance(power, dict) or power.get("pin") != 17 or not isinstance(power.get("physical_level"), int):
        return None
    raw = power.get("raw")
    if not isinstance(raw, str) or "GPIO17" not in raw:
        return None
    return {"physical_level": power["physical_level"], "enabled": power.get("enabled"), "raw": raw}


def _fan_port_owned_by_fan_service(output: str, allowed_pids: set[int]) -> bool:
    listeners: list[int | None] = []
    for line in output.splitlines():
        fields = line.split()
        if len(fields) < 4 or fields[0] != "LISTEN":
            continue
        if fields[3].rsplit(":", 1)[-1] != str(API_PORT):
            continue
        users = " ".join(fields[4:])
        match = re.search(r"pid=(\d+)", users)
        listeners.append(int(match.group(1)) if match else None)
    return not listeners or (
        len(listeners) == 1
        and listeners[0] in allowed_pids
    )


def _gpio_pwm_chips(gpio: int | None) -> list[dict[str, Any]]:
    result = []
    for chip in sorted(Path("/sys/class/pwm").glob("pwmchip*")):
        try:
            driver = (chip / "device" / "driver").resolve().name
        except OSError:
            continue
        if driver != "pwm-gpio":
            continue
        node = (chip / "device" / "of_node").resolve()
        try:
            specifier = (node / "gpios").read_bytes()
        except OSError:
            continue
        if len(specifier) != 12:
            continue
        _, offset, flags = struct.unpack(">III", specifier)
        if gpio is None or offset == gpio:
            result.append({"chip": str(chip), "gpio": offset, "flags": flags})
    return result


def _boot_paths() -> tuple[Path, Path]:
    config = next((path for path in BOOT_CONFIG_CANDIDATES if path.is_file()), None)
    if config is None:
        raise DeployError("Raspberry Pi boot config.txt was not found")
    overlays = config.parent / "overlays"
    return config, overlays


def _validate_config(config: Path, overlays: Path) -> None:
    if config.is_symlink() or not config.is_file() or not os.access(config, os.R_OK | os.W_OK):
        raise DeployError("boot config.txt is not a regular, writable file")
    if overlays.is_symlink() or not overlays.is_dir() or not os.access(overlays, os.R_OK | os.W_OK | os.X_OK):
        raise DeployError("boot overlays directory is not a regular writable directory")
    if not _existing_path_has_expected_type(overlays / f"{OVERLAY_NAME}.dtbo", "file"):
        raise DeployError("fan PWM overlay destination is not absent or a regular file")
    content = config.read_text(encoding="utf-8")
    if content.count(CONFIG_BEGIN) != content.count(CONFIG_END) or content.count(CONFIG_BEGIN) > 1:
        raise DeployError("fan-control boot-config markers are malformed or duplicated")
    managed_begin = content.find(CONFIG_BEGIN)
    managed_end = content.find(CONFIG_END)
    unmanaged = content if managed_begin < 0 else content[:managed_begin] + content[managed_end + len(CONFIG_END):]
    for raw in unmanaged.splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line.lower().startswith("dtoverlay="):
            continue
        value = line.split("=", 1)[1].strip()
        if value.split(",", 1)[0].strip() in HARDWARE_PWM_OVERLAY_NAMES:
            raise DeployError(
                "a pwm overlay outside the fan-control block would conflict with the fan hardware PWM"
            )
        if value.startswith("w1-gpio"):
            params = {item.partition("=")[0]: item.partition("=")[2] for item in value.split(",")[1:] if "=" in item}
            if params.get("gpiopin", "4") != str(_pins().nidec_probes):
                raise DeployError(
                    f"an existing w1-gpio overlay does not use the DS18B20 bus GPIO{_pins().nidec_probes} line"
                )


def _validate_hardware_pwm_overlay(overlays: Path) -> None:
    wanted = _hardware_pwm_overlay()
    if wanted is not None and not (overlays / f"{wanted[0]}.dtbo").is_file():
        raise DeployError(f"the stock {wanted[0]} overlay is not installed in {overlays}")


def _candidate_archive_check(directory: Path) -> bool:
    unit = directory / UNIT_RELATIVE_PATH
    overlay = directory / OVERLAY_RELATIVE_PATH
    if not unit.is_file() or not overlay.is_file():
        return False
    with tempfile.NamedTemporaryFile("wb", suffix=".service", delete=False) as temporary:
        temporary.write(unit.read_bytes())
        temp_path = Path(temporary.name)
    try:
        unit_ok, _ = _command_ok(["systemd-analyze", "verify", str(temp_path)], timeout=10)
        with tempfile.NamedTemporaryFile(prefix="gimbal-fan-overlay-check-", suffix=".dtbo", delete=False) as compiled:
            compiled_path = Path(compiled.name)
        try:
            overlay_ok, _ = _command_ok(
                ["dtc", "-q", "-@", "-I", "dts", "-O", "dtb", "-o", str(compiled_path), str(overlay)],
                timeout=15,
            )
            return unit_ok and overlay_ok and compiled_path.is_file() and compiled_path.stat().st_size > 0
        finally:
            compiled_path.unlink(missing_ok=True)
    finally:
        temp_path.unlink(missing_ok=True)


def _existing_path_has_expected_type(path: Path, expected: str) -> bool:
    """Reject symlinked managed paths and unexpected objects before root writes."""
    if path.is_symlink():
        return False
    if not path.exists():
        return True
    if expected == "directory":
        return path.is_dir()
    if expected == "file":
        return path.is_file()
    raise ValueError(f"unsupported managed path type: {expected}")


def _service_paths_safe() -> bool:
    directory_paths = (
        RELEASE_ROOT.parent,
        RELEASE_ROOT,
        RELEASE_ROOT / "releases",
        UNIT_PATH.parent,
        STATE_ROOT.parent,
        STATE_ROOT,
        BACKUP_ROOT.parent,
        BACKUP_ROOT,
        LOCK_PATH.parent,
    )
    if not all(_existing_path_has_expected_type(path, "directory") for path in directory_paths):
        return False
    if not _existing_path_has_expected_type(UNIT_PATH, "file"):
        return False
    if not _existing_path_has_expected_type(LOCK_PATH, "file"):
        return False
    if not all(
        _existing_path_has_expected_type(path, "file")
        for path in (
            STATE_ROOT / "release.env",
            STATE_ROOT / "settings.json",
            STATE_ROOT / "nidec-settings.json",
        )
    ):
        return False
    current = RELEASE_ROOT / "current"
    if current.is_symlink():
        releases = (RELEASE_ROOT / "releases").resolve()
        try:
            resolved = current.resolve(strict=True)
        except OSError:
            return False
        if resolved.parent != releases or not SHA256_RE.fullmatch(resolved.name):
            return False
        if not resolved.is_dir():
            return False
    elif current.exists():
        return False
    return True


def _preflight_state(
    release_id: str,
    commit: str,
    hashes: dict[str, str],
    candidate: Path,
    *,
    check_lock: bool = True,
) -> dict[str, Any]:
    checks: dict[str, bool] = {}
    evidence: dict[str, Any] = {}
    _set_pins(candidate)
    model_path = Path("/proc/device-tree/model")
    try:
        model = model_path.read_bytes().rstrip(b"\0").decode("ascii", "replace")
    except OSError:
        model = ""
    checks["host_is_lyra"] = socket.gethostname().split(".", 1)[0] == HOST_NAME
    checks["target_is_raspberry_pi_4"] = "Raspberry Pi 4" in model
    checks["privileged_tools_available"] = all(shutil.which(name) for name in ("dtc", "dtoverlay", "pinctrl", "systemctl", "curl"))
    try:
        config, overlays = _boot_paths()
        _validate_config(config, overlays)
        _validate_hardware_pwm_overlay(overlays)
        checks["boot_config_is_regular_and_safe"] = True
        checks["boot_overlay_directory_is_safe"] = True
        evidence["boot_config"] = str(config)
        evidence["overlay_directory"] = str(overlays)
    except (DeployError, OSError) as error:
        checks["boot_config_is_regular_and_safe"] = False
        checks["boot_overlay_directory_is_safe"] = False
        evidence["boot_config_error"] = str(error)
        config, overlays = None, None
    checks["candidate_archive_and_unit_validate"] = _candidate_archive_check(candidate)
    old_fan = _api_status()
    old_settings = _cpu_settings(old_fan)
    checks["fan_api_is_healthy_and_cpu_settings_are_readable"] = old_fan is not None and old_settings is not None
    checks["cpu_fan_settings_are_valid_for_migration"] = old_settings is not None
    motor = _motor_status()
    checks["motor_api_is_healthy_and_can_owner_is_ready"] = _motor_can_owner_is_safe(motor)
    motor_unit = _unit_state("pan-tilt-gimbal-api.service")
    checks["motor_api_pid_is_readable"] = motor_unit["active"] == "active" and isinstance(motor_unit["pid"], int) and motor_unit["pid"] > 0
    gpio17 = _gpio17_state(motor)
    checks["gpio17_state_is_readable"] = gpio17 is not None
    if gpio17 is not None:
        evidence["gpio17_before"] = gpio17
    checks["fan_service_paths_are_absent_or_managed"] = _service_paths_safe()
    pwm_chips = _gpio_pwm_chips(_pins().nidec_pwm)
    checks["fan_pwm_pin_is_absent_or_open_drain"] = not pwm_chips or (
        len(pwm_chips) == 1 and pwm_chips[0]["flags"] == OPEN_DRAIN_FLAGS
    )
    evidence["pwm_pin_chips"] = pwm_chips
    evidence["configured_pins"] = _pins().as_dict()
    evidence["pending_reboot_reasons"] = _pending_reboot_reasons()
    listener = _run(["ss", "-ltnpH"], timeout=5)
    old_service = _unit_state("p900-fan-api.service")
    shared_service = _unit_state("pan-tilt-gimbal-fan-api.service")
    allowed_pids = {
        pid
        for service in (old_service, shared_service)
        if service.get("active") == "active"
        for pid in (service.get("pid"),)
        if isinstance(pid, int) and not isinstance(pid, bool) and pid > 0
    }
    listener_owned = listener.returncode == 0 and _fan_port_owned_by_fan_service(
        listener.stdout.decode("utf-8", "replace"), allowed_pids
    )
    checks["service_port_is_available_or_owned_by_fan_api"] = listener.returncode == 0 and listener_owned
    preserved = {unit: _unit_state(unit) for unit in PRESERVED_UNITS}
    checks["preserved_service_states_are_readable"] = all(
        item["active"] in {"active", "inactive", "failed"} and item["enabled"] in {"enabled", "disabled", "static", "not-found", "enabled-runtime", "masked"}
        for item in preserved.values()
    )
    evidence["preserved_services_before"] = preserved
    if check_lock:
        lock_fd = -1
        try:
            LOCK_PATH.parent.mkdir(parents=True, exist_ok=True)
            lock_fd = os.open(LOCK_PATH, os.O_CREAT | os.O_RDWR, 0o600)
            fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            checks["release_lock_is_available"] = True
        except (BlockingIOError, OSError):
            checks["release_lock_is_available"] = False
        finally:
            if lock_fd >= 0:
                os.close(lock_fd)
    else:
        checks["release_lock_is_available"] = True
    evidence["source_commit"] = commit
    evidence["release_id"] = release_id
    evidence["cpu_fan_settings"] = old_settings
    evidence["old_fan_status"] = old_fan
    evidence["fan_service_before"] = shared_service
    evidence["legacy_fan_service_before"] = old_service
    return {
        "status": "preflight",
        "passed": set(checks) == PREFLIGHT_CHECKS and all(checks.values()),
        "release_id": release_id,
        "checks": checks,
        "evidence": evidence,
    }


def _remote_preflight(release_id: str, commit: str, hashes: dict[str, str], candidate: Path) -> dict[str, Any]:
    result = _preflight_state(release_id, commit, hashes, candidate)
    return result


def _read_overlay_flags() -> list[dict[str, Any]]:
    return _gpio_pwm_chips(None)


def _active_pwm_pin() -> int | None:
    """GPIO of the live open-drain Nidec software-PWM chip, whatever pin it was booted on."""

    chips = [item for item in _gpio_pwm_chips(None) if item.get("flags") == OPEN_DRAIN_FLAGS]
    return chips[0]["gpio"] if len(chips) == 1 else None


def _active_w1_pin() -> int | None:
    """GPIO of the live 1-Wire master; the kernel names its node ``onewire@<hex gpio>``."""

    for node in sorted(Path("/proc/device-tree").glob("onewire@*")):
        try:
            return int(node.name.partition("@")[2], 16)
        except ValueError:
            continue
    return None


def _pending_reboot_reasons() -> list[str]:
    """Boot-applied overlays cannot move at runtime; a changed pin map needs a reboot."""

    reasons = []
    active_pwm = _active_pwm_pin()
    if active_pwm is not None and active_pwm != _pins().nidec_pwm:
        reasons.append(f"Nidec PWM overlay is live on GPIO{active_pwm}; configured GPIO{_pins().nidec_pwm}")
    active_w1 = _active_w1_pin()
    if active_w1 is not None and active_w1 != _pins().nidec_probes:
        reasons.append(f"1-Wire overlay is live on GPIO{active_w1}; configured GPIO{_pins().nidec_probes}")
    return reasons


def _find_pwm_chip(gpio: int) -> Path | None:
    chips = _gpio_pwm_chips(gpio)
    return Path(chips[0]["chip"]) if len(chips) == 1 else None


def _pwm_readback(gpio: int | None = None) -> dict[str, Any]:
    gpio = _pins().nidec_pwm if gpio is None else gpio
    chip = _find_pwm_chip(gpio)
    if chip is None:
        return {"available": False}
    pwm = chip / "pwm0"
    try:
        period = int((pwm / "period").read_text(encoding="ascii").strip())
        duty = int((pwm / "duty_cycle").read_text(encoding="ascii").strip())
        enabled = int((pwm / "enable").read_text(encoding="ascii").strip())
        flags = next(item["flags"] for item in _read_overlay_flags() if item["gpio"] == gpio)
    except (OSError, ValueError, StopIteration):
        return {"available": False}
    return {"available": True, "chip": str(chip), "period_ns": period, "duty_ns": duty, "enabled": enabled, "gpio_flags": flags}


def _api_release() -> dict[str, Any] | None:
    code, payload = _http_json(f"{FAN_API_URL}/api/fan/release")
    return payload if code == 200 else None


def _nidec_status() -> dict[str, Any] | None:
    code, payload = _http_json(f"{FAN_API_URL}/api/nidec-fan/status")
    if code != 200 or not isinstance(payload, dict) or payload.get("status") != "ok":
        return None
    fan = payload.get("fan")
    return fan if isinstance(fan, dict) else None


def _nidec_auto_control_is_safe(status: dict[str, Any] | None) -> bool:
    if not isinstance(status, dict) or status.get("mode") != "auto":
        return False
    sensors = status.get("temperature_sensors")
    if not isinstance(sensors, dict):
        return False
    readings = sensors.get("readings")
    any_sensor_ready = isinstance(readings, list) and any(
        isinstance(item, dict) and item.get("available") is True for item in readings
    )
    requested = status.get("requested_duty_percent")
    duty = status.get("duty_percent")
    if (
        isinstance(requested, bool)
        or not isinstance(requested, int)
        or not 0 <= requested <= 100
        or isinstance(duty, bool)
        or not isinstance(duty, (int, float))
        or not 0 <= duty <= 100
    ):
        return False
    if status.get("failsafe") is True:
        settings = status.get("settings")
        failsafe_duty = settings.get("failsafe_duty_percent") if isinstance(settings, dict) else None
        if isinstance(failsafe_duty, bool) or not isinstance(failsafe_duty, int):
            failsafe_duty = 100
        return not any_sensor_ready and requested == failsafe_duty and duty == failsafe_duty
    return (
        status.get("failsafe") is False
        and any_sensor_ready
        and status.get("temperature_available") is True
        and status.get("automatic_profile_configured") is True
    )


def _nidec_pending_reboot_failsafe_is_safe(status: dict[str, Any] | None) -> bool:
    """With the PWM overlay awaiting its reboot, safe means: no PWM output, Q3 conducting."""

    if not isinstance(status, dict):
        return False
    gate = status.get("power_gate")
    return (
        status.get("output_configured") is False
        and isinstance(gate, dict)
        and gate.get("gpio") == _pins().nidec_power_gate
        and gate.get("enabled") is True
    )


def _q3_tracks_required_output(status: dict[str, Any] | None) -> bool:
    if not isinstance(status, dict):
        return False
    gate = status.get("power_gate")
    duty = status.get("duty_percent")
    return (
        isinstance(gate, dict)
        and gate.get("gpio") == _pins().nidec_power_gate
        and isinstance(duty, (int, float))
        and not isinstance(duty, bool)
        and 0 <= duty <= 100
        and gate.get("enabled") is (duty > 0)
    )


def _current_release_state(release_id: str) -> dict[str, Any] | None:
    path = STATE_ROOT / "release-history" / f"{release_id}.json"
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    return value if _is_sealed(value, "record_sha256") else None


def _config_contains_overlay(config: Path, name: str, param: tuple[str, int] | None = None) -> bool:
    try:
        for raw in config.read_text(encoding="utf-8").splitlines():
            line = raw.split("#", 1)[0].strip()
            if not line.lower().startswith("dtoverlay="):
                continue
            fields = line.split("=", 1)[1].split(",")
            if fields[0].strip() != name:
                continue
            if param is None:
                return True
            params = {item.partition("=")[0].strip(): item.partition("=")[2].strip() for item in fields[1:]}
            if params.get(param[0]) == str(param[1]):
                return True
    except OSError:
        return False
    return False


def _config_contains_overlay_params(config: Path, name: str, params: dict[str, int]) -> bool:
    try:
        for raw in config.read_text(encoding="utf-8").splitlines():
            line = raw.split("#", 1)[0].strip()
            if not line.lower().startswith("dtoverlay="):
                continue
            fields = line.split("=", 1)[1].split(",")
            if fields[0].strip() != name:
                continue
            found = {item.partition("=")[0].strip(): item.partition("=")[2].strip() for item in fields[1:]}
            if all(found.get(key) == str(value) for key, value in params.items()):
                return True
    except OSError:
        return False
    return False


def _systemd_preset_service() -> tuple[bool, str]:
    result = _run(["systemctl", "preset", "--dry-run", "pan-tilt-gimbal-fan-api.service"], timeout=5)
    return result.returncode == 0, result.stdout.decode("utf-8", "replace").strip()


def _ensure_safe_parent(path: Path) -> None:
    parent = path.parent
    if parent.exists() and (parent.is_symlink() or not parent.is_dir()):
        raise DeployError(f"release parent is not a real directory: {parent}")
    parent.mkdir(parents=True, exist_ok=True)
    if parent.is_symlink():
        raise DeployError(f"release parent unexpectedly became a symlink: {parent}")


def _copy_snapshot(path: Path, destination: Path) -> dict[str, Any]:
    if path.is_symlink():
        return {"kind": "symlink", "target": os.readlink(path)}
    if not path.exists():
        return {"kind": "absent"}
    info = path.lstat()
    if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
        raise DeployError(f"refusing to snapshot a non-regular or multiply-linked path: {path}")
    shutil.copy2(path, destination)
    return {"kind": "file", "sha256": hashlib.sha256(path.read_bytes()).hexdigest(), "mode": stat.S_IMODE(info.st_mode)}


def _fsync_file(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0))
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def _fsync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
    try:
        os.fsync(descriptor)
    except OSError as error:
        if error.errno != errno.EINVAL:  # a filesystem without directory fsync has nothing to flush
            raise
    finally:
        os.close(descriptor)


def _durable_replace(source: Path, destination: Path) -> None:
    """Flush the new file, rename it into place, then flush the directory entry.

    Boot files live on vfat and releases on ext4; without these flushes a prompt
    reboot can leave the renamed file empty (as happened to /boot/firmware/config.txt).
    """
    _fsync_file(source)
    os.replace(source, destination)
    _fsync_directory(destination.parent)


def _durable_write_bytes(path: Path, content: bytes) -> None:
    with open(path, "wb") as handle:
        handle.write(content)
        handle.flush()
        os.fsync(handle.fileno())


def _fsync_tree(root: Path) -> None:
    for directory, _names, files in os.walk(root):
        for name in files:
            candidate = Path(directory) / name
            if not candidate.is_symlink():
                _fsync_file(candidate)
        _fsync_directory(Path(directory))


def _restore_snapshot(path: Path, backup_file: Path, state: dict[str, Any]) -> None:
    kind = state.get("kind")
    if kind == "absent":
        path.unlink(missing_ok=True)
    elif kind == "symlink":
        temporary = path.with_name(path.name + ".rollback")
        temporary.unlink(missing_ok=True)
        os.symlink(str(state["target"]), temporary)
        os.replace(temporary, path)
        _fsync_directory(path.parent)
    elif kind == "file":
        if not backup_file.is_file() or hashlib.sha256(backup_file.read_bytes()).hexdigest() != state.get("sha256"):
            raise DeployError(f"rollback snapshot failed its content hash check: {path}")
        _ensure_safe_parent(path)
        temporary = path.with_name(path.name + ".rollback")
        shutil.copy2(backup_file, temporary)
        temporary.chmod(int(state.get("mode", 0o600)))
        _durable_replace(temporary, path)
    else:
        raise DeployError(f"rollback snapshot has an unsupported state for {path}")


def _append_boot_config(config: Path, *, w1_already_configured: bool) -> None:
    original = config.read_text(encoding="utf-8")
    begin = original.find(CONFIG_BEGIN)
    end = original.find(CONFIG_END)
    pins = _pins()
    # A floating PWM wire reads as 100 % to the fan's own pull-up, so the firmware drives it low from
    # power-on; the open-drain driver and the service take over once they start.
    managed = [CONFIG_BEGIN, "[all]", f"gpio={pins.nidec_pwm}=op,dl", f"dtoverlay={OVERLAY_NAME},gpio={pins.nidec_pwm}"]
    hardware = _hardware_pwm_overlay()
    if hardware is not None:
        managed.append(_overlay_line(*hardware))
    existing_block = original[begin : end + len(CONFIG_END)] if begin >= 0 else ""
    existing_w1_in_block = any(
        raw.split("#", 1)[0].strip().lower().startswith("dtoverlay=")
        and raw.split("#", 1)[0].split("=", 1)[1].split(",", 1)[0].strip() == W1_OVERLAY_NAME
        for raw in existing_block.splitlines()
    )
    if existing_w1_in_block or not w1_already_configured:
        managed.append(f"dtoverlay={W1_OVERLAY_NAME},gpiopin={pins.nidec_probes}")
    managed.append(CONFIG_END)
    block = "\n".join(managed) + "\n"
    if begin >= 0:
        end += len(CONFIG_END)
        updated = original[:begin] + block.rstrip("\n") + original[end:]
    else:
        updated = original.rstrip() + "\n\n" + block
    if updated == original:
        return
    temporary = config.with_name(config.name + ".gimbal-new")
    _durable_write_bytes(temporary, updated.encode("utf-8"))
    temporary.chmod(stat.S_IMODE(config.stat().st_mode))
    _durable_replace(temporary, config)


def _compile_overlay(source: Path, destination: Path) -> bool:
    """Install the boot-time overlay file; a boot-applied overlay only changes at the next reboot."""

    with tempfile.NamedTemporaryFile(prefix="gimbal-nidec-overlay-", suffix=".dtbo", delete=False) as temporary:
        output = Path(temporary.name)
    try:
        result = _run(["dtc", "-q", "-@", "-I", "dts", "-O", "dtb", "-o", str(output), str(source)], timeout=15)
        if result.returncode or not output.is_file() or output.stat().st_size == 0:
            raise DeployError("dtc could not compile the Nidec open-drain PWM overlay")
        compiled = output.read_bytes()
        if destination.is_file() and destination.read_bytes() == compiled:
            return False
        _ensure_safe_parent(destination)
        staged = destination.with_name(destination.name + ".gimbal-new")
        _durable_write_bytes(staged, compiled)
        staged.chmod(0o644)
        _durable_replace(staged, destination)
        return True
    finally:
        output.unlink(missing_ok=True)


def _load_dtoverlay(name: str, overlays: Path, *, load: bool) -> None:
    command = ["dtoverlay", "-d", str(overlays)]
    if not load:
        command.extend(["-r", name])
    else:
        command.append(name)
        if name == W1_OVERLAY_NAME:
            command.append(f"gpiopin={_pins().nidec_probes}")
        elif name == OVERLAY_NAME:
            command.append(f"gpio={_pins().nidec_pwm}")
        elif name in HARDWARE_PWM_OVERLAY_NAMES:
            wanted = _hardware_pwm_overlay()
            command.extend(f"{key}={value}" for key, value in (wanted[1] if wanted else {}).items())
    result = _run(command, timeout=12)
    if result.returncode:
        message = result.stderr.decode("utf-8", "replace").strip() or result.stdout.decode("utf-8", "replace").strip()
        raise DeployError(f"dtoverlay {'load' if load else 'remove'} failed for {name}: {message}")


def _overlay_loaded(name: str) -> bool:
    result = _run(["dtoverlay", "-l"], timeout=5)
    if result.returncode:
        raise DeployError("cannot read the currently loaded runtime overlays")
    return any(re.search(rf"(?:^|[\s_]){re.escape(name)}(?:$|[\s,])", line) for line in result.stdout.decode("utf-8", "replace").splitlines())


def _nidec_pwm_overlay_active() -> bool:
    """Recognize both runtime dtoverlay entries and boot-applied PWM devices."""

    try:
        if _overlay_loaded(OVERLAY_NAME):
            return True
    except DeployError:
        pass
    return _active_pwm_pin() is not None


def _w1_gpio_overlay_active() -> bool:
    """Recognize a boot-applied w1-gpio overlay through its kernel bus master."""

    try:
        if _overlay_loaded(W1_OVERLAY_NAME):
            return True
    except DeployError:
        pass
    return _w1_bus_master_present()


def _hardware_pwm_chip_present() -> bool:
    for chip in sorted(Path("/sys/class/pwm").glob("pwmchip*")):
        try:
            if (chip / "device" / "driver").resolve().name == HARDWARE_PWM_DRIVER:
                return True
        except OSError:
            continue
    return False


def _hardware_pwm_overlay_active() -> bool:
    """Recognize a boot-applied pwm overlay through the kernel's PWM0 chip."""

    wanted = _hardware_pwm_overlay()
    if wanted is None:
        return True
    try:
        if _overlay_loaded(wanted[0]):
            return True
    except DeployError:
        pass
    return _hardware_pwm_chip_present()


def _w1_bus_master_present() -> bool:
    return any(Path("/sys/bus/w1/devices").glob("w1_bus_master*"))


def _write_release_files(release_dir: Path, commit: str, release_id: str, hashes: dict[str, str]) -> None:
    artifact_map = {str(release_dir / path): hashes[path] for path in ARTIFACT_PATHS}
    record = {
        "schema": RUNTIME_ARTIFACTS_SCHEMA,
        "component": "fan-control",
        "release_id": release_id,
        "source_commit": commit,
        "artifacts": artifact_map,
    }
    record["manifest_sha256"] = hashlib.sha256(_json_bytes(record)).hexdigest()
    manifest_path = release_dir / "runtime-artifacts.json"
    _durable_write_bytes(
        manifest_path, (json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n").encode("utf-8")
    )
    manifest_path.chmod(0o600)
    env_path = STATE_ROOT / "release.env"
    env_path.parent.mkdir(parents=True, exist_ok=True)
    temp = env_path.with_name(env_path.name + ".gimbal-new")
    _durable_write_bytes(
        temp,
        f"GIMBAL_RELEASE_ID={release_id}\nGIMBAL_RELEASE_ARTIFACTS_FILE={RELEASE_ROOT}/current/runtime-artifacts.json\n".encode("ascii"),
    )
    temp.chmod(0o600)
    _durable_replace(temp, env_path)


def _install_release(release_id: str, commit: str, hashes: dict[str, str], candidate: Path) -> Path:
    _ensure_safe_parent(RELEASE_ROOT / "current")
    releases = RELEASE_ROOT / "releases"
    if releases.is_symlink() or (releases.exists() and not releases.is_dir()):
        raise DeployError("fan releases path is not a real directory")
    releases.mkdir(parents=True, exist_ok=True)
    release_dir = releases / release_id
    if release_dir.is_symlink():
        raise DeployError("release destination already exists as a symlink")
    if release_dir.exists():
        if release_dir.is_symlink() or not release_dir.is_dir():
            raise DeployError("release destination already exists and is not a real directory")
        for path, digest in hashes.items():
            installed = release_dir / path
            if (
                installed.is_symlink()
                or not installed.is_file()
                or installed.stat().st_nlink != 1
                or hashlib.sha256(installed.read_bytes()).hexdigest() != digest
            ):
                raise DeployError("existing release directory does not match the sealed artifact hashes")
    else:
        staging = releases / f".{release_id}.staging"
        if staging.exists() or staging.is_symlink():
            raise DeployError("stale fan release staging path exists; manual review is required")
        shutil.copytree(candidate, staging)
        (staging / "runtime-artifacts.json").unlink(missing_ok=True)
        for path in ARTIFACT_PATHS:
            installed = staging / path
            if not installed.is_file() or hashlib.sha256(installed.read_bytes()).hexdigest() != hashes[path]:
                raise DeployError(f"staged artifact failed its hash check: {path}")
        _fsync_tree(staging)
        os.replace(staging, release_dir)
        _fsync_directory(releases)
    _write_release_files(release_dir, commit, release_id, hashes)
    current = RELEASE_ROOT / "current"
    temporary = RELEASE_ROOT / f".current-{release_id[:12]}"
    temporary.unlink(missing_ok=True)
    os.symlink(str(release_dir), temporary)
    os.replace(temporary, current)
    _fsync_directory(RELEASE_ROOT)
    os.sync()
    return release_dir


def _set_profile_from_previous(old_settings: dict[str, Any] | None) -> None:
    if old_settings is None:
        return
    path = STATE_ROOT / "settings.json"
    STATE_ROOT.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".gimbal-migration")
    temporary.write_text(json.dumps(old_settings, sort_keys=True, separators=(",", ":")) + "\n", encoding="utf-8")
    temporary.chmod(0o600)
    os.replace(temporary, path)


def _atomic_service_file(source: Path) -> None:
    temporary = UNIT_PATH.with_name(UNIT_PATH.name + ".gimbal-new")
    shutil.copyfile(source, temporary)
    temporary.chmod(0o644)
    os.replace(temporary, UNIT_PATH)


def _fan_service_activation_command(was_active: bool) -> list[str]:
    if was_active:
        return ["systemctl", "restart", "pan-tilt-gimbal-fan-api.service"]
    return ["systemctl", "enable", "--now", "pan-tilt-gimbal-fan-api.service"]


def _atomic_write_json(path: Path, payload: dict[str, Any], field: str = "record_sha256") -> None:
    _ensure_safe_parent(path)
    record = _seal(payload, field)
    temporary = path.with_name(path.name + ".gimbal-new")
    temporary.write_text(json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n", encoding="utf-8")
    temporary.chmod(0o600)
    os.replace(temporary, path)


def _snapshot(release_id: str, config: Path, overlays: Path) -> tuple[str, dict[str, Any]]:
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    backup_dir = BACKUP_ROOT / f"{timestamp}-{release_id[:12]}"
    if BACKUP_ROOT.is_symlink() or (BACKUP_ROOT.exists() and not BACKUP_ROOT.is_dir()):
        raise DeployError("fan rollback root is not a real directory")
    if STATE_ROOT.is_symlink() or (STATE_ROOT.exists() and not STATE_ROOT.is_dir()):
        raise DeployError("fan state root is not a real directory")
    BACKUP_ROOT.mkdir(parents=True, mode=0o700, exist_ok=True)
    backup_dir.mkdir(parents=True, mode=0o700, exist_ok=False)
    snapshots: dict[str, Any] = {}
    paths = {
        "unit": UNIT_PATH,
        "boot_config": config,
        "release_env": STATE_ROOT / "release.env",
        "board_settings": STATE_ROOT / "settings.json",
        "nidec_settings": STATE_ROOT / "nidec-settings.json",
        "nidec_overlay": overlays / f"{OVERLAY_NAME}.dtbo",
    }
    for key, path in paths.items():
        snapshots[key] = _copy_snapshot(path, backup_dir / key)
    snapshots["current_link"] = _copy_snapshot(RELEASE_ROOT / "current", backup_dir / "current_link")
    snapshots["fan_service_before"] = _unit_state("pan-tilt-gimbal-fan-api.service")
    snapshots["legacy_fan_service_before"] = _unit_state("p900-fan-api.service")
    snapshots["preserved_services_before"] = {unit: _unit_state(unit) for unit in PRESERVED_UNITS}
    motor = _motor_status()
    snapshots["motor_api_pid_before"] = _unit_state("pan-tilt-gimbal-api.service").get("pid")
    snapshots["gpio17_before"] = _gpio17_state(motor)
    old_fan = _api_status()
    snapshots["cpu_settings_before"] = _cpu_settings(old_fan)
    snapshots["nidec_fan_status_before"] = _nidec_status()
    snapshots["nidec_overlay_loaded_before"] = _nidec_pwm_overlay_active()
    snapshots["w1_overlay_loaded_before"] = _w1_gpio_overlay_active()
    snapshots["hardware_pwm_overlay_loaded_before"] = _hardware_pwm_overlay_active()
    record = _seal({"schema": "pan-tilt-gimbal.fan-release-backup.v1", "release_id": release_id, "snapshots": snapshots}, "record_sha256")
    (backup_dir / "snapshot.json").write_text(json.dumps(record, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    (backup_dir / "snapshot.json").chmod(0o600)
    return str(backup_dir), snapshots


def _read_snapshot(backup_dir: str, release_id: str) -> dict[str, Any]:
    directory = Path(backup_dir)
    if (
        BACKUP_ROOT.is_symlink()
        or directory.parent != BACKUP_ROOT
        or directory.is_symlink()
        or not directory.is_dir()
        or not re.fullmatch(rf"\d{{8}}T\d{{6}}Z-{re.escape(release_id[:12])}", directory.name)
    ):
        raise DeployError("fan rollback snapshot path is outside the approved direct-child backup directory")
    path = directory / "snapshot.json"
    if not path.is_file() or path.is_symlink():
        raise DeployError("fan rollback snapshot is missing or not a regular file")
    if path.stat().st_nlink != 1:
        raise DeployError("fan rollback snapshot has an unexpected hard-link count")
    try:
        record = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise DeployError(f"cannot read fan rollback snapshot: {error}") from error
    if (
        not _is_sealed(record, "record_sha256")
        or record.get("schema") != "pan-tilt-gimbal.fan-release-backup.v1"
        or record.get("release_id") != release_id
    ):
        raise DeployError("fan rollback snapshot failed its integrity check")
    snapshots = record.get("snapshots")
    required = SNAPSHOT_KEYS
    if not isinstance(snapshots, dict) or set(snapshots) != required:
        raise DeployError("fan rollback snapshot has no state map")
    return snapshots


def _preserved_service_snapshot() -> dict[str, dict[str, Any]]:
    return {unit: _unit_state(unit) for unit in PRESERVED_UNITS}


def _runtime_checks(release_id: str, commit: str, hashes: dict[str, str], state: dict[str, Any]) -> tuple[dict[str, bool], dict[str, Any]]:
    evidence: dict[str, Any] = {}
    checks: dict[str, bool] = {}
    service = _unit_state("pan-tilt-gimbal-fan-api.service")
    release_dir = RELEASE_ROOT / "releases" / release_id
    _set_pins(release_dir)
    pins = _pins()
    # A pin move on a boot-applied overlay cannot take effect until reboot. Until then the
    # service is in its full-speed failsafe, so only the persisted configuration is checked.
    pending_reboot = bool(_pending_reboot_reasons())
    evidence["pending_reboot_reasons"] = _pending_reboot_reasons()
    evidence["configured_pins"] = pins.as_dict()
    current = RELEASE_ROOT / "current"
    resolved_current = str(current.resolve()) if current.exists() else None
    api_release = _api_release()
    expected_files = {str(release_dir / path): hashes[path] for path in ARTIFACT_PATHS}
    identity = api_release.get("release") if isinstance(api_release, dict) else None
    runtime_files = identity.get("artifacts", {}) if isinstance(identity, dict) else {}
    checks["fan_service_active"] = service["active"] == "active"
    checks["fan_service_enabled"] = service["enabled"] == "enabled"
    checks["active_release_link_matches"] = resolved_current == str(release_dir)
    checks["runtime_release_id_matches"] = (
        isinstance(identity, dict)
        and identity.get("release_id") == release_id
        and identity.get("component") == "fan-control"
    )
    release_identity = identity if isinstance(identity, dict) else {}
    checks["runtime_artifact_hashes_match"] = isinstance(runtime_files, dict) and runtime_files == expected_files and all(
        (release_dir / path).is_file() and hashlib.sha256((release_dir / path).read_bytes()).hexdigest() == digest
        for path, digest in hashes.items()
    )
    board = _api_status()
    old_settings = state.get("cpu_settings_before")
    checks["cpu_fan_api_healthy"] = board is not None and board.get("pin") == pins.cpu_fan and board.get("mode") == "auto"
    checks["cpu_fan_profile_preserved"] = isinstance(board, dict) and _cpu_settings(board) == old_settings
    nidec = _nidec_status()
    checks["nidec_fan_api_healthy"] = nidec is not None and nidec.get("pin") == pins.nidec_pwm
    active_pwm = _active_pwm_pin()
    pwm = _pwm_readback(active_pwm if pending_reboot else pins.nidec_pwm) if (active_pwm is not None or not pending_reboot) else {"available": False}
    # While a pin move awaits its reboot the live chip still belongs to the previous release; the
    # service then runs the failsafe and its period is not the new release's to define.
    period_ok = pending_reboot or pwm.get("period_ns") == _expected_pwm_period_ns()
    checks["nidec_pwm_period_is_10hz"] = pwm.get("available") is True and period_ok and pwm.get("enabled") == 1
    checks["nidec_pwm_gpio_is_open_drain"] = pwm.get("available") is True and pwm.get("gpio_flags") == OPEN_DRAIN_FLAGS
    if pending_reboot:
        # Configured pin has no PWM chip yet: the service must hold both fan groups at full
        # output with Q3 on, which is the safe state until the reboot applies the new overlay.
        checks["nidec_auto_control_is_safe"] = _nidec_pending_reboot_failsafe_is_safe(nidec)
        checks["q3_tracks_required_cooling_output"] = checks["nidec_auto_control_is_safe"]
    else:
        checks["nidec_auto_control_is_safe"] = _nidec_auto_control_is_safe(nidec)
        checks["q3_tracks_required_cooling_output"] = _q3_tracks_required_output(nidec)
    checks["legacy_p900_fan_service_is_inactive"] = _unit_state("p900-fan-api.service")["active"] != "active"
    motor = _motor_status()
    motor_unit = _unit_state("pan-tilt-gimbal-api.service")
    checks["motor_api_service_unchanged"] = (
        motor_unit["active"] == state.get("preserved_services_before", {}).get("pan-tilt-gimbal-api.service", {}).get("active")
    )
    checks["motor_api_pid_unchanged"] = motor_unit.get("pid") == state.get("motor_api_pid_before")
    checks["motor_can_owner_is_healthy"] = _motor_can_owner_is_safe(motor)
    gpio17 = _gpio17_state(motor)
    checks["gpio17_physical_state_unchanged"] = gpio17 == state.get("gpio17_before") and gpio17 is not None
    services_now = _preserved_service_snapshot()
    before = state.get("preserved_services_before")
    checks["preserved_service_states_unchanged"] = isinstance(before, dict) and services_now == before
    try:
        config, overlays = _boot_paths()
        checks["nidec_pwm_overlay_is_loaded_and_persistent"] = (
            _nidec_pwm_overlay_active()
            and _config_contains_overlay(config, OVERLAY_NAME, ("gpio", pins.nidec_pwm))
            and (overlays / f"{OVERLAY_NAME}.dtbo").is_file()
        )
        checks["one_wire_overlay_is_persistent"] = (
            _w1_gpio_overlay_active()
            and _config_contains_overlay(config, W1_OVERLAY_NAME, ("gpiopin", pins.nidec_probes))
        )
        hardware = _hardware_pwm_overlay()
        checks["hardware_pwm_overlay_is_loaded_and_persistent"] = hardware is None or (
            _hardware_pwm_overlay_active()
            and _config_contains_overlay_params(config, hardware[0], hardware[1])
            and (overlays / f"{hardware[0]}.dtbo").is_file()
        )
        evidence["boot_config"] = str(config)
        evidence["overlay_directory"] = str(overlays)
    except (DeployError, OSError):
        checks["nidec_pwm_overlay_is_loaded_and_persistent"] = False
        checks["one_wire_overlay_is_persistent"] = False
        checks["hardware_pwm_overlay_is_loaded_and_persistent"] = False
    checks["reboot_was_not_performed"] = True
    evidence.update(
        {
            "service": service,
            "runtime_release": release_identity,
            "board_fan": board,
            "nidec_fan": nidec,
            "pwm": pwm,
            "motor_api": motor_unit,
            "gpio17": gpio17,
            "preserved_services": services_now,
            "rollback_supported": True,
        }
    )
    return checks, evidence


def _runtime_state_record(release_id: str, commit: str, hashes: dict[str, str], backup_dir: str, snapshots: dict[str, Any]) -> dict[str, Any]:
    return _seal(
        {
            "schema": "pan-tilt-gimbal.fan-release-state.v1",
            "release_id": release_id,
            "source_commit": commit,
            "artifact_hashes": hashes,
            "backup_directory": backup_dir,
            "motor_api_pid_before": snapshots.get("motor_api_pid_before"),
            "gpio17_before": snapshots.get("gpio17_before"),
            "cpu_settings_before": snapshots.get("cpu_settings_before"),
            "preserved_services_before": snapshots.get("preserved_services_before"),
        },
        "record_sha256",
    )


def _state_for_verify(release_id: str, commit: str, hashes: dict[str, str]) -> dict[str, Any]:
    state = _current_release_state(release_id)
    if (
        not isinstance(state, dict)
        or state.get("release_id") != release_id
        or state.get("source_commit") != commit
        or state.get("artifact_hashes") != hashes
    ):
        raise DeployError("sealed fan runtime state does not match this release manifest")
    return state


def _remote_verify(release_id: str, commit: str, hashes: dict[str, str]) -> dict[str, Any]:
    state = _state_for_verify(release_id, commit, hashes)
    checks, evidence = _runtime_checks(release_id, commit, hashes, state)
    return {
        "status": "success" if all(checks.values()) else "failed",
        "passed": set(checks) == RUNTIME_CHECKS and all(checks.values()),
        "release_id": release_id,
        "checks": checks,
        "evidence": evidence,
        "rollback_supported": True,
    }


def _remote_apply(release_id: str, commit: str, hashes: dict[str, str], candidate: Path) -> dict[str, Any]:
    LOCK_PATH.parent.mkdir(parents=True, exist_ok=True)
    lock = LOCK_PATH.open("a+b")
    try:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except (BlockingIOError, OSError) as error:
        lock.close()
        raise DeployError("another fan release operation holds the deployment lock") from error
    try:
        config, overlays = _boot_paths()
        _validate_config(config, overlays)
        preflight = _preflight_state(release_id, commit, hashes, candidate, check_lock=False)
        if not preflight.get("passed"):
            raise DeployError("fan release preflight no longer passes: " + json.dumps(preflight.get("checks"), sort_keys=True))
        backup_dir, snapshots = _snapshot(release_id, config, overlays)
    except Exception:
        lock.close()
        raise
    current_profile = snapshots.get("cpu_settings_before")
    new_overlay_added = False
    new_w1_overlay_added = False
    new_hardware_overlay_added = False
    try:
        (Path(backup_dir) / "source_commit").write_text(commit + "\n", encoding="ascii")
        release_dir = _install_release(release_id, commit, hashes, candidate)
        _atomic_service_file(candidate / UNIT_RELATIVE_PATH)
        overlay_path = overlays / f"{OVERLAY_NAME}.dtbo"
        reboot_reasons = _pending_reboot_reasons()
        overlay_file_replaced = _compile_overlay(candidate / OVERLAY_RELATIVE_PATH, overlay_path)
        w1_existing = _config_contains_overlay(config, W1_OVERLAY_NAME)
        _append_boot_config(config, w1_already_configured=w1_existing)
        if not _nidec_pwm_overlay_active():
            _load_dtoverlay(OVERLAY_NAME, overlays, load=True)
            new_overlay_added = True
        if not _w1_gpio_overlay_active():
            _load_dtoverlay(W1_OVERLAY_NAME, overlays, load=True)
            new_w1_overlay_added = True
        hardware = _hardware_pwm_overlay()
        if hardware is not None and not _hardware_pwm_overlay_active():
            _load_dtoverlay(hardware[0], overlays, load=True)
            new_hardware_overlay_added = True
        _set_profile_from_previous(current_profile)
        _write_release_files(release_dir, commit, release_id, hashes)
        (STATE_ROOT / "release-history").mkdir(parents=True, exist_ok=True)
        state = _runtime_state_record(release_id, commit, hashes, backup_dir, snapshots)
        state_path = STATE_ROOT / "release-history" / f"{release_id}.json"
        state_tmp = state_path.with_name(state_path.name + ".gimbal-new")
        state_tmp.write_text(json.dumps(state, sort_keys=True, separators=(",", ":")) + "\n", encoding="utf-8")
        state_tmp.chmod(0o600)
        os.replace(state_tmp, state_path)
        _run(["systemctl", "daemon-reload"], timeout=10)
        was_active = snapshots["fan_service_before"].get("active") == "active"
        result = _run(_fan_service_activation_command(was_active), timeout=25)
        if result.returncode:
            detail = result.stderr.decode("utf-8", "replace").strip()
            raise DeployError("systemd could not activate the shared fan API: " + detail)
        deadline = time.monotonic() + 35
        checks: dict[str, bool] = {}
        evidence: dict[str, Any] = {}
        while time.monotonic() < deadline:
            checks, evidence = _runtime_checks(release_id, commit, hashes, state)
            if set(checks) == RUNTIME_CHECKS and all(checks.values()):
                break
            time.sleep(1)
        if set(checks) != RUNTIME_CHECKS or not all(checks.values()):
            raise DeployError("fan runtime verification failed: " + json.dumps(checks, sort_keys=True))
        evidence["new_nidec_overlay_loaded"] = new_overlay_added
        evidence["new_one_wire_overlay_loaded"] = new_w1_overlay_added
        evidence["new_hardware_pwm_overlay_loaded"] = new_hardware_overlay_added
        evidence["overlay_file_replaced"] = overlay_file_replaced
        evidence["reboot_required_reasons"] = reboot_reasons
        return {
            "status": "success",
            "passed": True,
            "release_id": release_id,
            "source_commit": commit,
            "backup_directory": backup_dir,
            "checks": checks,
            "evidence": evidence,
            "preserved_services": snapshots["preserved_services_before"],
            "rollback_supported": True,
            "gpio17_or_can_commands_sent": False,
            "reboot_performed": False,
            "reboot_required": bool(reboot_reasons),
            "boot_persistence_verified": False,
        }
    except Exception as error:
        try:
            _remote_rollback_locked(release_id, backup_dir)
            rolled_back = True
        except Exception as rollback_error:
            rolled_back = False
            error = DeployError(f"{error}; automatic fan rollback also failed: {rollback_error}")
        raise DeployError(f"fan release failed; automatic rollback {'verified' if rolled_back else 'FAILED'}: {error}") from error
    finally:
        lock.close()


def _remote_rollback(release_id: str, backup_dir: str) -> dict[str, Any]:
    LOCK_PATH.parent.mkdir(parents=True, exist_ok=True)
    lock = LOCK_PATH.open("a+b")
    try:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except (BlockingIOError, OSError) as error:
        lock.close()
        raise DeployError("another fan release operation holds the deployment lock") from error
    try:
        return _remote_rollback_locked(release_id, backup_dir)
    finally:
        lock.close()


def _remote_rollback_locked(release_id: str, backup_dir: str) -> dict[str, Any]:
    snapshots = _read_snapshot(backup_dir, release_id)
    current = RELEASE_ROOT / "current"
    unit_state = snapshots["fan_service_before"]
    # The service's stop hook deliberately leaves both fan groups at full output.
    _run(["systemctl", "stop", "pan-tilt-gimbal-fan-api.service"], timeout=20)
    if _unit_state("pan-tilt-gimbal-fan-api.service")["active"] == "active":
        raise DeployError("shared fan API remained active during rollback")
    live_pwm_pin = _active_pwm_pin()
    pwm = _pwm_readback(live_pwm_pin) if live_pwm_pin is not None else {"available": False}
    if pwm.get("available"):
        pwm_dir = Path(pwm["chip"]) / "pwm0"
        try:
            (pwm_dir / "enable").write_text("0", encoding="ascii")
            (Path(pwm["chip"]) / "unexport").write_text("0", encoding="ascii")
        except OSError:
            pass
    config, overlays = _boot_paths()
    if not snapshots.get("nidec_overlay_loaded_before") and _overlay_loaded(OVERLAY_NAME):
        _load_dtoverlay(OVERLAY_NAME, overlays, load=False)
    if not snapshots.get("w1_overlay_loaded_before") and _w1_gpio_overlay_active():
        _load_dtoverlay(W1_OVERLAY_NAME, overlays, load=False)
    if snapshots.get("hardware_pwm_overlay_loaded_before") is False:
        for name in HARDWARE_PWM_OVERLAY_NAMES:
            try:
                if _overlay_loaded(name):
                    _load_dtoverlay(name, overlays, load=False)
            except DeployError:
                pass
    backup_path = Path(backup_dir)
    path_map = {
        "unit": UNIT_PATH,
        "boot_config": config,
        "release_env": STATE_ROOT / "release.env",
        "board_settings": STATE_ROOT / "settings.json",
        "nidec_settings": STATE_ROOT / "nidec-settings.json",
        "nidec_overlay": overlays / f"{OVERLAY_NAME}.dtbo",
    }
    for key, path in path_map.items():
        _restore_snapshot(path, backup_path / key, snapshots[key])
    _restore_snapshot(current, backup_path / "current_link", snapshots["current_link"])
    _run(["systemctl", "daemon-reload"], timeout=10)
    for unit, old in (("pan-tilt-gimbal-fan-api.service", unit_state), ("p900-fan-api.service", snapshots["legacy_fan_service_before"])):
        if old.get("enabled") in {"enabled", "enabled-runtime"}:
            _run(["systemctl", "enable", unit], timeout=10)
        else:
            _run(["systemctl", "disable", unit], timeout=10)
    # The prior fan service is restored first; the new service remains stopped.
    if snapshots["legacy_fan_service_before"].get("active") == "active":
        result = _run(["systemctl", "start", "p900-fan-api.service"], timeout=20)
        if result.returncode:
            raise DeployError("could not restore the previously active P900-labelled Pi fan API")
    elif unit_state.get("active") == "active" and current.exists():
        result = _run(["systemctl", "start", "pan-tilt-gimbal-fan-api.service"], timeout=20)
        if result.returncode:
            raise DeployError("could not restore the previously active shared fan API")
    restored_motor = _motor_status()
    restored_gpio = _gpio17_state(restored_motor)
    restored_motor_unit = _unit_state("pan-tilt-gimbal-api.service")
    if (
        restored_motor_unit.get("pid") != snapshots.get("motor_api_pid_before")
        or restored_gpio != snapshots.get("gpio17_before")
    ):
        raise DeployError("motor API PID or GPIO17 changed during fan rollback")
    restored_legacy = _unit_state("p900-fan-api.service")
    restored_shared = _unit_state("pan-tilt-gimbal-fan-api.service")
    prior_legacy = snapshots["legacy_fan_service_before"]
    prior_shared = snapshots["fan_service_before"]
    prior_fan_service_restored = all(
        now.get(key) == before.get(key)
        for now, before in ((restored_legacy, prior_legacy), (restored_shared, prior_shared))
        for key in ("active", "enabled")
    )
    fan_status = _api_status()
    cpu_settings_restored = fan_status is not None and _cpu_settings(fan_status) == snapshots.get("cpu_settings_before")
    preserved_services_restored = _preserved_service_snapshot() == snapshots.get("preserved_services_before")
    can_owner_healthy = _motor_can_owner_is_safe(restored_motor)
    passed = (
        prior_fan_service_restored
        and cpu_settings_restored
        and preserved_services_restored
        and can_owner_healthy
        and restored_motor_unit.get("pid") == snapshots.get("motor_api_pid_before")
        and restored_gpio == snapshots.get("gpio17_before")
    )
    if not passed:
        raise DeployError("fan rollback did not restore its recorded fan, CPU profile, or preserved-service state")
    return {
        "status": "rolled_back",
        "passed": True,
        "release_id": release_id,
        "gpio17_unchanged": True,
        "can_or_motor_commands_sent": False,
        "prior_fan_service_restored": prior_fan_service_restored,
        "cpu_settings_restored": cpu_settings_restored,
        "preserved_services_restored": preserved_services_restored,
    }


def _remote_verify_for_apply(release_id: str, commit: str, hashes: dict[str, str]) -> dict[str, Any]:
    state = _state_for_verify(release_id, commit, hashes)
    checks, evidence = _runtime_checks(release_id, commit, hashes, state)
    return {"status": "success" if all(checks.values()) else "failed", "passed": set(checks) == RUNTIME_CHECKS and all(checks.values()), "release_id": release_id, "checks": checks, "evidence": evidence, "rollback_supported": True}


if __name__ == "__main__":
    raise SystemExit(main())
