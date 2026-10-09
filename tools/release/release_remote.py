"""Remote script generation and execution against the target host."""

from __future__ import annotations

import hashlib
import inspect
import json
import os
import re
import stat
import subprocess
from pathlib import Path
from typing import Any
if __package__:
    from .release_components import REMOTE_UNIT_ALLOWLIST
    from .release_helpers import ReleaseError, _decode
    from .release_pins import LYRA_TARGET, SHA256_RE
else:
    from release_components import REMOTE_UNIT_ALLOWLIST
    from release_helpers import ReleaseError, _decode
    from release_pins import LYRA_TARGET, SHA256_RE


def _migration_backup_status(
    backup_value: object,
    receipt: object,
    expected_release: str,
    inspect_path: Any,
    *,
    backup_root: str = "/var/backups/pan-tilt-gimbal-tft-migrations",
) -> dict[str, Any]:
    """Verify every TFT migration snapshot required for rollback and recovery.

    ``inspect_path`` returns ``{"kind": "directory"}`` for a real directory,
    or ``{"kind": "file", "nlink": 1, "sha256": ...}`` for a regular,
    single-link file. It is injected so the same decision logic is tested on
    local fixtures and executed remotely with privileged read-only inspection.
    """
    checks: dict[str, bool] = {"backup_directory": False}
    if (
        not isinstance(backup_value, str)
        or not isinstance(receipt, dict)
        or not isinstance(expected_release, str)
        or re.fullmatch(r"[0-9a-f]{64}", expected_release) is None
    ):
        return {"passed": False, "checks": checks}
    match = re.fullmatch(
        re.escape(backup_root) + r"/([0-9]{8}T[0-9]{6}Z)-" + re.escape(expected_release[:12]),
        backup_value,
    )
    if not match:
        return {"passed": False, "checks": checks}

    backup_path = Path(backup_value)
    directory_info = inspect_path(backup_path, False)
    checks["backup_directory"] = isinstance(directory_info, dict) and directory_info.get("kind") == "directory"

    expected_files = {
        "config.txt": receipt.get("boot_config_before_sha256"),
        "cmdline.txt": receipt.get("cmdline_before_sha256"),
        "rollback-gimbal-config.txt": receipt.get("boot_config_runtime_sha256"),
        "rollback-gimbal-cmdline.txt": receipt.get("cmdline_runtime_sha256"),
        "p900-tft-display": "b2a80f23fc1aa97d7ab1a772fbf87bffe4813aab84a2b34b0b4e7cb1d1bf3a6a",
        "p900-tft-backlight-on": "e4f6d43851c2be9982b401c8d92f3856de72dde165ff693da79dad535c1c63b1",
        "p900-tft-display.service": "05933c82c2c075b01d39040e5a69b3bbf8bbcfc676b8e6e7d29ebb6fcbd2cb7d",
        "p900-tft-backlight.service": "e9d421a5aa4d89bf623dea4d25df1f453ed3eb22dabc35979accf1c734219a4b",
        "p900-st7789.bin": "faf4ba533f3ca481ee95e20e7074a0724399d662948191cc1815f044fb0b5255",
        "p900-st7789.txt": "4489e646e7d6d4df9fb0d57176d052c2bb1513d1356f2063e2d5bd7f52ae7052",
    }
    console_keys = (
        "framebuffer_console_binding_before",
        "framebuffer_console_backup_sha256",
        "framebuffer_console_path",
        "framebuffer_console_binding_after",
    )
    console_present = tuple(key in receipt for key in console_keys)
    if any(console_present) and not all(console_present):
        checks["framebuffer_console_receipt_schema"] = False
        return {"passed": False, "checks": checks, "backup_dir": None}
    if all(console_present):
        if (
            not isinstance(receipt["framebuffer_console_binding_before"], str)
            or receipt["framebuffer_console_binding_before"] not in {"0", "1"}
            or not isinstance(receipt["framebuffer_console_binding_after"], str)
            or receipt["framebuffer_console_binding_after"] not in {"0", "1"}
            or not isinstance(receipt["framebuffer_console_path"], str)
            or re.fullmatch(r"/sys/class/vtconsole/vtcon[0-9]+", receipt["framebuffer_console_path"]) is None
        ):
            checks["framebuffer_console_receipt_schema"] = False
            return {"passed": False, "checks": checks, "backup_dir": None}
        expected_files["framebuffer-console.txt"] = receipt["framebuffer_console_backup_sha256"]
    for name, expected_hash in expected_files.items():
        valid_expected_hash = (
            isinstance(expected_hash, str) and re.fullmatch(r"[0-9a-f]{64}", expected_hash) is not None
        )
        info = inspect_path(backup_path / name, True) if checks["backup_directory"] and valid_expected_hash else None
        checks[name] = (
            isinstance(info, dict)
            and info.get("kind") == "file"
            and info.get("nlink") == 1
            and info.get("sha256") == expected_hash
        )
    return {
        "passed": all(checks.values()),
        "checks": checks,
        "backup_dir": backup_value if all(checks.values()) else None,
    }


def _inspect_migration_backup_path(path: Path, include_hash: bool) -> dict[str, Any]:
    """Inspect a migration snapshot without following or trusting its leaf path."""
    try:
        info = os.lstat(path)
    except OSError:
        return {"kind": "missing"}
    if stat.S_ISDIR(info.st_mode):
        return {"kind": "directory"}
    if not stat.S_ISREG(info.st_mode):
        return {"kind": "other"}

    result: dict[str, Any] = {"kind": "file", "nlink": info.st_nlink}
    if not include_hash or info.st_nlink != 1:
        return result

    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    try:
        descriptor = os.open(path, flags)
    except OSError:
        return {"kind": "other"}
    try:
        opened = os.fstat(descriptor)
        if (
            not stat.S_ISREG(opened.st_mode)
            or opened.st_nlink != 1
            or opened.st_dev != info.st_dev
            or opened.st_ino != info.st_ino
        ):
            return {"kind": "other"}
        digest = hashlib.sha256()
        while chunk := os.read(descriptor, 1024 * 1024):
            digest.update(chunk)
        result["sha256"] = digest.hexdigest()
    finally:
        os.close(descriptor)
    return result


def _remote_script() -> bytes:
    script = b"""#!/bin/bash
set -euo pipefail
mode=$1
expected_release=$2
shift 2
exec /usr/bin/python3 - \"$mode\" \"$expected_release\" \"$@\" <<'PY'
import fcntl
import hashlib
import json
import os
from pathlib import Path
import pwd
import re
import subprocess
import stat
import sys
from typing import Any

mode, expected_release, *units = sys.argv[1:]
TARGET_MODEL = \"Raspberry Pi 4 Model B\"
LOCK = Path(\"/run/lock/pan-tilt-gimbal-tft-operation.lock\")
STATUS = Path(\"/run/pan-tilt-gimbal-tft-display/status.json\")
RECEIPT = Path(\"/var/lib/pan-tilt-gimbal/releases/tft-migration-\" + expected_release + \".json\")

def command(args):
    return subprocess.run(args, capture_output=True, text=True, check=False)

BACKUP_PATH_INSPECTOR = r'''import hashlib, json, os, stat, sys
from pathlib import Path
from typing import Any
# MIGRATION_BACKUP_INSPECTOR_SOURCE
path = Path(sys.argv[1])
result = _inspect_migration_backup_path(path, sys.argv[2] == \"hash\")
print(json.dumps(result, separators=(\",\", \":\")))'''

def inspect_backup_path(path, include_hash):
    result = command([
        \"sudo\", \"-n\", \"/usr/bin/python3\", \"-c\", BACKUP_PATH_INSPECTOR,
        str(path), \"hash\" if include_hash else \"metadata\",
    ])
    if result.returncode != 0:
        return None
    try:
        value = json.loads(result.stdout)
    except (TypeError, json.JSONDecodeError):
        return None
    return value if isinstance(value, dict) else None

# MIGRATION_BACKUP_STATUS_SOURCE

def value(args):
    result = command(args)
    return result.stdout.strip() if result.returncode == 0 else \"\"

def unit_state(unit):
    return {
        \"active\": value([\"systemctl\", \"show\", unit, \"-p\", \"ActiveState\", \"--value\"]),
        \"enabled\": value([\"systemctl\", \"show\", unit, \"-p\", \"UnitFileState\", \"--value\"]),
        \"pid\": value([\"systemctl\", \"show\", unit, \"-p\", \"MainPID\", \"--value\"]),
    }

def pid_release_identity(pid):
    if not pid.isdigit() or pid == \"0\":
        return None
    try:
        entries = Path(\"/proc\", pid, \"environ\").read_bytes().split(b\"\\0\")
    except OSError:
        return None
    for entry in entries:
        name, separator, value = entry.partition(b\"=\")
        if separator and name == b\"GIMBAL_RELEASE_ID\":
            decoded = value.decode(\"utf-8\", \"replace\")
            return decoded or None
    return None

def lock_is_clear():
    try:
        lock_stat = LOCK.lstat()
    except FileNotFoundError:
        return True
    except OSError:
        return False
    try:
        operator_gid = pwd.getpwnam("chenliangyu").pw_gid
    except KeyError:
        return False
    if (
        not stat.S_ISREG(lock_stat.st_mode)
        or lock_stat.st_nlink != 1
        or lock_stat.st_uid != 0
        or lock_stat.st_gid != operator_gid
        or stat.S_IMODE(lock_stat.st_mode) != 0o660
    ):
        return False
    candidates = {
        f\"{os.major(lock_stat.st_dev):02x}:{os.minor(lock_stat.st_dev):02x}:{lock_stat.st_ino}\",
        f\"{os.major(lock_stat.st_dev):02x}:{os.minor(lock_stat.st_dev):02x}:{lock_stat.st_ino:x}\",
    }
    try:
        lines = Path(\"/proc/locks\").read_text(encoding=\"ascii\").splitlines()
    except OSError:
        return False
    return not any(\"FLOCK\" in line and any(candidate in line.split() for candidate in candidates) for line in lines)

def migration_preflight():
    model_path = Path(\"/proc/device-tree/model\")
    try:
        model = model_path.read_bytes().decode(\"utf-8\", \"replace\").replace(\"\\0\", \"\").strip()
    except OSError:
        model = \"\"
    config = Path(\"/boot/firmware/config.txt\")
    try:
        config_lines = config.read_text(encoding=\"utf-8\").splitlines()
    except OSError:
        config_lines = []
    cmdline = Path(\"/boot/firmware/cmdline.txt\")
    try:
        cmdline_lines = cmdline.read_text(encoding=\"utf-8\").splitlines()
    except OSError:
        cmdline_lines = []
    cursor_arg = \"vt.global_cursor_default=0\"
    if len(cmdline_lines) == 1 and cmdline_lines[0].strip():
        cursor_line = cmdline_lines[0]
        cursor_legacy_shape = True
    elif len(cmdline_lines) == 2 and cmdline_lines[0].strip() and cmdline_lines[1].strip() == cursor_arg:
        cursor_line = cmdline_lines[0]
        cursor_legacy_shape = True
    else:
        cursor_line = \"\"
        cursor_legacy_shape = False
    cursor_values = re.findall(r\"vt[.]global_cursor_default=\\S+\", cursor_line)
    cmdline_cursor_setting_safe = cursor_legacy_shape and len(cursor_values) <= 1 and all(
        value == cursor_arg for value in cursor_values
    )
    fbcon_arg = \"fbcon=map:1\"
    fbcon_values = re.findall(r\"fbcon=\\S+\", cursor_line)
    cmdline_fbcon_setting_safe = cursor_legacy_shape and len(fbcon_values) <= 1 and all(
        value == fbcon_arg for value in fbcon_values
    )
    framebuffer_vtcons = []
    try:
        for vtcon in sorted(Path(\"/sys/class/vtconsole\").glob(\"vtcon*\")):
            try:
                if \"frame buffer device\" in (vtcon / \"name\").read_text(encoding=\"ascii\").lower():
                    framebuffer_vtcons.append(vtcon)
            except OSError:
                framebuffer_vtcons.append(vtcon)
    except OSError:
        framebuffer_vtcons = []
    framebuffer_console_binding = None
    framebuffer_console_path = None
    try:
        if len(framebuffer_vtcons) == 1:
            framebuffer_console_path = framebuffer_vtcons[0]
            binding = (framebuffer_console_path / \"bind\").read_text(encoding=\"ascii\").strip()
            if binding in {\"0\", \"1\"}:
                framebuffer_console_binding = binding
    except (OSError, UnicodeDecodeError):
        framebuffer_console_binding = None
    try:
        framebuffer_entries = [
            line.strip() for line in Path("/proc/fb").read_text(encoding="ascii").splitlines() if line.strip()
        ]
        framebuffer_device = os.path.realpath("/sys/class/graphics/fb0/device")
        framebuffer_topology_single_tft_fb0 = (
            len(framebuffer_entries) == 1
            and re.fullmatch(r"0\\s+.+", framebuffer_entries[0]) is not None
            and "/spi0.0/" in f"{framebuffer_device.rstrip('/')}/"
        )
    except (OSError, UnicodeDecodeError):
        framebuffer_topology_single_tft_fb0 = False
    gpio17 = value([\"sudo\", \"-n\", \"pinctrl\", \"get\", \"17\"])
    try:
        panel_uevent = Path(\"/sys/bus/spi/devices/spi0.0/uevent\").read_text(encoding=\"utf-8\")
    except OSError:
        panel_uevent = \"\"
    panel_values = dict(
        line.split(\"=\", 1) for line in panel_uevent.splitlines() if \"=\" in line
    )
    panel_compatible = panel_values.get(\"OF_COMPATIBLE_0\", \"unknown\")
    driver = os.path.basename(os.path.realpath(\"/sys/bus/spi/devices/spi0.0/driver\"))
    services = {
        name: unit_state(name)
        for name in (
            \"p900-tft-display.service\",
            \"p900-tft-backlight.service\",
            \"pan-tilt-gimbal-api.service\",
            \"pan-tilt-gimbal-imu-observer.service\",
            \"pan-tilt-gimbal-tft-display.service\",
            \"pan-tilt-gimbal-tft-backlight.service\",
        )
    }
    new_paths = (
        Path(\"/usr/local/sbin/pan-tilt-gimbal-tft-display\"),
        Path(\"/etc/systemd/system/pan-tilt-gimbal-tft-display.service\"),
        Path(\"/usr/local/sbin/pan-tilt-gimbal-tft-backlight-on\"),
        Path(\"/etc/systemd/system/pan-tilt-gimbal-tft-backlight.service\"),
        Path(\"/lib/firmware/gimbal-st7789.bin\"),
        Path(\"/boot/firmware/gimbal-st7789.txt\"),
        Path(\"/etc/systemd/system/pan-tilt-gimbal-tft-display.service.d\"),
        Path(\"/etc/systemd/system/pan-tilt-gimbal-tft-display.service.d/95-release.conf\"),
    )
    old_display_enabled = services[\"p900-tft-display.service\"][\"enabled\"] == \"enabled\"
    old_backlight_enabled = services[\"p900-tft-backlight.service\"][\"enabled\"] == \"enabled\"
    old_display_active = services[\"p900-tft-display.service\"][\"active\"] == \"active\"
    old_backlight_active = services[\"p900-tft-backlight.service\"][\"active\"] == \"active\"
    checks = {
        \"host_is_lyra\": os.uname().nodename.split(\".\")[0] == \"Lyra\",
        \"target_is_pi4\": TARGET_MODEL in model,
        \"legacy_renderer_active_and_enabled\": old_display_active and old_display_enabled,
        \"legacy_backlight_active_and_enabled\": old_backlight_active and old_backlight_enabled,
        \"gimbal_api_active\": services[\"pan-tilt-gimbal-api.service\"][\"active\"] == \"active\",
        \"imu_observer_active\": services[\"pan-tilt-gimbal-imu-observer.service\"][\"active\"] == \"active\",
        \"new_tft_paths_unowned\": not any(path.exists() or path.is_symlink() for path in new_paths),
        \"legacy_boot_include_exact\": config_lines.count(\"include p900-st7789.txt\") == 1
            and not any(re.match(r\"^\\s*include\\s+.*gimbal-st7789\", line) for line in config_lines),
        \"cmdline_cursor_setting_safe\": cmdline_cursor_setting_safe,
        \"cmdline_fbcon_setting_safe\": cmdline_fbcon_setting_safe,
        \"framebuffer_console_identified\": framebuffer_console_binding in {\"0\", \"1\"},
        \"framebuffer_console_bind_sysfs_writable\": (
            framebuffer_console_path is not None
            and command([\"sudo\", \"-n\", \"/usr/bin/test\", \"-w\", str(framebuffer_console_path / \"bind\")]).returncode == 0
        ),
        \"framebuffer_topology_single_tft_fb0\": framebuffer_topology_single_tft_fb0,
        \"legacy_runtime_panel_and_driver_present\": panel_compatible == \"p900-st7789\"
            and panel_values.get(\"OF_COMPATIBLE_1\") == \"panel-mipi-dbi-spi\"
            and driver == \"panel-mipi-dbi-spi\",
        \"gpio17_output_state_readable\": \"GPIO17 = output\" in gpio17
            and (\"| hi\" in gpio17 or \"| lo\" in gpio17),
        \"migration_lock_clear\": lock_is_clear(),
        \"privileged_read_checks_available\": command([\"sudo\", \"-n\", \"true\"]).returncode == 0,
    }
    exp_state = value([\"systemctl\", \"show\", \"pan-tilt-sine-exp-api.service\", \"-p\", \"ActiveState\", \"--value\"])
    exp_pid = value([\"systemctl\", \"show\", \"pan-tilt-sine-exp-api.service\", \"-p\", \"MainPID\", \"--value\"])
    return {
        \"passed\": all(checks.values()),
        \"checks\": checks,
        \"services\": services,
        \"gpio17_observed\": gpio17,
        \"framebuffer_console\": {
            \"path\": str(framebuffer_console_path) if framebuffer_console_path is not None else \"unknown\",
            \"bound_before\": framebuffer_console_binding,
            \"will_unbind_during_apply\": framebuffer_console_binding == \"1\",
        },
        \"runtime_panel_compatible\": panel_compatible,
        \"temporary_experiment_observed\": {\"state\": exp_state or \"unknown\", \"pid\": exp_pid or \"unknown\"},
        \"release_identity\": \"unknown\",
        \"release_identity_source\": None,
    }

def migration_verify():
    services = {
        name: unit_state(name)
        for name in (
            \"p900-tft-display.service\",
            \"p900-tft-backlight.service\",
            \"pan-tilt-gimbal-tft-display.service\",
            \"pan-tilt-gimbal-tft-backlight.service\",
        )
    }
    pid = services[\"pan-tilt-gimbal-tft-display.service\"][\"pid\"]
    process_release = pid_release_identity(pid)
    try:
        status = json.loads(STATUS.read_text(encoding=\"utf-8\"))
    except (OSError, json.JSONDecodeError):
        status = {}
    display_value = status.get(\"display\") if isinstance(status, dict) else None
    display = display_value if isinstance(display_value, dict) else {}
    source_errors = status.get(\"source_errors\") if isinstance(status, dict) else None
    runtime_release = status.get(\"runtime_release\") if isinstance(status, dict) else None
    reported_status_id = runtime_release.get(\"release_id\") if isinstance(runtime_release, dict) else None
    identity_consistent = None if reported_status_id is None else reported_status_id == process_release
    receipt_result = command([\"sudo\", \"-n\", \"cat\", str(RECEIPT)])
    try:
        receipt_value = json.loads(receipt_result.stdout) if receipt_result.returncode == 0 else {}
    except (UnicodeDecodeError, json.JSONDecodeError):
        receipt_value = {}
    receipt = receipt_value if isinstance(receipt_value, dict) else {}
    backup_dir = receipt.get(\"backup_dir\")
    backup_status = _migration_backup_status(
        backup_dir, receipt, expected_release, inspect_backup_path
    )
    backup_dir_exists = backup_status.get(\"passed\") is True
    try:
        panel_uevent = Path(\"/sys/bus/spi/devices/spi0.0/uevent\").read_text(encoding=\"utf-8\")
    except OSError:
        panel_uevent = \"\"
    panel_values = dict(
        line.split(\"=\", 1) for line in panel_uevent.splitlines() if \"=\" in line
    )
    panel_compatible = panel_values.get(\"OF_COMPATIBLE_0\", \"unknown\")
    panel_driver = os.path.basename(os.path.realpath(\"/sys/bus/spi/devices/spi0.0/driver\"))
    try:
        boot_config_lines = Path(\"/boot/firmware/config.txt\").read_text(encoding=\"utf-8\").splitlines()
    except OSError:
        boot_config_lines = []
    boot_overlay_configured = boot_config_lines.count(\"include gimbal-st7789.txt\") == 1 and not any(
        re.match(r\"^\\s*include\\s+.*p900-st7789\", line) for line in boot_config_lines
    )
    framebuffer_vtcons = []
    try:
        framebuffer_vtcons = [
            path for path in sorted(Path(\"/sys/class/vtconsole\").glob(\"vtcon*\"))
            if \"frame buffer device\" in (path / \"name\").read_text(encoding=\"ascii\").lower()
        ]
        framebuffer_console_binding = (
            (framebuffer_vtcons[0] / \"bind\").read_text(encoding=\"ascii\").strip()
            if len(framebuffer_vtcons) == 1 else \"unknown\"
        )
    except (OSError, UnicodeDecodeError):
        framebuffer_console_binding = \"unknown\"
    console_receipt_keys = (
        \"framebuffer_console_binding_before\",
        \"framebuffer_console_backup_sha256\",
        \"framebuffer_console_path\",
        \"framebuffer_console_binding_after\",
    )
    console_receipt_presence = tuple(key in receipt for key in console_receipt_keys)
    console_receipt_compatible = (
        not any(console_receipt_presence)
        or (
            all(console_receipt_presence)
            and receipt.get(\"framebuffer_console_binding_after\") == \"0\"
            and backup_status.get(\"checks\", {}).get(\"framebuffer-console.txt\") is True
        )
    )
    checks = {
        \"new_display_active_and_enabled\": services[\"pan-tilt-gimbal-tft-display.service\"][\"active\"] == \"active\"
            and services[\"pan-tilt-gimbal-tft-display.service\"][\"enabled\"] == \"enabled\",
        \"new_backlight_active_and_enabled\": services[\"pan-tilt-gimbal-tft-backlight.service\"][\"active\"] == \"active\"
            and services[\"pan-tilt-gimbal-tft-backlight.service\"][\"enabled\"] == \"enabled\",
        \"legacy_tft_services_retired\": services[\"p900-tft-display.service\"][\"active\"] == \"inactive\"
            and services[\"p900-tft-display.service\"][\"enabled\"] == \"disabled"
            and services[\"p900-tft-backlight.service\"][\"active\"] == \"inactive\"
            and services[\"p900-tft-backlight.service\"][\"enabled\"] == \"disabled\",
        \"renderer_reports_fresh_frame\": display.get(\"state\") == \"rendered\"
            and (display.get(\"width\"), display.get(\"height\")) == (240, 320)
            and isinstance(display.get(\"render_count\"), int) and display[\"render_count\"] >= 1,
        \"renderer_process_reports_expected_release\": process_release == expected_release,
        \"status_and_process_identity_agree\": identity_consistent is not False,
        \"migration_receipt_matches_release\": receipt.get(\"release_id\") == expected_release
            and receipt.get(\"runtime_verified\") is True
            and receipt.get(\"migration_state\") == \"runtime_verified\"
            and console_receipt_compatible
            and receipt.get(\"reboot_performed\") is False,
        \"framebuffer_console_unbound\": len(framebuffer_vtcons) == 1
            and framebuffer_console_binding == \"0\",
        \"rollback_backup_present\": backup_dir_exists,
        \"runtime_sources_healthy\": isinstance(source_errors, dict)
            and all(key in source_errors and source_errors[key] is None for key in (\"api\", \"fan\")),
        \"runtime_panel_driver_bound\": panel_compatible in {\"p900-st7789\", \"gimbal-st7789\"}
            and panel_values.get(\"OF_COMPATIBLE_1\") == \"panel-mipi-dbi-spi\"
            and panel_driver == \"panel-mipi-dbi-spi\",
        \"boot_overlay_configured\": boot_overlay_configured,
    }
    return {
        \"passed\": all(checks.values()),
        \"checks\": checks,
        \"services\": services,
        \"running_release_identity\": process_release or \"unknown\",
        \"running_release_identity_source\": f\"/proc/{pid}/environ:GIMBAL_RELEASE_ID\" if process_release else None,
        \"process_id\": pid or \"unknown\",
        \"status_release_id_cross_check\": reported_status_id or \"unknown\",
        \"runtime_panel_compatible\": panel_compatible,
        \"framebuffer_console\": {
            \"binding\": framebuffer_console_binding,
            \"path\": str(framebuffer_vtcons[0]) if len(framebuffer_vtcons) == 1 else \"unknown\",
        },
        \"boot_persistence_verified\": panel_compatible == \"gimbal-st7789\" and boot_overlay_configured,
        \"rollback_backup_checks\": backup_status.get(\"checks\", {}),
        \"backup_dir\": backup_dir if backup_dir_exists else None,
        \"rollback_supported\": receipt.get(\"release_id\") == expected_release
            and receipt.get(\"runtime_verified\") is True
            and receipt.get(\"migration_state\") == \"runtime_verified\"
            and receipt.get(\"reboot_performed\") is False
            and backup_status.get(\"passed\") is True,
    }

if mode == \"preflight\":
    result = migration_preflight()
elif mode == \"verify\":
    result = migration_verify()
elif mode == \"snapshot\":
    result = {
        \"passed\": True,
        \"services\": {unit: unit_state(unit) for unit in units},
        \"running_release_identity\": {
            unit: (
                pid_release_identity(unit_state(unit)[\"pid\"]) or \"unknown\"
            )
            for unit in units
        },
    }
else:
    result = {\"passed\": False, \"error\": \"unknown remote operation\"}
print(json.dumps(result, sort_keys=True, separators=(\",\", \":\")))
PY
"""
    inspector_marker = b"# MIGRATION_BACKUP_INSPECTOR_SOURCE"
    status_marker = b"# MIGRATION_BACKUP_STATUS_SOURCE"
    if script.count(inspector_marker) != 1 or script.count(status_marker) != 1:
        raise ReleaseError("Remote verifier is missing its tested backup-validation hooks.")
    script = script.replace(
        inspector_marker,
        inspect.getsource(_inspect_migration_backup_path).encode("utf-8"),
    )
    return script.replace(status_marker, inspect.getsource(_migration_backup_status).encode("utf-8"))


def _run_remote(target: str, mode: str, expected_release: str, units: list[str] | None = None) -> dict[str, Any]:
    if target != LYRA_TARGET or mode not in {"preflight", "verify", "snapshot"}:
        raise ReleaseError("Remote operation is outside the exact host or mode allowlist.")
    if (mode in {"preflight", "verify"} and not SHA256_RE.fullmatch(expected_release)) or (
        mode == "snapshot" and expected_release != ""
    ):
        raise ReleaseError("Remote operation has an invalid release identity argument.")
    units = units or []
    if any(
        unit not in REMOTE_UNIT_ALLOWLIST or not re.fullmatch(r"[a-z0-9][a-z0-9@_.-]*\.(?:service|timer)", unit)
        for unit in units
    ):
        raise ReleaseError("Remote request contains an unknown or unsafe systemd unit.")
    completed = subprocess.run(
        [
            "ssh",
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=8",
            target,
            "bash",
            "-s",
            "--",
            mode,
            expected_release,
            *units,
        ],
        input=_remote_script(),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    if completed.returncode:
        detail = _decode(completed.stderr).strip()
        raise ReleaseError(f"Read-only Lyra query failed: {detail or 'SSH returned a non-zero status'}.")
    try:
        result = json.loads(completed.stdout.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise ReleaseError("Lyra returned malformed release status JSON.") from error
    if not isinstance(result, dict):
        raise ReleaseError("Lyra release status must be a JSON object.")
    return result
