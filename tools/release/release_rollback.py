"""Rollback to a prior release and success-receipt validation."""

from __future__ import annotations

import fcntl
import hashlib
import itertools
import json
import os
import re
import stat
import subprocess
import tempfile
from datetime import datetime
from pathlib import Path
from typing import Any
if __package__:
    from .release_components import (
        COMPONENTS,
        COMPONENT_ANCILLARY_SERVICE_EFFECTS,
        RECEIPT_SCHEMA,
        ROLLBACK_COMPONENT_LABELS,
    )
    from .release_helpers import ReleaseError, _decode, _now_utc, _record_digest
    from .release_host_journal import HOST_JOURNAL_BACKUP_ROOT, HOST_JOURNAL_SAFETY_RECEIPTS
    from .release_host_journal_ops import check_host_journal_rollback_output, host_journal_rollback_command
    from .release_pins import (
        APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256,
        APPROVED_CONTROL_RUNTIME_ENGINE_SHA256,
        APPROVED_FAN_CONTROL_DEPLOYER_SHA256,
        APPROVED_FAN_CONTROL_ENGINE_SHA256,
        CAMERA_STREAM_DEPLOYER,
        COMMIT_RE,
        CONTROL_RUNTIME_DEPLOYER,
        CONTROL_RUNTIME_ENGINE,
        FAN_CONTROL_DEPLOYER,
        FAN_CONTROL_ENGINE,
        IMU_OBSERVER_DEPLOYER,
        LYRA_TARGET,
        MIGRATION_DEPLOYER,
        SHA256_RE,
        TFT_STATUS_DEPLOYER,
    )
else:
    from release_components import (
        COMPONENTS,
        COMPONENT_ANCILLARY_SERVICE_EFFECTS,
        RECEIPT_SCHEMA,
        ROLLBACK_COMPONENT_LABELS,
    )
    from release_helpers import ReleaseError, _decode, _now_utc, _record_digest
    from release_host_journal import HOST_JOURNAL_BACKUP_ROOT, HOST_JOURNAL_SAFETY_RECEIPTS
    from release_host_journal_ops import check_host_journal_rollback_output, host_journal_rollback_command
    from release_pins import (
        APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256,
        APPROVED_CONTROL_RUNTIME_ENGINE_SHA256,
        APPROVED_FAN_CONTROL_DEPLOYER_SHA256,
        APPROVED_FAN_CONTROL_ENGINE_SHA256,
        CAMERA_STREAM_DEPLOYER,
        COMMIT_RE,
        CONTROL_RUNTIME_DEPLOYER,
        CONTROL_RUNTIME_ENGINE,
        FAN_CONTROL_DEPLOYER,
        FAN_CONTROL_ENGINE,
        IMU_OBSERVER_DEPLOYER,
        LYRA_TARGET,
        MIGRATION_DEPLOYER,
        SHA256_RE,
        TFT_STATUS_DEPLOYER,
    )


def _read_rollback_snapshot(path: Path) -> tuple[int, os.stat_result, bytes]:
    flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
    try:
        descriptor = os.open(path, flags)
    except OSError as error:
        raise ReleaseError(f"Cannot safely open release receipt {path}: {error}") from error
    try:
        file_stat = os.fstat(descriptor)
        if not stat.S_ISREG(file_stat.st_mode) or file_stat.st_nlink != 1:
            raise ReleaseError("Release receipt must be a regular, single-link file.")
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as error:
            raise ReleaseError("Another operation currently holds the release receipt.") from error
        content = _read_descriptor(descriptor)
        _ensure_receipt_path_matches(path, file_stat)
        return descriptor, file_stat, content
    except BaseException:
        os.close(descriptor)
        raise


def _read_descriptor(descriptor: int) -> bytes:
    os.lseek(descriptor, 0, os.SEEK_SET)
    chunks: list[bytes] = []
    while chunk := os.read(descriptor, 65536):
        chunks.append(chunk)
    return b"".join(chunks)


def _ensure_receipt_path_matches(path: Path, expected_stat: os.stat_result) -> None:
    try:
        current = os.stat(path, follow_symlinks=False)
    except OSError as error:
        raise ReleaseError(f"Release receipt changed during rollback: {error}") from error
    if (
        not stat.S_ISREG(current.st_mode)
        or current.st_dev != expected_stat.st_dev
        or current.st_ino != expected_stat.st_ino
        or current.st_nlink != 1
    ):
        raise ReleaseError("Release receipt was replaced during rollback; refusing to overwrite it.")


def _validate_success_receipt(receipt: dict[str, Any]) -> None:
    expected_keys = {
        "schema",
        "status",
        "created_at_utc",
        "manifest_sha256",
        "commit",
        "component_ids",
        "release_id",
        "target",
        "service_actions",
        "backup",
        "rollback_supported",
        "reboot_performed",
        "safety_receipts",
        "receipt_sha256",
    }
    optional_keys = ("boot_persistence_verified", "selection_sha256", "ancillary_effect_receipts", "boot_console_isolation")
    allowed_key_sets = {
        frozenset(expected_keys | {key for key, include in zip(optional_keys, flags, strict=True) if include})
        for flags in itertools.product((False, True), repeat=len(optional_keys))
    }
    if receipt.get("schema") != RECEIPT_SCHEMA or frozenset(receipt) not in allowed_key_sets:
        raise ReleaseError("Release receipt does not match the supported receipt schema.")
    supplied = receipt.get("receipt_sha256")
    if not isinstance(supplied, str) or not SHA256_RE.fullmatch(supplied):
        raise ReleaseError("Release receipt integrity check failed.")
    if _record_digest(receipt, "receipt_sha256") != supplied:
        raise ReleaseError("Release receipt integrity check failed.")
    if "selection_sha256" in receipt and (
        not isinstance(receipt["selection_sha256"], str) or not SHA256_RE.fullmatch(receipt["selection_sha256"])
    ):
        raise ReleaseError("Release receipt has an invalid runtime selection digest.")
    if receipt.get("status") != "success":
        raise ReleaseError("Rollback requires a successful, verified release receipt.")
    component_ids = receipt.get("component_ids")
    if component_ids not in [[component] for component in ROLLBACK_COMPONENT_LABELS]:
        raise ReleaseError("Rollback is supported only for component_ids naming one approved Lyra runtime component.")
    component_id = component_ids[0]
    if component_id == "gimbal-control-runtime" and "selection_sha256" in receipt:
        effects = receipt.get("ancillary_effect_receipts")
        expected_effect = COMPONENT_ANCILLARY_SERVICE_EFFECTS[component_id][0]
        if not isinstance(effects, list) or len(effects) != 1:
            raise ReleaseError("Control-runtime receipt omits proof of its ancillary panel lifecycle effect.")
        effect = effects[0]
        if (
            not isinstance(effect, dict)
            or set(effect) != {"host", "unit", "effect", "verified", "active_before", "active_after"}
            or any(effect.get(key) != value for key, value in expected_effect.items())
            or effect.get("verified") is not True
            or effect.get("active_before") not in {"active", "inactive"}
            or effect.get("active_after") != effect.get("active_before")
        ):
            raise ReleaseError("Control-runtime receipt has invalid ancillary panel restoration evidence.")
    elif "ancillary_effect_receipts" in receipt and receipt["ancillary_effect_receipts"] != []:
        raise ReleaseError("Release receipt claims an undeclared ancillary service effect.")
    if "boot_console_isolation" in receipt:
        isolation = receipt["boot_console_isolation"]
        if component_id != "tft-status-deployer" or not isinstance(isolation, dict) or set(isolation) != {
            "parameter",
            "persisted",
            "effective_this_boot",
            "reboot_required",
            "cmdline_before_sha256",
            "cmdline_after_sha256",
        }:
            raise ReleaseError("Release receipt has an invalid TFT boot-console isolation record.")
        if (
            isolation.get("parameter") != "fbcon=map:1"
            or isolation.get("persisted") is not True
            or type(isolation.get("effective_this_boot")) is not bool
            or isolation.get("reboot_required") is not (not isolation.get("effective_this_boot"))
            or not isinstance(isolation.get("cmdline_before_sha256"), str)
            or not SHA256_RE.fullmatch(isolation["cmdline_before_sha256"])
            or not isinstance(isolation.get("cmdline_after_sha256"), str)
            or not SHA256_RE.fullmatch(isolation["cmdline_after_sha256"])
        ):
            raise ReleaseError("Release receipt has an invalid TFT boot-console isolation record.")
    if receipt.get("rollback_supported") is not True:
        raise ReleaseError("Rollback is not supported by this release receipt.")
    if "boot_persistence_verified" in receipt and receipt["boot_persistence_verified"] is not False:
        raise ReleaseError("Rollback receipt cannot claim an unverified cold-boot state.")

    try:
        created = datetime.fromisoformat(str(receipt["created_at_utc"]).replace("Z", "+00:00"))
    except (TypeError, ValueError) as error:
        raise ReleaseError("Release receipt has an invalid creation timestamp.") from error
    if created.tzinfo is None:
        raise ReleaseError("Release receipt creation timestamp must include a timezone.")
    if (
        not isinstance(receipt.get("manifest_sha256"), str)
        or not SHA256_RE.fullmatch(receipt["manifest_sha256"])
        or not isinstance(receipt.get("commit"), str)
        or not COMMIT_RE.fullmatch(receipt["commit"])
        or not isinstance(receipt.get("release_id"), str)
        or not SHA256_RE.fullmatch(receipt["release_id"])
        or receipt.get("target") != LYRA_TARGET
        or receipt.get("reboot_performed") is not False
    ):
        raise ReleaseError("Release receipt contains invalid or unsupported runtime identity data.")

    expected_services = COMPONENTS[component_id]["services"]
    if receipt.get("service_actions") != expected_services:
        raise ReleaseError("Release receipt service actions do not match the approved runtime component.")
    backup = receipt.get("backup")
    backup_root = (
        "/var/backups/pan-tilt-gimbal-tft-migrations"
        if component_id == "legacy-tft-migration"
        else "/home/chenliangyu/pan-tilt-gimbal/releases/control-runtime-backups"
        if component_id == "gimbal-control-runtime"
        else "/var/backups/pan-tilt-gimbal-fan-api"
        if component_id == "fan-control"
        else "/var/backups/pan-tilt-gimbal-imu-observer"
        if component_id == "imu-observer"
        else "/var/backups/pan-tilt-gimbal-tft-status"
        if component_id == "tft-status-deployer"
        else "/var/backups/pan-tilt-gimbal-camera-stream"
        if component_id == "camera-stream"
        else HOST_JOURNAL_BACKUP_ROOT
        if component_id == "host-journal"
        else "/var/backups/pan-tilt-gimbal-panel"
    )
    backup_suffix = r"\.json" if component_id == "gimbal-control-runtime" else ""
    if (
        not isinstance(backup, dict)
        or set(backup) != {"known", "directory"}
        or backup.get("known") is not True
        or not isinstance(backup.get("directory"), str)
        or re.fullmatch(
            rf"{re.escape(backup_root)}/[0-9]{{8}}T[0-9]{{6}}Z-{receipt['release_id'][:12]}{backup_suffix}",
            backup["directory"],
        )
        is None
    ):
        raise ReleaseError("Release receipt does not identify a valid known migration backup.")
    safety = receipt.get("safety_receipts")
    expected_safety = HOST_JOURNAL_SAFETY_RECEIPTS if component_id == "host-journal" else {
        "api_service_unchanged": True,
        "control_service_unchanged": True,
        "other_services_unchanged": True,
        "camera_service_left_disabled": True,
        "recording_enabled": False,
        "can_or_motor_commands_sent": False,
    } if component_id == "camera-stream" else {
        "gpio17_unchanged": True,
        "can_or_motor_commands_sent": False,
        "cpu_fan_profile_preserved": True,
        "both_fan_groups_controlled_by_shared_service": True,
    } if component_id == "fan-control" else {
        "gpio17_unchanged": True,
        "temporary_experiments_stopped": False,
        "can_or_motor_commands_sent": False,
    }
    if safety != expected_safety:
        raise ReleaseError("Release receipt safety evidence is invalid.")


def _atomic_replace_receipt(
    path: Path,
    descriptor: int,
    original_stat: os.stat_result,
    original_content: bytes,
    updated_content: bytes,
) -> None:
    temporary_path: str | None = None
    temporary_fd = -1
    try:
        temporary_fd, temporary_path = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
        os.fchmod(temporary_fd, stat.S_IMODE(original_stat.st_mode) & 0o777)
        with os.fdopen(temporary_fd, "wb") as stream:
            temporary_fd = -1
            stream.write(updated_content)
            stream.flush()
            os.fsync(stream.fileno())

        _ensure_receipt_path_matches(path, original_stat)
        current_stat = os.fstat(descriptor)
        if (
            current_stat.st_dev != original_stat.st_dev
            or current_stat.st_ino != original_stat.st_ino
            or current_stat.st_size != original_stat.st_size
            or current_stat.st_mtime_ns != original_stat.st_mtime_ns
            or current_stat.st_ctime_ns != original_stat.st_ctime_ns
            or _read_descriptor(descriptor) != original_content
        ):
            raise ReleaseError("Release receipt contents changed during rollback; refusing to overwrite them.")
        _ensure_receipt_path_matches(path, original_stat)
        os.replace(temporary_path, path)
        temporary_path = None
        directory_flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0)
        directory_fd = os.open(path.parent, directory_flags)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    except ReleaseError:
        raise
    except OSError as error:
        raise ReleaseError(f"Could not atomically update release receipt {path}: {error}") from error
    finally:
        if temporary_fd >= 0:
            os.close(temporary_fd)
        if temporary_path is not None:
            try:
                os.unlink(temporary_path)
            except FileNotFoundError:
                pass


def rollback_release(receipt_path: Path, *, root: Path | None = None) -> dict[str, Any]:
    repository_root = (root or Path(__file__).resolve().parents[2]).resolve()
    descriptor, original_stat, original_content = _read_rollback_snapshot(receipt_path)
    try:
        try:
            receipt_value = json.loads(original_content.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            raise ReleaseError(f"Cannot read release receipt {receipt_path}: {error}") from error
        if not isinstance(receipt_value, dict):
            raise ReleaseError("Release receipt must contain a JSON object.")
        _validate_success_receipt(receipt_value)

        component_id = receipt_value["component_ids"][0]
        if component_id == "legacy-tft-migration":
            command = ["bash", str(repository_root / MIGRATION_DEPLOYER), "--rollback", receipt_value["release_id"]]
        elif component_id == "gimbal-control-runtime":
            wrapper_path = repository_root / CONTROL_RUNTIME_DEPLOYER
            engine_path = repository_root / CONTROL_RUNTIME_ENGINE
            if (
                not wrapper_path.is_file()
                or not os.access(wrapper_path, os.X_OK)
                or hashlib.sha256(wrapper_path.read_bytes()).hexdigest() != APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256
                or not engine_path.is_file()
                or hashlib.sha256(engine_path.read_bytes()).hexdigest() != APPROVED_CONTROL_RUNTIME_ENGINE_SHA256
            ):
                raise ReleaseError("Control-runtime rollback adapter files differ from their reviewed hashes.")
            command = [
                "bash",
                str(wrapper_path),
                "rollback",
                receipt_value["release_id"],
                receipt_value["commit"],
                "--backup",
                receipt_value["backup"]["directory"],
            ]
        elif component_id == "camera-stream":
            command = [
                "bash",
                str(repository_root / CAMERA_STREAM_DEPLOYER),
                "rollback",
                receipt_value["release_id"],
                "--backup",
                receipt_value["backup"]["directory"],
            ]
        elif component_id == "host-journal":
            command = host_journal_rollback_command(repository_root, receipt_value)
        elif component_id == "fan-control":
            wrapper_path = repository_root / FAN_CONTROL_DEPLOYER
            engine_path = repository_root / FAN_CONTROL_ENGINE
            if (
                not wrapper_path.is_file()
                or not os.access(wrapper_path, os.X_OK)
                or hashlib.sha256(wrapper_path.read_bytes()).hexdigest() != APPROVED_FAN_CONTROL_DEPLOYER_SHA256
                or not engine_path.is_file()
                or hashlib.sha256(engine_path.read_bytes()).hexdigest() != APPROVED_FAN_CONTROL_ENGINE_SHA256
            ):
                raise ReleaseError("Shared fan-control rollback adapter files differ from their reviewed hashes.")
            command = [
                "bash",
                str(wrapper_path),
                "rollback",
                receipt_value["release_id"],
                "-",
                "-",
                receipt_value["backup"]["directory"],
            ]
        elif component_id == "imu-observer":
            backup = receipt_value["backup"]["directory"]
            command = [
                "bash",
                str(repository_root / IMU_OBSERVER_DEPLOYER),
                "rollback",
                receipt_value["release_id"],
                "--backup",
                backup,
            ]
        elif component_id == "tft-status-deployer":
            remote_script = (
                "/opt/pan-tilt-gimbal-tft-display/releases/"
                f"{receipt_value['release_id']}/{TFT_STATUS_DEPLOYER}"
            )
            command = [
                "ssh",
                "-o",
                "BatchMode=yes",
                "-o",
                "ConnectTimeout=8",
                LYRA_TARGET,
                "sudo",
                "-n",
                "/usr/bin/python3",
                remote_script,
                "--remote",
                "rollback",
                receipt_value["release_id"],
            ]
        else:
            remote_script = (
                "/opt/pan-tilt-gimbal-panel/releases/"
                f"{receipt_value['release_id']}/tools/release/deploy_tailnet_panel.py"
            )
            command = [
                "ssh",
                "-o",
                "BatchMode=yes",
                "-o",
                "ConnectTimeout=8",
                LYRA_TARGET,
                "sudo",
                "-n",
                "/usr/bin/python3",
                remote_script,
                "--remote",
                "rollback",
                receipt_value["release_id"],
            ]
        try:
            completed = subprocess.run(
                command,
                cwd=repository_root,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
            )
        except OSError as error:
            label = ROLLBACK_COMPONENT_LABELS[component_id]
            raise ReleaseError(f"{label} rollback deployer could not be started: {error}") from error
        if completed.returncode != 0:
            stdout = _decode(completed.stdout) if isinstance(completed.stdout, bytes) else str(completed.stdout)
            stderr = _decode(completed.stderr) if isinstance(completed.stderr, bytes) else str(completed.stderr)
            label = ROLLBACK_COMPONENT_LABELS[component_id]
            raise ReleaseError(
                f"{label} rollback deployer failed; the local receipt was not changed.\n"
                + (stderr.strip() or stdout.strip())
            )

        if component_id == "legacy-tft-migration":
            expected_stdout = (
                "TFT_MIGRATION_ROLLED_BACK "
                f"release_id={receipt_value['release_id']} "
                "old_renderer=active runtime_panel=unchanged reboot_performed=no\n"
            ).encode("ascii")
            if not isinstance(completed.stdout, bytes) or completed.stdout != expected_stdout:
                actual_stdout = _decode(completed.stdout) if isinstance(completed.stdout, bytes) else repr(completed.stdout)
                raise ReleaseError(
                    "Legacy TFT rollback output was ambiguous; the local receipt was not changed.\n" + actual_stdout
                )
        elif component_id == "tailnet-panel":
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("Lyra panel rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("serve_restored") is not True
            ):
                raise ReleaseError("Lyra panel rollback output was ambiguous; receipt was not changed.")
        elif component_id == "tft-status-deployer":
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("TFT status rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("renderer_restored") is not True
                or rollback_result.get("gpio17_or_can_commands_sent") is not False
                or rollback_result.get("preserved_services_unchanged") is not True
            ):
                raise ReleaseError("TFT status rollback output was ambiguous; receipt was not changed.")
        elif component_id == "camera-stream":
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("Camera-stream rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("camera_files_restored") is not True
                or rollback_result.get("camera_service_state_restored") is not True
                or rollback_result.get("can_or_motor_commands_sent") is not False
            ):
                raise ReleaseError("Camera-stream rollback output was ambiguous; receipt was not changed.")
        elif component_id == "host-journal":
            check_host_journal_rollback_output(completed.stdout, receipt_value)
        elif component_id == "fan-control":
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("Shared fan-control rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("passed") is not True
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("gpio17_unchanged") is not True
                or rollback_result.get("can_or_motor_commands_sent") is not False
                or rollback_result.get("prior_fan_service_restored") is not True
                or rollback_result.get("cpu_settings_restored") is not True
                or rollback_result.get("preserved_services_restored") is not True
            ):
                raise ReleaseError("Shared fan-control rollback output was ambiguous; receipt was not changed.")
        elif component_id == "gimbal-control-runtime":
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("Control-runtime rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("gpio17_unchanged") is not True
                or rollback_result.get("imu_observer_restored") is not True
                or rollback_result.get("gpio17_or_can_commands_sent") is not False
            ):
                raise ReleaseError("Control-runtime rollback output was ambiguous; receipt was not changed.")
        else:
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("Lyra IMU observer rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("observer_restored") is not True
                or rollback_result.get("gpio17_or_can_commands_sent") is not False
            ):
                raise ReleaseError("Lyra IMU observer rollback output was ambiguous; receipt was not changed.")

        updated = dict(receipt_value)
        updated["status"] = "rolled_back"
        updated["rollback"] = {
            "rolled_back_at_utc": _now_utc(),
            "output_sha256": hashlib.sha256(completed.stdout).hexdigest(),
        }
        updated["receipt_sha256"] = _record_digest(updated, "receipt_sha256")
        updated_content = (json.dumps(updated, indent=2, sort_keys=True) + "\n").encode("utf-8")
        _atomic_replace_receipt(receipt_path, descriptor, original_stat, original_content, updated_content)
        stderr = _decode(completed.stderr) if isinstance(completed.stderr, bytes) else str(completed.stderr)
        return {"receipt": updated, "deployer_stdout": _decode(completed.stdout), "deployer_stderr": stderr}
    finally:
        os.close(descriptor)
