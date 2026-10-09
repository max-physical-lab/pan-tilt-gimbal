"""Apply orchestration and per-component staged deployment."""

from __future__ import annotations

import json
import os
import re
import subprocess
import tempfile
from pathlib import Path
from typing import Any
if __package__:
    from .release_adapters import (
        _release_id,
        _run_camera_stream_adapter,
        _run_control_runtime_adapter,
        _run_fan_control_adapter,
        _run_imu_observer_adapter,
        _run_tailnet_panel_adapter,
        _run_tft_status_adapter,
    )
    from .release_components import (
        CAMERA_STREAM_PRESERVED_SERVICES,
        CAMERA_STREAM_RUNTIME_CHECKS,
        COMPONENT_ANCILLARY_SERVICE_EFFECTS,
        CONTROL_RUNTIME_RUNTIME_CHECKS,
        FAN_CONTROL_PRESERVED_SERVICES,
        FAN_CONTROL_RUNTIME_CHECKS,
        IMU_OBSERVER_PRESERVED_SERVICES,
        IMU_OBSERVER_RUNTIME_CHECKS,
        RECEIPT_SCHEMA,
        TAILNET_PANEL_PRESERVED_SERVICES,
        TAILNET_PANEL_RUNTIME_CHECKS,
        TFT_STATUS_PRESERVED_SERVICES,
        TFT_STATUS_RUNTIME_CHECKS,
    )
    from .release_git import GitRepository
    from .release_helpers import ReleaseError, _decode, _now_utc, _record_digest
    from .release_manifest import _runtime_components_for_operation, _validate_runtime_selection, revalidate_manifest
    from .release_paths import (
        CAMERA_STREAM_ARTIFACTS,
        CONTROL_RUNTIME_ARTIFACTS,
        FAN_CONTROL_ARTIFACTS,
        IMU_OBSERVER_ARTIFACTS,
        TFT_STATUS_ARTIFACTS,
    )
    from .release_pins import (
        APPROVED_MIGRATION_DEPLOYER_SHA256,
        APPROVED_TAILNET_PANEL_DEPLOYER_SHA256,
        LYRA_TARGET,
        MIGRATION_DEPLOYER,
        SHA256_RE,
        TAILNET_PANEL_DEPLOYER,
    )
    from .release_preflight import (
        _camera_stream_component,
        _control_runtime_component,
        _fan_control_component,
        _imu_observer_component,
        _load_preflight,
        _migration_component,
        _tailnet_panel_component,
        _tft_status_component,
    )
else:
    from release_adapters import (
        _release_id,
        _run_camera_stream_adapter,
        _run_control_runtime_adapter,
        _run_fan_control_adapter,
        _run_imu_observer_adapter,
        _run_tailnet_panel_adapter,
        _run_tft_status_adapter,
    )
    from release_components import (
        CAMERA_STREAM_PRESERVED_SERVICES,
        CAMERA_STREAM_RUNTIME_CHECKS,
        COMPONENT_ANCILLARY_SERVICE_EFFECTS,
        CONTROL_RUNTIME_RUNTIME_CHECKS,
        FAN_CONTROL_PRESERVED_SERVICES,
        FAN_CONTROL_RUNTIME_CHECKS,
        IMU_OBSERVER_PRESERVED_SERVICES,
        IMU_OBSERVER_RUNTIME_CHECKS,
        RECEIPT_SCHEMA,
        TAILNET_PANEL_PRESERVED_SERVICES,
        TAILNET_PANEL_RUNTIME_CHECKS,
        TFT_STATUS_PRESERVED_SERVICES,
        TFT_STATUS_RUNTIME_CHECKS,
    )
    from release_git import GitRepository
    from release_helpers import ReleaseError, _decode, _now_utc, _record_digest
    from release_manifest import _runtime_components_for_operation, _validate_runtime_selection, revalidate_manifest
    from release_paths import (
        CAMERA_STREAM_ARTIFACTS,
        CONTROL_RUNTIME_ARTIFACTS,
        FAN_CONTROL_ARTIFACTS,
        IMU_OBSERVER_ARTIFACTS,
        TFT_STATUS_ARTIFACTS,
    )
    from release_pins import (
        APPROVED_MIGRATION_DEPLOYER_SHA256,
        APPROVED_TAILNET_PANEL_DEPLOYER_SHA256,
        LYRA_TARGET,
        MIGRATION_DEPLOYER,
        SHA256_RE,
        TAILNET_PANEL_DEPLOYER,
    )
    from release_preflight import (
        _camera_stream_component,
        _control_runtime_component,
        _fan_control_component,
        _imu_observer_component,
        _load_preflight,
        _migration_component,
        _tailnet_panel_component,
        _tft_status_component,
    )


def _atomic_write_new(path: Path, content: bytes, mode: int = 0o600) -> None:
    if not path.parent.is_dir():
        raise ReleaseError(f"Receipt parent directory does not exist: {path.parent}")
    descriptor = -1
    temporary_path: str | None = None
    try:
        descriptor, temporary_path = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
        os.fchmod(descriptor, mode)
        with os.fdopen(descriptor, "wb") as stream:
            descriptor = -1
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
        os.link(temporary_path, path)
    except OSError as error:
        raise ReleaseError(f"Refusing to overwrite or incompletely write receipt {path}: {error}") from error
    finally:
        if descriptor >= 0:
            os.close(descriptor)
        if temporary_path is not None:
            try:
                os.unlink(temporary_path)
            except FileNotFoundError:
                pass


def _apply_tailnet_panel_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _tailnet_panel_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("Lyra panel apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "tailnet-panel":
        raise ReleaseError("Lyra panel apply requires exactly one runtime component and no mixed service release.")
    if not component["transfer_artifacts"]:
        raise ReleaseError("Manifest contains no allowlisted Lyra panel artifacts.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "tailnet-panel":
        raise ReleaseError("Preflight receipt is not for the Lyra tailnet panel.")
    if preflight.get("tailnet_url") != "https://lyra-monitor.tail8c391d.ts.net":
        raise ReleaseError("Preflight receipt does not identify the approved tailnet URL.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    deployer = component.get("deployer")
    if (
        not isinstance(deployer, dict)
        or deployer.get("path") != TAILNET_PANEL_DEPLOYER
        or deployer.get("sha256") != APPROVED_TAILNET_PANEL_DEPLOYER_SHA256
    ):
        raise ReleaseError("Lyra panel deployer is absent or does not match the reviewed hash.")
    payload = _run_tailnet_panel_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or payload.get("tailnet_url") != "https://lyra-monitor.tail8c391d.ts.net"
        or not isinstance(checks, dict)
        or set(checks) != TAILNET_PANEL_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
    ):
        raise ReleaseError(
            "Lyra panel deployer returned success without the exact verified runtime receipt; "
            "deployment state requires read-only verification."
        )
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/var/backups/pan-tilt-gimbal-panel/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}",
            backup_directory,
        )
        is None
    ):
        raise ReleaseError("Lyra panel deployer returned no valid rollback backup directory.")
    preserved_services = payload.get("preserved_services")
    if not isinstance(preserved_services, dict) or set(preserved_services) != TAILNET_PANEL_PRESERVED_SERVICES:
        raise ReleaseError("Lyra panel deployer returned an incomplete unaffected-service snapshot.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["tailnet-panel"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "temporary_experiments_stopped": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def _apply_fan_control_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _fan_control_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("Shared fan-control apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "fan-control":
        raise ReleaseError("Fan-control apply requires exactly one runtime component and no mixed service release.")
    if [item.get("path") for item in component["transfer_artifacts"]] != list(FAN_CONTROL_ARTIFACTS):
        raise ReleaseError("Manifest does not contain the exact shared fan-control artifact closure.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "fan-control":
        raise ReleaseError("Preflight receipt is not for the shared fan-control component.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    payload = _run_fan_control_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or payload.get("gpio17_or_can_commands_sent") is not False
        or payload.get("reboot_performed") is not False
        or payload.get("boot_persistence_verified") is not False
        or not isinstance(checks, dict)
        or set(checks) != FAN_CONTROL_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
    ):
        failed_checks = sorted(key for key, value in checks.items() if value is not True) if isinstance(checks, dict) else None
        raise ReleaseError(
            "Lyra fan adapter returned success without the exact cooling, open-drain PWM, motor-state-preservation, "
            "and service-interference receipt. "
            + json.dumps({"failed_checks": failed_checks, "error": str(payload.get("error", ""))[:500]}, sort_keys=True)
        )
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/var/backups/pan-tilt-gimbal-fan-api/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}",
            backup_directory,
        ) is None
    ):
        raise ReleaseError("Lyra fan adapter returned no valid rollback backup directory.")
    preserved = payload.get("preserved_services")
    if not isinstance(preserved, dict) or set(preserved) != FAN_CONTROL_PRESERVED_SERVICES:
        raise ReleaseError("Lyra fan adapter returned an incomplete preserved-service snapshot.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["fan-control"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "can_or_motor_commands_sent": False,
            "cpu_fan_profile_preserved": True,
            "both_fan_groups_controlled_by_shared_service": True,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def _apply_control_runtime_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _control_runtime_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("Gimbal control-runtime apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "gimbal-control-runtime":
        raise ReleaseError("Control-runtime apply requires exactly one runtime component and no mixed service release.")
    if [item.get("path") for item in component["transfer_artifacts"]] != list(CONTROL_RUNTIME_ARTIFACTS):
        raise ReleaseError("Manifest does not contain the exact monolithic control-runtime artifact set.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "gimbal-control-runtime":
        raise ReleaseError("Preflight receipt is not for the gimbal control-runtime component.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    payload = _run_control_runtime_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or payload.get("gpio17_or_can_commands_sent") is not False
        or not isinstance(checks, dict)
        or set(checks) != CONTROL_RUNTIME_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
    ):
        failed_checks = (
            sorted(key for key, value in checks.items() if value is not True)
            if isinstance(checks, dict)
            else None
        )
        adapter_diagnostic = {
            "status": payload.get("status"),
            "error": str(payload.get("error", ""))[:500],
            "failed_checks": failed_checks,
            "recovery": payload.get("recovery") if isinstance(payload.get("recovery"), dict) else None,
        }
        raise ReleaseError(
            "Lyra control-runtime adapter returned success without the exact process, GPIO17, CAN-owner, "
            "and service-preservation receipt; deployment state requires read-only verification. "
            + json.dumps(adapter_diagnostic, sort_keys=True)
        )
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/home/chenliangyu/pan-tilt-gimbal/releases/control-runtime-backups/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}\.json",
            backup_directory,
        ) is None
    ):
        raise ReleaseError("Lyra control-runtime adapter returned no valid rollback backup path.")

    panel_effect = component["ancillary_service_effects"]
    services_before = payload.get("services_before")
    services_after = payload.get("services_after")
    if (
        panel_effect != COMPONENT_ANCILLARY_SERVICE_EFFECTS["gimbal-control-runtime"]
        or payload.get("panel_restored") is not True
        or not isinstance(services_before, dict)
        or not isinstance(services_after, dict)
    ):
        raise ReleaseError("Control-runtime adapter did not prove its declared ancillary panel lifecycle effect.")
    panel_unit = panel_effect[0]["unit"]
    panel_before = services_before.get(panel_unit)
    panel_after = services_after.get(panel_unit)
    active_before = panel_before.get("active") if isinstance(panel_before, dict) else None
    active_after = panel_after.get("active") if isinstance(panel_after, dict) else None
    if (
        active_before not in {"active", "inactive"}
        or active_after != active_before
        or not checks.get("panel_service_restored")
    ):
        raise ReleaseError("Control-runtime adapter could not verify the panel's pre-release state was restored.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["gimbal-control-runtime"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "ancillary_effect_receipts": [
            {
                **panel_effect[0],
                "verified": True,
                "active_before": active_before,
                "active_after": active_after,
            }
        ],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "temporary_experiments_stopped": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def _apply_imu_observer_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _imu_observer_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("IMU observer apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "imu-observer":
        raise ReleaseError("IMU observer apply requires exactly one runtime component and no mixed service release.")
    if len(component["transfer_artifacts"]) != len(IMU_OBSERVER_ARTIFACTS):
        raise ReleaseError("Manifest does not contain the complete IMU observer release artifact set.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "imu-observer":
        raise ReleaseError("Preflight receipt is not for the IMU observer.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    payload = _run_imu_observer_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or not isinstance(checks, dict)
        or set(checks) != IMU_OBSERVER_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
        or payload.get("gpio17_or_can_commands_sent") is not False
    ):
        raise ReleaseError(
            "Lyra observer adapter returned success without the exact 52 Hz stream and non-interference receipt; "
            "deployment state requires read-only verification."
        )
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/var/backups/pan-tilt-gimbal-imu-observer/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}",
            backup_directory,
        ) is None
    ):
        raise ReleaseError("Lyra IMU observer adapter returned no valid rollback backup directory.")
    preserved_services = payload.get("preserved_services")
    if not isinstance(preserved_services, dict) or set(preserved_services) != IMU_OBSERVER_PRESERVED_SERVICES:
        raise ReleaseError("Lyra IMU observer adapter returned an incomplete preserved-service snapshot.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["imu-observer"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "temporary_experiments_stopped": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def _apply_tft_status_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _tft_status_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("TFT status apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "tft-status-deployer":
        raise ReleaseError("TFT status apply requires exactly one runtime component and no mixed service release.")
    if len(component["transfer_artifacts"]) != len(TFT_STATUS_ARTIFACTS):
        raise ReleaseError("Manifest does not contain the complete TFT status release artifact set.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "tft-status-deployer":
        raise ReleaseError("Preflight receipt is not for the TFT status renderer.")

    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    payload = _run_tft_status_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or payload.get("gpio17_unchanged") is not True
        or payload.get("can_or_motor_commands_sent") is not False
        or not isinstance(checks, dict)
        or set(checks) != TFT_STATUS_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
    ):
        raise ReleaseError(
            "TFT status adapter returned success without the exact screen-frame and non-interference receipt; "
            "deployment state requires read-only verification."
        )
    boot_console_isolation = payload.get("boot_console_isolation")
    if not isinstance(boot_console_isolation, dict) or set(boot_console_isolation) != {
        "parameter",
        "persisted",
        "effective_this_boot",
        "reboot_required",
        "cmdline_before_sha256",
        "cmdline_after_sha256",
    }:
        raise ReleaseError("TFT status adapter returned no valid boot-console isolation receipt.")
    if (
        boot_console_isolation.get("parameter") != "fbcon=map:1"
        or boot_console_isolation.get("persisted") is not True
        or type(boot_console_isolation.get("effective_this_boot")) is not bool
        or type(boot_console_isolation.get("reboot_required")) is not bool
        or boot_console_isolation["reboot_required"] != (not boot_console_isolation["effective_this_boot"])
        or any(
            not isinstance(boot_console_isolation.get(key), str)
            or not SHA256_RE.fullmatch(boot_console_isolation[key])
            for key in ("cmdline_before_sha256", "cmdline_after_sha256")
        )
    ):
        raise ReleaseError("TFT status adapter returned an inconsistent boot-console isolation receipt.")
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/var/backups/pan-tilt-gimbal-tft-status/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}",
            backup_directory,
        ) is None
    ):
        raise ReleaseError("TFT status adapter returned no valid rollback backup directory.")
    preserved_services = payload.get("preserved_services")
    if not isinstance(preserved_services, dict) or set(preserved_services) != TFT_STATUS_PRESERVED_SERVICES:
        raise ReleaseError("TFT status adapter returned an incomplete preserved-service snapshot.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["tft-status-deployer"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "boot_console_isolation": boot_console_isolation,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "temporary_experiments_stopped": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def _apply_camera_stream_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _camera_stream_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("Camera-stream apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "camera-stream":
        raise ReleaseError("Camera-stream apply requires exactly one runtime component and no mixed service release.")
    if [item.get("path") for item in component["transfer_artifacts"]] != list(CAMERA_STREAM_ARTIFACTS):
        raise ReleaseError("Manifest does not contain the exact camera unit and configuration artifact set.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "camera-stream":
        raise ReleaseError("Preflight receipt is not for the camera-stream component.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    payload = _run_camera_stream_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or payload.get("reboot_performed") is not False
        or payload.get("recording_enabled") is not False
        or payload.get("can_or_motor_commands_sent") is not False
        or not isinstance(checks, dict)
        or set(checks) != CAMERA_STREAM_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
    ):
        raise ReleaseError(
            "Camera-stream adapter returned success without the exact disabled-service, Tailnet-only, "
            "recording-off, and non-interference receipt; deployment state requires read-only verification."
        )
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/var/backups/pan-tilt-gimbal-camera-stream/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}",
            backup_directory,
        ) is None
    ):
        raise ReleaseError("Camera-stream adapter returned no valid rollback backup directory.")
    preserved = payload.get("preserved_services")
    if not isinstance(preserved, dict) or set(preserved) != CAMERA_STREAM_PRESERVED_SERVICES:
        raise ReleaseError("Camera-stream adapter returned an incomplete preserved-service snapshot.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["camera-stream"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "api_service_unchanged": True,
            "control_service_unchanged": True,
            "other_services_unchanged": True,
            "camera_service_left_disabled": True,
            "recording_enabled": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def apply_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    revalidate_manifest(root, manifest, check_dirty=True)
    git = GitRepository(root)
    if git.head() != manifest["commit"]:
        raise ReleaseError("Apply requires the candidate commit to be the checked-out HEAD.")
    if manifest["non_head_override"]:
        raise ReleaseError("A non-HEAD plan is read-only and cannot be applied.")
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "gimbal-control-runtime":
        return _apply_control_runtime_release(root, manifest, preflight_path, receipt_path)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "fan-control":
        return _apply_fan_control_release(root, manifest, preflight_path, receipt_path)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "tailnet-panel":
        return _apply_tailnet_panel_release(root, manifest, preflight_path, receipt_path)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "imu-observer":
        return _apply_imu_observer_release(root, manifest, preflight_path, receipt_path)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "tft-status-deployer":
        return _apply_tft_status_release(root, manifest, preflight_path, receipt_path)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "camera-stream":
        return _apply_camera_stream_release(root, manifest, preflight_path, receipt_path)
    component = _migration_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("Apply is not supported: " + "; ".join(component["refusal_reasons"]))
    selected_id = _validate_runtime_selection(manifest)
    if selected_id != "legacy-tft-migration":
        raise ReleaseError("Selected runtime component has no registered apply adapter: " + str(selected_id))
    if not component["transfer_artifacts"]:
        raise ReleaseError("Manifest contains no allowlisted transfer artifacts.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "legacy-tft-migration":
        raise ReleaseError("Preflight receipt is not for the legacy TFT migration.")
    if preflight.get("checks", {}).get("migration_lock_clear") is not True:
        raise ReleaseError("A conflicting TFT migration lock was observed.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    deployer = component.get("deployer")
    if not isinstance(deployer, dict) or deployer.get("path") != MIGRATION_DEPLOYER:
        raise ReleaseError("Manifest does not name the dedicated legacy TFT migration deployer.")
    if deployer.get("sha256") != APPROVED_MIGRATION_DEPLOYER_SHA256:
        raise ReleaseError("Dedicated migration deployer hash is not allowlisted.")

    release_id = _release_id(component, manifest["commit"])
    completed = subprocess.run(
        ["bash", str(root / MIGRATION_DEPLOYER), LYRA_TARGET],
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    if completed.returncode:
        raise ReleaseError(
            "Dedicated migration deployer refused or failed; no success receipt was written.\n"
            + (stderr.strip() or stdout.strip())
        )
    success = re.search(rf"^TFT_MIGRATION_RUNTIME_OK release_id={re.escape(release_id)}(?:\s|$)", stdout, re.MULTILINE)
    backup = re.search(
        r"^PERSISTENCE_PENDING reboot_required=yes reboot_performed=no backup=(/var/backups/pan-tilt-gimbal-tft-migrations/[0-9]{8}T[0-9]{6}Z-[0-9a-f]{12})$",
        stdout,
        re.MULTILINE,
    )
    untouched = re.search(r"^UNTOUCHED .* GPIO17=unchanged$", stdout, re.MULTILINE)
    if not success or not backup or not backup.group(1).endswith(f"-{release_id[:12]}") or not untouched:
        raise ReleaseError(
            "Migration returned success without the expected release, backup, and safety receipts; "
            "deployment state requires read-only verification.\n" + stdout.strip()
        )

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["legacy-tft-migration"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup.group(1)},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "temporary_experiments_stopped": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_stdout": stdout, "deployer_stderr": stderr}
