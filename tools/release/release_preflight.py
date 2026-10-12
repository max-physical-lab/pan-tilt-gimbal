"""Preflight loading and per-component preflight receipts."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any
if __package__:
    from .release_components import (
        CAMERA_STREAM_PREFLIGHT_CHECKS,
        CONTROL_RUNTIME_PREFLIGHT_CHECKS,
        FAN_CONTROL_PREFLIGHT_CHECKS,
        IMU_OBSERVER_PREFLIGHT_CHECKS,
        MIGRATION_PREFLIGHT_CHECKS,
        PREFLIGHT_SCHEMA,
        TAILNET_PANEL_PREFLIGHT_CHECKS,
        TFT_STATUS_PREFLIGHT_CHECKS,
    )
    from .release_helpers import ReleaseError, _now_utc, _record_digest
    from .release_host_journal import HOST_JOURNAL_PREFLIGHT_CHECKS
    from .release_manifest import _read_json, _selected_runtime_component, _validate_runtime_selection
    from .release_pins import LYRA_HOST, LYRA_TARGET, MAX_PREFLIGHT_AGE
else:
    from release_components import (
        CAMERA_STREAM_PREFLIGHT_CHECKS,
        CONTROL_RUNTIME_PREFLIGHT_CHECKS,
        FAN_CONTROL_PREFLIGHT_CHECKS,
        IMU_OBSERVER_PREFLIGHT_CHECKS,
        MIGRATION_PREFLIGHT_CHECKS,
        PREFLIGHT_SCHEMA,
        TAILNET_PANEL_PREFLIGHT_CHECKS,
        TFT_STATUS_PREFLIGHT_CHECKS,
    )
    from release_helpers import ReleaseError, _now_utc, _record_digest
    from release_host_journal import HOST_JOURNAL_PREFLIGHT_CHECKS
    from release_manifest import _read_json, _selected_runtime_component, _validate_runtime_selection
    from release_pins import LYRA_HOST, LYRA_TARGET, MAX_PREFLIGHT_AGE


def _load_preflight(path: Path, manifest: dict[str, Any], *, now: datetime | None = None) -> dict[str, Any]:
    preflight = _read_json(path, "preflight receipt")
    if preflight.get("schema") != PREFLIGHT_SCHEMA:
        raise ReleaseError("Unsupported preflight receipt schema.")
    if preflight.get("manifest_sha256") != manifest["manifest_sha256"]:
        raise ReleaseError("Preflight receipt is for a different release manifest.")
    selected_id = _validate_runtime_selection(manifest)
    if selected_id is None:
        raise ReleaseError("Preflight receipt does not match the sealed runtime component selection.")
    selected_component = _selected_runtime_component(manifest)
    if (
        preflight.get("component_id") != selected_id
        or preflight.get("selection_sha256") != manifest["runtime_selection"]["selection_sha256"]
        or preflight.get("ancillary_service_effects") != selected_component["ancillary_service_effects"]
    ):
        raise ReleaseError("Preflight receipt does not match the sealed runtime component selection.")
    supplied_digest = preflight.get("preflight_sha256")
    if not isinstance(supplied_digest, str) or _record_digest(preflight, "preflight_sha256") != supplied_digest:
        raise ReleaseError("Preflight receipt integrity check failed.")
    if preflight.get("host") != LYRA_HOST or preflight.get("target") != LYRA_TARGET:
        raise ReleaseError("Preflight receipt host does not match the allowlisted Lyra target.")
    if preflight.get("passed") is not True:
        raise ReleaseError("Preflight did not pass.")
    try:
        created = datetime.fromisoformat(str(preflight["created_at_utc"]).replace("Z", "+00:00"))
    except (KeyError, ValueError) as error:
        raise ReleaseError("Preflight receipt has an invalid timestamp.") from error
    current = now or datetime.now(timezone.utc)
    if created.tzinfo is None or created > current + timedelta(seconds=30) or current - created > MAX_PREFLIGHT_AGE:
        raise ReleaseError("Preflight receipt is stale or from the future.")
    checks = preflight.get("checks")
    component_id = preflight.get("component_id")
    expected_checks = {
        "legacy-tft-migration": MIGRATION_PREFLIGHT_CHECKS,
        "gimbal-control-runtime": CONTROL_RUNTIME_PREFLIGHT_CHECKS,
        "fan-control": FAN_CONTROL_PREFLIGHT_CHECKS,
        "tailnet-panel": TAILNET_PANEL_PREFLIGHT_CHECKS,
        "imu-observer": IMU_OBSERVER_PREFLIGHT_CHECKS,
        "tft-status-deployer": TFT_STATUS_PREFLIGHT_CHECKS,
        "camera-stream": CAMERA_STREAM_PREFLIGHT_CHECKS,
        "host-journal": HOST_JOURNAL_PREFLIGHT_CHECKS,
    }.get(component_id)
    if (
        expected_checks is None
        or not isinstance(checks, dict)
        or set(checks) != expected_checks
        or not all(value is True for value in checks.values())
    ):
        raise ReleaseError("Preflight receipt is missing a required passing check.")
    return preflight


def _migration_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "legacy-tft-migration"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one legacy TFT migration component.")
    return matches[0]


def _tailnet_panel_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "tailnet-panel"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one Lyra tailnet-panel component.")
    return matches[0]


def _fan_control_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "fan-control"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one shared fan-control component.")
    return matches[0]


def _imu_observer_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "imu-observer"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one IMU observer component.")
    return matches[0]


def _tft_status_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "tft-status-deployer"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one TFT status component.")
    return matches[0]


def _camera_stream_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "camera-stream"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one camera-stream component.")
    return matches[0]


def _host_journal_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "host-journal"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one host-journal component.")
    return matches[0]


def _control_runtime_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [item for item in manifest["components"] if item["id"] == "gimbal-control-runtime"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one gimbal-control-runtime component.")
    return matches[0]


def _preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "legacy-tft-migration",
        "passed": remote.get("passed") is True
        and set(checks) == MIGRATION_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "services": remote.get("services", {}),
        "gpio17_observed": remote.get("gpio17_observed", "unknown"),
        "runtime_panel_compatible": remote.get("runtime_panel_compatible", "unknown"),
        "temporary_experiment_observed": remote.get("temporary_experiment_observed", {}),
        "running_release_identity": "unknown",
        "running_release_identity_source": None,
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _tailnet_panel_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra panel preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "tailnet-panel",
        "passed": remote.get("passed") is True
        and set(checks) == TAILNET_PANEL_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "state": remote.get("state", {}),
        "tailnet_url": remote.get("tailnet_url"),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _imu_observer_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra IMU observer preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "imu-observer",
        "passed": remote.get("passed") is True
        and set(checks) == IMU_OBSERVER_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "state": remote.get("state", {}),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _tft_status_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra TFT status preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "tft-status-deployer",
        "passed": remote.get("passed") is True
        and set(checks) == TFT_STATUS_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "state": remote.get("state", {}),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _camera_stream_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra camera-stream preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "camera-stream",
        "passed": remote.get("passed") is True
        and set(checks) == CAMERA_STREAM_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "state": remote.get("state", {}),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _host_journal_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra host-journal preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "host-journal",
        "passed": remote.get("passed") is True
        and set(checks) == HOST_JOURNAL_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "state": remote.get("state", {}),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _control_runtime_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra control-runtime preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "gimbal-control-runtime",
        "passed": remote.get("passed") is True
        and set(checks) == CONTROL_RUNTIME_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "evidence": remote.get("evidence", {}),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _fan_control_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra shared fan-control preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "fan-control",
        "passed": remote.get("passed") is True
        and set(checks) == FAN_CONTROL_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "evidence": remote.get("evidence", {}),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt
