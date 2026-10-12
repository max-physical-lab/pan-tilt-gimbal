"""Post-deployment manifest and runtime-state verification."""

from __future__ import annotations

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
    from .release_git import GitRepository
    from .release_helpers import ReleaseError
    from .release_host_journal_ops import _run_host_journal_adapter
    from .release_manifest import _runtime_components_for_operation, revalidate_manifest
    from .release_pins import LYRA_HOST, LYRA_TARGET
    from .release_preflight import (
        _camera_stream_component,
        _camera_stream_preflight_receipt,
        _control_runtime_component,
        _control_runtime_preflight_receipt,
        _fan_control_component,
        _fan_control_preflight_receipt,
        _host_journal_component,
        _host_journal_preflight_receipt,
        _imu_observer_component,
        _imu_observer_preflight_receipt,
        _migration_component,
        _preflight_receipt,
        _tailnet_panel_component,
        _tailnet_panel_preflight_receipt,
        _tft_status_component,
        _tft_status_preflight_receipt,
    )
    from .release_remote import _run_remote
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
    from release_git import GitRepository
    from release_helpers import ReleaseError
    from release_host_journal_ops import _run_host_journal_adapter
    from release_manifest import _runtime_components_for_operation, revalidate_manifest
    from release_pins import LYRA_HOST, LYRA_TARGET
    from release_preflight import (
        _camera_stream_component,
        _camera_stream_preflight_receipt,
        _control_runtime_component,
        _control_runtime_preflight_receipt,
        _fan_control_component,
        _fan_control_preflight_receipt,
        _host_journal_component,
        _host_journal_preflight_receipt,
        _imu_observer_component,
        _imu_observer_preflight_receipt,
        _migration_component,
        _preflight_receipt,
        _tailnet_panel_component,
        _tailnet_panel_preflight_receipt,
        _tft_status_component,
        _tft_status_preflight_receipt,
    )
    from release_remote import _run_remote


def verify_release(root: Path, manifest: dict[str, Any], *, preflight: bool = False) -> dict[str, Any]:
    revalidate_manifest(root, manifest, check_dirty=preflight, for_verify=not preflight)
    runtime_components = _runtime_components_for_operation(manifest, require_selection=preflight)
    if not runtime_components:
        return {
            "schema": "pan-tilt-gimbal.release-verification.v1",
            "manifest_sha256": manifest["manifest_sha256"],
            "passed": True,
            "components": [],
            "note": "Manifest has no runtime services.",
        }

    if preflight:
        if len(runtime_components) != 1 or runtime_components[0]["id"] not in {
            "legacy-tft-migration",
            "gimbal-control-runtime",
            "fan-control",
            "tailnet-panel",
            "imu-observer",
            "tft-status-deployer",
            "camera-stream",
            "host-journal",
        }:
            raise ReleaseError("Preflight requires exactly one supported Lyra runtime component.")
        if GitRepository(root).head() != manifest["commit"]:
            raise ReleaseError("Preflight requires the candidate commit to remain checked-out HEAD.")
        component = (
            _migration_component(manifest)
            if runtime_components[0]["id"] == "legacy-tft-migration"
            else _control_runtime_component(manifest)
            if runtime_components[0]["id"] == "gimbal-control-runtime"
            else _fan_control_component(manifest)
            if runtime_components[0]["id"] == "fan-control"
            else _tailnet_panel_component(manifest)
            if runtime_components[0]["id"] == "tailnet-panel"
            else _camera_stream_component(manifest)
            if runtime_components[0]["id"] == "camera-stream"
            else _host_journal_component(manifest)
            if runtime_components[0]["id"] == "host-journal"
            else _imu_observer_component(manifest)
            if runtime_components[0]["id"] == "imu-observer"
            else _tft_status_component(manifest)
        )
        if not component["apply_supported"]:
            raise ReleaseError(
                "Runtime component is not eligible for preflight: " + "; ".join(component["refusal_reasons"])
            )
        release_id = _release_id(component, manifest["commit"])
        if component["id"] == "legacy-tft-migration":
            remote = _run_remote(LYRA_TARGET, "preflight", release_id)
            result = _preflight_receipt(manifest, remote)
        elif component["id"] == "gimbal-control-runtime":
            remote = _run_control_runtime_adapter(root, "preflight", component, manifest["commit"])
            result = _control_runtime_preflight_receipt(manifest, remote)
        elif component["id"] == "fan-control":
            remote = _run_fan_control_adapter(root, "preflight", component, manifest["commit"])
            result = _fan_control_preflight_receipt(manifest, remote)
        elif component["id"] == "camera-stream":
            remote = _run_camera_stream_adapter(root, "preflight", component, manifest["commit"])
            result = _camera_stream_preflight_receipt(manifest, remote)
        elif component["id"] == "host-journal":
            remote = _run_host_journal_adapter(root, "preflight", component, manifest["commit"])
            result = _host_journal_preflight_receipt(manifest, remote)
        else:
            if component["id"] == "tailnet-panel":
                remote = _run_tailnet_panel_adapter(root, "preflight", component, manifest["commit"])
                result = _tailnet_panel_preflight_receipt(manifest, remote)
            elif component["id"] == "imu-observer":
                remote = _run_imu_observer_adapter(root, "preflight", component, manifest["commit"])
                result = _imu_observer_preflight_receipt(manifest, remote)
            else:
                remote = _run_tft_status_adapter(root, "preflight", component, manifest["commit"])
                result = _tft_status_preflight_receipt(manifest, remote)
        result["passed"] = result["passed"] and component["apply_supported"]
        return result

    output_components: list[dict[str, Any]] = []
    all_passed = True
    for component in runtime_components:
        if component["id"] == "legacy-tft-migration":
            release_id = _release_id(component, manifest["commit"])
            remote = _run_remote(LYRA_TARGET, "verify", release_id)
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": release_id,
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "services": remote.get("services", {}),
                "running_release_identity": remote.get("running_release_identity", "unknown"),
                "running_release_identity_source": remote.get("running_release_identity_source"),
                "process_id": remote.get("process_id", "unknown"),
                "status_release_id_cross_check": remote.get("status_release_id_cross_check", "unknown"),
                "runtime_panel_compatible": remote.get("runtime_panel_compatible", "unknown"),
                "boot_persistence_verified": remote.get("boot_persistence_verified") is True,
                "backup_dir": remote.get("backup_dir"),
                "rollback_backup_checks": remote.get("rollback_backup_checks", {}),
                "rollback_supported": remote.get("rollback_supported") is True,
            }
        elif component["id"] == "gimbal-control-runtime":
            remote = _run_control_runtime_adapter(root, "verify", component, manifest["commit"])
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "running_release_identity": remote.get("process", {}),
                "api_status": remote.get("api_status", {}),
                "services": remote.get("services", {}),
                "can_holder_roles": remote.get("can_holder_roles", {}),
                "rollback_supported": remote.get("rollback_supported") is True,
            }
        elif component["id"] == "fan-control":
            remote = _run_fan_control_adapter(root, "verify", component, manifest["commit"])
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "running_release_identity": remote.get("evidence", {}).get("runtime_release", {}),
                "fan_status": {
                    "pi_board": remote.get("evidence", {}).get("board_fan", {}),
                    "nidec_pair": remote.get("evidence", {}).get("nidec_fan", {}),
                    "nidec_pwm": remote.get("evidence", {}).get("pwm", {}),
                    "configured_pins": remote.get("evidence", {}).get("configured_pins", {}),
                    "pending_reboot_reasons": remote.get("evidence", {}).get("pending_reboot_reasons", []),
                },
                "motor_api": remote.get("evidence", {}).get("motor_api", {}),
                "gpio17": remote.get("evidence", {}).get("gpio17", {}),
                "preserved_services": remote.get("evidence", {}).get("preserved_services", {}),
                "rollback_supported": remote.get("rollback_supported") is True,
            }
        elif component["id"] == "tailnet-panel":
            remote = _run_tailnet_panel_adapter(root, "verify", component, manifest["commit"])
            remote_rollback_supported = remote.get("rollback_supported")
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "running_release_identity": remote.get("process", {}),
                "tailnet_url": remote.get("tailnet_url"),
                "rollback_supported": remote_rollback_supported if type(remote_rollback_supported) is bool else None,
            }
        elif component["id"] == "imu-observer":
            remote = _run_imu_observer_adapter(root, "verify", component, manifest["commit"])
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "running_release_identity": remote.get("evidence", {}).get("runtime_status", {}).get("runtime_release", {}),
                "sample_stream": remote.get("evidence", {}).get("sse_probe", {}),
                "preserved_services": remote.get("evidence", {}).get("preserved_services", {}),
            }
        elif component["id"] == "tft-status-deployer":
            remote = _run_tft_status_adapter(root, "verify", component, manifest["commit"])
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "running_release_identity": remote.get("runtime_release", {}),
                "preserved_services": remote.get("preserved_services", {}),
                "gpio17_unchanged": remote.get("gpio17_unchanged"),
                "framebuffer_writer_pids": remote.get("framebuffer_writer_pids", []),
                "fbcon_parameter_effective": remote.get("fbcon_parameter_effective"),
                "reboot_required": remote.get("reboot_required"),
                "backup_directory": remote.get("backup_directory"),
                "rollback_supported": remote.get("rollback_supported") is True,
            }
        elif component["id"] == "camera-stream":
            remote = _run_camera_stream_adapter(root, "verify", component, manifest["commit"])
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "state": remote.get("state", {}),
                "backup_directory": remote.get("backup_directory"),
                "rollback_supported": remote.get("rollback_supported") is True,
            }
        elif component["id"] == "host-journal":
            remote = _run_host_journal_adapter(root, "verify", component, manifest["commit"])
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "state": remote.get("state", {}),
                "backup_directory": remote.get("backup_directory"),
                "rollback_supported": remote.get("rollback_supported") is True,
            }
        else:
            services = component["services"]
            if any(service["host"] != LYRA_HOST for service in services):
                raise ReleaseError(f"No read-only verifier is registered for host {component['host']}.")
            units = sorted({service["unit"] for service in services})
            remote = _run_remote(LYRA_TARGET, "snapshot", "", units)
            states = remote.get("services", {})
            report = {
                "id": component["id"],
                "host": component["host"],
                "passed": False,
                "services": states,
                "running_release_identity": remote.get("running_release_identity", {}),
                "note": "Service state is reported read-only; no component health probe is registered.",
            }
        all_passed = all_passed and report["passed"]
        output_components.append(report)

    return {
        "schema": "pan-tilt-gimbal.release-verification.v1",
        "manifest_sha256": manifest["manifest_sha256"],
        "passed": all_passed,
        "components": output_components,
    }
