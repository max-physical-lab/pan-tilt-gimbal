"""Control-runtime manifest, verify and apply gates."""

from __future__ import annotations

import hashlib
import json
from copy import deepcopy
from pathlib import Path
from unittest.mock import patch

import pytest
from gimbal_release_support import make_control_runtime_git, make_panel_and_control_git, seal_receipt
from release_namespace import patch_release, set_release
from tools.release import (
    gimbal_release as release,
    release_adapters,
    release_apply,
    release_components,
    release_helpers,
    release_manifest,
    release_paths,
    release_pins,
    release_rollback,
    release_verify,
)


def test_control_runtime_manifest_pins_exact_monolithic_artifacts_and_service(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, wrapper, engine = make_control_runtime_git()
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256", hashlib.sha256(wrapper).hexdigest())
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_ENGINE_SHA256", hashlib.sha256(engine).hexdigest())

    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-30T00:00:00Z")
    component = next(item for item in manifest["components"] if item["id"] == "gimbal-control-runtime")

    assert component["apply_supported"] is True
    assert [item["path"] for item in component["transfer_artifacts"]] == list(release_paths.CONTROL_RUNTIME_ARTIFACTS)
    assert component["deployer"] == {
        "path": release_pins.CONTROL_RUNTIME_DEPLOYER,
        "mode": "100755",
        "sha256": hashlib.sha256(wrapper).hexdigest(),
    }
    assert component["adapter_engine"] == {
        "path": release_pins.CONTROL_RUNTIME_ENGINE,
        "mode": "100644",
        "sha256": hashlib.sha256(engine).hexdigest(),
    }
    assert component["services"] == [release_helpers._service("pan-tilt-gimbal-api.service", "restart")]
    assert set(component["changed_paths"]) == {
        "src/gimbalctl/motion/axis_calibration.py",
        "src/gimbalctl/motion/speed_units.py",
        "src/gimbalctl/motion/runtime.py",
        "src/gimbalctl/motion/runtime_model.py",
        "src/gimbalctl/motion/runtime_configuration.py",
        "src/gimbalctl/motion/runtime_references.py",
        "src/gimbalctl/motion/runtime_execution.py",
        "src/gimbalctl/motion/runtime_feedback_cycles.py",
        "src/gimbalctl/motion/runtime_telemetry.py",
        "src/gimbalctl/motion/runtime_diagnostics.py",
        "src/gimbalctl/motion/position_controller.py",
        "src/gimbalctl/motion/coordinated_path_planning.py",
        "src/gimbalctl/motion/axis_profiles.py",
        "src/gimbalctl/motion/position_feedback.py",
        "src/gimbalctl/motion/position_coordinates.py",
        "src/gimbalctl/motion/snapshot.py",
        "src/gimbalctl/motion/operator_path.py",
        "src/gimbalctl/motion/pointing_geometry.py",
        "tools/control_runtime/control_event_journal.py",
        "tools/control_runtime/speed_motion_trace.py",
        "tools/control_runtime/speed_lease_registry.py",
        "tools/control_runtime/motor_power_service.py",
        "tools/gimbal_control_api.py",
        "tools/control_runtime/state_constants.py",
        "tools/control_runtime/state_helpers.py",
        "tools/control_runtime/state_diagnostics.py",
        "tools/control_runtime/state_speed_commands.py",
        "tools/control_runtime/state_speed_safety.py",
        "tools/control_runtime/state_motion_loop.py",
        "tools/control_runtime/state_position_reference.py",
        "tools/control_runtime/state_power.py",
        "tools/control_runtime/state_can_transport.py",
        "tools/control_runtime/state_experiment_capture.py",
        "tools/control_runtime/state_stationary_capture.py",
        "tools/control_runtime/state_f5_stream.py",
        "tools/control_runtime/state_status_health.py",
        "tools/control_runtime/state_shutdown.py",
        "tools/control_runtime/state_motor_status.py",
    }


def test_control_runtime_verify_uses_only_monolithic_release_adapter(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, wrapper, engine = make_control_runtime_git()
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256", hashlib.sha256(wrapper).hexdigest())
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_ENGINE_SHA256", hashlib.sha256(engine).hexdigest())
    manifest = release_manifest.build_manifest(
        root, "base", git=git, selected_component="gimbal-control-runtime"
    )
    remote_result = {
        "passed": True,
        "checks": {"api_status_ready": True, "loaded_artifact_hashes_match": True},
        "process": {"pid": 123, "release_id": "release-test"},
        "api_status": {"status": "ok"},
        "services": {"pan-tilt-gimbal-api.service": "active"},
        "rollback_supported": True,
    }
    with (
        patch_release("revalidate_manifest"),
        patch_release("_run_control_runtime_adapter", return_value=remote_result) as adapter,
        patch.object(
            release.gimbal_release_status,
            "collect_runtime_status",
            side_effect=AssertionError("runtime comparison is not component verification"),
        ),
    ):
        result = release_verify.verify_release(root, manifest)

    adapter.assert_called_once()
    assert adapter.call_args.args[1] == "verify"
    assert result["passed"] is True
    assert result["components"][0]["id"] == "gimbal-control-runtime"
    assert result["components"][0]["rollback_supported"] is True


def make_control_runtime_preflight(manifest: dict) -> dict:
    receipt = {
        "schema": release_components.PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": release_manifest._selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": release_helpers._now_utc(),
        "host": release_pins.LYRA_HOST,
        "target": release_pins.LYRA_TARGET,
        "component_id": "gimbal-control-runtime",
        "passed": True,
        "checks": {key: True for key in release_components.CONTROL_RUNTIME_PREFLIGHT_CHECKS},
        "evidence": {"gpio17": {"physical_level": 0, "enabled": False}},
    }
    receipt["preflight_sha256"] = release_helpers._record_digest(receipt, "preflight_sha256")
    return receipt


def test_control_runtime_apply_requires_full_receipt_and_records_rollback_backup(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, wrapper, engine = make_control_runtime_git()
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256", hashlib.sha256(wrapper).hexdigest())
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_ENGINE_SHA256", hashlib.sha256(engine).hexdigest())
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-30T00:00:00Z")
    component = next(item for item in manifest["components"] if item["id"] == "gimbal-control-runtime")
    release_id = release_adapters._release_id(component, manifest["commit"])
    preflight_path = tmp_path / "preflight.json"
    preflight = make_control_runtime_preflight(manifest)
    assert set(preflight["checks"]) == release_components.CONTROL_RUNTIME_PREFLIGHT_CHECKS
    assert "motion_speed_ladder_idle" in preflight["checks"]
    preflight_path.write_text(json.dumps(preflight), encoding="utf-8")
    receipt_path = tmp_path / "release.json"
    deployment = {
        "status": "success",
        "release_id": release_id,
        "rollback_supported": True,
        "gpio17_or_can_commands_sent": False,
        "panel_restored": True,
        "services_before": {"pan-tilt-gimbal-panel.service": {"active": "active"}},
        "services_after": {"pan-tilt-gimbal-panel.service": {"active": "active"}},
        "backup_directory": (
            "/home/chenliangyu/pan-tilt-gimbal/releases/control-runtime-backups/"
            f"20260930T010203Z-{release_id[:12]}.json"
        ),
        "checks": {key: True for key in release_components.CONTROL_RUNTIME_RUNTIME_CHECKS},
    }
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_control_runtime_adapter", return_value=deployment) as adapter,
    ):
        result = release_apply.apply_release(root, manifest, preflight_path, receipt_path)

    adapter.assert_called_once_with(root, "apply", component, manifest["commit"])
    assert result["receipt"]["component_ids"] == ["gimbal-control-runtime"]
    assert result["receipt"]["ancillary_effect_receipts"] == [
        {
            **release_components.COMPONENT_ANCILLARY_SERVICE_EFFECTS["gimbal-control-runtime"][0],
            "verified": True,
            "active_before": "active",
            "active_after": "active",
        }
    ]
    assert result["receipt"]["backup"]["directory"] == deployment["backup_directory"]
    release_rollback._validate_success_receipt(result["receipt"])

    missing_ancillary = deepcopy(result["receipt"])
    missing_ancillary.pop("ancillary_effect_receipts")
    seal_receipt(missing_ancillary)
    with pytest.raises(release_helpers.ReleaseError, match="omits proof of its ancillary panel"):
        release_rollback._validate_success_receipt(missing_ancillary)

    invalid_receipt = deepcopy(result["receipt"])
    invalid_receipt["safety_receipts"]["gpio17_unchanged"] = False
    seal_receipt(invalid_receipt)
    with pytest.raises(release_helpers.ReleaseError, match="safety evidence"):
        release_rollback._validate_success_receipt(invalid_receipt)

    incomplete_panel_receipt = dict(deployment)
    incomplete_panel_receipt.pop("panel_restored")
    incomplete_path = tmp_path / "release-without-panel-proof.json"
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_control_runtime_adapter", return_value=incomplete_panel_receipt),
        pytest.raises(release_helpers.ReleaseError, match="ancillary panel lifecycle effect"),
    ):
        release_apply.apply_release(root, manifest, preflight_path, incomplete_path)
    assert not incomplete_path.exists()


def test_mixed_manifest_preflights_and_applies_only_selected_control_runtime(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, panel_wrapper, control_wrapper, control_engine = make_panel_and_control_git()
    set_release(monkeypatch, "APPROVED_TAILNET_PANEL_DEPLOYER_SHA256", hashlib.sha256(panel_wrapper).hexdigest())
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256", hashlib.sha256(control_wrapper).hexdigest()
    )
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_ENGINE_SHA256", hashlib.sha256(control_engine).hexdigest())

    manifest = release_manifest.build_manifest(
        root,
        "base",
        git=git,
        selected_component="gimbal-control-runtime",
        created_at_utc="2026-09-28T00:00:00Z",
    )
    panel = next(item for item in manifest["components"] if item["id"] == "tailnet-panel")
    control = next(item for item in manifest["components"] if item["id"] == "gimbal-control-runtime")
    assert manifest["runtime_selection"]["component_id"] == "gimbal-control-runtime"
    assert control["ancillary_service_effects"] == release_components.COMPONENT_ANCILLARY_SERVICE_EFFECTS[
        "gimbal-control-runtime"
    ]
    assert len(manifest["changed_files"]) == len(git.changes)
    assert release_manifest._runtime_components_for_operation(manifest, require_selection=True) == [control]
    assert panel["services"] == [release_helpers._service("pan-tilt-gimbal-panel.service", "restart")]

    preflight_remote = {
        "passed": True,
        "checks": {key: True for key in release_components.CONTROL_RUNTIME_PREFLIGHT_CHECKS},
        "evidence": {"gpio17": {"physical_level": 0, "enabled": False}},
    }
    release_id = release_adapters._release_id(control, manifest["commit"])
    apply_remote = {
        "status": "success",
        "release_id": release_id,
        "rollback_supported": True,
        "gpio17_or_can_commands_sent": False,
        "panel_restored": True,
        "services_before": {"pan-tilt-gimbal-panel.service": {"active": "active"}},
        "services_after": {"pan-tilt-gimbal-panel.service": {"active": "active"}},
        "backup_directory": (
            "/home/chenliangyu/pan-tilt-gimbal/releases/control-runtime-backups/"
            f"20260928T010203Z-{release_id[:12]}.json"
        ),
        "checks": {key: True for key in release_components.CONTROL_RUNTIME_RUNTIME_CHECKS},
    }
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_control_runtime_adapter", side_effect=[preflight_remote, apply_remote]) as adapter,
        patch_release("_run_tailnet_panel_adapter") as panel_adapter,
    ):
        preflight = release_verify.verify_release(root, manifest, preflight=True)
        assert preflight["component_id"] == "gimbal-control-runtime"
        preflight_path = tmp_path / "control-preflight.json"
        preflight_path.write_text(json.dumps(preflight), encoding="utf-8")
        receipt_path = tmp_path / "control-release.json"
        result = release_apply.apply_release(root, manifest, preflight_path, receipt_path)

    assert [call.args[1] for call in adapter.call_args_list] == ["preflight", "apply"]
    assert all(call.args[2]["id"] == "gimbal-control-runtime" for call in adapter.call_args_list)
    panel_adapter.assert_not_called()
    assert result["receipt"]["component_ids"] == ["gimbal-control-runtime"]
    assert result["receipt"]["service_actions"] == control["services"]
    assert result["receipt"]["selection_sha256"] == manifest["runtime_selection"]["selection_sha256"]
    assert result["receipt"]["ancillary_effect_receipts"][0]["unit"] == "pan-tilt-gimbal-panel.service"
    assert result["receipt"]["ancillary_effect_receipts"][0]["verified"] is True
