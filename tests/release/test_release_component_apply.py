"""Per-component preflight/apply/verify gates for TFT, tailnet panel, IMU observer and camera."""

from __future__ import annotations

import hashlib
import json
import subprocess
from pathlib import Path
from unittest.mock import patch

import pytest
from gimbal_release_support import (
    _index_blob,
    make_camera_stream_git,
    make_imu_observer_git,
    make_panel_and_control_git,
    make_tailnet_panel_git,
    make_tft_status_git,
)
from release_namespace import patch_release, set_release
from tools.release import (
    gimbal_release as release,
    release_adapters,
    release_apply,
    release_components,
    release_git,
    release_helpers,
    release_manifest,
    release_paths,
    release_pins,
    release_preflight,
    release_rollback,
    release_verify,
)


def _make_tft_status_preflight(manifest: dict) -> dict:
    receipt = {
        "schema": release_components.PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": release_manifest._selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": release_helpers._now_utc(),
        "host": release_pins.LYRA_HOST,
        "target": release_pins.LYRA_TARGET,
        "component_id": "tft-status-deployer",
        "passed": True,
        "checks": {key: True for key in release_components.TFT_STATUS_PREFLIGHT_CHECKS},
        "state": {},
    }
    receipt["preflight_sha256"] = release_helpers._record_digest(receipt, "preflight_sha256")
    return receipt


def test_tft_status_apply_requires_live_frame_and_noninterference_receipt(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, adapter = make_tft_status_git()
    set_release(monkeypatch, "APPROVED_TFT_STATUS_DEPLOYER_SHA256", hashlib.sha256(adapter).hexdigest())
    manifest = release_manifest.build_manifest(
        root, "base", git=git, selected_component="tft-status-deployer", created_at_utc="2026-09-28T00:00:00Z"
    )
    component = release_preflight._tft_status_component(manifest)
    release_id = release_adapters._release_id(component, manifest["commit"])
    preflight_path = tmp_path / "preflight.json"
    preflight_path.write_text(json.dumps(_make_tft_status_preflight(manifest)), encoding="utf-8")
    receipt_path = tmp_path / "release.json"
    preserved = {name: {"active": "active", "pid": "123"} for name in release_components.TFT_STATUS_PRESERVED_SERVICES}
    deployment_result = {
        "status": "success",
        "release_id": release_id,
        "backup_directory": f"/var/backups/pan-tilt-gimbal-tft-status/20260928T010203Z-{release_id[:12]}",
        "rollback_supported": True,
        "checks": {key: True for key in release_components.TFT_STATUS_RUNTIME_CHECKS},
        "preserved_services": preserved,
        "gpio17_unchanged": True,
        "boot_console_isolation": {
            "parameter": "fbcon=map:1",
            "persisted": True,
            "effective_this_boot": False,
            "reboot_required": True,
            "cmdline_before_sha256": "1" * 64,
            "cmdline_after_sha256": "2" * 64,
        },
        "can_or_motor_commands_sent": False,
    }
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_tft_status_adapter", return_value=deployment_result) as adapter_call,
    ):
        result = release_apply.apply_release(root, manifest, preflight_path, receipt_path)

    adapter_call.assert_called_once_with(root, "apply", component, manifest["commit"])
    assert result["receipt"]["component_ids"] == ["tft-status-deployer"]
    assert result["receipt"]["service_actions"] == component["services"]
    assert result["receipt"]["boot_console_isolation"]["reboot_required"] is True
    release_rollback._validate_success_receipt(result["receipt"])
    assert json.loads(receipt_path.read_text(encoding="utf-8"))["release_id"] == release_id


def test_tailnet_panel_release_plan_pins_exact_runtime_artifacts(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, deployer = make_tailnet_panel_git()
    set_release(monkeypatch, "APPROVED_TAILNET_PANEL_DEPLOYER_SHA256", hashlib.sha256(deployer).hexdigest())

    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    component = manifest["components"][0]

    assert component["id"] == "tailnet-panel"
    assert component["apply_supported"] is True
    assert [item["path"] for item in component["transfer_artifacts"]] == list(release_paths.TAILNET_PANEL_ARTIFACTS)
    assert component["deployer"]["path"] == release_pins.TAILNET_PANEL_DEPLOYER
    assert all(release_pins.SHA256_RE.fullmatch(item["sha256"]) for item in component["transfer_artifacts"])
    assert component["services"] == [release_helpers._service("pan-tilt-gimbal-panel.service", "restart")]


def test_verify_uses_panel_adapter_gates_and_never_status_comparison(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, deployer = make_tailnet_panel_git()
    set_release(monkeypatch, "APPROVED_TAILNET_PANEL_DEPLOYER_SHA256", hashlib.sha256(deployer).hexdigest())
    manifest = release_manifest.build_manifest(root, "base", git=git)
    adapter_result = {
        "passed": False,
        "checks": {"service_active": False, "tailscale_https_route_ready": False},
        "process": {"pid": 0},
        "tailnet_url": None,
    }
    with (
        patch_release("revalidate_manifest"),
        patch_release("_run_tailnet_panel_adapter", return_value=adapter_result) as adapter,
        patch.object(
            release.gimbal_release_status,
            "collect_runtime_status",
            side_effect=AssertionError("status --compare is not a verifier"),
        ),
    ):
        result = release_verify.verify_release(root, manifest)

    adapter.assert_called_once()
    assert adapter.call_args.args[1] == "verify"
    assert result["passed"] is False
    assert result["components"][0]["checks"] == adapter_result["checks"]


def _make_imu_observer_preflight(manifest: dict) -> dict:
    receipt = {
        "schema": release_components.PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": release_manifest._selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": release_helpers._now_utc(),
        "host": release_pins.LYRA_HOST,
        "target": release_pins.LYRA_TARGET,
        "component_id": "imu-observer",
        "passed": True,
        "checks": {key: True for key in release_components.IMU_OBSERVER_PREFLIGHT_CHECKS},
        "state": {},
    }
    receipt["preflight_sha256"] = release_helpers._record_digest(receipt, "preflight_sha256")
    return receipt


def test_imu_observer_plan_pins_only_observer_artifacts_and_exact_service(tmp_path: Path) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, _deployer = make_imu_observer_git()
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    component = release_preflight._imu_observer_component(manifest)

    assert component["apply_supported"] is True
    assert component["deployer"]["path"] == release_pins.IMU_OBSERVER_DEPLOYER
    assert [item["path"] for item in component["transfer_artifacts"]] == list(release_paths.IMU_OBSERVER_ARTIFACTS)
    assert component["services"] == [release_helpers._service("pan-tilt-gimbal-imu-observer.service", "restart")]
    assert release_paths.component_for_path("tools/release/deploy_imu_observer.py") == "imu-observer"


def test_imu_observer_apply_requires_52hz_stream_receipt_and_writes_rollback_receipt(
    tmp_path: Path,
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, _deployer = make_imu_observer_git()
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    component = release_preflight._imu_observer_component(manifest)
    release_id = release_adapters._release_id(component, manifest["commit"])
    preflight_path = tmp_path / "preflight.json"
    preflight_path.write_text(json.dumps(_make_imu_observer_preflight(manifest)), encoding="utf-8")
    receipt_path = tmp_path / "release.json"
    deployment_result = {
        "status": "success",
        "release_id": release_id,
        "backup_directory": f"/var/backups/pan-tilt-gimbal-imu-observer/20260928T010203Z-{release_id[:12]}",
        "rollback_supported": True,
        "checks": {key: True for key in release_components.IMU_OBSERVER_RUNTIME_CHECKS},
        "preserved_services": {
            name: {"active": "inactive" if name == "p900-imu-observer.service" else "active", "pid": "123"}
            for name in release_components.IMU_OBSERVER_PRESERVED_SERVICES
        },
        "gpio17_or_can_commands_sent": False,
    }
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_imu_observer_adapter", return_value=deployment_result) as adapter,
    ):
        result = release_apply.apply_release(root, manifest, preflight_path, receipt_path)

    adapter.assert_called_once_with(root, "apply", component, manifest["commit"])
    assert result["receipt"]["component_ids"] == ["imu-observer"]
    assert result["receipt"]["service_actions"] == component["services"]
    release_rollback._validate_success_receipt(result["receipt"])
    assert json.loads(receipt_path.read_text(encoding="utf-8"))["release_id"] == release_id


def _make_camera_preflight(manifest: dict) -> dict:
    receipt = {
        "schema": release_components.PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": release_manifest._selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": release_helpers._now_utc(),
        "host": release_pins.LYRA_HOST,
        "target": release_pins.LYRA_TARGET,
        "component_id": "camera-stream",
        "passed": True,
        "checks": {key: True for key in release_components.CAMERA_STREAM_PREFLIGHT_CHECKS},
        "state": {},
    }
    receipt["preflight_sha256"] = release_helpers._record_digest(receipt, "preflight_sha256")
    return receipt


def test_camera_stream_plan_registers_exact_files_and_leaves_camera_disabled(tmp_path: Path) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, _wrapper = make_camera_stream_git()
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    component = release_preflight._camera_stream_component(manifest)

    assert component["apply_supported"] is True
    assert [item["path"] for item in component["transfer_artifacts"]] == list(release_paths.CAMERA_STREAM_ARTIFACTS)
    assert component["services"] == [release_helpers._service("pan-tilt-gimbal-camera.service", "install-disabled")]
    assert component["restart_set"] == []
    assert release_paths.component_for_path(release_pins.CAMERA_STREAM_ENGINE) == "camera-stream"


def test_camera_verify_accepts_pinned_historical_adapter_from_source_commit(tmp_path: Path) -> None:
    repository = Path(__file__).parents[2]
    root = tmp_path
    for path in (release_pins.CAMERA_STREAM_DEPLOYER, release_pins.CAMERA_STREAM_ENGINE):
        committed = _index_blob(repository, path)
        destination = root / path
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(committed)
    old_wrapper = b"historical camera wrapper"
    old_engine = b"historical camera engine"
    old_artifacts = {
        release_pins.CAMERA_STREAM_DEPLOYER: ("100755", old_wrapper),
        release_pins.CAMERA_STREAM_ENGINE: ("100644", old_engine),
    }

    class HistoricalGit:
        def __init__(self, _root: Path) -> None:
            pass

        def file_at(self, _commit: str, path: str) -> tuple[str, bytes] | None:
            return old_artifacts.get(path)

    transfer_artifacts = []
    for path in release_paths.CAMERA_STREAM_ARTIFACTS:
        source = repository / path
        transfer_artifacts.append(
            {"path": path, "mode": "100644", "sha256": hashlib.sha256(source.read_bytes()).hexdigest()}
        )
    component = {
        "id": "camera-stream",
        "deployer": {
            "path": release_pins.CAMERA_STREAM_DEPLOYER,
            "mode": "100755",
            "sha256": hashlib.sha256(old_wrapper).hexdigest(),
        },
        "adapter_engine": {
            "path": release_pins.CAMERA_STREAM_ENGINE,
            "mode": "100644",
            "sha256": hashlib.sha256(old_engine).hexdigest(),
        },
        "transfer_artifacts": transfer_artifacts,
    }
    stdout = b'{"passed":true,"status":"verified"}'
    with (
        patch_release("GitRepository", HistoricalGit),
        patch.object(
            release_git.subprocess,
            "run",
            return_value=subprocess.CompletedProcess([], 0, stdout=stdout, stderr=b""),
        ) as run,
    ):
        result = release_adapters._run_camera_stream_adapter(root, "verify", component, "a" * 40)

    assert result["passed"] is True
    assert run.call_count == 1
    component["deployer"]["sha256"] = release_pins.APPROVED_CAMERA_STREAM_DEPLOYER_SHA256
    with patch_release("GitRepository", HistoricalGit):
        with pytest.raises(release_helpers.ReleaseError, match="pinned camera-stream release engine"):
            release_adapters._run_camera_stream_adapter(root, "apply", component, "a" * 40)


def test_camera_stream_apply_receipt_and_rollback_are_pinned_to_the_camera_adapter(
    tmp_path: Path,
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, _wrapper = make_camera_stream_git()
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    component = release_preflight._camera_stream_component(manifest)
    release_id = release_adapters._release_id(component, manifest["commit"])
    preflight_path = tmp_path / "preflight.json"
    preflight_path.write_text(json.dumps(_make_camera_preflight(manifest)), encoding="utf-8")
    receipt_path = tmp_path / "camera-release.json"
    preserved = {
        name: {"load": "loaded", "active": "active", "pid": "123", "enabled": "enabled"}
        for name in release_components.CAMERA_STREAM_PRESERVED_SERVICES
    }
    deployment_result = {
        "status": "success",
        "release_id": release_id,
        "backup_directory": (
            f"/var/backups/pan-tilt-gimbal-camera-stream/20260928T010203Z-{release_id[:12]}"
        ),
        "rollback_supported": True,
        "reboot_performed": False,
        "recording_enabled": False,
        "can_or_motor_commands_sent": False,
        "checks": {key: True for key in release_components.CAMERA_STREAM_RUNTIME_CHECKS},
        "preserved_services": preserved,
    }
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_camera_stream_adapter", return_value=deployment_result) as adapter,
    ):
        result = release_apply.apply_release(root, manifest, preflight_path, receipt_path)

    adapter.assert_called_once_with(root, "apply", component, manifest["commit"])
    assert result["receipt"]["component_ids"] == ["camera-stream"]
    assert result["receipt"]["service_actions"] == component["services"]
    release_rollback._validate_success_receipt(result["receipt"])

    rollback_stdout = json.dumps(
        {
            "status": "rolled_back",
            "release_id": release_id,
            "camera_files_restored": True,
            "camera_service_state_restored": True,
            "can_or_motor_commands_sent": False,
        }
    ).encode() + b"\n"
    with patch.object(
        release_git.subprocess,
        "run",
        return_value=subprocess.CompletedProcess([], 0, stdout=rollback_stdout, stderr=b""),
    ) as run:
        rolled_back = release_rollback.rollback_release(receipt_path, root=root)

    command = run.call_args.args[0]
    assert command == [
        "bash",
        str(root / release_pins.CAMERA_STREAM_DEPLOYER),
        "rollback",
        release_id,
        "--backup",
        deployment_result["backup_directory"],
    ]
    assert rolled_back["receipt"]["status"] == "rolled_back"


def _make_tailnet_preflight(manifest: dict) -> dict:
    receipt = {
        "schema": release_components.PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": release_manifest._selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": release_helpers._now_utc(),
        "host": release_pins.LYRA_HOST,
        "target": release_pins.LYRA_TARGET,
        "component_id": "tailnet-panel",
        "passed": True,
        "checks": {key: True for key in release_components.TAILNET_PANEL_PREFLIGHT_CHECKS},
        "state": {},
        "tailnet_url": "https://lyra-monitor.tail8c391d.ts.net",
    }
    receipt["preflight_sha256"] = release_helpers._record_digest(receipt, "preflight_sha256")
    return receipt


def test_tailnet_panel_apply_requires_full_runtime_receipt_and_creates_rollback_receipt(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, deployer = make_tailnet_panel_git()
    set_release(monkeypatch, "APPROVED_TAILNET_PANEL_DEPLOYER_SHA256", hashlib.sha256(deployer).hexdigest())
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    component = manifest["components"][0]
    release_id = release_adapters._release_id(component, manifest["commit"])
    preflight_path = tmp_path / "preflight.json"
    preflight_path.write_text(json.dumps(_make_tailnet_preflight(manifest)), encoding="utf-8")
    receipt_path = tmp_path / "release.json"
    preserved = {name: {"active": "active", "pid": "123"} for name in release_components.TAILNET_PANEL_PRESERVED_SERVICES}
    deployment_result = {
        "status": "success",
        "release_id": release_id,
        "backup_directory": f"/var/backups/pan-tilt-gimbal-panel/20260928T010203Z-{release_id[:12]}",
        "rollback_supported": True,
        "tailnet_url": "https://lyra-monitor.tail8c391d.ts.net",
        "checks": {key: True for key in release_components.TAILNET_PANEL_RUNTIME_CHECKS},
        "preserved_services": preserved,
    }
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_tailnet_panel_adapter", return_value=deployment_result) as adapter,
    ):
        result = release_apply.apply_release(root, manifest, preflight_path, receipt_path)

    adapter.assert_called_once_with(root, "apply", component, manifest["commit"])
    assert result["receipt"]["component_ids"] == ["tailnet-panel"]
    assert result["receipt"]["boot_persistence_verified"] is False
    release_rollback._validate_success_receipt(result["receipt"])
    assert json.loads(receipt_path.read_text(encoding="utf-8"))["release_id"] == release_id

    rollback_stdout = json.dumps(
        {"status": "rolled_back", "release_id": release_id, "serve_restored": True}
    ).encode() + b"\n"
    with patch.object(
        release_git.subprocess,
        "run",
        return_value=subprocess.CompletedProcess([], 0, stdout=rollback_stdout, stderr=b""),
    ) as run:
        rolled_back = release_rollback.rollback_release(receipt_path, root=root)
    command = run.call_args.args[0]
    assert command[0] == "ssh"
    assert command[-3:] == ["--remote", "rollback", release_id]
    assert str(Path("/opt/pan-tilt-gimbal-panel/releases") / release_id / "tools/release/deploy_tailnet_panel.py") in command
    assert rolled_back["receipt"]["status"] == "rolled_back"


def test_mixed_manifest_preflights_and_applies_only_selected_panel(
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
        root, "base", git=git, selected_component="tailnet-panel", created_at_utc="2026-09-28T00:00:00Z"
    )
    panel = next(item for item in manifest["components"] if item["id"] == "tailnet-panel")
    control = next(item for item in manifest["components"] if item["id"] == "gimbal-control-runtime")
    assert {"tailnet-panel", "gimbal-control-runtime"} <= {item["id"] for item in manifest["components"]}
    assert len(manifest["changed_files"]) == len(git.changes)
    assert {item["path"] for item in manifest["changed_files"]} == {path for _status, path in git.changes}
    assert manifest["runtime_selection"]["component_id"] == "tailnet-panel"
    assert panel["ancillary_service_effects"] == []
    assert release_manifest._runtime_components_for_operation(manifest, require_selection=True) == [panel]
    assert control["services"] == [release_helpers._service("pan-tilt-gimbal-api.service", "restart")]

    preflight_remote = {
        "passed": True,
        "checks": {key: True for key in release_components.TAILNET_PANEL_PREFLIGHT_CHECKS},
        "state": {},
        "tailnet_url": "https://lyra-monitor.tail8c391d.ts.net",
    }
    release_id = release_adapters._release_id(panel, manifest["commit"])
    preserved = {name: {"active": "active", "pid": "123"} for name in release_components.TAILNET_PANEL_PRESERVED_SERVICES}
    apply_remote = {
        "status": "success",
        "release_id": release_id,
        "backup_directory": f"/var/backups/pan-tilt-gimbal-panel/20260928T010203Z-{release_id[:12]}",
        "rollback_supported": True,
        "tailnet_url": "https://lyra-monitor.tail8c391d.ts.net",
        "checks": {key: True for key in release_components.TAILNET_PANEL_RUNTIME_CHECKS},
        "preserved_services": preserved,
    }
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_tailnet_panel_adapter", side_effect=[preflight_remote, apply_remote]) as adapter,
        patch_release("_run_control_runtime_adapter") as control_adapter,
    ):
        preflight = release_verify.verify_release(root, manifest, preflight=True)
        assert preflight["component_id"] == "tailnet-panel"
        assert preflight["selection_sha256"] == manifest["runtime_selection"]["selection_sha256"]
        preflight_path = tmp_path / "panel-preflight.json"
        preflight_path.write_text(json.dumps(preflight), encoding="utf-8")
        receipt_path = tmp_path / "panel-release.json"
        result = release_apply.apply_release(root, manifest, preflight_path, receipt_path)

    assert [call.args[1] for call in adapter.call_args_list] == ["preflight", "apply"]
    assert all(call.args[2]["id"] == "tailnet-panel" for call in adapter.call_args_list)
    control_adapter.assert_not_called()
    assert result["receipt"]["component_ids"] == ["tailnet-panel"]
    assert result["receipt"]["service_actions"] == panel["services"]
    assert result["receipt"]["selection_sha256"] == manifest["runtime_selection"]["selection_sha256"]
    assert "ancillary_effect_receipts" not in result["receipt"]


@pytest.mark.parametrize(
    ("reported_rollback_support", "expected_rollback_support"),
    [(None, None), (False, False), (True, True)],
)
def test_tailnet_panel_verify_preserves_rollback_support_evidence(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    reported_rollback_support: bool | None,
    expected_rollback_support: bool | None,
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, deployer = make_tailnet_panel_git()
    set_release(monkeypatch, "APPROVED_TAILNET_PANEL_DEPLOYER_SHA256", hashlib.sha256(deployer).hexdigest())
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    remote_result: dict[str, object] = {"passed": True, "checks": {}, "process": {}}
    if reported_rollback_support is not None:
        remote_result["rollback_supported"] = reported_rollback_support

    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_tailnet_panel_adapter", return_value=remote_result),
    ):
        result = release_verify.verify_release(root, manifest)

    assert result["components"][0]["rollback_supported"] is expected_rollback_support


def test_apply_cli_accepts_component_result_without_legacy_deployer_stdout(tmp_path: Path) -> None:
    receipt = {"status": "success", "component_ids": ["tailnet-panel"]}
    with (
        patch_release("load_manifest", return_value={"manifest": "fixture"}),
        patch_release("apply_release", return_value={"receipt": receipt}) as apply,
        patch_release("_print_json") as print_json,
    ):
        result = release.main(
            [
                "apply",
                "--manifest",
                str(tmp_path / "manifest.json"),
                "--preflight",
                str(tmp_path / "preflight.json"),
                "--receipt",
                str(tmp_path / "receipt.json"),
            ],
            root=tmp_path,
        )

    assert result == 0
    apply.assert_called_once_with(
        tmp_path.resolve(),
        {"manifest": "fixture"},
        tmp_path / "preflight.json",
        tmp_path / "receipt.json",
    )
    print_json.assert_called_once_with(receipt)
