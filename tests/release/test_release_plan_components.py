"""Component map, selection, plan manifests and per-component plan pins."""

from __future__ import annotations

import hashlib
import json
import os
import pwd
import stat
from copy import deepcopy
from pathlib import Path
from unittest.mock import patch

import pytest
from gimbal_release_support import (
    COMMIT,
    FakeGit,
    make_control_runtime_git,
    make_preflight,
    make_tailnet_panel_git,
    make_tft_status_git,
)
from release_namespace import set_release
from tools.release import (
    deploy_fan_api as fan_control_deploy,
    deploy_tft_status as gimbal_tft_status_deploy,
    gimbal_release as release,
    release_adapters,
    release_components,
    release_helpers,
    release_manifest,
    release_paths,
    release_pins,
    release_preflight,
    release_remote,
)


def test_component_map_pins_migration_and_refuses_initial_tft_deployers():
    release_components.validate_component_map()
    assert release_components.COMPONENTS["legacy-tft-migration"]["introduced_by"] == COMMIT
    assert release_paths.component_for_path("tools/gimbal_tft_display.py") == "tft-status-deployer"
    assert release_paths.component_for_path("deploy/installers/migrate-legacy-tft.sh") == "legacy-tft-migration"
    assert release_paths.component_for_path(release_pins.TFT_STATUS_DEPLOYER) == "tft-status-deployer"
    assert release_components.COMPONENTS["tft-status-deployer"]["supported"] is True
    for path, component_id in (
        ("deploy/installers/deploy-gimbal-tft-display.sh", "tft-display-deployer"),
        ("deploy/installers/deploy-gimbal-tft-backlight.sh", "tft-backlight-deployer"),
        # The refused legacy shell helper ships nothing, so it must not gate renderer releases.
        ("deploy/installers/deploy-gimbal-tft-status.sh", "release-tooling"),
    ):
        assert release_paths.component_for_path(path) == component_id
    assert release_components.COMPONENTS["tft-display-deployer"]["supported"] is False


def test_control_runtime_api_facade_and_local_panel_paths_have_explicit_owners() -> None:
    release_components.validate_component_map()
    assert release_paths.component_for_path("tools/gimbal_control_core.py") == "gimbal-api"
    assert release_paths.component_for_path("tools/gimbal_control_start_guard.py") == "gimbal-control-runtime"
    assert release_paths.component_for_path("tools/control_runtime/encoder_auto_return_capture_routes.py") == "gimbal-control-runtime"
    assert release_paths.component_for_path("tools/control_runtime/encoder_poll_capture_routes.py") == "gimbal-control-runtime"
    assert release_paths.component_for_path("tools/gimbal_camera_host.py") == "gimbal-control-runtime"
    assert release_paths.component_for_path("src/gimbalctl/service/control_rpc.py") == "gimbal-api"
    assert release_paths.component_for_path("deploy/units/pan-tilt-gimbal-control.service") == "gimbal-api"
    assert release_paths.component_for_path("tools/gimbal_control_api_facade.py") == "gimbal-api"
    assert release_paths.component_for_path("deploy/units/pan-tilt-gimbal-api.service.d/90-control-facade.conf") == "gimbal-api"
    assert release_paths.component_for_path("deploy/config/com.chenliangyu.pan-tilt-gimbal-panel.plist") == "local-panel"
    assert release_paths.component_for_path("web/system.html") == "tailnet-panel"
    assert release_paths.component_for_path("web/motor/stop-requests.mjs") == "tailnet-panel"
    assert release_paths.component_for_path("web/gimbal_panel.html") == "tailnet-panel"  # retired path stays classified
    assert release_paths.component_for_path("tools/reports/motion_speed_ladder_fetch.py") == "operator-tools"
    assert release_paths.component_for_path("tools/reports/position_experiment_report.py") == "operator-tools"
    assert release_paths.component_for_path("tools/reports/encoder_log_report.py") == "operator-tools"
    assert release_paths.component_for_path("tools/reports/motion_duration_study_report.py") == "operator-tools"
    assert release_paths.component_for_path("tools/reports/phase1_encoder_archive_report.py") == "operator-tools"
    assert release_paths.component_for_path("src/gimbalctl/phase1/coordinator.py") == "gimbal-control-runtime"
    assert release_paths.component_for_path("src/gimbalctl/position_stream/coordinator.py") == "experiment-evidence"
    assert release_paths.component_for_path("src/gimbalctl/position_stream/f5_mapping.py") == "experiment-evidence"
    assert "src/gimbalctl/position_stream/f5_mapping.py" not in release_paths.CONTROL_RUNTIME_ARTIFACTS
    assert "src/gimbalctl/position_stream/f5_mapping.py" not in release_paths.CONTROL_RUNTIME_PATHS
    assert release_components.COMPONENTS["experiment-evidence"]["supported"] is False
    assert release_components.COMPONENTS["gimbal-control-runtime"]["supported"] is True
    assert release_components.COMPONENTS["gimbal-api"]["supported"] is False
    assert release_components.COMPONENTS["local-panel"]["supported"] is False
    assert release_components.COMPONENTS["tailnet-panel"]["supported"] is True


def test_shared_fan_control_has_a_pinned_exact_release_closure() -> None:
    release_components.validate_component_map()
    assert release_components.COMPONENTS["fan-control"]["supported"] is True
    assert release_paths.component_for_path("tools/gimbal_fan_api.py") == "fan-control"
    for path in ("src/gimbalctl/hardware/fan_loop.py", "src/gimbalctl/hardware/fan_power.py"):
        assert release_paths.component_for_path(path) == "fan-control"
    assert release_paths.component_for_path("src/gimbalctl/__init__.py") != "fan-control"
    assert release_paths.component_for_path(release_pins.FAN_CONTROL_ENGINE) == "fan-control"
    assert release_paths.component_for_path(release_pins.FAN_CONTROL_DEPLOYER) == "fan-control"
    assert release_paths.FAN_CONTROL_ARTIFACTS == fan_control_deploy.ARTIFACT_PATHS
    assert release_components.FAN_CONTROL_PREFLIGHT_CHECKS == fan_control_deploy.PREFLIGHT_CHECKS
    assert release_components.FAN_CONTROL_RUNTIME_CHECKS == fan_control_deploy.RUNTIME_CHECKS
    assert release_components.SERVICE_ACTION_ALLOWLIST["fan-control"] == frozenset(
        {
            ("p900-fan-api.service", "stop"),
            ("pan-tilt-gimbal-fan-api.service", "enable-and-start"),
        }
    )


def test_shared_fan_control_release_identity_matches_remote_adapter_order() -> None:
    hashes = {path: hashlib.sha256(path.encode()).hexdigest() for path in release_paths.FAN_CONTROL_ARTIFACTS}
    component = {
        "id": "fan-control",
        "transfer_artifacts": [
            {"path": path, "sha256": digest} for path, digest in hashes.items()
        ],
    }

    assert release_adapters._release_id(component, COMMIT) == fan_control_deploy.release_identity(COMMIT, hashes)


def test_shared_fan_control_component_rejects_unreviewed_paths() -> None:
    changed = [{"path": "tools/gimbal_fan_api.py", "change": "M"}]
    artifacts = [{"path": path, "sha256": "a" * 64} for path in release_paths.FAN_CONTROL_ARTIFACTS]
    wrapper = {
        "path": release_pins.FAN_CONTROL_DEPLOYER,
        "mode": "100755",
        "sha256": release_pins.APPROVED_FAN_CONTROL_DEPLOYER_SHA256,
    }
    engine = {
        "path": release_pins.FAN_CONTROL_ENGINE,
        "mode": "100644",
        "sha256": release_pins.APPROVED_FAN_CONTROL_ENGINE_SHA256,
    }

    supported, reasons = release_manifest._component_supported(
        "fan-control", COMMIT, COMMIT, changed, artifacts, wrapper, None, engine
    )
    assert supported, reasons

    unsupported, reasons = release_manifest._component_supported(
        "fan-control",
        COMMIT,
        COMMIT,
        [{"path": "src/gimbalctl/unknown_fan_dependency.py", "change": "M"}],
        artifacts,
        wrapper,
        None,
        engine,
    )
    assert not unsupported
    assert any("outside its reviewed runtime closure" in reason for reason in reasons)


def test_split_gimbal_api_paths_stay_unsupported_and_outside_monolithic_release(tmp_path: Path) -> None:
    split_paths = {
        "src/gimbalctl/service/control_rpc.py",
        "tools/gimbal_control_core.py",
        "deploy/units/pan-tilt-gimbal-control.service",
    }
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, _wrapper, _engine = make_control_runtime_git()
    for path in split_paths:
        git.files[path] = ("100644", f"split API/core source: {path}\n".encode())
    git.changes.extend(("M", path) for path in sorted(split_paths))

    manifest = release_manifest.build_manifest(
        root,
        "base",
        git=git,
        selected_component="gimbal-control-runtime",
        created_at_utc="2026-10-04T00:00:00Z",
    )

    selected = release_manifest._selected_runtime_component(manifest)
    split = next(item for item in manifest["components"] if item["id"] == "gimbal-api")
    assert release_manifest._runtime_components_for_operation(manifest, require_selection=True) == [selected]
    assert selected["services"] == [release_helpers._service("pan-tilt-gimbal-api.service", "restart")]
    assert set(selected["changed_paths"]).isdisjoint(split_paths)
    assert set(split["changed_paths"]) == split_paths
    assert split["services"] == [
        release_helpers._service("pan-tilt-gimbal-control.service", "restart"),
        release_helpers._service("pan-tilt-gimbal-api.service", "restart"),
    ]
    assert split["apply_supported"] is False
    assert split["deployer"] is None
    assert split["transfer_artifacts"] == []

    with pytest.raises(release_helpers.ReleaseError, match="Selected runtime component is unsupported for release apply: gimbal-api"):
        release_manifest.build_manifest(
            root,
            "base",
            git=git,
            selected_component="gimbal-api",
            created_at_utc="2026-10-04T00:00:00Z",
        )


def test_phase1_study_sources_are_exact_no_service_evidence_paths() -> None:
    expected_paths = {
        "src/gimbalctl/phase1/application.py",
        "src/gimbalctl/phase1/archive/store.py",
        "src/gimbalctl/phase1/archive/reader.py",
        "src/gimbalctl/phase1/archive/sealing.py",
        "src/gimbalctl/phase1/archive/verification.py",
        "src/gimbalctl/phase1/capture_session.py",
        "src/gimbalctl/phase1/coordinator.py",
        "src/gimbalctl/phase1/coordinator_contracts.py",
        "src/gimbalctl/phase1/encoder/capture.py",
        "src/gimbalctl/phase1/encoder/evidence.py",
        "src/gimbalctl/phase1/encoder/metrics.py",
        "src/gimbalctl/phase1/encoder/report.py",
        "src/gimbalctl/phase1/encoder/sample.py",
        "src/gimbalctl/phase1/evidence/reducer.py",
        "src/gimbalctl/phase1/archive/evidence.py",
        "src/gimbalctl/phase1/archive/evidence_reader.py",
        "src/gimbalctl/phase1/archive/evidence_schema.py",
        "src/gimbalctl/phase1/evidence/window.py",
        "src/gimbalctl/phase1/evidence/session.py",
        "src/gimbalctl/phase1/motion_acceptance.py",
        "src/gimbalctl/phase1/path.py",
        "src/gimbalctl/phase1/rate/qualification.py",
        "src/gimbalctl/phase1/rate/workflow.py",
        "src/gimbalctl/phase1/search_policy.py",
        "src/gimbalctl/phase1/validation.py",
        "src/gimbalctl/phase1/session_ports.py",
        "src/gimbalctl/phase1/session_recorder.py",
        "src/gimbalctl/phase1/tref_search.py",
    }

    assert release_paths.PHASE1_STUDY_SOURCE_PATHS == expected_paths
    for path in expected_paths:
        expected_component = (
            "gimbal-control-runtime"
            if path in release_paths.CONTROL_RUNTIME_PATHS
            else "experiment-evidence"
        )
        assert release_paths.component_for_path(path) == expected_component

    component = release_components.COMPONENTS["experiment-evidence"]
    assert component["supported"] is False
    assert component["services"] == []
    assert component["artifact_paths"] == []
    for path in (
        "src/gimbalctl/phase1_study_future.py",
        "src/gimbalctl/phase1_study/new_module.py",
    ):
        with pytest.raises(release_helpers.ReleaseError, match="Unmapped changed path"):
            release_paths.component_for_path(path)


def test_phase1_study_paths_remain_in_selected_runtime_manifest_inventory(tmp_path: Path) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, _wrapper, _engine = make_control_runtime_git()
    for path in release_paths.PHASE1_STUDY_SOURCE_PATHS:
        git.files[path] = ("100644", f"offline evidence module: {path}\n".encode())
    git.changes.extend(("M", path) for path in sorted(release_paths.PHASE1_STUDY_SOURCE_PATHS))

    manifest = release_manifest.build_manifest(
        root,
        "base",
        git=git,
        selected_component="gimbal-control-runtime",
        created_at_utc="2026-10-04T00:00:00Z",
    )

    assert manifest["runtime_selection"]["component_id"] == "gimbal-control-runtime"
    evidence = next(item for item in manifest["components"] if item["id"] == "experiment-evidence")
    assert set(evidence["changed_paths"]) == (
        release_paths.PHASE1_STUDY_SOURCE_PATHS - release_paths.CONTROL_RUNTIME_PATHS
    )
    assert evidence["services"] == []
    assert evidence["restart_set"] == []
    assert evidence["transfer_artifacts"] == []
    assert evidence["apply_supported"] is False

    selected = release_manifest._selected_runtime_component(manifest)
    assert selected["id"] == "gimbal-control-runtime"
    assert selected["services"] == [release_helpers._service("pan-tilt-gimbal-api.service", "restart")]
    assert release_paths.PHASE1_STUDY_SOURCE_PATHS & release_paths.CONTROL_RUNTIME_PATHS <= set(
        selected["changed_paths"]
    )
    assert set(selected["changed_paths"]) <= set(release_paths.CONTROL_RUNTIME_ARTIFACTS)


def test_unknown_deploy_path_fails_closed():
    with pytest.raises(release_helpers.ReleaseError, match="Unmapped changed path"):
        release_paths.component_for_path("deploy/unreviewed-helper.sh")


def test_only_todo_markdown_plans_are_no_service_documentation(tmp_path: Path) -> None:
    assert release_paths.component_for_path("TODO/01-plan.md") == "documentation"
    assert release_paths.component_for_path("TODO/DONE/README.md") == "documentation"
    for path in (
        "TODO/new.py",
        "TODO/data.json",
        "TODO/script.sh",
    ):
        with pytest.raises(release_helpers.ReleaseError, match="Unmapped changed path"):
            release_paths.component_for_path(path)

    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git = FakeGit({"TODO/01-plan.md": ("100644", b"plan\n")}, [("A", "TODO/01-plan.md")])
    manifest = release_manifest.build_manifest(root, "base", git=git)
    assert [record["path"] for record in manifest["changed_files"]] == ["TODO/01-plan.md"]
    assert manifest["changed_files"][0]["component_id"] == "documentation"
    assert manifest["runtime_selection"]["component_id"] is None
    assert manifest["restart_set"] == []


def test_runtime_selection_is_required_sealed_and_bound_to_preflight(migration_release, tmp_path: Path):
    root, git, manifest = migration_release
    assert manifest["runtime_selection"]["component_id"] == "legacy-tft-migration"
    modified = deepcopy(manifest)
    modified["runtime_selection"]["selection_sha256"] = "0" * 64
    modified = release_manifest._seal_manifest(modified)
    with pytest.raises(release_helpers.ReleaseError, match="selector digest mismatch"):
        release_manifest.revalidate_manifest(root, modified, check_dirty=False, git=git)

    preflight = make_preflight(manifest)
    preflight["component_id"] = "tailnet-panel"
    preflight["preflight_sha256"] = release_helpers._record_digest(preflight, "preflight_sha256")
    path = tmp_path / "wrong-selection-preflight.json"
    path.write_text(json.dumps(preflight), encoding="utf-8")
    with pytest.raises(release_helpers.ReleaseError, match="sealed runtime component selection"):
        release_preflight._load_preflight(path, manifest)


def test_component_selection_rejects_unknown_unsupported_and_unchanged_components(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    panel_git, panel_wrapper = make_tailnet_panel_git()
    set_release(monkeypatch, "APPROVED_TAILNET_PANEL_DEPLOYER_SHA256", hashlib.sha256(panel_wrapper).hexdigest())

    with pytest.raises(release_helpers.ReleaseError, match="Unknown runtime component selection"):
        release_manifest.build_manifest(root, "base", git=panel_git, selected_component="not-a-component")
    with pytest.raises(release_helpers.ReleaseError, match="not changed"):
        release_manifest.build_manifest(root, "base", git=panel_git, selected_component="camera-stream")

    unsupported_git = FakeGit(
        {"tools/gimbal_control_api_facade.py": ("100644", b"facade\n")},
        [("A", "tools/gimbal_control_api_facade.py")],
    )
    with pytest.raises(release_helpers.ReleaseError, match="unsupported for release apply"):
        release_manifest.build_manifest(root, "base", git=unsupported_git, selected_component="gimbal-api")


def test_plan_cli_refuses_repeated_component_selection(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(release.sys, "version_info", (3, 13))
    result = release.main(
        [
            "plan",
            "--base",
            "base",
            "--component",
            "tailnet-panel",
            "--component",
            "gimbal-control-runtime",
        ],
        root=tmp_path / release_components.REPOSITORY_NAME,
    )
    assert result == 2


def test_component_service_allowlist_rejects_unknown_unit():
    altered = deepcopy(release_components.COMPONENTS["gimbal-api"])
    altered["services"][0]["unit"] = "unknown-dangerous.service"
    with patch.dict(release_components.COMPONENTS, {"gimbal-api": altered}):
        with pytest.raises(release_helpers.ReleaseError, match="allowlist"):
            release_components.validate_component_map()


def test_plan_has_exact_artifact_hashes_and_only_migration_service_actions(migration_release):
    _root, _git, manifest = migration_release
    component = manifest["components"][0]
    transfers = component["transfer_artifacts"]

    assert component["id"] == "legacy-tft-migration"
    assert component["apply_supported"] is True
    assert component["deployer"]["path"] == release_pins.MIGRATION_DEPLOYER
    assert all(item["component_id"] == component["id"] for item in manifest["changed_files"])
    assert all(item["host"] == release_pins.LYRA_HOST for item in manifest["changed_files"])
    assert all(item["service_actions"] == component["services"] for item in manifest["changed_files"])
    assert [item["path"] for item in transfers] == [*release_paths.MIGRATION_ARTIFACTS, release_pins.GENERATED_FIRMWARE_PATH]
    assert all(release_pins.SHA256_RE.fullmatch(item["sha256"]) for item in transfers)
    assert set(component["changed_paths"]) == (set(release_paths.MIGRATION_ARTIFACTS) - release_paths.TFT_STATUS_PATHS) | {release_pins.MIGRATION_DEPLOYER}
    assert {entry["unit"] for entry in manifest["restart_set"]} == {
        "pan-tilt-gimbal-tft-display.service",
        "pan-tilt-gimbal-tft-backlight.service",
    }
    assert not any("deploy-gimbal-tft-display.sh" in item["path"] for item in transfers)


def test_tft_status_plan_pins_exact_files_and_preexisting_renderer_identity(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, adapter = make_tft_status_git()
    set_release(monkeypatch, "APPROVED_TFT_STATUS_DEPLOYER_SHA256", hashlib.sha256(adapter).hexdigest())

    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    component = release_preflight._tft_status_component(manifest)

    assert component["apply_supported"] is True
    assert component["deployer"]["path"] == release_pins.TFT_STATUS_DEPLOYER
    assert component["expected_current_renderer_sha256"] == hashlib.sha256(b"previous committed TFT renderer\n").hexdigest()
    assert component["expected_current_unit_sha256"] == hashlib.sha256(b"previous committed TFT unit\n").hexdigest()
    assert [item["path"] for item in component["transfer_artifacts"]] == list(release_paths.TFT_STATUS_ARTIFACTS)
    assert component["services"] == [release_helpers._service("pan-tilt-gimbal-tft-display.service", "restart")]
    release_id = release_adapters._release_id(component, manifest["commit"])
    assert release_id
    altered_baseline = deepcopy(component)
    altered_baseline["expected_current_unit_sha256"] = "f" * 64
    assert release_adapters._release_id(altered_baseline, manifest["commit"]) != release_id


def test_installed_unit_hash_is_read_from_its_pre_move_location(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, adapter = make_tft_status_git()
    git.base_files = {
        "tools/gimbal_tft_display.py": ("100644", b"previous committed TFT renderer\n"),
        "deploy/pan-tilt-gimbal-tft-display.service": ("100644", b"previous committed TFT unit\n"),
    }
    set_release(monkeypatch, "APPROVED_TFT_STATUS_DEPLOYER_SHA256", hashlib.sha256(adapter).hexdigest())

    component = release_preflight._tft_status_component(
        release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    )

    assert component["expected_current_unit_sha256"] == hashlib.sha256(b"previous committed TFT unit\n").hexdigest()
    assert component["refusal_reasons"] == []


def test_a_base_with_no_trace_of_the_unit_is_still_refused(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, adapter = make_tft_status_git()
    git.base_files = {"tools/gimbal_tft_display.py": ("100644", b"previous committed TFT renderer\n")}
    set_release(monkeypatch, "APPROVED_TFT_STATUS_DEPLOYER_SHA256", hashlib.sha256(adapter).hexdigest())

    component = release_preflight._tft_status_component(
        release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    )

    assert component["apply_supported"] is False
    assert any("unit hash" in reason for reason in component["refusal_reasons"])


def test_a_changed_legacy_shell_helper_does_not_block_the_renderer_release(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, adapter = make_tft_status_git()
    git.files["deploy/installers/deploy-gimbal-tft-status.sh"] = ("100755", b"#!/bin/sh\n")
    git.changes = [*git.changes, ("A", "deploy/installers/deploy-gimbal-tft-status.sh")]
    set_release(monkeypatch, "APPROVED_TFT_STATUS_DEPLOYER_SHA256", hashlib.sha256(adapter).hexdigest())

    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    component = release_preflight._tft_status_component(manifest)

    assert component["refusal_reasons"] == []
    assert component["apply_supported"] is True
    assert "deploy/installers/deploy-gimbal-tft-status.sh" not in component["changed_paths"]


def test_multi_component_commit_can_be_planned_as_separate_sealed_releases(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    tft_git, tft_adapter = make_tft_status_git()
    panel_git, panel_deployer = make_tailnet_panel_git()
    set_release(monkeypatch, "APPROVED_TFT_STATUS_DEPLOYER_SHA256", hashlib.sha256(tft_adapter).hexdigest())
    set_release(monkeypatch, "APPROVED_TAILNET_PANEL_DEPLOYER_SHA256", hashlib.sha256(panel_deployer).hexdigest()
    )
    files = {**tft_git.files, **panel_git.files}
    base_files = {**files, **tft_git.base_files}
    changes = sorted(set(tft_git.changes + panel_git.changes))
    git = FakeGit(files, changes, base_files=base_files)

    tft_manifest = release_manifest.build_manifest(
        root, "base", git=git, selected_component="tft-status-deployer", created_at_utc="2026-09-28T00:00:00Z"
    )
    panel_manifest = release_manifest.build_manifest(
        root, "base", git=git, selected_component="tailnet-panel", created_at_utc="2026-09-28T00:00:00Z"
    )

    assert tft_manifest["commit"] == panel_manifest["commit"] == git.commit
    assert tft_manifest["runtime_selection"]["component_id"] == "tft-status-deployer"
    assert panel_manifest["runtime_selection"]["component_id"] == "tailnet-panel"
    for manifest in (tft_manifest, panel_manifest):
        assert {item["id"] for item in manifest["components"]} == {"tft-status-deployer", "tailnet-panel"}
        assert len(manifest["changed_files"]) == len(git.changes)
    assert [item["id"] for item in release_manifest._runtime_components_for_operation(tft_manifest, require_selection=True)] == [
        "tft-status-deployer"
    ]
    assert [item["id"] for item in release_manifest._runtime_components_for_operation(panel_manifest, require_selection=True)] == [
        "tailnet-panel"
    ]
    release_manifest.revalidate_manifest(root, tft_manifest, check_dirty=True, git=git)
    release_manifest.revalidate_manifest(root, panel_manifest, check_dirty=True, git=git)


def test_tft_migration_and_renderer_releases_share_one_target_transaction_lock() -> None:
    script = (Path(__file__).parents[2] / "deploy" / "installers" / "migrate-legacy-tft.sh").read_text(encoding="utf-8")
    lock = release_pins.TFT_OPERATION_LOCK

    assert str(gimbal_tft_status_deploy.LOCK_PATH) == lock
    assert "exec 9>>\"$operation_lock\"" in script
    assert "exec 9>>\"$lock\"" in script
    assert f"lock={lock}" in script
    assert "def lock_is_clear():" in release_remote._remote_script().decode()
    assert "stat.S_IMODE(lock_stat.st_mode) != 0o660" in release_remote._remote_script().decode()
    assert "pwd.getpwnam(\"chenliangyu\").pw_gid" in release_remote._remote_script().decode()
    assert "pan-tilt-gimbal-tft-migration.lock" not in script


def test_migration_preflight_rejects_dangling_operation_lock_symlink(tmp_path: Path) -> None:
    remote_source = release_remote._remote_script().decode("utf-8")
    start = remote_source.index("def lock_is_clear():")
    end = remote_source.index("\ndef migration_preflight():", start)
    namespace = {
        "LOCK": tmp_path / "operation.lock",
        "Path": Path,
        "pwd": pwd,
        "stat": stat,
        "os": os,
    }
    exec(remote_source[start:end], namespace)
    lock_is_clear = namespace["lock_is_clear"]

    assert lock_is_clear() is True
    namespace["LOCK"].symlink_to(tmp_path / "missing-target")
    assert lock_is_clear() is False


def test_migration_preflight_checks_framebuffer_bind_writability_as_root_without_mutating_it() -> None:
    remote_script = release_remote._remote_script().decode("utf-8")

    assert 'command(["sudo", "-n", "/usr/bin/test", "-w", str(framebuffer_console_path / "bind")])' in remote_script
    assert 'os.access(framebuffer_console_path / "bind", os.W_OK)' not in remote_script


def test_release_plan_accepts_worktree_directory_using_project_identity(tmp_path: Path) -> None:
    root = tmp_path / "codex-generated-worktree-name"
    root.mkdir()
    (root / "pyproject.toml").write_text('[project]\nname = "pan-tilt-gimbal"\n', encoding="utf-8")
    git = FakeGit({}, [])

    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")

    assert manifest["repository"] == release_components.REPOSITORY_NAME
