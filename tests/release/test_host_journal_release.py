"""Host-journal registry wiring: pins, plan, preflight/apply/verify gates and the rollback receipt."""

from __future__ import annotations

import ast
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import subprocess
from unittest.mock import patch

import pytest
from gimbal_release_support import FakeGit, _index_blob
from release_namespace import patch_release
from tools.release import (
    deploy_host_journal as engine,
    release_adapters,
    release_apply,
    release_components,
    release_git,
    release_helpers,
    release_host_journal as registry,
    release_manifest,
    release_paths,
    release_pins,
    release_preflight,
    release_rollback,
    release_verify,
)


ROOT = Path(__file__).parents[2]
CREATED = "2026-10-12T00:00:00Z"
CONF = registry.HOST_JOURNAL_ARTIFACTS[0]


def make_host_journal_git(*, dirty: set[str] | None = None) -> FakeGit:
    files = {CONF: ("100644", (ROOT / CONF).read_bytes())}
    files[release_pins.HOST_JOURNAL_DEPLOYER] = ("100755", _index_blob(ROOT, release_pins.HOST_JOURNAL_DEPLOYER))
    files[release_pins.HOST_JOURNAL_ENGINE] = ("100644", _index_blob(ROOT, release_pins.HOST_JOURNAL_ENGINE))
    return FakeGit(files, [("M", path) for path in registry.HOST_JOURNAL_PATHS], dirty=dirty)


@pytest.fixture
def planned(tmp_path: Path):
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git = make_host_journal_git()
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc=CREATED)
    return root, git, manifest


def _component(manifest: dict) -> dict:
    return release_preflight._host_journal_component(manifest)


def _preflight(manifest: dict, checks: dict[str, bool] | None = None) -> dict:
    receipt = {
        "schema": release_components.PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": release_manifest._selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": release_helpers._now_utc(),
        "host": release_pins.LYRA_HOST,
        "target": release_pins.LYRA_TARGET,
        "component_id": "host-journal",
        "passed": True,
        "checks": checks if checks is not None else {key: True for key in registry.HOST_JOURNAL_PREFLIGHT_CHECKS},
        "state": {},
    }
    receipt["preflight_sha256"] = release_helpers._record_digest(receipt, "preflight_sha256")
    return receipt


def _deployment_result(release_id: str) -> dict:
    return {
        "status": "success",
        "release_id": release_id,
        "backup_directory": f"{registry.HOST_JOURNAL_BACKUP_ROOT}/20261012T010203Z-{release_id[:12]}",
        "rollback_supported": True,
        "reboot_performed": False,
        "journald_restarted": True,
        "gpio17_or_can_commands_sent": False,
        "checks": {key: True for key in registry.HOST_JOURNAL_RUNTIME_CHECKS},
        "preserved_services": {
            name: {"load": "loaded", "active": "active", "pid": "123", "enabled": "enabled"}
            for name in registry.HOST_JOURNAL_PRESERVED_SERVICES
        },
    }


def _rolled_back(release_id: str, **overrides) -> dict:
    result = {
        "status": "rolled_back",
        "release_id": release_id,
        "config_restored": True,
        "journald_restarted": True,
        "persistent_journal_files_left_in_place": True,
        "pan_tilt_services_unchanged": True,
        "gpio17_or_can_commands_sent": False,
        "checks": {"previous_file_state_restored": True, "journald_active": True},
    }
    return {**result, **overrides}


def _index_constant(path: str, name: str) -> str:
    for node in ast.parse(_index_blob(ROOT, path).decode("utf-8")).body:
        if isinstance(node, ast.Assign) and any(getattr(target, "id", None) == name for target in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError(f"candidate index has no literal {name} in {path}")


def _apply(planned, tmp_path: Path, result: dict | None = None) -> tuple[dict, Path, dict]:
    root, git, manifest = planned
    component = _component(manifest)
    release_id = release_adapters._release_id(component, manifest["commit"])
    preflight_path = tmp_path / "preflight.json"
    preflight_path.write_text(json.dumps(_preflight(manifest)), encoding="utf-8")
    receipt_path = tmp_path / "host-journal-release.json"
    deployment = result if result is not None else _deployment_result(release_id)
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_host_journal_adapter", return_value=deployment) as adapter,
    ):
        applied = release_apply.apply_release(root, manifest, preflight_path, receipt_path)
    adapter.assert_called_once_with(root, "apply", component, manifest["commit"])
    return applied, receipt_path, component


# ---- pins and mirrored constants ----------------------------------------------------------------


def test_approved_host_journal_adapter_hashes_match_candidate_index() -> None:
    wrapper = _index_blob(ROOT, release_pins.HOST_JOURNAL_DEPLOYER)
    engine_bytes = _index_blob(ROOT, release_pins.HOST_JOURNAL_ENGINE)
    approved_wrapper = _index_constant("tools/release/release_pins.py", "APPROVED_HOST_JOURNAL_DEPLOYER_SHA256")
    approved_engine = _index_constant("tools/release/release_pins.py", "APPROVED_HOST_JOURNAL_ENGINE_SHA256")
    assert approved_wrapper == release_pins.APPROVED_HOST_JOURNAL_DEPLOYER_SHA256
    assert approved_engine == release_pins.APPROVED_HOST_JOURNAL_ENGINE_SHA256
    assert hashlib.sha256(wrapper).hexdigest() == approved_wrapper
    assert hashlib.sha256(engine_bytes).hexdigest() == approved_engine
    mode = subprocess.run(
        ["git", "ls-files", "-s", "--", release_pins.HOST_JOURNAL_DEPLOYER],
        cwd=ROOT,
        check=True,
        stdout=subprocess.PIPE,
        text=True,
    ).stdout.split()[0]
    assert mode == "100755"


def test_registry_constants_mirror_the_engine_exactly() -> None:
    assert registry.HOST_JOURNAL_PREFLIGHT_CHECKS == engine.PREFLIGHT_CHECKS
    assert registry.HOST_JOURNAL_RUNTIME_CHECKS == engine.RUNTIME_CHECKS
    assert registry.HOST_JOURNAL_PRESERVED_SERVICES == frozenset(engine.PRESERVED_SERVICES)
    assert registry.HOST_JOURNAL_ARTIFACTS == engine.ARTIFACT_PATHS == (engine.CONF_ARTIFACT,)
    assert registry.HOST_JOURNAL_BACKUP_ROOT == str(engine.BACKUP_ROOT)
    assert release_pins.LYRA_TARGET == engine.TARGET
    assert release_pins.HOST_JOURNAL_ENGINE == "tools/release/deploy_host_journal.py"
    assert (ROOT / release_pins.HOST_JOURNAL_ENGINE).is_file() and (ROOT / CONF).is_file()


def test_release_identity_is_the_engines_own_algorithm(planned) -> None:
    _root, git, manifest = planned
    component = _component(manifest)
    hashes = {item["path"]: item["sha256"] for item in component["transfer_artifacts"]}
    assert release_adapters._release_id(component, manifest["commit"]) == engine.release_identity(manifest["commit"], hashes)
    extra = deepcopy(component)
    extra["transfer_artifacts"].append({"path": "deploy/config/other.conf", "mode": "100644", "sha256": "0" * 64})
    with pytest.raises(release_helpers.ReleaseError, match="Host-journal transfer set"):
        release_adapters._release_id(extra, manifest["commit"])


# ---- plan and classification --------------------------------------------------------------------


def test_plan_registers_the_exact_conf_and_only_a_journald_restart(planned) -> None:
    _root, _git, manifest = planned
    component = _component(manifest)
    assert component["apply_supported"] is True and component["refusal_reasons"] == []
    assert [item["path"] for item in component["transfer_artifacts"]] == [CONF]
    assert component["services"] == [release_helpers._service("systemd-journald.service", "restart")]
    assert component["restart_set"] == [{"host": "Lyra", "unit": "systemd-journald.service"}]
    assert component["deployer"]["path"] == release_pins.HOST_JOURNAL_DEPLOYER and component["deployer"]["mode"] == "100755"
    assert component["adapter_engine"]["path"] == release_pins.HOST_JOURNAL_ENGINE
    assert manifest["runtime_selection"]["component_id"] == "host-journal"
    assert manifest["restart_set"] == [{"host": "Lyra", "unit": "systemd-journald.service"}]
    assert not any(
        item["unit"].startswith(("pan-tilt-gimbal-", "p900-")) for item in component["services"]
    ), "a pan-tilt service must never be a service action of this component"
    release_manifest.revalidate_manifest(ROOT, manifest, check_dirty=False, git=make_host_journal_git())
    release_manifest.revalidate_manifest(ROOT, manifest, check_dirty=False, git=make_host_journal_git(), for_verify=True)


def test_allowlists_name_journald_restart_and_nothing_else() -> None:
    release_components.validate_component_map()
    assert release_components.SERVICE_ACTION_ALLOWLIST["host-journal"] == frozenset(
        {("systemd-journald.service", "restart")}
    )
    assert release_components.COMPONENT_HOST_ALLOWLIST["host-journal"] == release_pins.LYRA_HOST
    assert release_components.ROLLBACK_COMPONENT_LABELS["host-journal"] == "Host journal"
    assert "systemd-journald.service" in release_components.REMOTE_UNIT_ALLOWLIST


@pytest.mark.parametrize(
    ("path", "component"),
    [
        (CONF, "host-journal"),
        (release_pins.HOST_JOURNAL_DEPLOYER, "host-journal"),
        (release_pins.HOST_JOURNAL_ENGINE, "host-journal"),
        ("tools/release/release_host_journal.py", "release-tooling"),
        ("tools/release/release_host_journal_ops.py", "release-tooling"),
        ("tests/release/test_host_journal_deploy.py", "validation"),
        ("tests/release/test_host_journal_release.py", "validation"),
    ],
)
def test_paths_are_classified(path: str, component: str) -> None:
    assert release_paths.component_for_path(path) == component


@pytest.mark.parametrize(
    ("arrange", "reason"),
    [
        (lambda files: files.update({release_pins.HOST_JOURNAL_DEPLOYER: ("100755", b"#!/bin/sh\n")}), "wrapper"),
        (lambda files: files.update({release_pins.HOST_JOURNAL_DEPLOYER: ("100644", files[release_pins.HOST_JOURNAL_DEPLOYER][1])}), "wrapper"),
        (lambda files: files.update({release_pins.HOST_JOURNAL_ENGINE: ("100644", b"print('swapped')\n")}), "engine"),
        (lambda files: files.update({release_pins.HOST_JOURNAL_ENGINE: ("100755", files[release_pins.HOST_JOURNAL_ENGINE][1])}), "engine"),
    ],
)
def test_plan_refuses_an_adapter_that_is_not_the_pinned_one(tmp_path: Path, arrange, reason: str) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git = make_host_journal_git()
    arrange(git.files)
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc=CREATED)
    component = _component(manifest)
    assert component["apply_supported"] is False
    assert any(reason in item for item in component["refusal_reasons"])
    with pytest.raises(release_helpers.ReleaseError, match="unsupported"):
        release_manifest.build_manifest(
            root, "base", git=git, created_at_utc=CREATED, selected_component="host-journal"
        )


def test_plan_refuses_a_dirty_conf_and_a_missing_conf(tmp_path: Path) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    with pytest.raises(release_helpers.ReleaseError, match="Dirty candidate"):
        release_manifest.build_manifest(root, "base", git=make_host_journal_git(dirty={CONF}), created_at_utc=CREATED)
    git = make_host_journal_git()
    git.files.pop(CONF)
    git.changes[:] = [("D", CONF), *[change for change in git.changes if change[1] != CONF]]
    with pytest.raises(release_helpers.ReleaseError, match="artifact is missing"):
        release_manifest.build_manifest(root, "base", git=git, created_at_utc=CREATED)


# ---- preflight and verify -----------------------------------------------------------------------


def test_preflight_receipt_needs_the_exact_passing_check_set(planned, tmp_path: Path) -> None:
    root, _git, manifest = planned
    path = tmp_path / "preflight.json"
    path.write_text(json.dumps(_preflight(manifest)), encoding="utf-8")
    assert release_preflight._load_preflight(path, manifest)["component_id"] == "host-journal"
    checks = {key: True for key in registry.HOST_JOURNAL_PREFLIGHT_CHECKS}
    for broken in ({**checks, "free_space_covers_policy": False}, {k: v for k, v in checks.items() if k != "journald_active"}, {**checks, "extra": True}):
        path.write_text(json.dumps(_preflight(manifest, broken)), encoding="utf-8")
        with pytest.raises(release_helpers.ReleaseError, match="passing check"):
            release_preflight._load_preflight(path, manifest)
    remote = {"passed": True, "checks": checks, "state": {"free_bytes": 1}}
    receipt = release_preflight._host_journal_preflight_receipt(manifest, remote)
    assert receipt["passed"] is True and receipt["component_id"] == "host-journal"
    assert release_preflight._host_journal_preflight_receipt(manifest, {**remote, "passed": False})["passed"] is False
    assert release_preflight._host_journal_preflight_receipt(manifest, {"checks": {**checks, "journald_active": False}})["passed"] is False
    with pytest.raises(release_helpers.ReleaseError, match="no checks"):
        release_preflight._host_journal_preflight_receipt(manifest, {})


def test_verify_preflight_runs_the_host_journal_adapter_and_never_the_others(planned) -> None:
    root, git, manifest = planned
    remote = {"passed": True, "checks": {key: True for key in registry.HOST_JOURNAL_PREFLIGHT_CHECKS}, "state": {}}
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_host_journal_adapter", return_value=remote) as adapter,
        patch_release("_run_camera_stream_adapter") as camera,
    ):
        result = release_verify.verify_release(root, manifest, preflight=True)
    adapter.assert_called_once_with(root, "preflight", _component(manifest), manifest["commit"])
    camera.assert_not_called()
    assert result["component_id"] == "host-journal" and result["passed"] is True


def test_verify_report_exposes_checks_state_and_rollback_availability(planned) -> None:
    root, git, manifest = planned
    remote = {
        "passed": True,
        "checks": {key: True for key in registry.HOST_JOURNAL_RUNTIME_CHECKS},
        "state": {"effective_storage": "persistent"},
        "backup_directory": f"{registry.HOST_JOURNAL_BACKUP_ROOT}/20261012T010203Z-abcdefabcdef",
        "rollback_supported": True,
    }
    with patch_release("GitRepository", return_value=git), patch_release("_run_host_journal_adapter", return_value=remote):
        result = release_verify.verify_release(root, manifest)
    report = result["components"][0]
    assert result["passed"] is True and report["id"] == "host-journal"
    assert report["expected_release_identity"] == release_adapters._release_id(_component(manifest), manifest["commit"])
    assert report["state"] == {"effective_storage": "persistent"} and report["rollback_supported"] is True
    failing = {**remote, "passed": False, "rollback_supported": False}
    with patch_release("GitRepository", return_value=git), patch_release("_run_host_journal_adapter", return_value=failing):
        assert release_verify.verify_release(root, manifest)["passed"] is False


# ---- adapter runner -----------------------------------------------------------------------------


def _run_adapter(mode: str, component: dict, *, stdout: bytes = b'{"passed":true}', code: int = 0, backup=None):
    completed = subprocess.CompletedProcess([], code, stdout=stdout, stderr=b"")
    with patch.object(release_git.subprocess, "run", return_value=completed) as run:
        from tools.release import release_host_journal_ops as ops

        result = ops._run_host_journal_adapter(ROOT, mode, component, "a" * 40, backup=backup)
    return result, run


def test_runner_passes_the_sealed_pairs_and_the_release_id(planned) -> None:
    _root, _git, manifest = planned
    component = _component(manifest)
    for mode in ("preflight", "apply", "verify"):
        _result, run = _run_adapter(mode, component)
        command = run.call_args.args[0]
        release_id = release_adapters._release_id(component, "a" * 40)
        assert command == [
            "bash",
            str(ROOT / release_pins.HOST_JOURNAL_DEPLOYER),
            mode,
            release_id,
            "a" * 40,
            f"{CONF}={component['transfer_artifacts'][0]['sha256']}",
        ]
        assert run.call_args.kwargs["cwd"] == ROOT


def test_runner_rollback_needs_its_backup_and_uses_the_backup_flag(planned) -> None:
    _root, _git, manifest = planned
    component = _component(manifest)
    with pytest.raises(release_helpers.ReleaseError, match="recorded backup"):
        _run_adapter("rollback", component)
    _result, run = _run_adapter("rollback", component, backup="/var/backups/x")
    assert run.call_args.args[0][2:3] == ["rollback"] and run.call_args.args[0][-2:] == ["--backup", "/var/backups/x"]
    with pytest.raises(release_helpers.ReleaseError, match="Unsupported"):
        _run_adapter("restart", component)


def test_runner_exit_status_and_output_contract(planned) -> None:
    _root, _git, manifest = planned
    component = _component(manifest)
    assert _run_adapter("preflight", component, stdout=b'{"passed":false}', code=1)[0] == {"passed": False}
    assert _run_adapter("verify", component, stdout=b'{"passed":false}', code=1)[0] == {"passed": False}
    with pytest.raises(release_helpers.ReleaseError, match="boom"):
        _run_adapter("apply", component, stdout=b'{"error":"boom"}', code=1)
    with pytest.raises(release_helpers.ReleaseError, match="malformed"):
        _run_adapter("apply", component, stdout=b"not json")
    with pytest.raises(release_helpers.ReleaseError, match="JSON object"):
        _run_adapter("apply", component, stdout=b"[]")


def test_runner_accepts_a_pinned_historical_adapter_for_read_only_verify_only(planned) -> None:
    _root, _git, manifest = planned
    old_engine = b"historical host-journal engine"
    component = deepcopy(_component(manifest))
    component["adapter_engine"]["sha256"] = hashlib.sha256(old_engine).hexdigest()

    class HistoricalGit:
        def __init__(self, _root: Path) -> None:
            pass

        def file_at(self, _commit: str, path: str):
            return ("100644", old_engine) if path == release_pins.HOST_JOURNAL_ENGINE else None

    with patch_release("GitRepository", HistoricalGit):
        result, run = _run_adapter("verify", component)
        assert result == {"passed": True} and run.call_count == 1
        for mode in ("preflight", "apply"):
            with pytest.raises(release_helpers.ReleaseError, match="pinned host-journal release engine"):
                _run_adapter(mode, component)
        component["adapter_engine"]["sha256"] = "0" * 64
        with pytest.raises(release_helpers.ReleaseError, match="does not match its source commit"):
            _run_adapter("verify", component)


def test_runner_refuses_local_files_that_differ_from_their_pins(planned, tmp_path: Path) -> None:
    from tools.release import release_host_journal_ops as ops

    _root, _git, manifest = planned
    for path in (release_pins.HOST_JOURNAL_DEPLOYER, release_pins.HOST_JOURNAL_ENGINE):
        (tmp_path / path).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / path).write_bytes((ROOT / path).read_bytes())
    with patch.object(release_git.subprocess, "run") as run:
        (tmp_path / release_pins.HOST_JOURNAL_ENGINE).write_bytes(b"tampered")
        with pytest.raises(release_helpers.ReleaseError, match="differ from their reviewed hashes"):
            ops._run_host_journal_adapter(tmp_path, "apply", _component(manifest), "a" * 40)
        run.assert_not_called()


# ---- apply and rollback -------------------------------------------------------------------------


def test_apply_receipt_and_rollback_are_pinned_to_the_host_journal_adapter(planned, tmp_path: Path) -> None:
    applied, receipt_path, component = _apply(planned, tmp_path)
    receipt = applied["receipt"]
    release_id = receipt["release_id"]
    assert receipt["component_ids"] == ["host-journal"] and receipt["service_actions"] == component["services"]
    assert receipt["reboot_performed"] is False and receipt["rollback_supported"] is True
    assert receipt["safety_receipts"] == registry.HOST_JOURNAL_SAFETY_RECEIPTS
    assert receipt["backup"]["directory"].startswith(registry.HOST_JOURNAL_BACKUP_ROOT + "/")
    release_rollback._validate_success_receipt(receipt)
    assert json.loads(receipt_path.read_text(encoding="utf-8"))["release_id"] == release_id

    output = json.dumps(_rolled_back(release_id)).encode() + b"\n"
    with patch.object(
        release_git.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, stdout=output, stderr=b"")
    ) as run:
        rolled_back = release_rollback.rollback_release(receipt_path, root=ROOT)
    assert run.call_args.args[0] == [
        "bash",
        str(ROOT / release_pins.HOST_JOURNAL_DEPLOYER),
        "rollback",
        release_id,
        "--backup",
        receipt["backup"]["directory"],
    ]
    assert rolled_back["receipt"]["status"] == "rolled_back"
    assert json.loads(receipt_path.read_text(encoding="utf-8"))["status"] == "rolled_back"
    assert not any("restart" in part or "systemctl" in part for part in run.call_args.args[0])


@pytest.mark.parametrize(
    "mutate",
    [
        lambda result: result.update(status="failed"),
        lambda result: result.update(release_id="1" * 64),
        lambda result: result.update(rollback_supported=False),
        lambda result: result.update(reboot_performed=True),
        lambda result: result.update(gpio17_or_can_commands_sent=True),
        lambda result: result["checks"].update(config_hash_matches=False),
        lambda result: result["checks"].pop("config_hash_matches"),
        lambda result: result["checks"].update(extra=True),
        lambda result: result.update(checks=None),
        lambda result: result.update(backup_directory="/var/backups/pan-tilt-gimbal-camera-stream/20261012T010203Z-abcdefabcdef"),
        lambda result: result.update(backup_directory=result["backup_directory"] + "; rm -rf /"),
        lambda result: result.update(backup_directory=None),
        lambda result: result["preserved_services"].pop("pan-tilt-gimbal-api.service"),
        lambda result: result.update(preserved_services=[]),
    ],
)
def test_apply_refuses_an_adapter_success_without_the_exact_receipt(planned, tmp_path: Path, mutate) -> None:
    _root, _git, manifest = planned
    release_id = release_adapters._release_id(_component(manifest), manifest["commit"])
    result = _deployment_result(release_id)
    mutate(result)
    with pytest.raises(release_helpers.ReleaseError, match="Host-journal adapter returned|exact"):
        _apply(planned, tmp_path, result)
    assert not (tmp_path / "host-journal-release.json").exists()


def test_apply_refuses_without_a_matching_preflight_or_over_an_existing_receipt(planned, tmp_path: Path) -> None:
    root, git, manifest = planned
    receipt_path = tmp_path / "receipt.json"
    receipt_path.write_text("{}", encoding="utf-8")
    preflight_path = tmp_path / "preflight.json"
    preflight_path.write_text(json.dumps(_preflight(manifest)), encoding="utf-8")
    with patch_release("GitRepository", return_value=git), patch_release("_run_host_journal_adapter") as adapter:
        with pytest.raises(release_helpers.ReleaseError, match="Receipt already exists"):
            release_apply.apply_release(root, manifest, preflight_path, receipt_path)
        receipt_path.unlink()
        preflight_path.write_text(json.dumps(_preflight(manifest, {"journald_active": True})), encoding="utf-8")
        with pytest.raises(release_helpers.ReleaseError, match="passing check"):
            release_apply.apply_release(root, manifest, preflight_path, receipt_path)
        with pytest.raises(release_helpers.ReleaseError, match="Cannot read preflight"):
            release_apply.apply_release(root, manifest, tmp_path / "missing.json", receipt_path)
    adapter.assert_not_called()


@pytest.mark.parametrize(
    "output",
    [
        b"not json",
        json.dumps(_rolled_back("1" * 64)).encode(),
        json.dumps({"status": "rolled_back"}).encode(),
        b"[]",
    ],
)
def test_rollback_with_ambiguous_output_leaves_the_receipt_unchanged(planned, tmp_path: Path, output: bytes) -> None:
    applied, receipt_path, _component_record = _apply(planned, tmp_path)
    release_id = applied["receipt"]["release_id"]
    before = receipt_path.read_bytes()
    outputs = [
        output,
        json.dumps(_rolled_back(release_id, config_restored=False)).encode(),
        json.dumps(_rolled_back(release_id, persistent_journal_files_left_in_place=False)).encode(),
        json.dumps(_rolled_back(release_id, pan_tilt_services_unchanged=False)).encode(),
        json.dumps(_rolled_back(release_id, gpio17_or_can_commands_sent=True)).encode(),
        json.dumps(_rolled_back(release_id, checks={"journald_active": False})).encode(),
        json.dumps(_rolled_back(release_id, checks={})).encode(),
    ]
    for stdout in outputs:
        with patch.object(
            release_git.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, stdout=stdout, stderr=b"")
        ):
            with pytest.raises(release_helpers.ReleaseError, match="malformed|ambiguous"):
                release_rollback.rollback_release(receipt_path, root=ROOT)
        assert receipt_path.read_bytes() == before


def test_rollback_failure_status_and_unpinned_local_adapter_leave_the_receipt_unchanged(planned, tmp_path: Path) -> None:
    applied, receipt_path, _component_record = _apply(planned, tmp_path)
    before = receipt_path.read_bytes()
    with patch.object(
        release_git.subprocess, "run", return_value=subprocess.CompletedProcess([], 1, stdout=b"", stderr=b"journald refused")
    ):
        with pytest.raises(release_helpers.ReleaseError, match="Host journal rollback deployer failed"):
            release_rollback.rollback_release(receipt_path, root=ROOT)
    assert receipt_path.read_bytes() == before
    with patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match="differ from their reviewed hashes"):
            release_rollback.rollback_release(receipt_path, root=tmp_path)
    run.assert_not_called()
    assert receipt_path.read_bytes() == before


def test_receipt_validation_pins_backup_root_safety_and_component(planned, tmp_path: Path) -> None:
    applied, _receipt_path, _component_record = _apply(planned, tmp_path)
    receipt = applied["receipt"]

    def sealed(**changes) -> dict:
        value = {**deepcopy(receipt), **changes}
        value["receipt_sha256"] = release_helpers._record_digest(value, "receipt_sha256")
        return value

    release_rollback._validate_success_receipt(sealed())
    wrong_root = f"/var/backups/pan-tilt-gimbal-camera-stream/20261012T010203Z-{receipt['release_id'][:12]}"
    for changes, message in (
        ({"backup": {"known": True, "directory": wrong_root}}, "valid known migration backup"),
        ({"safety_receipts": {**receipt["safety_receipts"], "pan_tilt_services_unchanged": False}}, "safety evidence"),
        ({"safety_receipts": {"gpio17_unchanged": True, "can_or_motor_commands_sent": False}}, "safety evidence"),
        ({"component_ids": ["host-journal", "camera-stream"]}, "one approved"),
        ({"service_actions": []}, "service actions"),
        ({"reboot_performed": True}, "invalid or unsupported"),
    ):
        with pytest.raises(release_helpers.ReleaseError, match=message):
            release_rollback._validate_success_receipt(sealed(**changes))
