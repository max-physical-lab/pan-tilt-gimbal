"""Recovery of a failed control-runtime apply and the remote recovery script."""

from __future__ import annotations

import hashlib
import json
import os
import re
import subprocess
from pathlib import Path
from unittest.mock import patch

import pytest
from gimbal_release_support import FakeGit, _load_control_runtime_remote_helpers, make_control_runtime_git
from release_namespace import patch_release, set_release
from tools.release import (
    deploy_control_runtime as control_runtime_deploy,
    deploy_imu_observer as imu_observer_deploy,
    release_components,
    release_helpers,
    release_manifest,
    release_pins,
    release_recovery,
)


def _known_failed_apply_manifest(root: Path, git: FakeGit) -> dict:
    manifest = release_manifest.build_manifest(
        root, "base", git=git, created_at_utc="2026-10-05T00:00:00Z",
        selected_component="gimbal-control-runtime",
    )
    component = next(item for item in manifest["components"] if item["id"] == "gimbal-control-runtime")
    component["transfer_artifacts"] = [
        item for item in component["transfer_artifacts"]
        if item["path"] != release_pins.FAILED_APPLY_OMITTED_CONTROL_ARTIFACT
    ]
    selection = manifest["runtime_selection"]
    component_sha = hashlib.sha256(release_helpers._canonical_json(component)).hexdigest()
    selection["component_sha256"] = component_sha
    selection["selection_sha256"] = hashlib.sha256(
        release_helpers._canonical_json({"component_id": "gimbal-control-runtime", "component_sha256": component_sha})
    ).hexdigest()
    manifest["manifest_sha256"] = release_helpers._manifest_digest(manifest)
    return manifest


def test_failed_apply_recovery_accepts_only_exact_manifest_and_writes_typed_receipt(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, wrapper, engine = make_control_runtime_git()
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256", hashlib.sha256(wrapper).hexdigest())
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_ENGINE_SHA256", hashlib.sha256(engine).hexdigest())
    manifest = _known_failed_apply_manifest(root, git)
    set_release(monkeypatch, "FAILED_APPLY_MANIFEST_SHA256", manifest["manifest_sha256"])
    set_release(monkeypatch, "FAILED_APPLY_SOURCE_COMMIT", manifest["commit"])
    manifest_path = tmp_path / "failed-apply.json"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
    remote_result = {
        "schema": "pan-tilt-gimbal.failed-apply-recovery-result.v1",
        "status": "recovered",
        "checks": {"exact_failed_owner": True},
        "restored_runtime_checks": {"api_healthy": True, "panel_restored": True, "imu_restored": True},
        "evidence": {"ingress_gate_removed_after_verification": True},
        "ingress_gate_left_in_place": False,
    }
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_control_runtime_adapter", return_value=remote_result) as adapter,
    ):
        result = release_recovery.recover_failed_control_runtime_apply(manifest_path, root=root)

    component = next(item for item in manifest["components"] if item["id"] == "gimbal-control-runtime")
    expected_rid = release_recovery._failed_apply_release_identity(component, manifest["commit"])
    adapter.assert_called_once_with(
        root.resolve(), "recover", component, manifest["commit"], release_id_override=expected_rid
    )
    receipt = result["receipt"]
    assert receipt["schema"] == release_recovery.FAILED_APPLY_RECOVERY_SCHEMA
    assert receipt["status"] == "recovered"
    assert receipt["failed_release_id"] == expected_rid
    assert receipt["receipt_sha256"] == release_helpers._record_digest(receipt, "receipt_sha256")
    assert json.loads(Path(result["receipt_path"]).read_text())["receipt_sha256"] == receipt["receipt_sha256"]


def test_failed_apply_recovery_refuses_unrecognized_manifest_before_adapter(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, wrapper, engine = make_control_runtime_git()
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256", hashlib.sha256(wrapper).hexdigest())
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_ENGINE_SHA256", hashlib.sha256(engine).hexdigest())
    manifest = _known_failed_apply_manifest(root, git)
    set_release(monkeypatch, "FAILED_APPLY_MANIFEST_SHA256", "f" * 64)
    set_release(monkeypatch, "FAILED_APPLY_SOURCE_COMMIT", "e" * 40)
    manifest_path = tmp_path / "other-manifest.json"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_control_runtime_adapter") as adapter,
        pytest.raises(release_helpers.ReleaseError, match="exact known failed apply"),
    ):
        release_recovery.recover_failed_control_runtime_apply(manifest_path, root=root)
    adapter.assert_not_called()


def test_failed_apply_recovery_adapter_uses_historical_artifact_set() -> None:
    hashes = {path: "a" * 64 for path in control_runtime_deploy.RECOVERY_ARTIFACT_PATHS}
    completed = subprocess.CompletedProcess([], 0, b'{"status":"recovered"}', b"")

    with patch.object(control_runtime_deploy.subprocess, "run", return_value=completed) as remote:
        payload = control_runtime_deploy.invoke_remote(
            "recover", "b" * 64, "c" * 40, hashes
        )

    assert payload == {"status": "recovered"}
    command = remote.call_args.args[0]
    remote_command = command[-1]
    assert "src/gimbalctl/phase1/tref_search.py=" not in remote_command
    assert "src/gimbalctl/phase1/coordinator.py=" in remote_command
    assert "src/gimbalctl/encoder/stationary_capture.py=" in remote_command


def test_local_recovery_wrapper_returns_success_for_recovered_status(capsys: pytest.CaptureFixture[str]) -> None:
    commit = "c" * 40
    hashes = {path: "a" * 64 for path in control_runtime_deploy.RECOVERY_ARTIFACT_PATHS}
    release_id = control_runtime_deploy.recovery_release_identity(commit, hashes)
    arguments = ["recover", release_id, commit, *(f"{path}={hashes[path]}" for path in hashes)]

    with patch.object(control_runtime_deploy, "invoke_remote", return_value={"status": "recovered"}):
        exit_code = control_runtime_deploy.main(arguments)

    assert exit_code == 0
    assert json.loads(capsys.readouterr().out) == {"status": "recovered"}


def test_local_runtime_wrapper_rejects_recovered_status_outside_recovery_mode(
    capsys: pytest.CaptureFixture[str],
) -> None:
    commit = "c" * 40
    hashes = {path: "a" * 64 for path in control_runtime_deploy.ARTIFACT_PATHS}
    release_id = control_runtime_deploy.release_identity(commit, hashes)
    arguments = ["verify", release_id, commit, *(f"{path}={hashes[path]}" for path in hashes)]

    with patch.object(control_runtime_deploy, "invoke_remote", return_value={"status": "recovered"}):
        exit_code = control_runtime_deploy.main(arguments)

    assert exit_code == 1
    assert json.loads(capsys.readouterr().out) == {"status": "recovered"}


def test_failed_apply_recovery_adapter_rejects_current_artifact_set() -> None:
    hashes = {path: "a" * 64 for path in control_runtime_deploy.ARTIFACT_PATHS}

    with pytest.raises(control_runtime_deploy.DeployError, match="artifact set or ordering"):
        control_runtime_deploy.invoke_remote(
            "recover", "b" * 64, "c" * 40, hashes
        )


@pytest.mark.parametrize(
    ("api", "gpio", "holders", "holders_known", "current", "backup", "dropin", "runtime", "artifacts", "expected"),
    [
        ({"LoadState": "loaded", "ActiveState": "failed", "MainPID": "0"}, {"level": "low"}, set(), True, True, True, True, True, True, True),
        ({"LoadState": "loaded", "ActiveState": "failed", "MainPID": "0"}, {"level": "high"}, set(), True, True, True, True, True, True, False),
        ({"LoadState": "loaded", "ActiveState": "failed", "MainPID": "0"}, {"level": "unknown"}, set(), True, True, True, True, True, True, None),
        ({"LoadState": "loaded", "ActiveState": "failed", "MainPID": "0"}, {"level": "low"}, {"4321"}, True, True, True, True, True, True, False),
        ({"LoadState": "loaded", "ActiveState": "active", "MainPID": "77"}, {"level": "low"}, set(), True, True, True, True, True, True, False),
        ({"LoadState": "loaded", "ActiveState": "failed", "MainPID": "0"}, {"level": "low"}, set(), False, True, True, True, True, True, None),
        ({"LoadState": "loaded", "ActiveState": "failed", "MainPID": "0"}, {"level": "low"}, set(), True, False, True, True, True, True, False),
        ({"LoadState": "loaded", "ActiveState": "failed", "MainPID": "0"}, {"level": "low"}, set(), True, True, False, True, True, True, False),
    ],
)
def test_failed_apply_recovery_preconditions_refuse_unsafe_or_unknown_state(
    api, gpio, holders, holders_known, current, backup, dropin, runtime, artifacts, expected
) -> None:
    helpers = _load_control_runtime_remote_helpers("failed_apply_recovery_preconditions")
    checks = helpers["failed_apply_recovery_preconditions"](
        "a" * 64, api, gpio, holders, holders_known, current, backup, dropin, runtime, artifacts, True
    )
    outcome = all(value is True for value in checks.values())
    if expected is None:
        assert outcome is False
        assert any(value is None for value in checks.values())
    else:
        assert outcome is expected


def _run_remote_failed_apply_recovery(
    tmp_path: Path, *, panel_restore_ok: bool = True, fence_unit_ok: bool = True,
    readback_fails_after_gate_delete: bool = False, gate_reinsert_ok: bool = True,
) -> tuple[dict, list[str], dict]:
    import stat

    root = tmp_path
    releases = root / "releases"
    manifests = root / "manifests"
    previous = releases / ("control-runtime-" + "b" * 12)
    candidate = releases / ("control-runtime-" + "a" * 12)
    previous.mkdir(parents=True)
    candidate.mkdir()
    artifact = candidate / "api.py"
    artifact.write_text("candidate", encoding="utf-8")
    digest = hashlib.sha256(artifact.read_bytes()).hexdigest()
    rid = "a" * 64
    commit = "c" * 40
    current = root / "current"
    current.symlink_to(candidate, target_is_directory=True)
    manifests.mkdir()
    runtime_manifest = manifests / f"{rid}.json"
    sealed_manifest = {"component": "gimbal-control-runtime", "release_id": rid,
                       "source_commit": commit, "artifacts": {str(artifact): digest}}
    sealed_manifest["manifest_sha256"] = release_helpers._record_digest(sealed_manifest, "manifest_sha256")
    runtime_manifest.write_text(json.dumps(sealed_manifest), encoding="utf-8")
    dropin = root / "control-runtime.conf"
    dropin.write_bytes(b"failed managed drop-in")
    units = {
        "pan-tilt-gimbal-api.service": {"LoadState": "loaded", "ActiveState": "failed", "MainPID": "0"},
        "pan-tilt-gimbal-panel.service": {"LoadState": "loaded", "ActiveState": "inactive", "MainPID": "0"},
        "pan-tilt-gimbal-imu-observer.service": {"LoadState": "loaded", "ActiveState": "inactive", "MainPID": "0"},
        "pan-tilt-gimbal-control.service": {"LoadState": "loaded", "ActiveState": "inactive", "MainPID": "0"},
        "p900-gimbal-api.service": {"LoadState": "not-found", "ActiveState": "inactive", "MainPID": "0"},
    }
    prior_snapshot = {unit: {"load": "loaded", "active": "inactive"} for unit in units}
    prior_snapshot["pan-tilt-gimbal-api.service"] = {"load": "loaded", "active": "failed", "pid": "0"}
    services_before = {
        unit: {"active": "active" if unit.endswith(("api.service", "panel.service")) else "inactive"}
        for unit in units
    }
    backup = {"record": {"services_before": services_before}, "previous_release": previous,
              "prior_dropin": b"old managed drop-in", "prior_release_id": "b" * 64,
              "prior_commit": "d" * 40, "prior_hashes": {"api.py": "e" * 64}, "path": "backup.json"}
    gate_state = {"present": False}
    gate_delete_readback_pending = {"value": False}
    gate_delete_readback_failed = {"value": False}
    events: list[str] = []
    def service_snapshot():
        snapshot = {unit: {"load": state["LoadState"], "active": state["ActiveState"], "pid": state["MainPID"]}
                    for unit, state in units.items()}
        return snapshot
    def systemd(unit):
        return dict(units[unit])
    def sudo(*args, **kwargs):
        if args[:2] == ("rm", "-f"):
            Path(args[2]).unlink(missing_ok=True)
        elif args[:2] == ("systemctl", "start"):
            unit = args[2]
            units[unit].update(ActiveState="active", MainPID="100")
            events.append("start:" + unit)
        elif args[:2] == ("systemctl", "stop"):
            unit = args[2]
            if not (unit == "pan-tilt-gimbal-api.service" and units[unit]["ActiveState"] == "failed"):
                units[unit].update(ActiveState="inactive", MainPID="0")
            events.append("stop:" + unit)
        elif args[:2] == ("systemctl", "reset-failed"):
            unit = args[2]
            units[unit].update(ActiveState="inactive", MainPID="0")
            events.append("reset-failed:" + unit)
        elif args[:3] == ("iptables", "-w", "-I"):
            gate_state["present"] = gate_reinsert_ok
            events.append("gate:reinsert")
        return None
    def gate_tailnet(enabled):
        gate_state["present"] = enabled
        if not enabled and readback_fails_after_gate_delete:
            gate_delete_readback_pending["value"] = True
        events.append("gate:on" if enabled else "gate:off")
    def firewall_present():
        if (gate_delete_readback_pending["value"] and not gate_delete_readback_failed["value"]):
            gate_delete_readback_failed["value"] = True
            raise RuntimeError("injected ambiguous firewall readback after delete")
        return gate_state["present"]
    def atomic_link(path):
        current.unlink()
        current.symlink_to(path, target_is_directory=True)
        events.append("link:restore")
    def install_managed_dropin(contents, _suffix):
        dropin.write_bytes(contents)
        events.append("dropin:restore")
    namespace = {
        "re": re, "os": os, "stat": stat, "json": json, "hashlib": hashlib,
        "Path": Path, "API_UNIT": "pan-tilt-gimbal-api.service",
        "PANEL_UNIT": "pan-tilt-gimbal-panel.service", "IMU_UNIT": "pan-tilt-gimbal-imu-observer.service",
        "CONTROL_UNIT": "pan-tilt-gimbal-control.service", "OLD_API_UNITS": ("p900-gimbal-api.service",),
        "FIREWALL_ARGS": [],
        "RELEASES": releases, "MANIFEST_ROOT": manifests, "CURRENT": current, "DROPIN": dropin,
        "systemd": systemd, "service_snapshot": service_snapshot,
        "physical_gpio17_readback": lambda: {"level": "low", "status": "ok"},
        "can_holders": lambda: (set(), True), "recovery_backup": lambda *_: (backup, None),
        "control_runtime_dropin": lambda *_: b"failed managed drop-in",
        "firewall_present": firewall_present, "gate_tailnet": gate_tailnet,
        "failed_apply_recovery_preconditions": _load_control_runtime_remote_helpers(
            "failed_apply_recovery_preconditions"
        )["failed_apply_recovery_preconditions"],
        "verify_seal": lambda value, field: value.get(field) == release_helpers._record_digest(value, field),
        "same_service_state": lambda left, right: left == right,
        "root_managed_runtime_manifest": lambda path, value, expected_rid, expected_commit, expected_artifacts: (
            path.is_file() and value.get("release_id") == expected_rid
            and value.get("source_commit") == expected_commit
            and value.get("artifacts") == expected_artifacts
        ),
        "root_managed_dropin_matches": lambda expected: dropin.is_file() and dropin.read_bytes() == expected,
        "managed_release_directory": lambda path: path.is_dir() and not path.is_symlink()
            and path.resolve().parent == releases.resolve(),
        "runtime_artifacts_match": lambda release_dir, hashes: all(
            (release_dir / path).is_file()
            and hashlib.sha256((release_dir / path).read_bytes()).hexdigest() == digest
            for path, digest in hashes.items()
        ),
        "atomic_link": atomic_link, "install_managed_dropin": install_managed_dropin,
        "sudo": sudo,
        "wait_unit": lambda unit, active, _timeout: (
            (active is False or unit != "pan-tilt-gimbal-panel.service" or panel_restore_ok)
            and (fence_unit_ok or active is True)
            and units[unit]["ActiveState"] == ("active" if active else "inactive")
        ),
        "wait_api": lambda: True, "wait_imu_observer": lambda: True,
        "check_release_runtime": lambda *_args, **_kwargs: (events.append("runtime:verified") or {
            "passed": True, "checks": {"api_healthy": True, "panel_restored": True, "imu_restored": True}
        }),
    }
    remote = _load_control_runtime_remote_helpers("recover_failed_apply", "ensure_tailnet_gate", "inactive_control_owners")
    remote.update(namespace)
    return remote["recover_failed_apply"](rid, commit, {"api.py": digest}), events, gate_state


def test_failed_apply_recovery_restores_services_before_opening_ingress(tmp_path: Path) -> None:
    result, events, gate = _run_remote_failed_apply_recovery(tmp_path)

    assert result["status"] == "recovered", result.get("evidence", {}).get("error") or result
    assert events.index("gate:on") < events.index("link:restore")
    assert events.index("gate:on") < events.index("stop:pan-tilt-gimbal-api.service")
    assert events.index("stop:pan-tilt-gimbal-api.service") < events.index("reset-failed:pan-tilt-gimbal-api.service")
    assert events.index("stop:pan-tilt-gimbal-api.service") < events.index("stop:pan-tilt-gimbal-panel.service")
    assert events.index("stop:pan-tilt-gimbal-panel.service") < events.index("stop:pan-tilt-gimbal-imu-observer.service")
    assert events.index("stop:pan-tilt-gimbal-imu-observer.service") < events.index("link:restore")
    assert events.index("link:restore") < events.index("start:pan-tilt-gimbal-api.service")
    assert events.index("runtime:verified") < events.index("gate:off")
    assert gate["present"] is False


def test_failed_apply_recovery_keeps_ingress_gated_after_partial_restore(tmp_path: Path) -> None:
    result, events, gate = _run_remote_failed_apply_recovery(tmp_path, panel_restore_ok=False)

    assert result["status"] == "failed", result
    assert gate["present"] is True
    assert "gate:off" not in events


def test_failed_apply_recovery_fencing_failure_keeps_gate_and_release_unchanged(tmp_path: Path) -> None:
    result, events, gate = _run_remote_failed_apply_recovery(tmp_path, fence_unit_ok=False)

    assert result["status"] == "failed"
    assert gate["present"] is True
    assert "link:restore" not in events
    assert "gate:off" not in events


def test_failed_gate_removal_readback_reinstalls_gate_before_returning(tmp_path: Path) -> None:
    result, events, gate = _run_remote_failed_apply_recovery(tmp_path, readback_fails_after_gate_delete=True)

    assert result["status"] == "failed"
    assert gate["present"] is True
    assert events.index("gate:off") < events.index("gate:reinsert")
    assert result["ingress_gate_left_in_place"] is True


def test_failed_gate_reinsertion_is_reported_unknown_not_failed(tmp_path: Path) -> None:
    result, events, gate = _run_remote_failed_apply_recovery(
        tmp_path, readback_fails_after_gate_delete=True, gate_reinsert_ok=False
    )

    assert result["status"] == "unknown"
    assert result["ingress_gate_left_in_place"] is False
    assert events.index("gate:off") < events.index("gate:reinsert")
    assert gate["present"] is False


@pytest.mark.parametrize(
    "control,legacy,expected",
    [
        ({"LoadState": "loaded", "ActiveState": "inactive", "MainPID": "0"},
         {"LoadState": "not-found", "ActiveState": "inactive", "MainPID": "0"}, True),
        ({"LoadState": "loaded", "ActiveState": "active", "MainPID": "55"},
         {"LoadState": "not-found", "ActiveState": "inactive", "MainPID": "0"}, False),
        ({"LoadState": "query-error", "ActiveState": "unknown", "MainPID": "0"},
         {"LoadState": "not-found", "ActiveState": "inactive", "MainPID": "0"}, False),
        ({"LoadState": "loaded", "ActiveState": "inactive", "MainPID": "0"},
         {"LoadState": "loaded", "ActiveState": "failed", "MainPID": "0"}, False),
    ],
)
def test_recovery_requires_split_and_legacy_control_owners_known_inactive(control, legacy, expected) -> None:
    helpers = _load_control_runtime_remote_helpers("inactive_control_owners")
    helpers["CONTROL_UNIT"] = "split.service"
    helpers["OLD_API_UNITS"] = ("old-api.service",)
    helpers["systemd"] = lambda unit: control if unit == "split.service" else legacy

    states, inactive = helpers["inactive_control_owners"]()

    assert inactive is expected
    assert set(states) == {"split.service", "old-api.service"}


def test_remote_recovery_reports_success_exit_code_for_recovered_result() -> None:
    exit_code = _load_control_runtime_remote_helpers("adapter_exit_code")["adapter_exit_code"]

    assert exit_code({"status": "recovered"}) == 0
    assert exit_code({"status": "failed"}) == 1
    assert exit_code({"status": "unknown"}) == 1


def test_failed_apply_recovery_timeout_is_recorded_unknown(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, wrapper, engine = make_control_runtime_git()
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256", hashlib.sha256(wrapper).hexdigest())
    set_release(monkeypatch, "APPROVED_CONTROL_RUNTIME_ENGINE_SHA256", hashlib.sha256(engine).hexdigest())
    manifest = _known_failed_apply_manifest(root, git)
    set_release(monkeypatch, "FAILED_APPLY_MANIFEST_SHA256", manifest["manifest_sha256"])
    set_release(monkeypatch, "FAILED_APPLY_SOURCE_COMMIT", manifest["commit"])
    manifest_path = tmp_path / "failed-apply-timeout.json"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
    timeout = subprocess.TimeoutExpired("adapter", 180)
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_control_runtime_adapter", side_effect=timeout),
    ):
        result = release_recovery.recover_failed_control_runtime_apply(manifest_path, root=root)

    assert result["receipt"]["status"] == "unknown"
    assert result["receipt"]["evidence"] == {"adapter_error": "TimeoutExpired: Command 'adapter' timed out after 180 seconds"}


def test_control_runtime_execstart_normalization_ignores_only_runtime_fields() -> None:
    first = (
        "{ path=/usr/bin/python3 ; argv[]=/usr/bin/python3 /opt/gimbal/api.py ; "
        "ignore_errors=no ; start_time=[1.2s] ; stop_time=[n/a] ; pid=321 ; code=(null) ; status=0/0 }"
    )
    restarted = first.replace("start_time=[1.2s]", "start_time=[2.4s]").replace("pid=321", "pid=654")
    changed_command = restarted.replace("/opt/gimbal/api.py", "/tmp/other-api.py")
    normalize = _load_control_runtime_remote_helpers("normalized_exec_start")["normalized_exec_start"]

    assert normalize(first) == normalize(restarted)
    assert normalize(first) != normalize(changed_command)


def test_control_runtime_requires_fresh_52hz_imu_after_service_restart() -> None:
    payload = {
        "gimbal": {
            "imu": {
                "state": "sampling_52hz",
                "fresh": True,
                "latest": {"metrics": {"gyro_sample_rate_hz": 53.0, "accel_sample_rate_hz": 52.5}},
            }
        }
    }

    remote = _load_control_runtime_remote_helpers("api_gimbal", "imu_observer_ready")
    assert remote["imu_observer_ready"](payload)
    payload["gimbal"]["imu"]["latest"]["metrics"]["gyro_sample_rate_hz"] = True
    assert not remote["imu_observer_ready"](payload)


def test_control_runtime_imu_gate_follows_the_reported_stream_rate() -> None:
    from gimbalctl.hardware.imu_timing import StreamTiming

    remote = _load_control_runtime_remote_helpers("api_gimbal", "imu_observer_ready")
    bands = remote["IMU_STREAM_BANDS"]
    for hz in (104, 208, 416):
        assert bands[hz] == pytest.approx(StreamTiming(hz).gate_band_hz)
    assert bands[52] == (45.0, 60.0)

    def payload(stream_hz, rate):
        imu = {"state": "sampling_52hz", "fresh": True, "latest": {"metrics": {"gyro_sample_rate_hz": rate, "accel_sample_rate_hz": rate}}}
        if stream_hz is not None:
            imu["stream_hz"] = stream_hz
        return {"gimbal": {"imu": imu}}

    assert remote["imu_observer_ready"](payload(208, 211.0))
    assert not remote["imu_observer_ready"](payload(None, 211.0))  # an unreported rate is held to 52 Hz
    assert not remote["imu_observer_ready"](payload(208, 53.0))
    assert not remote["imu_observer_ready"](payload(7, 211.0))


def test_imu_observer_release_gate_matches_all_adapter_runtime_checks() -> None:
    assert release_components.IMU_OBSERVER_RUNTIME_CHECKS == imu_observer_deploy.RUNTIME_CHECKS
    assert release_components.IMU_OBSERVER_PREFLIGHT_CHECKS == imu_observer_deploy.PREFLIGHT_CHECKS
