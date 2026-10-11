from __future__ import annotations

import copy
import hashlib
import json
import os
from pathlib import Path
import subprocess

import pytest

from tools.release import status as release_status
from tools.release import status_identity
from tools.release import deploy_imu_observer as observer_deploy
from tools.release import runtime_status
from tools.release import release_components
from tools.release import release_helpers
from tools.release import release_manifest
from tools.release import release_paths
from release_namespace import set_release


def test_tailnet_panel_status_inventory_matches_release_artifacts() -> None:
    assert runtime_status.COMPONENTS["tailnet-panel"]["artifacts"] == release_paths.TAILNET_PANEL_ARTIFACTS
    assert "web/system.html" in runtime_status.COMPONENTS["tailnet-panel"]["artifacts"]
    assert "web/motor/stop-requests.mjs" in runtime_status.COMPONENTS["tailnet-panel"]["artifacts"]
    assert "web/core/control-client.mjs" in runtime_status.COMPONENTS["tailnet-panel"]["artifacts"]
    assert "src/gimbalctl/panel/web_assets.py" in runtime_status.COMPONENTS["tailnet-panel"]["artifacts"]


def test_control_runtime_status_inventory_matches_release_artifacts() -> None:
    artifacts = runtime_status.COMPONENTS["gimbal-control-runtime"]["artifacts"]

    assert "src/gimbalctl/motion/position_coordinates.py" in artifacts
    assert "src/gimbalctl/motion/coordinated_path_planning.py" in artifacts
    assert "src/gimbalctl/motion/axis_position_state.py" in artifacts
    assert "src/gimbalctl/motion/axis_profiles.py" in artifacts
    assert "src/gimbalctl/motion/position_feedback.py" in artifacts
    assert "src/gimbalctl/motion/position_controller.py" in artifacts
    assert "src/gimbalctl/motion/snapshot.py" in artifacts
    assert "src/gimbalctl/can/f5_pacer.py" in artifacts
    assert "src/gimbalctl/can/f5_pacer_stream.py" in artifacts
    assert "src/gimbalctl/service/status_response_cache.py" in artifacts
    assert "tools/gimbal_camera_host.py" in artifacts
    assert "tools/control_runtime/encoder_poll_capture_routes.py" in artifacts
    assert artifacts == release_paths.CONTROL_RUNTIME_ARTIFACTS


def _git(root: Path, *args: str) -> str:
    result = subprocess.run(
        ["git", "-C", str(root), *args],
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    return result.stdout.strip()


def _commit(root: Path, filename: str, content: str, message: str) -> str:
    (root / filename).write_text(content, encoding="utf-8")
    _git(root, "add", filename)
    _git(root, "commit", "-m", message)
    return _git(root, "rev-parse", "HEAD")


def test_commit_distance_reports_ancestor_divergence_and_unrelated_histories(tmp_path: Path) -> None:
    root = tmp_path / "repo"
    root.mkdir()
    _git(root, "init", "-q")
    _git(root, "config", "user.name", "Runtime status tests")
    _git(root, "config", "user.email", "runtime-status@example.invalid")
    first = _commit(root, "base.txt", "one\n", "base")
    _git(root, "branch", "-M", "main")
    second = _commit(root, "main.txt", "two\n", "main child")
    _git(root, "checkout", "-q", "-b", "side", first)
    side = _commit(root, "side.txt", "side\n", "side child")
    git = release_status.StatusGitRepository(root)

    assert git.commit_distance(first, second) == {
        "relation": "behind", "running_only": 0, "target_only": 1,
    }
    assert git.commit_distance(second, first) == {
        "relation": "ahead", "running_only": 1, "target_only": 0,
    }
    assert git.commit_distance(second, side) == {
        "relation": "diverged", "running_only": 1, "target_only": 1,
    }

    _git(root, "checkout", "-q", "--orphan", "unrelated")
    _git(root, "rm", "-q", "-rf", ".")
    unrelated = _commit(root, "unrelated.txt", "other root\n", "unrelated root")
    assert git.commit_distance(second, unrelated) == {
        "relation": "unrelated", "running_only": 2, "target_only": 1,
    }


def test_runtime_status_requires_process_release_and_loaded_hashes_to_agree(
    tmp_path: Path, monkeypatch
) -> None:
    configs = copy.deepcopy(runtime_status.COMPONENTS)
    panel = configs["tailnet-panel"]
    base = tmp_path / "panel"
    releases = base / "releases"
    release_id = "a" * 64
    release_root = releases / release_id
    release_root.mkdir(parents=True)
    hashes = {}
    for relative in panel["artifacts"]:
        path = release_root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(("fixture:" + relative).encode())
        hashes[relative] = hashlib.sha256(path.read_bytes()).hexdigest()
    panel["current"] = str(base / "current")
    panel["artifact_root"] = str(releases)
    panel["record_root"] = str(tmp_path / "records")
    Path(panel["current"]).symlink_to(release_root)
    record = {
        "release_id": release_id,
        "source_commit": "b" * 40,
        "adapter_version": "2",
        "artifact_hashes": hashes,
    }
    record["record_sha256"] = hashlib.sha256(runtime_status._canonical(record)).hexdigest()
    loaded = {
        str(release_root / relative): digest
        for relative, digest in hashes.items()
        if relative != "deploy/units/pan-tilt-gimbal-panel.service"
    }

    monkeypatch.setattr(runtime_status, "COMPONENTS", configs)
    monkeypatch.setattr(runtime_status, "_unit", lambda _unit: {
        "LoadState": "loaded", "ActiveState": "active", "SubState": "running",
        "MainPID": "123", "UnitFileState": "enabled", "ExecStart": "panel", "ActiveEnterTimestamp": "now",
    })
    monkeypatch.setattr(runtime_status, "_process", lambda _pid: {
        "pid": 123, "started_at": "now", "exe": "/usr/bin/python3", "cmdline": [],
        "release_id": release_id, "artifact_manifest": None,
    })
    monkeypatch.setattr(runtime_status, "_read_manifest", lambda *_args: (None, "not used"))
    monkeypatch.setattr(runtime_status, "_read_deployment_record", lambda *_args: (record, None))
    monkeypatch.setattr(runtime_status, "_http_json", lambda _url: {
        "status": "ok",
        "release": {"component": "tailnet-panel", "release_id": release_id, "artifacts": loaded},
    })
    monkeypatch.setattr(runtime_status, "_health", lambda *_args: {"healthy": True, "status": "ok"})

    status = runtime_status._component_status("tailnet-panel")
    assert status["source_commit"] == "b" * 40
    assert status["source_proof"] == "sealed-release-record"
    assert status["consistent"] is True
    assert all(status["consistency"].values())

    monkeypatch.setattr(runtime_status, "_process", lambda _pid: {
        "pid": 123, "started_at": "now", "exe": "/usr/bin/python3", "cmdline": [],
        "release_id": "c" * 64, "artifact_manifest": None,
    })
    mismatched = runtime_status._component_status("tailnet-panel")
    assert mismatched["consistent"] is False
    assert mismatched["consistency"]["active_release_matches_process"] is False


def test_release_artifact_order_reads_pinned_component_tuple() -> None:
    source = b'''
TAILNET_PANEL_RUNTIME_ARTIFACTS = ("src/gimbalctl/__init__.py", "tools/panel.py")
TAILNET_PANEL_UNIT = "deploy/panel.service"
TAILNET_PANEL_ARTIFACTS = (*TAILNET_PANEL_RUNTIME_ARTIFACTS, TAILNET_PANEL_UNIT)
'''
    assert status_identity.artifact_order_from_source(source, "tailnet-panel") == (
        "src/gimbalctl/__init__.py", "tools/panel.py", "deploy/panel.service",
    )


def test_release_artifact_order_resolves_constants_defined_in_a_companion_module() -> None:
    pins = b'FAN_CONTROL_ENGINE = "tools/release/deploy_fan_api.py"\n'
    paths = b'FAN_CONTROL_ARTIFACTS = ("tools/gimbal_fan_api.py", FAN_CONTROL_ENGINE)\n'
    assert status_identity.artifact_order_from_source(paths, "fan-control", pins) == (
        "tools/gimbal_fan_api.py", "tools/release/deploy_fan_api.py",
    )
    assert status_identity.artifact_order_from_source(paths, "fan-control") is None


def test_legacy_release_backtrace_requires_release_id_and_full_hashes() -> None:
    first = "a" * 40
    second = "b" * 40
    artifacts = ("src/gimbalctl/__init__.py", "tools/panel.py")
    hashes = {path: hashlib.sha256(path.encode()).hexdigest() for path in artifacts}

    class Git:
        def __init__(self, commits):
            self.available = commits

        def commits(self):
            return self.available

        def commits_touching(self, *_paths):
            return []

        def file_at(self, _commit, _path):
            return None

        def find_commit(self, revision):
            return revision if revision in self.available else None

        def blob_sha256(self, commit, path):
            return hashes[path] if commit in {first, second} else None

    component = {
        "component": "tailnet-panel",
        "release_id": status_identity.status_release_id(first, artifacts, hashes),
        "artifact_hashes": hashes,
    }

    current_artifacts = {"tailnet-panel": artifacts}
    resolved = status_identity.verified_status_commit(Git([first, second]), component, current_artifacts)
    assert resolved == (first, "unique-release-id-and-artifact-match", None)

    # Both commits have identical file bytes, but the release ID binds the
    # source commit, so hash equality alone cannot claim the other version.
    missing_source = status_identity.verified_status_commit(Git([second]), component, current_artifacts)
    assert missing_source[0] is None
    assert missing_source[1] == "unknown"
    assert "no local Git commit" in (missing_source[2] or "")


def test_status_helper_content_pin_matches_reviewed_source() -> None:
    helper = Path(__file__).parents[2] / release_status.RUNTIME_STATUS_HELPER
    assert hashlib.sha256(helper.read_bytes()).hexdigest() == release_status.RUNTIME_STATUS_HELPER_SHA256


def test_imu_runtime_health_uses_observer_writer_schema_and_deploy_freshness_rules(
    tmp_path: Path, monkeypatch
) -> None:
    status_path = tmp_path / "observer-status.json"
    monkeypatch.setitem(runtime_status.COMPONENTS["imu-observer"], "status_file", str(status_path))
    monkeypatch.setattr(runtime_status.time, "monotonic", lambda: 100.0)
    assert runtime_status.IMU_MIN_SAMPLE_RATE_HZ == observer_deploy.MIN_SAMPLE_RATE_HZ
    assert runtime_status.IMU_MAX_SAMPLE_RATE_HZ == observer_deploy.MAX_SAMPLE_RATE_HZ
    assert runtime_status.IMU_MAX_SAMPLE_AGE_SECONDS == 0.15
    assert runtime_status.IMU_MAX_STATUS_AGE_SECONDS == 2.5

    status = {
        "state": "sampling_52hz",
        "status_monotonic": 99.0,
        "sample_age_seconds": 0.02,
        "latest": {"metrics": {"gyro_sample_rate_hz": 52.7, "accel_sample_rate_hz": 53.0}},
    }
    status_path.write_text(json.dumps(status), encoding="utf-8")
    health = runtime_status._health("imu-observer", {"ActiveState": "active"})
    assert health == {"healthy": True, "status": "sampling_52hz", "fresh": True}

    # The status writer does not publish a top-level `fresh`; health must be
    # derived from its status/sample timestamps and measured channel rates.
    status["sample_age_seconds"] = 0.16
    status_path.write_text(json.dumps(status), encoding="utf-8")
    assert runtime_status._health("imu-observer", {"ActiveState": "active"}) == {
        "healthy": False, "status": "sampling_52hz", "fresh": False,
    }

    status["sample_age_seconds"] = 0.02
    status["latest"]["metrics"]["gyro_sample_rate_hz"] = 10.0
    status_path.write_text(json.dumps(status), encoding="utf-8")
    assert runtime_status._health("imu-observer", {"ActiveState": "active"})["healthy"] is False


def test_imu_runtime_health_treats_invalid_utf8_status_as_unavailable(
    tmp_path: Path, monkeypatch
) -> None:
    status_path = tmp_path / "observer-status.json"
    status_path.write_bytes(b'{"state":"sampling_52hz",\xff}')
    monkeypatch.setitem(runtime_status.COMPONENTS["imu-observer"], "status_file", str(status_path))

    assert runtime_status._health("imu-observer", {"ActiveState": "active"}) == {
        "healthy": False, "status": "unavailable", "fresh": False,
    }


def test_unit_status_includes_systemd_start_failure_fields(monkeypatch) -> None:
    monkeypatch.setattr(
        runtime_status,
        "_run",
        lambda *_args: (
            0,
            "ActiveState=failed\nResult=exit-code\nExecMainStatus=1\n",
        ),
    )

    status = runtime_status._unit("pan-tilt-gimbal-api.service")

    assert status["ActiveState"] == "failed"
    assert status["Result"] == "exit-code"
    assert status["ExecMainStatus"] == "1"


def test_startup_journal_is_only_requested_for_inactive_api(monkeypatch) -> None:
    calls = []
    monkeypatch.setattr(runtime_status, "_startup_journal", lambda unit: calls.append(("journal", unit)) or {"status": "ok"})
    monkeypatch.setattr(
        runtime_status,
        "_gpio17_physical_readback",
        lambda: calls.append(("gpio17",)) or {"parsed_level": "low"},
    )

    assert runtime_status._startup_diagnostic(
        "gimbal-control-runtime", {"ActiveState": "active"}
    ) is None
    assert runtime_status._startup_diagnostic("tailnet-panel", {"ActiveState": "failed"}) is None
    assert runtime_status._startup_diagnostic(
        "gimbal-control-runtime", {"ActiveState": "inactive"}
    ) == {"journal": {"status": "ok"}, "gpio17_physical_readback": {"parsed_level": "low"}}
    assert calls == [("journal", "pan-tilt-gimbal-api.service"), ("gpio17",)]


@pytest.mark.parametrize(
    ("output", "expected_level"),
    [(b"17: op dl // GPIO17 = output\n", "low"), (b"17: op dh // GPIO17 = output\n", "high"),
     (b"17: ip pd // GPIO17 = input\n", "unknown"), (b"17: ip lo | hi\n", "unknown")],
)
def test_gpio17_readback_parses_only_unambiguous_physical_level(monkeypatch, output, expected_level) -> None:
    calls = []

    def fake_run(args, **kwargs):
        calls.append((args, kwargs))
        return subprocess.CompletedProcess(args, 0, output)

    monkeypatch.setattr(runtime_status.subprocess, "run", fake_run)

    result = runtime_status._gpio17_physical_readback()

    assert result["parsed_level"] == expected_level
    assert result["raw_output"] == output.decode()
    assert result["status"] == "ok"
    assert calls[0][0] == ["pinctrl", "get", "17"]
    assert calls[0][1]["timeout"] == runtime_status.GPIO17_READBACK_TIMEOUT_SECONDS
    assert calls[0][1]["stdout"] == subprocess.PIPE
    assert calls[0][1]["stderr"] == subprocess.STDOUT


def test_gpio17_readback_output_is_bounded_and_timeout_is_unknown(monkeypatch) -> None:
    args_seen = []

    def oversized_run(args, **kwargs):
        args_seen.append(args)
        return subprocess.CompletedProcess(args, 0, b"lo " + b"x" * runtime_status.GPIO17_READBACK_MAX_BYTES)

    monkeypatch.setattr(runtime_status.subprocess, "run", oversized_run)
    oversized = runtime_status._gpio17_physical_readback()
    assert oversized["status"] == "truncated"
    assert oversized["truncated"] is True
    assert len(oversized["raw_output"].encode()) == runtime_status.GPIO17_READBACK_MAX_BYTES
    assert oversized["parsed_level"] == "unknown"

    def timeout_run(args, **kwargs):
        raise subprocess.TimeoutExpired(args, kwargs["timeout"], output=b"17: ip")

    monkeypatch.setattr(runtime_status.subprocess, "run", timeout_run)
    timeout = runtime_status._gpio17_physical_readback()
    assert timeout["status"] == "timeout"
    assert timeout["parsed_level"] == "unknown"
    assert timeout["raw_output"] == "17: ip"
    assert args_seen == [["pinctrl", "get", "17"]]


def test_startup_journal_requests_80_lines_and_caps_output(monkeypatch) -> None:
    read_fd, write_fd = os.pipe()
    os.write(write_fd, b"x" * (runtime_status.STARTUP_JOURNAL_MAX_BYTES + 4096))
    os.close(write_fd)

    class CompletedProcess:
        returncode = 0

        def __init__(self):
            self.stdout = os.fdopen(read_fd, "rb")

        def poll(self):
            return self.returncode

        def wait(self, timeout=None):
            return self.returncode

    observed = {}

    def fake_popen(args, **kwargs):
        observed["args"] = args
        observed["kwargs"] = kwargs
        return CompletedProcess()

    monkeypatch.setattr(runtime_status.subprocess, "Popen", fake_popen)

    journal = runtime_status._startup_journal("pan-tilt-gimbal-api.service")

    assert observed["args"] == [
        "journalctl", "--unit", "pan-tilt-gimbal-api.service", "--lines=80", "--no-pager",
        "--output=short-iso-precise",
    ]
    assert observed["kwargs"]["stderr"] == runtime_status.subprocess.DEVNULL
    assert journal["status"] == "truncated"
    assert journal["lines_requested"] == 80
    assert len(journal["text"].encode("utf-8")) == runtime_status.STARTUP_JOURNAL_MAX_BYTES


def test_status_refuses_unpinned_helper_before_invoking_ssh(tmp_path: Path, monkeypatch) -> None:
    helper = tmp_path / release_status.RUNTIME_STATUS_HELPER
    helper.parent.mkdir(parents=True)
    helper.write_text("import os; os.system('unsafe')\n", encoding="utf-8")
    monkeypatch.setattr(
        release_status,
        "StatusGitRepository",
        lambda *_args, **_kwargs: type("Git", (), {"resolve_commit": lambda _self, _rev: "a" * 40})(),
    )
    calls = []

    def forbidden_runner(*_args, **_kwargs):
        calls.append(True)
        raise AssertionError("SSH must not run for an unpinned helper")

    with pytest.raises(release_status.RuntimeStatusError, match="not approved"):
        release_status.collect_runtime_status(
            tmp_path,
            "target",
            current_artifacts={},
            runner=forbidden_runner,
        )
    assert calls == []


def test_status_sends_the_exact_pinned_helper_bytes_to_sudo(tmp_path: Path, monkeypatch) -> None:
    source_root = Path(__file__).parents[2]
    helper = tmp_path / release_status.RUNTIME_STATUS_HELPER
    helper.parent.mkdir(parents=True)
    helper_bytes = (source_root / release_status.RUNTIME_STATUS_HELPER).read_bytes()
    helper.write_bytes(helper_bytes)

    class Git:
        def __init__(self, *_args, **_kwargs):
            pass

        def resolve_commit(self, _revision):
            return "a" * 40

    monkeypatch.setattr(release_status, "StatusGitRepository", Git)
    snapshot = {
        "schema": "pan-tilt-gimbal.runtime-status.v1",
        "observed_at_utc": "2026-10-04T00:00:00Z",
        "host": "Lyra",
        "components": [],
    }
    calls = []

    def runner(argv, **kwargs):
        calls.append((argv, kwargs))
        return subprocess.CompletedProcess(argv, 0, json.dumps(snapshot).encode(), b"")

    result = release_status.collect_runtime_status(
        tmp_path,
        "target",
        current_artifacts={},
        runner=runner,
    )

    assert result["schema"] == release_status.STATUS_SCHEMA
    assert len(calls) == 1
    argv, kwargs = calls[0]
    assert argv[:2] == ["ssh", "-T"]
    assert argv[-5:] == [release_status.LYRA_TARGET, "sudo", "-n", "/usr/bin/python3", "-"]
    assert kwargs["input"] == helper_bytes


def test_old_manifest_verify_uses_its_pinned_git_snapshot_not_current_path_map(
    tmp_path: Path, monkeypatch
) -> None:
    root = tmp_path / release_components.REPOSITORY_NAME
    files = {"docs/old-release.md": ("100644", b"historical\n")}
    git = type("FakeGitForPinnedVerify", (), {
        "resolve_commit": lambda _self, value: "a" * 40 if value == "base" else "b" * 40,
        "head": lambda _self: "b" * 40,
        "dirty_paths": lambda _self: set(),
        "changed_paths": lambda _self, _base, _commit: [("A", "docs/old-release.md")],
        "file_at": lambda _self, _commit, path: files.get(path),
    })()
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-10-03T00:00:00Z")
    set_release(monkeypatch, "GitRepository", lambda _root: git)
    set_release(monkeypatch, "component_for_path", lambda _path: (_ for _ in ()).throw(release_helpers.ReleaseError("new path map")))

    release_manifest.revalidate_manifest(root, manifest, check_dirty=False, for_verify=True, git=git)


def _tft_fixture(tmp_path: Path, monkeypatch, *, loaded_renderer: str | None = None, process_release: str | None = None):
    """A TFT install shaped like the real one: a sealed record with `commit`, no `current` link."""
    configs = copy.deepcopy(runtime_status.COMPONENTS)
    tft = configs["tft-status"]
    release_id = "a" * 64
    release_root = tmp_path / "releases" / release_id
    renderer = tft["renderer_path"]
    hashes = {}
    for relative in (renderer, "src/gimbalctl/display/canvas.py", "deploy/pan-tilt-gimbal-tft-display.service"):
        path = release_root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(("fixture:" + relative).encode())
        hashes[relative] = hashlib.sha256(path.read_bytes()).hexdigest()
    tft["artifact_root"] = str(tmp_path / "releases")
    tft["record_root"] = str(tmp_path / "records")
    record = {
        "release_id": release_id,
        "commit": "b" * 40,
        "artifact_hashes": hashes,
        "display_package_sha256": "d" * 64,
    }
    record["record_sha256"] = hashlib.sha256(runtime_status._canonical(record)).hexdigest()
    status_file = tmp_path / "status.json"
    status_file.write_text(json.dumps({"runtime_release": {
        "release_id": release_id,
        "artifact_sha256": loaded_renderer or hashes[renderer],
        "package_artifact_sha256": "d" * 64,
    }}))
    tft["status_file"] = str(status_file)
    monkeypatch.setattr(runtime_status, "COMPONENTS", configs)
    monkeypatch.setattr(runtime_status, "_unit", lambda _unit: {
        "LoadState": "loaded", "ActiveState": "active", "SubState": "running",
        "MainPID": "123", "UnitFileState": "enabled", "ExecStart": "tft", "ActiveEnterTimestamp": "now",
    })
    monkeypatch.setattr(runtime_status, "_process", lambda _pid: {
        "pid": 123, "started_at": "now", "exe": "/usr/bin/python3", "cmdline": [],
        "release_id": process_release or release_id, "artifact_manifest": None,
    })
    monkeypatch.setattr(runtime_status, "_read_deployment_record", lambda *_args: (record, None))
    monkeypatch.setattr(runtime_status, "_health", lambda *_args: {"healthy": True, "status": "ok"})
    return release_id, hashes


def test_tft_status_reads_the_commit_from_its_sealed_record(tmp_path: Path, monkeypatch) -> None:
    release_id, hashes = _tft_fixture(tmp_path, monkeypatch)

    status = runtime_status._component_status("tft-status")

    assert status["release_id"] == release_id
    assert status["source_commit"] == "b" * 40
    assert status["source_proof"] == "sealed-release-record"
    assert status["artifact_hashes"] == hashes
    assert status["consistent"] is True


def test_tft_status_flags_a_renderer_that_is_not_the_recorded_one(tmp_path: Path, monkeypatch) -> None:
    _tft_fixture(tmp_path, monkeypatch, loaded_renderer="e" * 64)

    status = runtime_status._component_status("tft-status")

    assert status["consistency"]["loaded_artifacts_match_record"] is False
    assert status["consistent"] is False


def test_tft_status_flags_a_process_from_a_different_release(tmp_path: Path, monkeypatch) -> None:
    _tft_fixture(tmp_path, monkeypatch, process_release="c" * 64)

    status = runtime_status._component_status("tft-status")

    assert status["consistent"] is False


def test_status_table_suggests_the_installed_commit_as_plan_base(capsys) -> None:
    component = {
        "component": "tft-status",
        "service": {"ActiveState": "active"},
        "process": {"pid": 5},
        "health": {"status": "ok"},
        "consistent": True,
        "running_commit": "b" * 40,
        "resolved_source_commit": "b" * 40,
        "distance": {"relation": "behind", "running_only": 0, "target_only": 3},
        "distance_text": "落後 3 個提交",
    }

    release_status.print_status_table(
        {"target_commit": "c" * 40, "observed_at_utc": "now", "components": [component]}, verbose=False
    )

    assert f"plan --base {'b' * 12} --component tft-status-deployer" in capsys.readouterr().out


def test_the_helper_imu_band_matches_the_observers_own_stream_timing() -> None:
    from gimbalctl.hardware.imu_timing import StreamTiming
    from tools.release import runtime_status

    for hz in (52, 104, 208, 416):
        assert runtime_status.IMU_STREAM_BANDS[hz] == pytest.approx(StreamTiming(hz).gate_band_hz)
