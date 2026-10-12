"""Control-runtime adapter, remote-helper, drop-in and import-closure checks."""

from __future__ import annotations

import ast
import hashlib
import json
import os
from pathlib import Path, PurePosixPath

import pytest
from gimbalctl.can import f5_pacer_constants
from gimbal_release_support import _index_blob, _load_control_runtime_remote_helpers, make_control_runtime_git
from tools.release import (
    deploy_camera_stream as camera_stream_deploy,
    deploy_control_runtime as control_runtime_deploy,
    release_components,
    release_manifest,
    release_paths,
    release_pins,
)


def _control_runtime_remote_constants(*names: str) -> dict:
    constants = {
        node.targets[0].id: ast.literal_eval(node.value)
        for node in ast.parse(control_runtime_deploy.REMOTE_SOURCE).body
        if isinstance(node, ast.Assign)
        and len(node.targets) == 1
        and isinstance(node.targets[0], ast.Name)
        and node.targets[0].id in names
    }
    assert set(constants) == set(names)
    return constants


def _local_control_api_import_closure(
    entrypoint: str = "tools/gimbal_control_api.py", *, root: Path | None = None
) -> set[str]:
    """Return an entrypoint and every transitively imported project source module."""
    root = root or Path(__file__).parents[2]
    # Dotted module name -> repository path for every tools module; a package
    # directory resolves to its __init__.py, which Python executes on import.
    local_tool_modules = {
        ".".join(path.relative_to(root / "tools").with_suffix("").parts).removesuffix(".__init__"):
            path.relative_to(root).as_posix()
        for path in (root / "tools").rglob("*.py")
    }
    local_module_prefixes = (
        "control_runtime", "phase1_api", "encoder_", "gimbal_", "motion_", "monolithic_", "phase1_",
    )
    pending = [entrypoint]
    visited: set[str] = set()

    def package_inits(parts: list[str], base: Path) -> list[str]:
        """Return the __init__.py of every package directory on a dotted path."""
        inits = []
        for depth in range(1, len(parts) + 1):
            candidate = base.joinpath(*parts[:depth], "__init__.py")
            if (root / candidate).is_file():
                inits.append(candidate.as_posix())
        return inits

    def module_paths(module_name: str) -> list[str]:
        if module_name in local_tool_modules:
            return [local_tool_modules[module_name]]
        if module_name.startswith(local_module_prefixes):
            relative = Path("tools", *module_name.split(".")).with_suffix(".py")
            if not (root / relative).is_file():
                raise AssertionError(f"imported local module {module_name!r} is missing: {relative}")
            return [
                relative.as_posix(),
                *package_inits(module_name.split(".")[:-1], Path("tools")),
            ]
        if module_name == "gimbalctl":
            relative = Path("src/gimbalctl/__init__.py")
            parts: list[str] = []
        elif module_name.startswith("gimbalctl."):
            parts = module_name.split(".")[1:]
            relative = Path("src", "gimbalctl", *parts).with_suffix(".py")
            if not (root / relative).is_file():
                package_init = relative.with_suffix("") / "__init__.py"
                if (root / package_init).is_file():
                    relative = package_init
        else:
            return []
        if not (root / relative).is_file():
            raise AssertionError(f"imported local module {module_name!r} is missing: {relative}")
        return [relative.as_posix(), *package_inits(parts[:-1], Path("src", "gimbalctl"))]

    while pending:
        relative_path = pending.pop()
        if relative_path in visited:
            continue
        visited.add(relative_path)
        tree = ast.parse((root / relative_path).read_text(encoding="utf-8"))
        is_package_init = relative_path == "src/gimbalctl/__init__.py"
        if relative_path.startswith("src/gimbalctl/"):
            module_name = "gimbalctl" if is_package_init else "gimbalctl." + Path(relative_path).stem
            package_parts = module_name.split(".") if is_package_init else module_name.split(".")[:-1]
        else:
            package_parts = []

        for node in ast.walk(tree):
            imported_modules: set[str] = set()
            if isinstance(node, ast.Import):
                imported_modules.update(
                    alias.name
                    for alias in node.names
                    if alias.name == "gimbalctl"
                    or alias.name.startswith("gimbalctl.")
                    or alias.name in local_tool_modules
                    or alias.name.startswith(local_module_prefixes)
                )
            elif isinstance(node, ast.ImportFrom):
                if node.level == 0:
                    if node.module == "gimbalctl" or (node.module or "").startswith("gimbalctl."):
                        imported_modules.add(node.module or "gimbalctl")
                        if node.module == "gimbalctl":
                            imported_modules.update(
                                "gimbalctl." + alias.name
                                for alias in node.names
                                if (root / "src" / "gimbalctl" / f"{alias.name}.py").is_file()
                            )
                    elif node.module in local_tool_modules or (node.module or "").startswith(local_module_prefixes):
                        imported_modules.add(node.module or "")
                elif package_parts:
                    base_parts = package_parts[: len(package_parts) - node.level + 1]
                    if node.module:
                        imported_modules.add(".".join((*base_parts, *node.module.split("."))))
                    else:
                        imported_modules.add(".".join(base_parts))
                        imported_modules.update(".".join((*base_parts, alias.name)) for alias in node.names)

            for imported_module in imported_modules:
                pending.extend(module_paths(imported_module))

    return visited


def test_local_api_import_closure_fails_when_transitive_package_module_is_missing(tmp_path: Path) -> None:
    (tmp_path / "tools").mkdir()
    (tmp_path / "src" / "gimbalctl").mkdir(parents=True)
    (tmp_path / "tools" / "gimbal_control_api.py").write_text(
        "from gimbalctl.present import Present\n", encoding="utf-8"
    )
    (tmp_path / "src" / "gimbalctl" / "__init__.py").write_text("", encoding="utf-8")
    (tmp_path / "src" / "gimbalctl" / "present.py").write_text(
        "from .missing import Missing\n", encoding="utf-8"
    )

    with pytest.raises(AssertionError, match="gimbalctl.missing.*is missing"):
        _local_control_api_import_closure(root=tmp_path)


def test_local_api_import_closure_does_not_treat_package_exports_as_modules(tmp_path: Path) -> None:
    (tmp_path / "tools").mkdir()
    (tmp_path / "src" / "gimbalctl").mkdir(parents=True)
    (tmp_path / "tools" / "gimbal_control_api.py").write_text(
        "from gimbalctl import PublicSymbol\n", encoding="utf-8"
    )
    (tmp_path / "src" / "gimbalctl" / "__init__.py").write_text(
        "PublicSymbol = object()\n", encoding="utf-8"
    )

    assert _local_control_api_import_closure(root=tmp_path) == {
        "tools/gimbal_control_api.py",
        "src/gimbalctl/__init__.py",
    }


def _control_api_identity_paths() -> tuple[str, ...]:
    root = Path(__file__).parents[2]
    tree = ast.parse((root / "tools/gimbal_control_api.py").read_text(encoding="utf-8"))
    assignment = next(
        node
        for node in tree.body
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "CONTROL_RUNTIME_ARTIFACT_PATHS" for target in node.targets)
    )

    def path_parts(node: ast.expr) -> list[str]:
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div):
            return [*path_parts(node.left), *path_parts(node.right)]
        if isinstance(node, ast.Name) and node.id == "ROOT":
            return []
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            return [node.value]
        raise AssertionError("unexpected expression in CONTROL_RUNTIME_ARTIFACT_PATHS")

    assert isinstance(assignment.value, ast.Tuple)
    return tuple(Path(*path_parts(item)).as_posix() for item in assignment.value.elts)


def _index_constant(root: Path, path: str, name: str) -> str:
    module = ast.parse(_index_blob(root, path).decode("utf-8"))
    for node in module.body:
        if isinstance(node, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == name for target in node.targets
        ):
            value = ast.literal_eval(node.value)
            assert isinstance(value, str)
            return value
    raise AssertionError(f"candidate index has no literal {name} in {path}")


def test_approved_tft_migration_deployer_hash_matches_repository_source() -> None:
    deployer = Path(__file__).parents[2] / release_pins.MIGRATION_DEPLOYER
    assert hashlib.sha256(deployer.read_bytes()).hexdigest() == release_pins.APPROVED_MIGRATION_DEPLOYER_SHA256


def test_approved_tailnet_panel_deployer_hash_matches_repository_source() -> None:
    deployer = Path(__file__).parents[2] / release_pins.TAILNET_PANEL_DEPLOYER
    assert hashlib.sha256(deployer.read_bytes()).hexdigest() == release_pins.APPROVED_TAILNET_PANEL_DEPLOYER_SHA256


def test_approved_imu_observer_release_wrapper_hash_matches_repository_source() -> None:
    deployer = Path(__file__).parents[2] / release_pins.IMU_OBSERVER_DEPLOYER
    assert hashlib.sha256(deployer.read_bytes()).hexdigest() == release_pins.APPROVED_IMU_OBSERVER_DEPLOYER_SHA256


def test_approved_tft_status_adapter_hash_matches_repository_source() -> None:
    deployer = Path(__file__).parents[2] / release_pins.TFT_STATUS_DEPLOYER
    assert hashlib.sha256(deployer.read_bytes()).hexdigest() == release_pins.APPROVED_TFT_STATUS_DEPLOYER_SHA256


def test_approved_camera_stream_adapter_hashes_match_candidate_index() -> None:
    root = Path(__file__).parents[2]
    wrapper = _index_blob(root, release_pins.CAMERA_STREAM_DEPLOYER)
    engine = _index_blob(root, release_pins.CAMERA_STREAM_ENGINE)
    approved_wrapper = _index_constant(root, "tools/release/release_pins.py", "APPROVED_CAMERA_STREAM_DEPLOYER_SHA256")
    approved_engine = _index_constant(root, "tools/release/release_pins.py", "APPROVED_CAMERA_STREAM_ENGINE_SHA256")
    assert approved_wrapper == release_pins.APPROVED_CAMERA_STREAM_DEPLOYER_SHA256
    assert approved_engine == release_pins.APPROVED_CAMERA_STREAM_ENGINE_SHA256
    assert hashlib.sha256(wrapper).hexdigest() == approved_wrapper
    assert hashlib.sha256(engine).hexdigest() == approved_engine
    assert release_components.CAMERA_STREAM_RUNTIME_CHECKS == camera_stream_deploy.RUNTIME_CHECKS
    assert release_components.CAMERA_STREAM_PREFLIGHT_CHECKS == camera_stream_deploy.PREFLIGHT_CHECKS


def test_approved_control_runtime_adapter_hashes_and_remote_source_match() -> None:
    root = Path(__file__).parents[2]
    wrapper = _index_blob(root, release_pins.CONTROL_RUNTIME_DEPLOYER)
    engine = _index_blob(root, release_pins.CONTROL_RUNTIME_ENGINE)
    approved_wrapper = _index_constant(root, "tools/release/release_pins.py", "APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256")
    approved_engine = _index_constant(root, "tools/release/release_pins.py", "APPROVED_CONTROL_RUNTIME_ENGINE_SHA256")
    assert approved_wrapper == release_pins.APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256
    assert approved_engine == release_pins.APPROVED_CONTROL_RUNTIME_ENGINE_SHA256
    assert hashlib.sha256(wrapper).hexdigest() == approved_wrapper
    assert hashlib.sha256(engine).hexdigest() == approved_engine
    compile(control_runtime_deploy.REMOTE_SOURCE, "<control-runtime-remote>", "exec")
    remote_checks = ast.parse(control_runtime_deploy.REMOTE_SOURCE)
    constants = {
        node.targets[0].id: node.value
        for node in remote_checks.body
        if isinstance(node, ast.Assign)
        and len(node.targets) == 1
        and isinstance(node.targets[0], ast.Name)
        and node.targets[0].id in {"ARTIFACTS", "PREFLIGHT_CHECKS", "RUNTIME_CHECKS"}
    }
    assert tuple(ast.literal_eval(constants["ARTIFACTS"])) == release_paths.CONTROL_RUNTIME_ARTIFACTS
    remote_prefight = ast.literal_eval(constants["PREFLIGHT_CHECKS"])
    remote_runtime = ast.literal_eval(constants["RUNTIME_CHECKS"])
    assert release_components.CONTROL_RUNTIME_PREFLIGHT_CHECKS == frozenset(remote_prefight)
    assert release_components.CONTROL_RUNTIME_RUNTIME_CHECKS == frozenset(remote_runtime)
    assert release_paths.CONTROL_RUNTIME_ARTIFACTS == control_runtime_deploy.ARTIFACT_PATHS


def test_control_runtime_dropin_scopes_phase1_archive_write_access(tmp_path: Path) -> None:
    remote_helpers = _load_control_runtime_remote_helpers("control_runtime_dropin", "phase1_archive_write_access_ready")
    archive_root = tmp_path / "observer" / "experiments"
    archive_root.mkdir(parents=True)
    remote_helpers.update(
        {
            "DROPIN_MARKER": b"# managed\n",
            "ARCHIVE_ROOT": archive_root,
            "os": os,
            **_control_runtime_remote_constants("F5_PACER_RTPRIO"),
        }
    )
    dropin = remote_helpers["control_runtime_dropin"]("a" * 64, Path("/manifest.json"))
    assert dropin.splitlines() == [
        b"# managed",
        b"[Service]",
        f"ReadWritePaths={archive_root}".encode(),
        b"LimitRTPRIO=30",
        b"RestrictRealtime=no",
        b"KillMode=control-group",
        b"Environment=GIMBAL_RELEASE_ID=" + b"a" * 64,
        b"Environment=GIMBAL_RELEASE_ARTIFACTS_FILE=/manifest.json",
    ]
    service = {
        "User": "chenliangyu",
        "ReadWritePaths": str(archive_root),
    }
    assert remote_helpers["phase1_archive_write_access_ready"](service, dropin)
    assert not remote_helpers["phase1_archive_write_access_ready"](
        {**service, "ReadWritePaths": str(archive_root.parent)}, dropin
    )
    assert not remote_helpers["phase1_archive_write_access_ready"](
        {**service, "User": "root"}, dropin
    )


def test_control_runtime_check_sets_match_release_cli_independently_of_pins() -> None:
    remote = _control_runtime_remote_constants("ARTIFACTS", "PREFLIGHT_CHECKS", "RUNTIME_CHECKS")
    assert tuple(remote["ARTIFACTS"]) == release_paths.CONTROL_RUNTIME_ARTIFACTS
    assert len(remote["RUNTIME_CHECKS"]) == len(set(remote["RUNTIME_CHECKS"]))
    assert frozenset(remote["RUNTIME_CHECKS"]) == release_components.CONTROL_RUNTIME_RUNTIME_CHECKS
    assert frozenset(remote["PREFLIGHT_CHECKS"]) == release_components.CONTROL_RUNTIME_PREFLIGHT_CHECKS
    pacer_checks = {"realtime_priority_limit_is_active", "api_kill_mode_is_control_group"}
    assert pacer_checks <= release_components.CONTROL_RUNTIME_RUNTIME_CHECKS
    # Preflight runs the new adapter against the old runtime, which has no RT drop-in yet.
    assert not pacer_checks & release_components.CONTROL_RUNTIME_PREFLIGHT_CHECKS
    pacer = release_paths.CONTROL_RUNTIME_ARTIFACTS.index("src/gimbalctl/can/f5_pacer.py")
    assert release_paths.CONTROL_RUNTIME_ARTIFACTS[pacer - 1] == "src/gimbalctl/motion/f5_feedforward.py"


def test_control_runtime_rtprio_grant_matches_the_f5_pacer_request() -> None:

    granted = _control_runtime_remote_constants("F5_PACER_RTPRIO")["F5_PACER_RTPRIO"]
    assert granted == f5_pacer_constants.F5_PACER_SCHED_PRIORITY


def test_control_runtime_dropin_grants_pacer_realtime_limit_and_control_group_kill(tmp_path: Path) -> None:
    remote = _load_control_runtime_remote_helpers(
        "control_runtime_dropin", "realtime_priority_limit_ready", "control_group_kill_mode_ready"
    )
    remote.update(_control_runtime_remote_constants("DROPIN_MARKER", "F5_PACER_RTPRIO"))
    remote["ARCHIVE_ROOT"] = tmp_path
    dropin = remote["control_runtime_dropin"]("a" * 64, Path("/manifest.json"))
    lines = dropin.splitlines()
    assert {b"LimitRTPRIO=30", b"RestrictRealtime=no", b"KillMode=control-group"} <= set(lines)
    assert not any(line.startswith(b"CPUScheduling") for line in lines)
    old_dropin = b"".join(
        line + b"\n" for line in lines
        if line not in {b"LimitRTPRIO=30", b"RestrictRealtime=no", b"KillMode=control-group"}
    )
    unit = {"LimitRTPRIO": "30", "LimitRTPRIOSoft": "30", "RestrictRealtime": "no", "KillMode": "control-group"}
    limits = (
        "Limit                     Soft Limit           Hard Limit           Units     \n"
        "Max nice priority         0                    0                    \n"
        "Max realtime priority     30                   30                   \n"
        "Max realtime timeout      unlimited            unlimited            us        \n"
    )
    ready = remote["realtime_priority_limit_ready"]
    assert ready(unit, dropin, limits)
    assert not ready(unit, old_dropin, limits)
    assert not ready(unit, None, limits)
    assert not ready(unit, dropin, None)
    assert not ready(unit, dropin, limits.replace("30                   30", "0                    0"))
    assert not ready(unit, dropin, limits.replace("30                   30", "0                    30"))
    assert not ready({**unit, "LimitRTPRIOSoft": "0"}, dropin, limits)
    assert not ready({**unit, "LimitRTPRIO": "infinity"}, dropin, limits)
    assert not ready({**unit, "RestrictRealtime": "yes"}, dropin, limits)
    kill_mode = remote["control_group_kill_mode_ready"]
    assert kill_mode(unit, dropin)
    assert not kill_mode({**unit, "KillMode": "mixed"}, dropin)
    assert not kill_mode(unit, old_dropin)
    assert not kill_mode(unit, None)


def _pacer_holder_helpers(proc: dict[tuple[str, str], str]) -> dict:
    remote = _load_control_runtime_remote_helpers("running_api_can_holders", "f5_pacer_child_verified")
    remote.update(_control_runtime_remote_constants("API_UNIT", "F5_PACER_MODULE", "LEGACY_F5_PACER_MODULE"))
    remote.update({"PurePosixPath": PurePosixPath, "proc_text": lambda pid, name: proc.get((pid, name))})
    return remote


def _pacer_child_proc(pid: str, *, ppid: str = "100", cgroup: str | None = None, argv: tuple[str, ...] | None = None) -> dict:
    argv = argv or ("/usr/bin/python3", "-m", "gimbalctl.can.f5_pacer", "--tty-fd", "3", "--control-fd", "4", "--priority", "30")
    return {
        (pid, "status"): f"Name:\tpython3\nState:\tS (sleeping)\nTgid:\t{pid}\nPid:\t{pid}\nPPid:\t{ppid}\n",
        (pid, "cgroup"): cgroup or "0::/system.slice/pan-tilt-gimbal-api.service\n",
        (pid, "cmdline"): "\0".join(argv) + "\0",
    }


def test_running_api_can_holders_accept_main_pid_and_one_verified_pacer_child() -> None:
    holders = _pacer_holder_helpers({**_pacer_child_proc("101"), **_pacer_child_proc("102")})["running_api_can_holders"]
    assert holders(set(), "100") == (True, {})
    assert holders({"100"}, "100") == (True, {"100": "api_main_pid"})
    assert holders({"100", "101"}, "100") == (True, {"100": "api_main_pid", "101": "f5_pacer_child"})
    assert holders({"101"}, "100") == (True, {"101": "f5_pacer_child"})
    # A second pacer child is never an allowed holder.
    assert holders({"100", "101", "102"}, "100") == (
        False, {"100": "api_main_pid", "101": "f5_pacer_child", "102": "f5_pacer_child"}
    )
    # A stopped or unknown API cannot vouch for any holder.
    assert holders({"101"}, "0") == (False, {"101": "foreign"})
    assert holders({"0"}, "0") == (False, {"0": "foreign"})


def test_running_api_can_holders_recognise_the_pacer_of_a_pre_restructuring_release() -> None:
    legacy = _pacer_child_proc("101", argv=("/usr/bin/python3", "-m", "gimbalctl.f5_pacer", "--priority", "30"))
    holders = _pacer_holder_helpers(legacy)["running_api_can_holders"]
    assert holders({"100", "101"}, "100") == (True, {"100": "api_main_pid", "101": "f5_pacer_child"})


@pytest.mark.parametrize(
    "child",
    [
        _pacer_child_proc("101", ppid="1"),
        _pacer_child_proc("101", cgroup="0::/user.slice/user-1000.slice/session-3.scope\n"),
        _pacer_child_proc("101", cgroup="0::/system.slice/pan-tilt-gimbal-api.service.evil\n"),
        _pacer_child_proc("101", argv=("/usr/bin/python3", "-m", "gimbalctl.f5_pacer_tool")),
        _pacer_child_proc("101", argv=("/usr/bin/python3", "-c", "import gimbalctl.can.f5_pacer")),
        _pacer_child_proc("101", argv=("/usr/bin/socat", "gimbalctl.can.f5_pacer", "-m")),
        {key: value for key, value in _pacer_child_proc("101").items() if key[1] != "cgroup"},
        {key: value for key, value in _pacer_child_proc("101").items() if key[1] != "cmdline"},
        {},
    ],
    ids=[
        "wrong-parent", "other-cgroup", "lookalike-cgroup", "lookalike-module", "not-module-launch",
        "argv-order", "unreadable-cgroup", "vanished-cmdline", "unrelated-unreadable",
    ],
)
def test_running_api_can_holders_reject_unverified_children(child: dict) -> None:
    holders = _pacer_holder_helpers(child)["running_api_can_holders"]
    assert holders({"100", "101"}, "100") == (False, {"100": "api_main_pid", "101": "foreign"})


def test_control_runtime_proc_reader_treats_invalid_or_missing_pids_as_unreadable() -> None:
    remote = _load_control_runtime_remote_helpers("proc_text")
    remote["Path"] = Path
    for pid in ("0", "", "-1", "1/../2", None, "999999999"):
        assert remote["proc_text"](pid, "status") is None


def test_only_running_api_holder_checks_admit_the_pacer_child() -> None:
    functions = {
        node.name: node
        for node in ast.parse(control_runtime_deploy.REMOTE_SOURCE).body
        if isinstance(node, ast.FunctionDef)
    }

    def calls(name: str, callee: str) -> int:
        return sum(
            isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == callee
            for node in ast.walk(functions[name])
        )

    def source(name: str) -> str:
        return ast.get_source_segment(control_runtime_deploy.REMOTE_SOURCE, functions[name]) or ""

    admitting = {name for name in functions if calls(name, "running_api_can_holders")}
    assert admitting == {"preflight", "apply", "check_release_runtime"}
    assert calls("apply", "running_api_can_holders") == 1
    # Once the API is stopped (post-stop, in-place recovery, rollback, failed-apply
    # recovery) KillMode=control-group has reaped the pacer, so ownership must be empty.
    assert source("apply").count("if not holders_known or holders: raise RuntimeError") == 2
    assert "if holders_known and not holders: break" in source("apply")
    assert "if not holders_known or holders: raise RuntimeError" in source("restore_previous")
    assert '"CAN_ownership_known_and_empty": holders_known and not holders' in source("recover_failed_apply")
    assert "can_check = None if not holders_known else not holders" in source("failed_apply_recovery_preconditions")


def test_control_runtime_verification_reports_pacer_holder_roles_and_realtime_policy(tmp_path: Path) -> None:
    remote = _load_control_runtime_remote_helpers(
        "check_release_runtime", "api_gimbal", "running_api_can_holders", "f5_pacer_child_verified",
        "control_runtime_dropin", "phase1_archive_write_access_ready", "realtime_priority_limit_ready",
        "control_group_kill_mode_ready",
    )
    remote.update(_control_runtime_remote_constants(
        "API_UNIT", "PANEL_UNIT", "IMU_UNIT", "TAILNET_IP", "DROPIN_MARKER", "F5_PACER_RTPRIO", "F5_PACER_MODULE",
        "LEGACY_F5_PACER_MODULE",
    ))
    archive_root = tmp_path / "experiments"
    archive_root.mkdir()
    dropin_path = tmp_path / "90-control-runtime-release.conf"
    remote.update({"ARCHIVE_ROOT": archive_root, "DROPIN": dropin_path, "os": os, "Path": Path, "PurePosixPath": PurePosixPath})
    dropin_path.write_bytes(remote["control_runtime_dropin"]("a" * 64, Path("/manifest.json")))
    unit = {
        "LoadState": "loaded", "ActiveState": "active", "MainPID": "100", "User": "chenliangyu",
        "ReadWritePaths": str(archive_root), "LimitRTPRIO": "30", "LimitRTPRIOSoft": "30",
        "RestrictRealtime": "no", "KillMode": "control-group",
    }
    proc = {**_pacer_child_proc("101"), ("100", "limits"): "Max realtime priority     30                   30\n"}
    holders = {"value": {"100", "101"}}
    services = {name: {"load": "loaded", "active": "active"} for name in (remote["PANEL_UNIT"], remote["IMU_UNIT"])}
    remote.update({
        "api_status": lambda: {"status": "ok", "gimbal": {}},
        "systemd": lambda _unit: unit,
        "can_holders": lambda: (holders["value"], True),
        "proc_text": lambda pid, name: proc.get((pid, name)),
        "service_snapshot": lambda: services,
        "run": lambda *_args, **_kwargs: None,
        "gpio17_is_low": lambda _status: True,
        "imu_observer_ready": lambda _status: True,
        "same_service_state": lambda left, right, **_kwargs: left == right,
        "CURRENT": tmp_path / "current", "RELEASES": tmp_path / "releases",
    })
    verify = remote["check_release_runtime"]

    result = verify("a" * 64, "b" * 40, {}, baseline=services)
    assert result["can_holder_roles"] == {"100": "api_main_pid", "101": "f5_pacer_child"}
    assert result["checks"]["can_device_has_no_foreign_owner"] is True
    assert result["checks"]["realtime_priority_limit_is_active"] is True
    assert result["checks"]["api_kill_mode_is_control_group"] is True
    assert result["checks"]["phase1_archive_write_access_is_active"] is True
    assert set(result["checks"]) == release_components.CONTROL_RUNTIME_RUNTIME_CHECKS

    holders["value"] = {"100", "101", "555"}
    result = verify("a" * 64, "b" * 40, {}, baseline=services)
    assert result["can_holder_roles"]["555"] == "foreign"
    assert result["checks"]["can_device_has_no_foreign_owner"] is False

    holders["value"] = {"100"}
    proc[("100", "limits")] = "Max realtime priority     0                    0\n"
    result = verify("a" * 64, "b" * 40, {}, baseline=services)
    assert result["checks"]["can_device_has_no_foreign_owner"] is True
    assert result["checks"]["realtime_priority_limit_is_active"] is False


def test_embedded_control_runtime_manifest_uses_its_pinned_adapter_version() -> None:
    remote_tree = ast.parse(control_runtime_deploy.REMOTE_SOURCE)
    version_assignment = next(
        node
        for node in remote_tree.body
        if isinstance(node, ast.Assign)
        and len(node.targets) == 1
        and isinstance(node.targets[0], ast.Name)
        and node.targets[0].id == "ADAPTER_VERSION"
    )
    assert ast.literal_eval(version_assignment.value) == control_runtime_deploy.ADAPTER_VERSION

    selected = [
        version_assignment,
        *[
            node
            for node in remote_tree.body
            if isinstance(node, ast.FunctionDef)
            and node.name in {"seal", "runtime_manifest", "apply"}
        ],
    ]
    assert {node.name for node in selected if isinstance(node, ast.FunctionDef)} == {
        "seal",
        "runtime_manifest",
        "apply",
    }
    apply_function = next(node for node in selected if isinstance(node, ast.FunctionDef) and node.name == "apply")
    assert any(
        isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "runtime_manifest"
        for node in ast.walk(apply_function)
    )

    namespace = {"hashlib": hashlib, "json": json}
    module = ast.Module(body=selected, type_ignores=[])
    exec(compile(module, "<control-runtime-manifest>", "exec"), namespace)
    hashes = {"src/gimbalctl/motion/value_types.py": "a" * 64}
    manifest = namespace["runtime_manifest"](
        "release-123",
        "b" * 40,
        hashes,
        Path("/srv/releases/control-runtime-release-123"),
        "2026-10-04T00:00:00Z",
    )
    assert manifest == {
        "schema": "pan-tilt-gimbal.runtime-artifacts.v1",
        "component": "gimbal-control-runtime",
        "release_id": "release-123",
        "source_commit": "b" * 40,
        "adapter_version": control_runtime_deploy.ADAPTER_VERSION,
        "published_at_utc": "2026-10-04T00:00:00Z",
        "artifacts": {
            "/srv/releases/control-runtime-release-123/src/gimbalctl/motion/value_types.py": "a" * 64
        },
        "manifest_sha256": hashlib.sha256(
            json.dumps(
                {
                    "schema": "pan-tilt-gimbal.runtime-artifacts.v1",
                    "component": "gimbal-control-runtime",
                    "release_id": "release-123",
                    "source_commit": "b" * 40,
                    "adapter_version": control_runtime_deploy.ADAPTER_VERSION,
                    "published_at_utc": "2026-10-04T00:00:00Z",
                    "artifacts": {
                        "/srv/releases/control-runtime-release-123/src/gimbalctl/motion/value_types.py": "a" * 64
                    },
                },
                sort_keys=True,
                separators=(",", ":"),
            ).encode()
        ).hexdigest(),
    }


def test_control_runtime_artifact_closure_covers_api_imports_and_runtime_identity() -> None:
    required_imports = _local_control_api_import_closure()
    release_artifacts = set(release_paths.CONTROL_RUNTIME_ARTIFACTS)
    assert required_imports <= release_artifacts
    assert "src/gimbalctl/motion_speed_ladder_runtime.py" not in release_artifacts
    assert "src/gimbalctl/motion/studies/speed_ladder_archive.py" in release_artifacts
    assert "src/gimbalctl/motion_duration_study_runtime.py" not in release_artifacts
    assert "src/gimbalctl/f5_speed_scale.py" not in release_artifacts
    assert "src/gimbalctl/motion/studies/duration_archive.py" in release_artifacts
    for retired in release_paths.RETIRED_CONTROL_RUNTIME_PATHS:
        assert retired not in release_artifacts
        assert release_paths.component_for_path(retired) == "gimbal-control-runtime"

    coordinator = "src/gimbalctl/phase1/coordinator.py"
    coordinator_imports = _local_control_api_import_closure(coordinator)
    runnable_phase1_coordinator_sources = {
        coordinator,
        "src/gimbalctl/phase1/coordinator_contracts.py",
        "src/gimbalctl/phase1/rate/workflow.py",
        "src/gimbalctl/phase1/tref_search.py",
    }
    assert runnable_phase1_coordinator_sources <= release_artifacts
    assert coordinator_imports <= release_artifacts

    package_artifacts = tuple(path for path in release_paths.CONTROL_RUNTIME_ARTIFACTS if path.startswith("src/gimbalctl/"))
    assert _control_api_identity_paths() == release_paths.CONTROL_RUNTIME_ARTIFACTS
    assert set(_control_api_identity_paths()) == set(package_artifacts) | {
        "tools/control_runtime/__init__.py",
        "tools/phase1_api/__init__.py",
        "tools/control_runtime/position_command_writer.py",
        "tools/control_runtime/motor_power_service.py",
        "tools/control_runtime/can_bus_session.py",
        "tools/control_runtime/control_event_journal.py",
        "tools/control_runtime/speed_motion_trace.py",
        "tools/control_runtime/encoder_capture_coordinator.py",
        "tools/control_runtime/encoder_poll_grid.py",
        "tools/control_runtime/speed_lease_registry.py",
        "tools/control_runtime/position_control_service.py",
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
        "tools/gimbal_camera_host.py",
        "tools/control_runtime/encoder_auto_return_capture_routes.py",
        "tools/control_runtime/encoder_poll_capture_routes.py",
        "tools/phase1_api/candidate_routes.py",
        "tools/phase1_api/candidate_api_adapter.py",
        "tools/control_runtime/monolithic_can_owner_adapter.py",
        "tools/phase1_api/candidate_service.py",
        "tools/phase1_api/candidate_operation.py",
        "tools/phase1_api/candidate_feedback.py",
        "tools/phase1_api/candidate_cleanup.py",
        "tools/phase1_api/candidate_capture.py",
        "tools/control_runtime/motion_trace_capture.py",
        "tools/phase1_api/candidate_window.py",
        "tools/phase1_api/candidate_evidence.py",
        "tools/phase1_api/study_api_adapter.py",
        "tools/phase1_api/study_service.py",
        "tools/phase1_api/study_routes.py",
        "tools/phase1_api/rate_trial_port.py",
        "tools/phase1_api/rate_trial_operation.py",
        "tools/phase1_api/study_candidate_port.py",
    }
    assert set(package_artifacts) <= release_paths.CONTROL_RUNTIME_PATHS
    assert release_paths.CONTROL_RUNTIME_ARTIFACTS == control_runtime_deploy.ARTIFACT_PATHS
    preflight_evidence = "src/gimbalctl/encoder/stationary_preflight_evidence.py"
    assert release_paths.component_for_path(preflight_evidence) == "gimbal-control-runtime"
    assert package_artifacts[package_artifacts.index(preflight_evidence) : package_artifacts.index(
        "src/gimbalctl/encoder/auto_return_capture.py"
    )] == (
        preflight_evidence,
        "src/gimbalctl/encoder/stationary_preflight_probe.py",
    )

    required_encoder_and_planner_modules = {
        "src/gimbalctl/can/owner_runtime.py",
        "src/gimbalctl/phase1/archive/store.py",
        "src/gimbalctl/phase1/archive/sealing.py",
        "src/gimbalctl/phase1/archive/verification.py",
        "src/gimbalctl/phase1/capture_session.py",
        "src/gimbalctl/phase1/encoder/capture.py",
        "src/gimbalctl/phase1/encoder/evidence.py",
        "src/gimbalctl/phase1/evidence/session.py",
        "src/gimbalctl/phase1/archive/evidence.py",
        "src/gimbalctl/phase1/archive/evidence_schema.py",
        "src/gimbalctl/phase1/evidence/window.py",
        "src/gimbalctl/phase1/evidence/reducer.py",
        "src/gimbalctl/phase1/motion_acceptance.py",
        "src/gimbalctl/phase1/rate/qualification.py",
        "src/gimbalctl/phase1/candidate/session.py",
        "src/gimbalctl/phase1/candidate/control.py",
        "src/gimbalctl/can/owner_control.py",
        "src/gimbalctl/encoder/stationary_capture.py",
        "src/gimbalctl/encoder/stationary_preflight_evidence.py",
        "src/gimbalctl/encoder/stationary_preflight_probe.py",
        "src/gimbalctl/encoder/auto_return_capture.py",
        "tools/control_runtime/encoder_auto_return_capture_routes.py",
        "tools/control_runtime/encoder_poll_capture_routes.py",
        "src/gimbalctl/can/rx_dispatcher.py",
        "src/gimbalctl/can/tx_scheduler.py",
        "src/gimbalctl/encoder/feedback.py",
        "src/gimbalctl/encoder/feedback_models.py",
        "src/gimbalctl/encoder/feedback_polling.py",
        "src/gimbalctl/encoder/feedback_auto_return.py",
        "src/gimbalctl/encoder/velocity.py",
        "src/gimbalctl/motion/pointing_geometry.py",
        "src/gimbalctl/motion/operator_path.py",
        "src/gimbalctl/motion/coordinated_retarget.py",
        "src/gimbalctl/motion/send_trace.py",
        "src/gimbalctl/motion/position_coordinates.py",
        "src/gimbalctl/motion/position_controller.py",
        "src/gimbalctl/motion/snapshot.py",
        "src/gimbalctl/motion/trajectory_polynomial.py",
        "src/gimbalctl/motion/f5_feedforward.py",
        "src/gimbalctl/can/f5_pacer.py",
        "src/gimbalctl/can/f5_pacer_constants.py",
        "src/gimbalctl/can/f5_pacer_protocol.py",
        "src/gimbalctl/can/f5_pacer_core.py",
        "src/gimbalctl/can/f5_pacer_runner.py",
        "src/gimbalctl/can/f5_pacer_stream.py",
        "src/gimbalctl/service/status_response_cache.py",
        "src/gimbalctl/motion/axis_position_state.py",
        "src/gimbalctl/motion/axis_planner.py",
        "src/gimbalctl/motion/coordinated_planner.py",
        "src/gimbalctl/motion/coordinated_path_planning.py",
        "src/gimbalctl/motion/profiles.py",
        "src/gimbalctl/motion/value_types.py",
        "src/gimbalctl/motion/axis_profiles.py",
        "src/gimbalctl/motion/position_feedback.py",
    }
    assert required_encoder_and_planner_modules <= release_artifacts


def test_control_runtime_preflight_checks_legacy_speed_ladder_only_during_transition() -> None:
    payload = {
        "status": "ok",
        "gimbal": {
            "status_age_seconds": 0.1,
            "motor_power": {"enabled": False, "physical_level": 0},
            "safety": {"axes": {"1": {"active": False}, "2": {"active": False}}},
            "experiment": {"state": "idle"},
            "motion_control": {
                "axes": {
                    "1": {"state": "speed", "reference_captured": False},
                    "2": {"state": "speed", "reference_captured": False},
                }
            },
        },
    }

    remote_helpers = _load_control_runtime_remote_helpers(
        "api_gimbal", "api_safety_checks", "legacy_speed_ladder_terminal_check"
    )
    ladder_terminal = remote_helpers["legacy_speed_ladder_terminal_check"]
    preflight_checks = remote_helpers["api_safety_checks"](payload)
    assert "motion_speed_ladder_idle" not in preflight_checks
    assert ladder_terminal(payload) is True  # New runtimes omit the retired field.
    for state in ("preflight", "qualifying_update_rate", "running", "cancelling", "finalizing"):
        payload["gimbal"]["motion_speed_ladder"] = {"state": state}
        assert ladder_terminal(payload) is False
    for state in ("idle", "completed", "cancelled", "failed"):
        payload["gimbal"]["motion_speed_ladder"] = {"state": state}
        assert ladder_terminal(payload) is True
    payload["gimbal"]["motion_speed_ladder"] = {}
    assert ladder_terminal(payload) is False
    payload["gimbal"]["motion_speed_ladder"] = None
    assert ladder_terminal(payload) is False
    payload["gimbal"]["motion_speed_ladder"] = {"state": "running"}
    assert "motion_speed_ladder_idle" not in remote_helpers["api_safety_checks"](payload)

    assert "motion_speed_ladder_idle" in release_components.CONTROL_RUNTIME_PREFLIGHT_CHECKS
    assert "motion_speed_ladder_idle" not in release_components.CONTROL_RUNTIME_RUNTIME_CHECKS

    # The legacy duration-study guard accepts a retired runtime that omits the
    # field, but any running or malformed legacy report blocks the upgrade.
    gimbal = payload["gimbal"]
    gimbal.pop("motion_speed_ladder", None)
    assert remote_helpers["api_safety_checks"](payload)["motion_duration_study_idle"] is True
    for state in ("preflight", "running", "cancelling", "finalizing"):
        gimbal["motion_duration_study"] = {"state": state}
        assert remote_helpers["api_safety_checks"](payload)["motion_duration_study_idle"] is False
    for state in ("idle", "complete", "completed", "cancelled", "failed"):
        gimbal["motion_duration_study"] = {"state": state}
        assert remote_helpers["api_safety_checks"](payload)["motion_duration_study_idle"] is True
    gimbal["motion_duration_study"] = None
    assert remote_helpers["api_safety_checks"](payload)["motion_duration_study_idle"] is False
    assert "motion_duration_study_idle" in release_components.CONTROL_RUNTIME_PREFLIGHT_CHECKS
    assert "motion_duration_study_idle" not in release_components.CONTROL_RUNTIME_RUNTIME_CHECKS


def test_control_runtime_release_accepts_only_retired_source_deletions(tmp_path: Path) -> None:
    assert set(control_runtime_deploy.RETIRED_ARTIFACT_PATHS) == release_paths.RETIRED_CONTROL_RUNTIME_PATHS
    assert not release_paths.RETIRED_CONTROL_RUNTIME_PATHS & set(release_paths.CONTROL_RUNTIME_ARTIFACTS)
    retired_literal = next(
        node for node in ast.parse(control_runtime_deploy.REMOTE_SOURCE).body
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", None) == "RETIRED_ARTIFACTS"
    )
    assert set(ast.literal_eval(retired_literal.value)) == release_paths.RETIRED_CONTROL_RUNTIME_PATHS
    assert "(new_dir / retired).unlink(missing_ok=True)" in control_runtime_deploy.REMOTE_SOURCE

    def plan(deleted: set[str]):
        root = tmp_path / f"plan-{len(deleted)}-{sorted(deleted)[0][-12:]}" / release_components.REPOSITORY_NAME
        root.mkdir(parents=True)
        git, _wrapper, _engine = make_control_runtime_git()
        for path in deleted:
            git.files.pop(path, None)
        git.changes.extend(("D", path) for path in sorted(deleted))
        manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-10-05T00:00:00Z")
        return next(item for item in manifest["components"] if item["id"] == "gimbal-control-runtime")

    retired = plan(set(release_paths.RETIRED_CONTROL_RUNTIME_PATHS))
    assert retired["apply_supported"] is True, retired.get("refusal_reasons")
    assert {item["path"] for item in retired["changed_files"] if item["change"] == "D"} == set(
        release_paths.RETIRED_CONTROL_RUNTIME_PATHS
    ) if "changed_files" in retired else True

    unsupported = plan({"tools/gimbal_control_start_guard.py"})
    assert unsupported["apply_supported"] is False
    assert any("deleting runtime artifacts" in reason for reason in unsupported["refusal_reasons"])
