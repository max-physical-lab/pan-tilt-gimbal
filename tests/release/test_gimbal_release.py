from __future__ import annotations

import ast
from copy import deepcopy
from datetime import datetime, timedelta, timezone
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import pwd
import re
import subprocess
import stat
from unittest.mock import Mock, patch

import pytest

from tools.release import deploy_imu_observer as imu_observer_deploy
from tools.release import deploy_camera_stream as camera_stream_deploy
from tools.release import deploy_control_runtime as control_runtime_deploy
from tools.release import deploy_fan_api as fan_control_deploy
from tools.release import gimbal_release as release
from tools.release import deploy_tft_status as gimbal_tft_status_deploy
from gimbalctl.can import f5_pacer_constants
from tools.release import release_adapters
from tools.release import release_apply
from tools.release import release_components
from tools.release import release_firmware
from tools.release import release_git
from tools.release import release_helpers
from tools.release import release_manifest
from tools.release import release_paths
from tools.release import release_pins
from tools.release import release_preflight
from tools.release import release_recovery
from tools.release import release_remote
from tools.release import release_rollback
from tools.release import release_verify
from tools.release import retired_paths
from release_namespace import patch_release, set_release


COMMIT = release_pins.APPROVED_MIGRATION_COMMIT
BASE = "0" * 40
OTHER_COMMIT = "b" * 40
OTHER_HEAD = "c" * 40


def _load_control_runtime_remote_helpers(*names: str) -> dict:
    tree = ast.parse(control_runtime_deploy.REMOTE_SOURCE)
    selected = [
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name in names
    ]
    assert {node.name for node in selected} == set(names)
    namespace = {"re": re}
    module = ast.Module(body=selected, type_ignores=[])
    exec(compile(module, "<control-runtime-remote-helpers>", "exec"), namespace)
    return namespace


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


def _index_blob(root: Path, path: str) -> bytes:
    """Read candidate bytes without letting an unstaged edit redefine approval."""
    return subprocess.run(
        ["git", "show", f":{path}"],
        cwd=root,
        check=True,
        stdout=subprocess.PIPE,
    ).stdout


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


def test_imu_observer_release_gate_matches_all_adapter_runtime_checks() -> None:
    assert release_components.IMU_OBSERVER_RUNTIME_CHECKS == imu_observer_deploy.RUNTIME_CHECKS
    assert release_components.IMU_OBSERVER_PREFLIGHT_CHECKS == imu_observer_deploy.PREFLIGHT_CHECKS


VALID_TFT_SOURCE = b"""\
import os

FIRMWARE_MAGIC = b"MG"
FIRMWARE_VERSION = 1
INIT_COMMANDS: tuple[tuple[int, bytes], ...] = ((1, b"\\xaa"),)

def encode_firmware(commands=INIT_COMMANDS):
    encoded = bytearray(FIRMWARE_MAGIC)
    encoded.append(FIRMWARE_VERSION)
    for command, parameters in commands:
        if not 0 <= command <= 0xFF:
            raise ValueError(f"command byte out of range: {command}")
        if len(parameters) > 0xFF:
            raise ValueError("a command cannot have more than 255 parameters")
        encoded.extend((command, len(parameters)))
        encoded.extend(parameters)
    if len(encoded) == len(FIRMWARE_MAGIC) + 1:
        raise ValueError("at least one panel command is required")
    return bytes(encoded)

def build_init_file(path):
    payload = encode_firmware()
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        temporary.write_bytes(payload)
        os.chmod(temporary, 0o644)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)

def main():
    if args.command == "build-init":
        build_init_file(args.output)
        print(f"Wrote {len(encode_firmware())} bytes of ST7789 initialization firmware to {args.output}")
        return 0
"""


class FakeGit:
    def __init__(
        self,
        files: dict[str, tuple[str, bytes]],
        changes: list[tuple[str, str]],
        *,
        commit: str = COMMIT,
        head: str = COMMIT,
        dirty: set[str] | None = None,
        base_files: dict[str, tuple[str, bytes]] | None = None,
    ) -> None:
        self.files = files
        self.base_files = base_files if base_files is not None else files
        self.changes = changes
        self.commit = commit
        self.head_value = head
        self.dirty = dirty or set()

    def resolve_commit(self, revision: str) -> str:
        if revision in {"base", BASE}:
            return BASE
        if revision in {"HEAD", "candidate", self.commit}:
            return self.commit
        return revision

    def head(self) -> str:
        return self.head_value

    def changed_paths(self, _base: str, _commit: str) -> list[tuple[str, str]]:
        return self.changes

    def dirty_paths(self) -> set[str]:
        return set(self.dirty)

    def file_at(self, commit: str, path: str) -> tuple[str, bytes] | None:
        return (self.base_files if commit == BASE else self.files).get(path)


def make_migration_git(*, dirty: set[str] | None = None) -> tuple[FakeGit, bytes]:
    deployer_bytes = b"#!/usr/bin/env bash\n# reviewed fixture\n"
    files = {path: ("100644", (f"fixture artifact: {path}\n".encode())) for path in release_paths.MIGRATION_ARTIFACTS}
    files["tools/gimbal_tft_display.py"] = ("100644", VALID_TFT_SOURCE)
    files[release_pins.MIGRATION_DEPLOYER] = ("100755", deployer_bytes)
    paths = [path for path in release_paths.MIGRATION_ARTIFACTS if path not in release_paths.TFT_STATUS_PATHS]
    paths.append(release_pins.MIGRATION_DEPLOYER)
    changes = [("M", path) for path in paths]
    return FakeGit(files, changes, dirty=dirty), deployer_bytes


def make_tft_status_git(*, dirty: set[str] | None = None) -> tuple[FakeGit, bytes]:
    repository = Path(__file__).parents[2]
    files = {path: ("100644", (repository / path).read_bytes()) for path in release_paths.TFT_STATUS_ARTIFACTS}
    base_files = {
        "tools/gimbal_tft_display.py": ("100644", b"previous committed TFT renderer\n"),
        "deploy/units/pan-tilt-gimbal-tft-display.service": ("100644", b"previous committed TFT unit\n"),
    }
    changes = [("M", path) for path in release_paths.TFT_STATUS_ARTIFACTS]
    adapter = files[release_pins.TFT_STATUS_DEPLOYER][1]
    return FakeGit(files, changes, dirty=dirty, base_files=base_files), adapter


def make_tailnet_panel_git(*, dirty: set[str] | None = None) -> tuple[FakeGit, bytes]:
    repository = Path(__file__).parents[2]
    files = {path: ("100644", (repository / path).read_bytes()) for path in release_paths.TAILNET_PANEL_ARTIFACTS}
    deployer_bytes = (repository / release_pins.TAILNET_PANEL_DEPLOYER).read_bytes()
    files[release_pins.TAILNET_PANEL_DEPLOYER] = ("100755", deployer_bytes)
    changes = [
        ("M", path)
        for path in (
            "tools/gimbal_panel.py",
            "tools/release/deploy_tailnet_panel.py",
            release_paths.TAILNET_PANEL_UNIT,
            release_pins.TAILNET_PANEL_DEPLOYER,
        )
    ]
    return FakeGit(files, changes, dirty=dirty), deployer_bytes


def make_imu_observer_git(*, dirty: set[str] | None = None) -> tuple[FakeGit, bytes]:
    repository = Path(__file__).parents[2]
    files = {path: ("100644", (repository / path).read_bytes()) for path in release_paths.IMU_OBSERVER_ARTIFACTS}
    deployer_bytes = (repository / release_pins.IMU_OBSERVER_DEPLOYER).read_bytes()
    files[release_pins.IMU_OBSERVER_DEPLOYER] = ("100755", deployer_bytes)
    changed_paths = {
        "src/gimbalctl/hardware/imu.py",
        "src/gimbalctl/hardware/imu_stream.py",
        "tools/gimbal_imu_observer.py",
        "tools/imu_observer/__init__.py",
        "tools/imu_observer/config.py",
        "tools/imu_observer/i2c_driver.py",
        "tools/imu_observer/observation_support.py",
        "tools/imu_observer/capture.py",
        "tools/release/deploy_imu_observer.py",
        "deploy/units/pan-tilt-gimbal-imu-observer-release.conf",
        release_pins.IMU_OBSERVER_DEPLOYER,
    }
    return FakeGit(files, [("M", path) for path in sorted(changed_paths)], dirty=dirty), deployer_bytes


def make_camera_stream_git(*, dirty: set[str] | None = None) -> tuple[FakeGit, bytes]:
    repository = Path(__file__).parents[2]
    files = {
        path: ("100644", (repository / path).read_bytes())
        for path in release_paths.CAMERA_STREAM_ARTIFACTS
    }
    wrapper = _index_blob(repository, release_pins.CAMERA_STREAM_DEPLOYER)
    engine = _index_blob(repository, release_pins.CAMERA_STREAM_ENGINE)
    files[release_pins.CAMERA_STREAM_DEPLOYER] = ("100755", wrapper)
    files[release_pins.CAMERA_STREAM_ENGINE] = ("100644", engine)
    paths = (*release_paths.CAMERA_STREAM_ARTIFACTS, release_pins.CAMERA_STREAM_DEPLOYER, release_pins.CAMERA_STREAM_ENGINE)
    return FakeGit(files, [("M", path) for path in paths], dirty=dirty), wrapper


def make_control_runtime_git(*, dirty: set[str] | None = None) -> tuple[FakeGit, bytes, bytes]:
    repository = Path(__file__).parents[2]
    files = {
        path: ("100644", (repository / path).read_bytes())
        for path in release_paths.CONTROL_RUNTIME_ARTIFACTS
    }
    wrapper = (repository / release_pins.CONTROL_RUNTIME_DEPLOYER).read_bytes()
    engine = (repository / release_pins.CONTROL_RUNTIME_ENGINE).read_bytes()
    files[release_pins.CONTROL_RUNTIME_DEPLOYER] = ("100755", wrapper)
    files[release_pins.CONTROL_RUNTIME_ENGINE] = ("100644", engine)
    changed = (
        "src/gimbalctl/motion/axis_calibration.py",
        "src/gimbalctl/motion/speed_units.py",
        "src/gimbalctl/motion/operator_path.py",
        "src/gimbalctl/motion/pointing_geometry.py",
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
        release_pins.CONTROL_RUNTIME_DEPLOYER,
        release_pins.CONTROL_RUNTIME_ENGINE,
    )
    return FakeGit(files, [("M", path) for path in changed], dirty=dirty), wrapper, engine


def make_panel_and_control_git() -> tuple[FakeGit, bytes, bytes, bytes]:
    panel_git, panel_wrapper = make_tailnet_panel_git()
    control_git, control_wrapper, control_engine = make_control_runtime_git()
    files = {**panel_git.files, **control_git.files}
    changes = sorted(set(panel_git.changes + control_git.changes), key=lambda item: item[1])
    return FakeGit(files, changes), panel_wrapper, control_wrapper, control_engine


@pytest.fixture
def migration_release(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, deployer_bytes = make_migration_git()
    set_release(monkeypatch, "APPROVED_MIGRATION_DEPLOYER_SHA256",
        hashlib.sha256(deployer_bytes).hexdigest(),
    )
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    return root, git, manifest


def make_preflight(manifest: dict, *, checks: dict[str, bool] | None = None, created: datetime | None = None) -> dict:
    required = {
        "host_is_lyra",
        "target_is_pi4",
        "legacy_renderer_active_and_enabled",
        "legacy_backlight_active_and_enabled",
        "gimbal_api_active",
        "imu_observer_active",
        "new_tft_paths_unowned",
        "legacy_boot_include_exact",
        "cmdline_cursor_setting_safe",
        "cmdline_fbcon_setting_safe",
        "framebuffer_console_identified",
        "framebuffer_console_bind_sysfs_writable",
        "framebuffer_topology_single_tft_fb0",
        "legacy_runtime_panel_and_driver_present",
        "gpio17_output_state_readable",
        "migration_lock_clear",
        "privileged_read_checks_available",
    }
    result = {
        "schema": release_components.PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": release_manifest._selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": (created or datetime.now(timezone.utc)).isoformat().replace("+00:00", "Z"),
        "host": release_pins.LYRA_HOST,
        "target": release_pins.LYRA_TARGET,
        "component_id": "legacy-tft-migration",
        "passed": True,
        "checks": checks if checks is not None else {key: True for key in required},
    }
    result["preflight_sha256"] = release_helpers._record_digest(result, "preflight_sha256")
    return result


def make_success_receipt(manifest: dict) -> dict:
    component = manifest["components"][0]
    release_id = release_adapters._release_id(component, manifest["commit"])
    receipt = {
        "schema": release_components.RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": release_helpers._now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["legacy-tft-migration"],
        "release_id": release_id,
        "target": release_pins.LYRA_TARGET,
        "service_actions": deepcopy(release_components.COMPONENTS["legacy-tft-migration"]["services"]),
        "backup": {
            "known": True,
            "directory": f"/var/backups/pan-tilt-gimbal-tft-migrations/20260928T010203Z-{release_id[:12]}",
        },
        "rollback_supported": True,
        "reboot_performed": False,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "temporary_experiments_stopped": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = release_helpers._record_digest(receipt, "receipt_sha256")
    return receipt


def seal_receipt(receipt: dict) -> dict:
    receipt["receipt_sha256"] = release_helpers._record_digest(receipt, "receipt_sha256")
    return receipt


def test_component_map_pins_migration_and_refuses_initial_tft_deployers():
    release_components.validate_component_map()
    assert release_components.COMPONENTS["legacy-tft-migration"]["introduced_by"] == COMMIT
    assert release_paths.component_for_path("tools/gimbal_tft_display.py") == "tft-status-deployer"
    assert release_paths.component_for_path("deploy/installers/migrate-legacy-tft.sh") == "legacy-tft-migration"
    assert release_paths.component_for_path(release_pins.TFT_STATUS_DEPLOYER) == "tft-status-deployer"
    assert release_components.COMPONENTS["tft-status-deployer"]["supported"] is True
    for path, component_id in (
        ("deploy/installers/deploy-gimbal-tft-display.sh", "tft-display-deployer"),
        ("deploy/installers/deploy-gimbal-tft-status.sh", "tft-status-deployer"),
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


def test_firmware_builder_reads_static_ast_and_rejects_changed_encoder():
    assert release_firmware.firmware_bytes_from_source(VALID_TFT_SOURCE) == b"MG\x01\x01\x01\xaa"
    changed = VALID_TFT_SOURCE.replace(b"encoded.append(FIRMWARE_VERSION)", b"encoded.append(0)")
    with pytest.raises(release_helpers.ReleaseError, match="encoder changed"):
        release_firmware.firmware_bytes_from_source(changed)


def test_git_repository_uses_mocked_shell_free_git_calls(tmp_path: Path):
    runner = Mock(return_value=subprocess.CompletedProcess(["git"], 0, stdout=(COMMIT + "\n").encode(), stderr=b""))
    git = release_git.GitRepository(tmp_path, runner=runner)

    assert git.resolve_commit("HEAD") == COMMIT
    runner.assert_called_once()
    args = runner.call_args.args[0]
    assert args[:2] == ["git", "rev-parse"]
    assert "shell" not in runner.call_args.kwargs


def test_non_head_plan_requires_explicit_read_only_override(tmp_path: Path):
    root = tmp_path / release_components.REPOSITORY_NAME
    files = {"docs/release-note.md": ("100644", b"note\n")}
    git = FakeGit(files, [("A", "docs/release-note.md")], commit=OTHER_COMMIT, head=OTHER_HEAD)

    with pytest.raises(release_helpers.ReleaseError, match="not HEAD"):
        release_manifest.build_manifest(root, "base", "candidate", git=git)
    plan = release_manifest.build_manifest(root, "base", "candidate", allow_non_head=True, git=git)
    assert plan["non_head_override"] is True
    assert plan["components"][0]["id"] == "documentation"


def test_plan_rejects_dirty_candidate_path_but_ignores_unrelated_dirty_files(tmp_path: Path):
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    files = {"docs/release-note.md": ("100644", b"note\n")}
    changed = [("A", "docs/release-note.md")]
    dirty_candidate = FakeGit(files, changed, dirty={"docs/release-note.md"})
    with pytest.raises(release_helpers.ReleaseError, match="Dirty candidate"):
        release_manifest.build_manifest(root, "base", git=dirty_candidate)

    unrelated_dirty = FakeGit(files, changed, dirty={"src/gimbalctl/can/bus.py"})
    plan = release_manifest.build_manifest(root, "base", git=unrelated_dirty)
    assert plan["changed_files"][0]["path"] == "docs/release-note.md"


def test_plan_refuses_dirty_migration_artifact_closure(migration_release, monkeypatch: pytest.MonkeyPatch):
    root, _git, _manifest = migration_release
    dirty_git, _ = make_migration_git(dirty={"tools/gimbal_tft_display.py"})
    set_release(monkeypatch, "APPROVED_MIGRATION_DEPLOYER_SHA256",
        hashlib.sha256(dirty_git.files[release_pins.MIGRATION_DEPLOYER][1]).hexdigest(),
    )
    with pytest.raises(release_helpers.ReleaseError, match="Dirty candidate"):
        release_manifest.build_manifest(root, "base", git=dirty_git)


def test_plan_refuses_dirty_artifact_even_when_not_in_candidate_diff(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, deployer_bytes = make_migration_git(dirty={release_paths.MIGRATION_ARTIFACTS[0]})
    git.changes = [("M", release_pins.MIGRATION_DEPLOYER)]
    set_release(monkeypatch, "APPROVED_MIGRATION_DEPLOYER_SHA256",
        hashlib.sha256(deployer_bytes).hexdigest(),
    )
    with pytest.raises(release_helpers.ReleaseError, match="migration artifact"):
        release_manifest.build_manifest(root, "base", git=git)


def test_manifest_revalidation_detects_candidate_hash_change(migration_release):
    root, git, manifest = migration_release
    path = release_paths.MIGRATION_ARTIFACTS[-1]
    mode, content = git.files[path]
    git.files[path] = (mode, content + b"changed")
    with pytest.raises(release_helpers.ReleaseError, match="no longer match Git"):
        release_manifest.revalidate_manifest(root, manifest, check_dirty=False, git=git)


def test_camera_historical_engine_manifest_is_read_only_verifiable(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, _wrapper = make_camera_stream_git()
    historical_engine = b"historical, reviewed camera verifier engine\n"
    git.files[release_pins.CAMERA_STREAM_ENGINE] = ("100644", historical_engine)
    historical_hash = hashlib.sha256(historical_engine).hexdigest()
    current_hash = release_pins.APPROVED_CAMERA_STREAM_ENGINE_SHA256
    set_release(monkeypatch, "APPROVED_CAMERA_STREAM_ENGINE_SHA256", historical_hash)
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    assert manifest["components"][0]["apply_supported"] is True

    set_release(monkeypatch, "APPROVED_CAMERA_STREAM_ENGINE_SHA256", current_hash)
    with pytest.raises(release_helpers.ReleaseError, match="no longer match Git"):
        release_manifest.revalidate_manifest(root, manifest, check_dirty=False, git=git)

    release_manifest.revalidate_manifest(root, manifest, check_dirty=False, git=git, for_verify=True)


def test_saved_manifest_digest_detects_tampering(migration_release, tmp_path: Path):
    _root, _git, manifest = migration_release
    altered = dict(manifest)
    altered["commit"] = OTHER_COMMIT
    path = tmp_path / "release.json"
    path.write_text(json.dumps(altered), encoding="utf-8")
    with pytest.raises(release_helpers.ReleaseError, match="SHA-256 mismatch"):
        release_manifest.load_manifest(path)


def test_preflight_requires_all_checks_matching_manifest_and_fresh_timestamp(migration_release, tmp_path: Path):
    _root, _git, manifest = migration_release
    preflight = make_preflight(manifest)
    path = tmp_path / "preflight.json"
    path.write_text(json.dumps(preflight), encoding="utf-8")
    assert release_preflight._load_preflight(path, manifest)["passed"] is True

    conflicted_checks = dict(preflight["checks"], migration_lock_clear=False)
    conflicted = make_preflight(manifest, checks=conflicted_checks)
    path.write_text(json.dumps(conflicted), encoding="utf-8")
    with pytest.raises(release_helpers.ReleaseError, match="passing check"):
        release_preflight._load_preflight(path, manifest)

    stale = make_preflight(manifest, created=datetime.now(timezone.utc) - timedelta(minutes=6))
    path.write_text(json.dumps(stale), encoding="utf-8")
    with pytest.raises(release_helpers.ReleaseError, match="stale"):
        release_preflight._load_preflight(path, manifest)


def test_apply_missing_preflight_never_invokes_deployer(migration_release, tmp_path: Path):
    root, git, manifest = migration_release
    missing_preflight = tmp_path / "missing-preflight.json"
    receipt = tmp_path / "release-receipt.json"
    with patch_release("GitRepository", return_value=git), patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match="Cannot read preflight"):
            release_apply.apply_release(root, manifest, missing_preflight, receipt)
    run.assert_not_called()


def test_apply_invokes_only_the_pinned_migration_deployer_when_mocked(migration_release, tmp_path: Path):
    root, git, manifest = migration_release
    preflight_path = tmp_path / "preflight.json"
    preflight_path.write_text(json.dumps(make_preflight(manifest)), encoding="utf-8")
    receipt_path = tmp_path / "receipt.json"
    component = manifest["components"][0]
    release_id = release_adapters._release_id(component, manifest["commit"])
    output = (
        f"TFT_MIGRATION_RUNTIME_OK release_id={release_id} driver=panel-mipi-dbi-spi render_count=3\n"
        f"PERSISTENCE_PENDING reboot_required=yes reboot_performed=no "
        f"backup=/var/backups/pan-tilt-gimbal-tft-migrations/20260928T000000Z-{release_id[:12]}\n"
        "UNTOUCHED api_pid=10 imu_pid=11 fan_pid=12 experiment_state=active GPIO17=unchanged\n"
    ).encode()
    completed = subprocess.CompletedProcess([], 0, stdout=output, stderr=b"")
    with (
        patch_release("GitRepository", return_value=git),
        patch.object(release_git.subprocess, "run", return_value=completed) as run,
    ):
        result = release_apply.apply_release(root, manifest, preflight_path, receipt_path)

    assert run.call_args.args[0] == ["bash", str(root / release_pins.MIGRATION_DEPLOYER), release_pins.LYRA_TARGET]
    assert result["receipt"]["status"] == "success"
    assert result["receipt"]["rollback_supported"] is True
    assert result["receipt"]["safety_receipts"]["gpio17_unchanged"] is True
    assert result["receipt"]["boot_persistence_verified"] is False
    assert json.loads(receipt_path.read_text(encoding="utf-8"))["release_id"] == release_id


def test_apply_unsupported_component_never_invokes_deployer(tmp_path: Path):
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    files = {"tools/gimbal_control_api_facade.py": ("100644", b"source\n")}
    git = FakeGit(files, [("M", "tools/gimbal_control_api_facade.py")])
    manifest = release_manifest.build_manifest(root, "base", git=git)
    with patch_release("GitRepository", return_value=git), patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match="unsupported for release apply"):
            release_apply.apply_release(root, manifest, tmp_path / "unused", tmp_path / "receipt")
    run.assert_not_called()


def test_verify_reports_process_identity_only_and_preserves_unknown(migration_release):
    root, git, manifest = migration_release
    expected_release = release_adapters._release_id(manifest["components"][0], manifest["commit"])
    checks = {"migration_receipt_matches_release": False, "rollback_backup_present": False}
    remote_result = {
        "passed": False,
        "checks": checks,
        "services": {},
        "running_release_identity": "unknown",
        "running_release_identity_source": None,
        "process_id": "unknown",
        "status_release_id_cross_check": "unknown",
    }
    with (
        patch_release("GitRepository", return_value=git),
        patch_release("_run_remote", return_value=remote_result) as remote,
    ):
        result = release_verify.verify_release(root, manifest)
    assert result["components"][0]["running_release_identity"] == "unknown"
    assert result["components"][0]["running_release_identity_source"] is None
    assert result["components"][0]["expected_release_identity"] == expected_release
    assert result["components"][0]["source_commit"] == manifest["commit"]
    assert result["components"][0]["checks"] == checks
    assert remote.call_args.args[1] == "verify"
    remote_source = release_remote._remote_script().decode()
    assert 'Path("/proc", pid, "environ").read_bytes()' in remote_source
    assert 'command(["sudo", "-n", "cat", str(RECEIPT)])' in remote_source
    assert "_migration_backup_status(" in remote_source
    assert '\"rollback_backup_checks\": backup_status.get(\"checks\", {})' in remote_source
    assert "os.lstat(path)" in remote_source
    assert "O_NOFOLLOW" in remote_source
    assert "while chunk := os.read(descriptor, 1024 * 1024)" in remote_source
    assert "hashlib.file_digest" not in remote_source
    assert "sha256sum" not in remote_source
    remote_python = remote_source.split("<<'PY'\n", 1)[1].rsplit("\nPY\n", 1)[0]
    parsed_remote = ast.parse(remote_python)
    inspector_assignment = next(
        node
        for node in parsed_remote.body
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "BACKUP_PATH_INSPECTOR" for target in node.targets)
    )
    assert isinstance(inspector_assignment.value, ast.Constant)
    assert isinstance(inspector_assignment.value.value, str)
    compile(inspector_assignment.value.value, "<remote-backup-inspector>", "exec")


def test_tft_rollback_support_requires_every_real_backup_snapshot():
    release_id = "a" * 64
    backup_root = "/fixture/backups"
    backup = f"{backup_root}/20260928T010203Z-{release_id[:12]}"
    receipt = {
        "boot_config_before_sha256": "1" * 64,
        "cmdline_before_sha256": "2" * 64,
        "boot_config_runtime_sha256": "3" * 64,
        "cmdline_runtime_sha256": "4" * 64,
        "framebuffer_console_binding_before": "1",
        "framebuffer_console_backup_sha256": "5" * 64,
        "framebuffer_console_path": "/sys/class/vtconsole/vtcon1",
        "framebuffer_console_binding_after": "0",
    }
    files = {
        "config.txt": "1" * 64,
        "cmdline.txt": "2" * 64,
        "rollback-gimbal-config.txt": "3" * 64,
        "rollback-gimbal-cmdline.txt": "4" * 64,
        "p900-tft-display": "b2a80f23fc1aa97d7ab1a772fbf87bffe4813aab84a2b34b0b4e7cb1d1bf3a6a",
        "p900-tft-backlight-on": "e4f6d43851c2be9982b401c8d92f3856de72dde165ff693da79dad535c1c63b1",
        "p900-tft-display.service": "05933c82c2c075b01d39040e5a69b3bbf8bbcfc676b8e6e7d29ebb6fcbd2cb7d",
        "p900-tft-backlight.service": "e9d421a5aa4d89bf623dea4d25df1f453ed3eb22dabc35979accf1c734219a4b",
        "p900-st7789.bin": "faf4ba533f3ca481ee95e20e7074a0724399d662948191cc1815f044fb0b5255",
        "p900-st7789.txt": "4489e646e7d6d4df9fb0d57176d052c2bb1513d1356f2063e2d5bd7f52ae7052",
        "framebuffer-console.txt": "5" * 64,
    }

    def inspect(path: Path, include_hash: bool):
        if str(path) == backup:
            return {"kind": "directory"}
        digest = files.get(path.name)
        if digest is None or not include_hash:
            return {"kind": "missing"}
        return {"kind": "file", "nlink": 1, "sha256": digest}

    verified = release_remote._migration_backup_status(
        backup, receipt, release_id, inspect, backup_root=backup_root
    )
    assert verified["passed"] is True
    assert len(verified["checks"]) == 12
    assert verified["backup_dir"] == backup

    legacy_receipt = {
        key: value for key, value in receipt.items() if not key.startswith("framebuffer_console_")
    }
    legacy_files = {name: digest for name, digest in files.items() if name != "framebuffer-console.txt"}

    def inspect_legacy(path: Path, include_hash: bool):
        if str(path) == backup:
            return {"kind": "directory"}
        digest = legacy_files.get(path.name)
        if digest is None or not include_hash:
            return {"kind": "missing"}
        return {"kind": "file", "nlink": 1, "sha256": digest}

    legacy_verified = release_remote._migration_backup_status(
        backup, legacy_receipt, release_id, inspect_legacy, backup_root=backup_root
    )
    assert legacy_verified["passed"] is True
    assert len(legacy_verified["checks"]) == 11
    assert "framebuffer-console.txt" not in legacy_verified["checks"]

    partial_receipt = {**legacy_receipt, "framebuffer_console_binding_after": "0"}
    partial = release_remote._migration_backup_status(
        backup, partial_receipt, release_id, inspect_legacy, backup_root=backup_root
    )
    assert partial["passed"] is False
    assert partial["checks"]["framebuffer_console_receipt_schema"] is False

    del files["p900-st7789.bin"]
    missing_snapshot = release_remote._migration_backup_status(
        backup, receipt, release_id, inspect, backup_root=backup_root
    )
    assert missing_snapshot["passed"] is False
    assert missing_snapshot["checks"]["p900-st7789.bin"] is False
    assert missing_snapshot["backup_dir"] is None

    files["p900-st7789.bin"] = "f" * 64
    corrupt_snapshot = release_remote._migration_backup_status(
        backup, receipt, release_id, inspect, backup_root=backup_root
    )
    assert corrupt_snapshot["passed"] is False
    assert corrupt_snapshot["checks"]["p900-st7789.bin"] is False


def test_tft_rollback_backup_rejects_symlinked_directory_and_unscoped_path(tmp_path):
    release_id = "b" * 64
    root = "/fixture/backups"
    backup = f"{root}/20260928T010203Z-{release_id[:12]}"
    receipt = {}

    symlink = release_remote._migration_backup_status(
        backup,
        receipt,
        release_id,
        lambda _path, _include_hash: {"kind": "other"},
        backup_root=root,
    )
    assert symlink["passed"] is False
    assert symlink["checks"]["backup_directory"] is False

    real_directory = tmp_path / "real-backup"
    real_directory.mkdir()
    symlinked_backup = tmp_path / f"20260928T010203Z-{release_id[:12]}"
    symlinked_backup.symlink_to(real_directory, target_is_directory=True)
    actual_symlink = release_remote._migration_backup_status(
        str(symlinked_backup),
        receipt,
        release_id,
        release_remote._inspect_migration_backup_path,
        backup_root=str(tmp_path),
    )
    assert actual_symlink["passed"] is False
    assert actual_symlink["checks"]["backup_directory"] is False

    calls: list[Path] = []

    def should_not_inspect(path: Path, _include_hash: bool):
        calls.append(path)
        return {"kind": "directory"}

    unscoped = release_remote._migration_backup_status(
        f"{root}/../outside",
        receipt,
        release_id,
        should_not_inspect,
        backup_root=root,
    )
    assert unscoped["passed"] is False
    assert calls == []


def test_migration_backup_inspector_hashes_regular_file_and_rejects_links(tmp_path):
    source = tmp_path / "snapshot"
    source.write_bytes(b"original boot config\n")
    symlink = tmp_path / "snapshot-link"
    symlink.symlink_to(source)
    hardlink = tmp_path / "snapshot-hardlink"
    hardlink.hardlink_to(source)

    inspected = release_remote._inspect_migration_backup_path(source, True)
    assert inspected == {
        "kind": "file",
        "nlink": 2,
    }
    assert "sha256" not in inspected
    assert release_remote._inspect_migration_backup_path(symlink, True) == {"kind": "other"}
    assert release_remote._inspect_migration_backup_path(hardlink, True) == {
        "kind": "file",
        "nlink": 2,
    }

    release_id = "b" * 64
    backup_root = str(tmp_path)
    backup = f"{backup_root}/20260928T010203Z-{release_id[:12]}"
    backup_path = Path(backup)
    backup_path.mkdir()
    linked_snapshot = backup_path / "config.txt"
    linked_snapshot.write_bytes(b"boot config\n")
    (backup_path / "config-hardlink.txt").hardlink_to(linked_snapshot)
    def inspect_backup(path: Path, include_hash: bool):
        if path == backup_path:
            return {"kind": "directory"}
        return release_remote._inspect_migration_backup_path(path, include_hash)

    full_snapshot = release_remote._migration_backup_status(
        backup,
        {
            "boot_config_before_sha256": hashlib.sha256(b"boot config\n").hexdigest(),
            "cmdline_before_sha256": "2" * 64,
            "boot_config_runtime_sha256": "3" * 64,
            "cmdline_runtime_sha256": "4" * 64,
            "framebuffer_console_binding_before": "1",
            "framebuffer_console_backup_sha256": "5" * 64,
            "framebuffer_console_path": "/sys/class/vtconsole/vtcon1",
            "framebuffer_console_binding_after": "0",
        },
        release_id,
        inspect_backup,
        backup_root=backup_root,
    )
    assert full_snapshot["passed"] is False
    assert full_snapshot["checks"]["config.txt"] is False

    hardlink.unlink()
    inspected = release_remote._inspect_migration_backup_path(source, True)
    assert inspected["kind"] == "file"
    assert inspected["nlink"] == 1
    assert inspected["sha256"] == hashlib.sha256(source.read_bytes()).hexdigest()
    assert release_remote._inspect_migration_backup_path(tmp_path / "missing", True) == {"kind": "missing"}


def test_remote_query_rejects_unknown_units_before_ssh():
    with patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match="unknown or unsafe systemd unit"):
            release_remote._run_remote(release_pins.LYRA_TARGET, "snapshot", "", ["reboot.service"])
    run.assert_not_called()


def test_remote_query_rejects_invalid_release_identity_before_ssh():
    with patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match="invalid release identity"):
            release_remote._run_remote(release_pins.LYRA_TARGET, "verify", "not-a-sha256")
    run.assert_not_called()


def test_remote_query_uses_mocked_read_only_ssh():
    completed = subprocess.CompletedProcess([], 0, stdout=b'{"passed":true}', stderr=b"")
    with patch.object(release_git.subprocess, "run", return_value=completed) as run:
        result = release_remote._run_remote(
            release_pins.LYRA_TARGET,
            "snapshot",
            "",
            ["pan-tilt-gimbal-api.service"],
        )
    assert result == {"passed": True}
    command = run.call_args.args[0]
    assert command[0] == "ssh"
    assert release_pins.LYRA_TARGET in command
    assert "snapshot" in command
    assert b"systemctl" in run.call_args.kwargs["input"]


def test_embedded_remote_python_is_syntactically_valid_and_reads_pid_environment():
    script = release_remote._remote_script().decode("utf-8")
    remote_python = script.split("<<'PY'\n", maxsplit=1)[1].split("\nPY\n", maxsplit=1)[0]
    ast.parse(remote_python)
    assert 'Path("/proc", pid, "environ").read_bytes()' in remote_python
    assert 'Path("/sys/bus/spi/devices/spi0.0/uevent")' in remote_python
    assert '"boot_persistence_verified"' in remote_python
    assert '"legacy_runtime_panel_and_driver_present"' in remote_python
    assert '"rollback_backup_present"' in remote_python
    assert '\"backup_dir\": backup_dir if backup_dir_exists else None' in remote_python
    assert 'value(["dtoverlay", "-l"])' not in remote_python
    assert "sha256sum" not in remote_python


def test_rollback_requires_explicit_receipt_and_refuses_unsupported_restore(migration_release, tmp_path: Path):
    _root, _git, _manifest = migration_release
    missing = tmp_path / "no-receipt.json"
    with pytest.raises(release_helpers.ReleaseError, match="Cannot safely open release receipt"):
        release_rollback.rollback_release(missing)

    receipt = make_success_receipt(_manifest)
    receipt["rollback_supported"] = False
    seal_receipt(receipt)
    path = tmp_path / "receipt.json"
    path.write_text(json.dumps(receipt), encoding="utf-8")
    with pytest.raises(release_helpers.ReleaseError, match="Rollback is not supported"):
        release_rollback.rollback_release(path)


def test_rollback_dispatches_exact_fixed_target_free_argv_and_reseals_receipt(migration_release, tmp_path: Path):
    root, _git, manifest = migration_release
    path = tmp_path / "receipt.json"
    original = make_success_receipt(manifest)
    path.write_text(json.dumps(original), encoding="utf-8")
    success_line = (
        f"TFT_MIGRATION_ROLLED_BACK release_id={original['release_id']} "
        "old_renderer=active runtime_panel=unchanged reboot_performed=no\n"
    ).encode()
    completed = subprocess.CompletedProcess([], 0, stdout=success_line, stderr=b"")

    with patch.object(release_git.subprocess, "run", return_value=completed) as run:
        result = release_rollback.rollback_release(path, root=root)

    assert run.call_args.args[0] == [
        "bash",
        str(root / release_pins.MIGRATION_DEPLOYER),
        "--rollback",
        original["release_id"],
    ]
    assert run.call_args.kwargs["cwd"] == root
    assert release_pins.LYRA_TARGET not in run.call_args.args[0]
    saved = json.loads(path.read_text(encoding="utf-8"))
    assert saved["status"] == "rolled_back"
    assert saved["rollback"]["output_sha256"] == hashlib.sha256(success_line).hexdigest()
    datetime.fromisoformat(saved["rollback"]["rolled_back_at_utc"].replace("Z", "+00:00"))
    assert saved["receipt_sha256"] == release_helpers._record_digest(saved, "receipt_sha256")
    assert result["receipt"] == saved
    assert result["deployer_stdout"] == success_line.decode()
    assert not list(tmp_path.glob(f".{path.name}.*"))


def test_rollback_cli_does_not_accept_arbitrary_target():
    with pytest.raises(SystemExit):
        release.build_parser().parse_args(
            ["rollback", "--receipt", "/tmp/receipt.json", "--target", "attacker@example.invalid"]
        )


@pytest.mark.parametrize(
    ("returncode", "output_kind", "stderr", "error"),
    [
        (1, "failure", b"remote error\n", "deployer failed"),
        (0, "wrong-id", b"", "ambiguous"),
        (0, "extra-line", b"", "ambiguous"),
        (0, "missing-newline", b"", "ambiguous"),
    ],
)
def test_rollback_failure_or_ambiguous_output_never_changes_receipt(
    migration_release,
    tmp_path: Path,
    returncode: int,
    output_kind: str,
    stderr: bytes,
    error: str,
):
    _root, _git, manifest = migration_release
    receipt = make_success_receipt(manifest)
    success_line = (
        f"TFT_MIGRATION_ROLLED_BACK release_id={receipt['release_id']} "
        "old_renderer=active runtime_panel=unchanged reboot_performed=no\n"
    ).encode()
    stdout = {
        "failure": b"rollback failed\n",
        "wrong-id": success_line.replace(receipt["release_id"].encode(), b"f" * 64),
        "extra-line": success_line + b"extra\n",
        "missing-newline": success_line[:-1],
    }[output_kind]
    path = tmp_path / "receipt.json"
    path.write_text(json.dumps(receipt), encoding="utf-8")
    before = path.read_bytes()
    completed = subprocess.CompletedProcess([], returncode, stdout=stdout, stderr=stderr)

    with patch.object(release_git.subprocess, "run", return_value=completed):
        with pytest.raises(release_helpers.ReleaseError, match=error):
            release_rollback.rollback_release(path, root=tmp_path)

    assert path.read_bytes() == before


@pytest.mark.parametrize(
    ("mutation", "error"),
    [
        (lambda receipt: receipt.__setitem__("release_id", "f" * 64), "integrity check failed"),
        (lambda receipt: (receipt.__setitem__("status", "failed"), seal_receipt(receipt)), "successful, verified"),
        (lambda receipt: (receipt.__setitem__("rollback_supported", False), seal_receipt(receipt)), "not supported"),
        (
            lambda receipt: (receipt.__setitem__("component_ids", ["legacy-tft-migration", "gimbal-api"]), seal_receipt(receipt)),
            "only for component_ids",
        ),
        (lambda receipt: (receipt.pop("backup"), seal_receipt(receipt)), "supported receipt schema"),
    ],
)
def test_rollback_refuses_tampered_unverified_or_unsupported_receipts(
    migration_release, tmp_path: Path, mutation, error: str
):
    _root, _git, manifest = migration_release
    receipt = make_success_receipt(manifest)
    mutation(receipt)
    path = tmp_path / "receipt.json"
    path.write_text(json.dumps(receipt), encoding="utf-8")

    with patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match=error):
            release_rollback.rollback_release(path, root=tmp_path)
    run.assert_not_called()


def test_rollback_refuses_symlink_receipt_without_touching_target(migration_release, tmp_path: Path):
    _root, _git, manifest = migration_release
    target = tmp_path / "valid-receipt.json"
    target.write_text(json.dumps(make_success_receipt(manifest)), encoding="utf-8")
    link = tmp_path / "receipt.json"
    link.symlink_to(target)
    before = target.read_bytes()

    with patch.object(release_git.subprocess, "run") as run:
        with pytest.raises(release_helpers.ReleaseError, match="safely open"):
            release_rollback.rollback_release(link, root=tmp_path)
    run.assert_not_called()
    assert target.read_bytes() == before


def test_rollback_does_not_overwrite_receipt_replaced_during_deployer(migration_release, tmp_path: Path):
    _root, _git, manifest = migration_release
    path = tmp_path / "receipt.json"
    original = make_success_receipt(manifest)
    path.write_text(json.dumps(original), encoding="utf-8")
    replacement = tmp_path / "replacement.json"
    replacement.write_text('{"owned_by":"concurrent_writer"}\n', encoding="utf-8")
    expected_output = (
        f"TFT_MIGRATION_ROLLED_BACK release_id={original['release_id']} "
        "old_renderer=active runtime_panel=unchanged reboot_performed=no\n"
    ).encode()
    completed = subprocess.CompletedProcess([], 0, stdout=expected_output, stderr=b"")

    def replace_receipt(*_args, **_kwargs):
        replacement.replace(path)
        return completed

    with patch.object(release_git.subprocess, "run", side_effect=replace_receipt):
        with pytest.raises(release_helpers.ReleaseError, match="replaced during rollback"):
            release_rollback.rollback_release(path, root=tmp_path)

    assert path.read_text(encoding="utf-8") == '{"owned_by":"concurrent_writer"}\n'
    assert not replacement.exists()


def test_read_only_plan_does_not_use_subprocess(migration_release):
    root, git, _manifest = migration_release
    with patch.object(release_git.subprocess, "run", side_effect=AssertionError("unexpected subprocess")):
        plan = release_manifest.build_manifest(root, "base", git=git)
    assert plan["commit"] == COMMIT


def test_every_tracked_path_is_assigned_to_a_release_component() -> None:
    """A new file without a component would make every later release plan fail closed."""
    root = Path(__file__).parents[2]
    tracked = subprocess.run(
        ["git", "ls-files", "-z"], cwd=root, check=True, stdout=subprocess.PIPE
    ).stdout.decode("utf-8").split("\0")
    unmapped = []
    for path in filter(None, tracked):
        try:
            release_paths.component_for_path(path)
        except release_helpers.ReleaseError:
            unmapped.append(path)
    assert not unmapped, f"tracked paths without a release component: {unmapped}"


@pytest.mark.parametrize(
    "artifacts_name",
    [
        "FAN_CONTROL_ARTIFACTS",
        "CONTROL_RUNTIME_ARTIFACTS",
        "IMU_OBSERVER_ARTIFACTS",
        "TAILNET_PANEL_RUNTIME_ARTIFACTS",
        "TFT_STATUS_ARTIFACTS",
    ],
)
def test_artifact_lists_ship_the_package_initialisers_of_every_python_module(artifacts_name: str) -> None:
    """Deployed trees must contain each package's __init__.py, not rely on namespace packages."""
    root = Path(__file__).parents[2]
    artifacts = set(getattr(release_paths, artifacts_name))
    missing = set()
    for artifact in artifacts:
        path = PurePosixPath(artifact)
        if path.suffix != ".py" or path.parts[0] not in {"src", "tools"}:
            continue
        if path.parts[:2] == ("tools", "release"):
            continue  # deployers run as standalone scripts on the Pi, never imported as a package
        package_root = 2 if path.parts[0] == "src" else 1
        for depth in range(package_root + 1, len(path.parts)):
            initialiser = PurePosixPath(*path.parts[:depth], "__init__.py").as_posix()
            if (root / initialiser).is_file() and initialiser not in artifacts:
                missing.add(initialiser)
    assert not missing, f"{artifacts_name} lacks package initialisers: {sorted(missing)}"


@pytest.mark.parametrize(
    ("factory", "component_id", "live_path"),
    [
        (make_imu_observer_git, "imu-observer", "deploy/installers/deploy-gimbal-imu-observer.sh"),
        (make_tailnet_panel_git, "tailnet-panel", None),
    ],
)
def test_staged_release_adapters_tolerate_retired_path_deletions_only(
    tmp_path: Path, factory, component_id: str, live_path: str | None
) -> None:
    """Fresh-directory adapters never inherit old files, so a historical move must not block them."""
    retired = sorted(path for path, owner in retired_paths.RETIRED_PATH_COMPONENTS.items() if owner == component_id)
    assert retired, f"no retired paths recorded for {component_id}"

    def plan(deleted: list[str]) -> dict:
        root = tmp_path / f"{component_id}-{len(deleted)}-{deleted[0][-10:]}" / release_components.REPOSITORY_NAME
        root.mkdir(parents=True)
        git, _deployer = factory()
        for path in deleted:
            git.files.pop(path, None)
        git.changes[:] = [change for change in git.changes if change[1] not in deleted]
        git.changes.extend(("D", path) for path in deleted)
        manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-10-05T00:00:00Z")
        return next(item for item in manifest["components"] if item["id"] == component_id)

    assert plan(retired)["apply_supported"] is True
    if live_path is not None:  # a component-owned path that is not a recorded move still blocks apply
        refused = plan([live_path])
        assert refused["apply_supported"] is False
        assert any("deleting runtime artifacts" in reason for reason in refused["refusal_reasons"])


def test_byte_identical_move_of_a_component_file_does_not_leave_the_runtime_closure(tmp_path: Path) -> None:
    moved = "deploy/units/pan-tilt-gimbal-imu-observer.service"  # owned by imu-observer, not a deployed artifact
    old_path = "deploy/pan-tilt-gimbal-imu-observer.service"
    assert retired_paths.RETIRED_PATH_COMPONENTS[old_path] == "imu-observer"
    assert moved not in release_paths.IMU_OBSERVER_ARTIFACTS

    def plan(new_bytes: bytes) -> dict:
        root = tmp_path / f"move-{len(new_bytes)}" / release_components.REPOSITORY_NAME
        root.mkdir(parents=True)
        git, _deployer = make_imu_observer_git()
        git.base_files = dict(git.files)
        git.base_files[old_path] = ("100644", b"[Service]\nExecStart=/observer\n")
        git.files[moved] = ("100644", new_bytes)
        git.changes.extend([("D", old_path), ("A", moved)])
        manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-10-05T00:00:00Z")
        return next(item for item in manifest["components"] if item["id"] == "imu-observer")

    assert plan(b"[Service]\nExecStart=/observer\n")["apply_supported"] is True
    edited = plan(b"[Service]\nExecStart=/observer --changed\n")
    assert edited["apply_supported"] is False
    assert any("outside its reviewed runtime closure" in reason for reason in edited["refusal_reasons"])


def test_control_runtime_staging_creates_new_package_directories_but_never_follows_links(tmp_path: Path) -> None:
    namespace = _load_control_runtime_remote_helpers("write_staged_artifact")
    namespace.update(
        {"os": os, "stat": stat, "tempfile": __import__("tempfile"), "Path": Path, "PurePosixPath": PurePosixPath}
    )
    write = namespace["write_staged_artifact"]
    root = tmp_path / "release"
    (root / "src" / "gimbalctl").mkdir(parents=True)

    write(root, "src/gimbalctl/can/bus.py", b"new package directory")

    assert (root / "src" / "gimbalctl" / "can" / "bus.py").read_bytes() == b"new package directory"
    assert stat.S_IMODE((root / "src" / "gimbalctl" / "can").stat().st_mode) == 0o755
    outside = tmp_path / "outside"
    outside.mkdir()
    (root / "src" / "gimbalctl" / "motion").symlink_to(outside)
    with pytest.raises(RuntimeError, match="not a real directory"):
        write(root, "src/gimbalctl/motion/runtime.py", b"escapes")
    assert not (outside / "runtime.py").exists()


def test_control_api_starts_from_a_tree_holding_only_its_release_artifacts(tmp_path: Path) -> None:
    """The deployed tree is exactly the artifact list, so anything missing from it fails on Lyra."""
    import shutil
    import sys

    root = Path(__file__).parents[2]
    for artifact in release_paths.CONTROL_RUNTIME_ARTIFACTS:
        destination = tmp_path / artifact
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(root / artifact, destination)

    result = subprocess.run(
        [sys.executable, "-E", "-s", "tools/gimbal_control_api.py", "--help"],
        cwd=tmp_path, capture_output=True, text=True, check=False,
    )

    assert result.returncode == 0, result.stderr[-1500:]
    assert result.stdout.startswith("usage: gimbal_control_api.py")
