"""Shared fixtures for the release tests: fake Git, per-component Git builders, preflight/receipt builders."""

from __future__ import annotations

import ast
import re
import subprocess
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path

from tools.release import (
    deploy_control_runtime as control_runtime_deploy,
    release_adapters,
    release_components,
    release_helpers,
    release_manifest,
    release_paths,
    release_pins,
)


COMMIT = release_pins.APPROVED_MIGRATION_COMMIT
BASE = "0" * 40


def _load_control_runtime_remote_helpers(*names: str) -> dict:
    tree = ast.parse(control_runtime_deploy.REMOTE_SOURCE)
    selected = [
        node
        for node in tree.body
        if (isinstance(node, ast.FunctionDef) and node.name in names)
        # Module-level IMU_* tables the selected helpers read (e.g. the stream-rate acceptance bands).
        or (isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id.startswith("IMU_") for t in node.targets))
    ]
    assert {node.name for node in selected if isinstance(node, ast.FunctionDef)} == set(names)
    namespace = {"re": re}
    module = ast.Module(body=selected, type_ignores=[])
    exec(compile(module, "<control-runtime-remote-helpers>", "exec"), namespace)
    return namespace


def _index_blob(root: Path, path: str) -> bytes:
    """Read candidate bytes without letting an unstaged edit redefine approval."""
    return subprocess.run(
        ["git", "show", f":{path}"],
        cwd=root,
        check=True,
        stdout=subprocess.PIPE,
    ).stdout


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
        "src/gimbalctl/hardware/imu_fifo.py",
        "src/gimbalctl/hardware/imu_stream.py",
        "tools/gimbal_imu_observer.py",
        "tools/imu_observer/__init__.py",
        "tools/imu_observer/config.py",
        "tools/imu_observer/i2c_driver.py",
        "tools/imu_observer/observation_support.py",
        "tools/imu_observer/capture.py",
        "tools/imu_observer/sampling.py",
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
