"""Host-journal operations: the pinned adapter runner, the apply receipt and the rollback command and result."""

from __future__ import annotations

import hashlib
import json
import os
import re
import subprocess
from pathlib import Path
from typing import Any
if __package__:
    from .release_adapters import _release_id
    from .release_components import RECEIPT_SCHEMA
    from .release_git import GitRepository
    from .release_helpers import ReleaseError, _atomic_write_new, _decode, _now_utc, _record_digest
    from .release_host_journal import (
        HOST_JOURNAL_BACKUP_ROOT,
        HOST_JOURNAL_PRESERVED_SERVICES,
        HOST_JOURNAL_RUNTIME_CHECKS,
        HOST_JOURNAL_SAFETY_RECEIPTS,
    )
    from .release_manifest import _runtime_components_for_operation
    from .release_pins import (
        APPROVED_HOST_JOURNAL_DEPLOYER_SHA256,
        APPROVED_HOST_JOURNAL_ENGINE_SHA256,
        HOST_JOURNAL_DEPLOYER,
        HOST_JOURNAL_ENGINE,
        LYRA_TARGET,
    )
    from .release_preflight import _host_journal_component, _load_preflight
else:
    from release_adapters import _release_id
    from release_components import RECEIPT_SCHEMA
    from release_git import GitRepository
    from release_helpers import ReleaseError, _atomic_write_new, _decode, _now_utc, _record_digest
    from release_host_journal import (
        HOST_JOURNAL_BACKUP_ROOT,
        HOST_JOURNAL_PRESERVED_SERVICES,
        HOST_JOURNAL_RUNTIME_CHECKS,
        HOST_JOURNAL_SAFETY_RECEIPTS,
    )
    from release_manifest import _runtime_components_for_operation
    from release_pins import (
        APPROVED_HOST_JOURNAL_DEPLOYER_SHA256,
        APPROVED_HOST_JOURNAL_ENGINE_SHA256,
        HOST_JOURNAL_DEPLOYER,
        HOST_JOURNAL_ENGINE,
        LYRA_TARGET,
    )
    from release_preflight import _host_journal_component, _load_preflight


def _local_adapter_files_match_pins(root: Path) -> bool:
    return all(
        (root / path).is_file() and hashlib.sha256((root / path).read_bytes()).hexdigest() == pin
        for path, pin in (
            (HOST_JOURNAL_DEPLOYER, APPROVED_HOST_JOURNAL_DEPLOYER_SHA256),
            (HOST_JOURNAL_ENGINE, APPROVED_HOST_JOURNAL_ENGINE_SHA256),
        )
    )


def _run_host_journal_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
    *,
    backup: str | None = None,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify", "rollback"}:
        raise ReleaseError("Unsupported host-journal adapter operation.")
    for artifact, path, expected_mode, current_hash, label in (
        (component.get("deployer"), HOST_JOURNAL_DEPLOYER, "100755", APPROVED_HOST_JOURNAL_DEPLOYER_SHA256, "wrapper"),
        (component.get("adapter_engine"), HOST_JOURNAL_ENGINE, "100644", APPROVED_HOST_JOURNAL_ENGINE_SHA256, "engine"),
    ):
        if (
            not isinstance(artifact, dict)
            or artifact.get("path") != path
            or artifact.get("mode") != expected_mode
            or not isinstance(artifact.get("sha256"), str)
        ):
            raise ReleaseError(f"Manifest does not name a valid host-journal release {label}.")
        if artifact["sha256"] != current_hash:
            if mode != "verify":
                raise ReleaseError(f"Manifest does not name the pinned host-journal release {label}.")
            # Read-only verify of an older release: its adapter is checked against the source commit, and the
            # current pinned adapter (which verifies by release identity alone) does the reading.
            historical = GitRepository(root).file_at(commit, path)
            if (
                historical is None
                or historical[0] != expected_mode
                or hashlib.sha256(historical[1]).hexdigest() != artifact["sha256"]
            ):
                raise ReleaseError(f"Manifest host-journal release {label} does not match its source commit.")
    if not _local_adapter_files_match_pins(root):
        raise ReleaseError("Local host-journal release adapter files differ from their reviewed hashes.")
    release_id = _release_id(component, commit)
    wrapper = str(root / HOST_JOURNAL_DEPLOYER)
    if mode == "rollback":
        if not backup:
            raise ReleaseError("Host-journal rollback requires its recorded backup directory.")
        command = ["bash", wrapper, mode, release_id, "--backup", backup]
    else:
        pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
        command = ["bash", wrapper, mode, release_id, commit, *pairs]
    try:
        completed = subprocess.run(
            command, cwd=root, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=240, check=False
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        raise ReleaseError(f"Host-journal adapter could not complete: {error}") from error
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(f"Host-journal adapter returned malformed JSON: {stderr.strip() or stdout.strip()}") from error
    if not isinstance(payload, dict):
        raise ReleaseError("Host-journal adapter result must be a JSON object.")
    if completed.returncode not in ({0, 1} if mode in {"preflight", "verify"} else {0}):
        raise ReleaseError("Host-journal adapter failed: " + str(payload.get("error") or stderr.strip()))
    return payload


def _apply_host_journal_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _host_journal_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("Host-journal apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "host-journal":
        raise ReleaseError("Host-journal apply requires exactly one runtime component and no mixed service release.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "host-journal":
        raise ReleaseError("Preflight receipt is not for the host-journal component.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    payload = _run_host_journal_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or payload.get("reboot_performed") is not False
        or payload.get("gpio17_or_can_commands_sent") is not False
        or not isinstance(checks, dict)
        or set(checks) != HOST_JOURNAL_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
    ):
        raise ReleaseError(
            "Host-journal adapter returned success without the exact persistent-journal, no-reboot and "
            "non-interference receipt; deployment state requires read-only verification."
        )
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(rf"{HOST_JOURNAL_BACKUP_ROOT}/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}", backup_directory)
        is None
    ):
        raise ReleaseError("Host-journal adapter returned no valid rollback backup directory.")
    preserved = payload.get("preserved_services")
    if not isinstance(preserved, dict) or set(preserved) != HOST_JOURNAL_PRESERVED_SERVICES:
        raise ReleaseError("Host-journal adapter returned an incomplete preserved-service snapshot.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["host-journal"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": dict(HOST_JOURNAL_SAFETY_RECEIPTS),
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def host_journal_rollback_command(repository_root: Path, receipt: dict[str, Any]) -> list[str]:
    """The pinned wrapper's rollback invocation for this receipt's backup (local files must match their pins)."""
    if not _local_adapter_files_match_pins(repository_root) or not os.access(
        repository_root / HOST_JOURNAL_DEPLOYER, os.X_OK
    ):
        raise ReleaseError("Host-journal rollback adapter files differ from their reviewed hashes.")
    return [
        "bash",
        str(repository_root / HOST_JOURNAL_DEPLOYER),
        "rollback",
        receipt["release_id"],
        "--backup",
        receipt["backup"]["directory"],
    ]


def check_host_journal_rollback_output(stdout: bytes, receipt: dict[str, Any]) -> None:
    """Accept only the unambiguous rolled-back payload; the local receipt stays untouched otherwise."""
    try:
        result = json.loads(_decode(stdout))
    except json.JSONDecodeError as error:
        raise ReleaseError("Host-journal rollback output was malformed; receipt was not changed.") from error
    checks = result.get("checks") if isinstance(result, dict) else None
    if (
        not isinstance(result, dict)
        or result.get("status") != "rolled_back"
        or result.get("release_id") != receipt["release_id"]
        or result.get("config_restored") is not True
        or result.get("pan_tilt_services_unchanged") is not True
        or result.get("gpio17_or_can_commands_sent") is not False
        or result.get("persistent_journal_files_left_in_place") is not True
        or not isinstance(checks, dict)
        or not checks
        or not all(value is True for value in checks.values())
    ):
        raise ReleaseError("Host-journal rollback output was ambiguous; receipt was not changed.")
