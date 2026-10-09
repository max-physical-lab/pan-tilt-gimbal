"""Recovery of one reviewed failed control-runtime apply."""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
from pathlib import Path
from typing import Any
if __package__:
    from .release_adapters import _run_control_runtime_adapter
    from .release_apply import _atomic_write_new
    from .release_helpers import ReleaseError, _now_utc, _record_digest
    from .release_manifest import _runtime_components_for_operation, load_manifest, revalidate_manifest
    from .release_paths import CONTROL_RUNTIME_ARTIFACTS
    from .release_pins import (
        FAILED_APPLY_MANIFEST_SHA256,
        FAILED_APPLY_OMITTED_CONTROL_ARTIFACT,
        FAILED_APPLY_SOURCE_COMMIT,
        SHA256_RE,
    )
else:
    from release_adapters import _run_control_runtime_adapter
    from release_apply import _atomic_write_new
    from release_helpers import ReleaseError, _now_utc, _record_digest
    from release_manifest import _runtime_components_for_operation, load_manifest, revalidate_manifest
    from release_paths import CONTROL_RUNTIME_ARTIFACTS
    from release_pins import (
        FAILED_APPLY_MANIFEST_SHA256,
        FAILED_APPLY_OMITTED_CONTROL_ARTIFACT,
        FAILED_APPLY_SOURCE_COMMIT,
        SHA256_RE,
    )


FAILED_APPLY_RECOVERY_SCHEMA = "pan-tilt-gimbal.failed-apply-recovery.v1"


def _failed_apply_release_identity(component: dict[str, Any], commit: str) -> str:
    artifacts = component.get("transfer_artifacts")
    expected_paths = tuple(
        path for path in CONTROL_RUNTIME_ARTIFACTS
        if path != FAILED_APPLY_OMITTED_CONTROL_ARTIFACT
    )
    if (
        not isinstance(artifacts, list)
        or tuple(item.get("path") for item in artifacts if isinstance(item, dict)) != expected_paths
        or len(artifacts) != len(expected_paths)
    ):
        raise ReleaseError("Recovery supports only the sealed failed apply that omitted the Phase 1 T_ref module.")
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    for item in artifacts:
        path, artifact_hash = item.get("path"), item.get("sha256")
        if not isinstance(artifact_hash, str) or not SHA256_RE.fullmatch(artifact_hash):
            raise ReleaseError("Failed-apply manifest contains an invalid runtime artifact hash.")
        digest.update(f"{path}={artifact_hash}\n".encode())
    return digest.hexdigest()


def recover_failed_control_runtime_apply(
    manifest_path: Path,
    *,
    root: Path | None = None,
    receipt_path: Path | None = None,
) -> dict[str, Any]:
    """Restore only the known failed control-runtime apply described by a pinned manifest."""
    repository_root = (root or Path(__file__).resolve().parents[2]).resolve()
    manifest = load_manifest(manifest_path)
    revalidate_manifest(repository_root, manifest, check_dirty=False, for_verify=True)
    if (
        manifest.get("manifest_sha256") != FAILED_APPLY_MANIFEST_SHA256
        or manifest.get("commit") != FAILED_APPLY_SOURCE_COMMIT
    ):
        raise ReleaseError("Recovery is restricted to the exact known failed apply manifest and source commit.")
    components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(components) != 1 or components[0].get("id") != "gimbal-control-runtime":
        raise ReleaseError("Failed-apply recovery accepts only one selected gimbal-control-runtime manifest.")
    component = components[0]
    release_id = _failed_apply_release_identity(component, manifest["commit"])
    evidence_path = receipt_path or manifest_path.with_name(
        f"{manifest_path.stem}.recovery-receipt.json"
    )
    if evidence_path.resolve() == manifest_path.resolve():
        raise ReleaseError("Recovery receipt must not overwrite its source manifest.")
    if (
        not evidence_path.parent.is_dir()
        or not os.access(evidence_path.parent, os.W_OK | os.X_OK)
        or evidence_path.exists()
        or evidence_path.is_symlink()
    ):
        raise ReleaseError("Recovery evidence path must be writable and unused before contacting the adapter.")
    try:
        payload = _run_control_runtime_adapter(
            repository_root,
            "recover",
            component,
            manifest["commit"],
            release_id_override=release_id,
        )
        adapter_error = None
    except (ReleaseError, OSError, subprocess.SubprocessError) as error:
        payload = None
        adapter_error = f"{type(error).__name__}: {error}"
    adapter_status = payload.get("status") if isinstance(payload, dict) else "unknown"
    if adapter_status not in {"recovered", "refused", "failed", "unknown"}:
        adapter_status = "unknown"
    if adapter_status == "recovered":
        checks = payload.get("checks")
        restored_checks = payload.get("restored_runtime_checks")
        evidence = payload.get("evidence")
        if (
            payload.get("schema") != "pan-tilt-gimbal.failed-apply-recovery-result.v1"
            or not isinstance(checks, dict) or not checks or not all(value is True for value in checks.values())
            or not isinstance(restored_checks, dict) or not restored_checks
            or not all(value is True for value in restored_checks.values())
            or payload.get("ingress_gate_left_in_place") is not False
            or not isinstance(evidence, dict)
            or evidence.get("ingress_gate_removed_after_verification") is not True
        ):
            adapter_status = "unknown"
    receipt: dict[str, Any] = {
        "schema": FAILED_APPLY_RECOVERY_SCHEMA,
        "status": adapter_status,
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "commit": manifest["commit"],
        "component_id": "gimbal-control-runtime",
        "failed_release_id": release_id,
        "evidence": payload if isinstance(payload, dict) else {"adapter_error": adapter_error},
        "receipt_sha256": "",
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(evidence_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode())
    return {"receipt": receipt, "receipt_path": str(evidence_path)}
