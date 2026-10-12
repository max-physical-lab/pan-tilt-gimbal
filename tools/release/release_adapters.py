"""Deploy-engine adapters and release-identifier computation."""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
from pathlib import Path
from typing import Any
if __package__:
    from .release_git import GitRepository
    from .release_helpers import ReleaseError, _decode
    from .release_host_journal import HOST_JOURNAL_ARTIFACTS
    from .release_paths import (
        CAMERA_STREAM_ARTIFACTS,
        CONTROL_RUNTIME_ARTIFACTS,
        FAN_CONTROL_ARTIFACTS,
        IMU_OBSERVER_ARTIFACTS,
        MIGRATION_ARTIFACTS,
        TAILNET_PANEL_ARTIFACTS,
        TFT_STATUS_ARTIFACTS,
    )
    from .release_pins import (
        APPROVED_CAMERA_STREAM_DEPLOYER_SHA256,
        APPROVED_CAMERA_STREAM_ENGINE_SHA256,
        APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256,
        APPROVED_CONTROL_RUNTIME_ENGINE_SHA256,
        APPROVED_FAN_CONTROL_DEPLOYER_SHA256,
        APPROVED_FAN_CONTROL_ENGINE_SHA256,
        APPROVED_IMU_OBSERVER_DEPLOYER_SHA256,
        APPROVED_TAILNET_PANEL_DEPLOYER_SHA256,
        APPROVED_TFT_STATUS_DEPLOYER_SHA256,
        CAMERA_STREAM_DEPLOYER,
        CAMERA_STREAM_ENGINE,
        CONTROL_RUNTIME_DEPLOYER,
        CONTROL_RUNTIME_ENGINE,
        FAN_CONTROL_DEPLOYER,
        FAN_CONTROL_ENGINE,
        GENERATED_FIRMWARE_PATH,
        IMU_OBSERVER_DEPLOYER,
        SHA256_RE,
        TAILNET_PANEL_DEPLOYER,
        TFT_STATUS_DEPLOYER,
    )
else:
    from release_git import GitRepository
    from release_helpers import ReleaseError, _decode
    from release_host_journal import HOST_JOURNAL_ARTIFACTS
    from release_paths import (
        CAMERA_STREAM_ARTIFACTS,
        CONTROL_RUNTIME_ARTIFACTS,
        FAN_CONTROL_ARTIFACTS,
        IMU_OBSERVER_ARTIFACTS,
        MIGRATION_ARTIFACTS,
        TAILNET_PANEL_ARTIFACTS,
        TFT_STATUS_ARTIFACTS,
    )
    from release_pins import (
        APPROVED_CAMERA_STREAM_DEPLOYER_SHA256,
        APPROVED_CAMERA_STREAM_ENGINE_SHA256,
        APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256,
        APPROVED_CONTROL_RUNTIME_ENGINE_SHA256,
        APPROVED_FAN_CONTROL_DEPLOYER_SHA256,
        APPROVED_FAN_CONTROL_ENGINE_SHA256,
        APPROVED_IMU_OBSERVER_DEPLOYER_SHA256,
        APPROVED_TAILNET_PANEL_DEPLOYER_SHA256,
        APPROVED_TFT_STATUS_DEPLOYER_SHA256,
        CAMERA_STREAM_DEPLOYER,
        CAMERA_STREAM_ENGINE,
        CONTROL_RUNTIME_DEPLOYER,
        CONTROL_RUNTIME_ENGINE,
        FAN_CONTROL_DEPLOYER,
        FAN_CONTROL_ENGINE,
        GENERATED_FIRMWARE_PATH,
        IMU_OBSERVER_DEPLOYER,
        SHA256_RE,
        TAILNET_PANEL_DEPLOYER,
        TFT_STATUS_DEPLOYER,
    )


def _release_id(component: dict[str, Any], commit: str) -> str:
    files = {item["path"]: item["sha256"] for item in component["transfer_artifacts"]}
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    if component.get("id") == "legacy-tft-migration":
        if set(files) != set(MIGRATION_ARTIFACTS) | {GENERATED_FIRMWARE_PATH}:
            raise ReleaseError("Migration transfer set differs from the reviewed exact artifact list.")
        paths = (*MIGRATION_ARTIFACTS, GENERATED_FIRMWARE_PATH)
    elif component.get("id") == "fan-control":
        if set(files) != set(FAN_CONTROL_ARTIFACTS):
            raise ReleaseError("Fan-control transfer set differs from the reviewed exact artifact list.")
        paths = FAN_CONTROL_ARTIFACTS
    elif component.get("id") == "tailnet-panel":
        if set(files) != set(TAILNET_PANEL_ARTIFACTS):
            raise ReleaseError("Lyra panel transfer set differs from the reviewed exact artifact list.")
        paths = TAILNET_PANEL_ARTIFACTS
    elif component.get("id") == "imu-observer":
        if set(files) != set(IMU_OBSERVER_ARTIFACTS):
            raise ReleaseError("IMU observer transfer set differs from the reviewed exact artifact list.")
        paths = IMU_OBSERVER_ARTIFACTS
    elif component.get("id") == "tft-status-deployer":
        if set(files) != set(TFT_STATUS_ARTIFACTS):
            raise ReleaseError("TFT status transfer set differs from the reviewed exact artifact list.")
        previous_hash = component.get("expected_current_renderer_sha256")
        if not isinstance(previous_hash, str) or not SHA256_RE.fullmatch(previous_hash):
            raise ReleaseError("TFT status manifest has no valid source-base renderer hash.")
        previous_unit_hash = component.get("expected_current_unit_sha256")
        if not isinstance(previous_unit_hash, str) or not SHA256_RE.fullmatch(previous_unit_hash):
            raise ReleaseError("TFT status manifest has no valid source-base unit hash.")
        paths = TFT_STATUS_ARTIFACTS
        digest.update(f"expected_current_renderer_sha256={previous_hash}\n".encode())
        digest.update(f"expected_current_unit_sha256={previous_unit_hash}\n".encode())
    elif component.get("id") == "gimbal-control-runtime":
        if set(files) != set(CONTROL_RUNTIME_ARTIFACTS):
            raise ReleaseError("Control-runtime transfer set differs from the reviewed exact artifact list.")
        paths = CONTROL_RUNTIME_ARTIFACTS
    elif component.get("id") == "camera-stream":
        if set(files) != set(CAMERA_STREAM_ARTIFACTS):
            raise ReleaseError("Camera-stream transfer set differs from the reviewed exact artifact list.")
        paths = CAMERA_STREAM_ARTIFACTS
    elif component.get("id") == "host-journal":
        if set(files) != set(HOST_JOURNAL_ARTIFACTS):
            raise ReleaseError("Host-journal transfer set differs from the reviewed exact artifact list.")
        paths = HOST_JOURNAL_ARTIFACTS
    else:
        raise ReleaseError("No release identity algorithm is registered for this component.")
    for path in paths:
        digest.update(f"{path}={files[path]}\n".encode())
    return digest.hexdigest()


def _run_fan_control_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
    *,
    backup: str | None = None,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify", "rollback"}:
        raise ReleaseError("Unsupported shared fan-control adapter operation.")
    deployer = component.get("deployer")
    engine = component.get("adapter_engine")
    if (
        not isinstance(deployer, dict)
        or deployer.get("path") != FAN_CONTROL_DEPLOYER
        or deployer.get("sha256") != APPROVED_FAN_CONTROL_DEPLOYER_SHA256
        or not isinstance(engine, dict)
        or engine.get("path") != FAN_CONTROL_ENGINE
        or engine.get("sha256") != APPROVED_FAN_CONTROL_ENGINE_SHA256
    ):
        raise ReleaseError("Manifest does not name the reviewed shared fan-control adapter.")
    wrapper_path = root / FAN_CONTROL_DEPLOYER
    engine_path = root / FAN_CONTROL_ENGINE
    if (
        not wrapper_path.is_file()
        or not os.access(wrapper_path, os.X_OK)
        or hashlib.sha256(wrapper_path.read_bytes()).hexdigest() != APPROVED_FAN_CONTROL_DEPLOYER_SHA256
        or not engine_path.is_file()
        or hashlib.sha256(engine_path.read_bytes()).hexdigest() != APPROVED_FAN_CONTROL_ENGINE_SHA256
    ):
        raise ReleaseError("Local shared fan-control adapter files differ from their reviewed hashes.")
    release_id = _release_id(component, commit)
    if mode == "rollback":
        if not backup:
            raise ReleaseError("Shared fan-control rollback requires its receipt-bound backup directory.")
        arguments = ["bash", str(wrapper_path), mode, release_id, "-", "-", backup]
    else:
        pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
        arguments = ["bash", str(wrapper_path), mode, release_id, commit, "-", "-", *pairs]
    try:
        completed = subprocess.run(
            arguments,
            cwd=root,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=180,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        raise ReleaseError(f"Shared fan-control adapter could not complete: {error}") from error
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(f"Shared fan-control adapter returned malformed JSON: {stderr.strip() or stdout.strip()}") from error
    if not isinstance(payload, dict):
        raise ReleaseError("Shared fan-control adapter result must be a JSON object.")
    if completed.returncode not in ({0, 1} if mode in {"preflight", "verify"} else {0}):
        raise ReleaseError("Shared fan-control adapter failed: " + str(payload.get("error") or stderr.strip()))
    return payload


def _run_tailnet_panel_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify"}:
        raise ReleaseError("Unsupported Lyra panel adapter operation.")
    deployer = component.get("deployer")
    if (
        not isinstance(deployer, dict)
        or deployer.get("path") != TAILNET_PANEL_DEPLOYER
        or deployer.get("sha256") != APPROVED_TAILNET_PANEL_DEPLOYER_SHA256
    ):
        raise ReleaseError("Manifest does not name the pinned Lyra tailnet-panel deployer.")
    release_id = _release_id(component, commit)
    pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
    completed = subprocess.run(
        ["bash", str(root / TAILNET_PANEL_DEPLOYER), mode, release_id, commit, *pairs],
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(
            f"Lyra panel adapter returned malformed JSON: {stderr.strip() or stdout.strip()}"
        ) from error
    if not isinstance(payload, dict):
        raise ReleaseError("Lyra panel adapter result must be a JSON object.")
    if completed.returncode not in ({0, 1} if mode in {"preflight", "verify"} else {0}):
        raise ReleaseError("Lyra panel adapter failed: " + str(payload.get("error") or stderr.strip()))
    return payload


def _run_imu_observer_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
    *,
    backup: str | None = None,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify", "rollback"}:
        raise ReleaseError("Unsupported Lyra IMU observer adapter operation.")
    deployer = component.get("deployer")
    if (
        not isinstance(deployer, dict)
        or deployer.get("path") != IMU_OBSERVER_DEPLOYER
        or deployer.get("sha256") != APPROVED_IMU_OBSERVER_DEPLOYER_SHA256
        or deployer.get("mode") != "100755"
    ):
        raise ReleaseError("Manifest does not name the pinned IMU observer release wrapper.")
    release_id = _release_id(component, commit)
    if mode == "rollback":
        if not backup:
            raise ReleaseError("IMU observer rollback requires its recorded backup directory.")
        command = ["bash", str(root / IMU_OBSERVER_DEPLOYER), mode, release_id, "--backup", backup]
    else:
        pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
        command = ["bash", str(root / IMU_OBSERVER_DEPLOYER), mode, release_id, commit, *pairs]
    completed = subprocess.run(
        command,
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(
            f"Lyra IMU observer adapter returned malformed JSON: {stderr.strip() or stdout.strip()}"
        ) from error
    if not isinstance(payload, dict):
        raise ReleaseError("Lyra IMU observer adapter result must be a JSON object.")
    allowed_exit_codes = {0, 1} if mode in {"preflight", "verify"} else {0}
    if completed.returncode not in allowed_exit_codes:
        raise ReleaseError("Lyra IMU observer adapter failed: " + str(payload.get("error") or stderr.strip()))
    return payload


def _run_tft_status_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify"}:
        raise ReleaseError("Unsupported Lyra TFT status adapter operation.")
    deployer = component.get("deployer")
    if (
        not isinstance(deployer, dict)
        or deployer.get("path") != TFT_STATUS_DEPLOYER
        or deployer.get("sha256") != APPROVED_TFT_STATUS_DEPLOYER_SHA256
    ):
        raise ReleaseError("Manifest does not name the pinned Lyra TFT status release adapter.")
    previous_hash = component.get("expected_current_renderer_sha256")
    if not isinstance(previous_hash, str) or not SHA256_RE.fullmatch(previous_hash):
        raise ReleaseError("TFT status manifest has no valid source-base renderer hash.")
    previous_unit_hash = component.get("expected_current_unit_sha256")
    if not isinstance(previous_unit_hash, str) or not SHA256_RE.fullmatch(previous_unit_hash):
        raise ReleaseError("TFT status manifest has no valid source-base unit hash.")
    release_id = _release_id(component, commit)
    pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
    completed = subprocess.run(
        [
            "uv",
            "run",
            "--project",
            str(root),
            "python",
            str(root / TFT_STATUS_DEPLOYER),
            mode,
            release_id,
            commit,
            previous_hash,
            previous_unit_hash,
            *pairs,
        ],
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(
            f"Lyra TFT status adapter returned malformed JSON: {stderr.strip() or stdout.strip()}"
        ) from error
    if not isinstance(payload, dict):
        raise ReleaseError("Lyra TFT status adapter result must be a JSON object.")
    if completed.returncode not in ({0, 1} if mode in {"preflight", "verify"} else {0}):
        raise ReleaseError("Lyra TFT status adapter failed: " + str(payload.get("error") or stderr.strip()))
    return payload


def _run_camera_stream_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
    *,
    backup: str | None = None,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify", "rollback"}:
        raise ReleaseError("Unsupported camera-stream adapter operation.")
    deployer = component.get("deployer")
    engine = component.get("adapter_engine")
    for artifact, path, expected_mode, current_hash, label in (
        (deployer, CAMERA_STREAM_DEPLOYER, "100755", APPROVED_CAMERA_STREAM_DEPLOYER_SHA256, "wrapper"),
        (engine, CAMERA_STREAM_ENGINE, "100644", APPROVED_CAMERA_STREAM_ENGINE_SHA256, "engine"),
    ):
        if (
            not isinstance(artifact, dict)
            or artifact.get("path") != path
            or artifact.get("mode") != expected_mode
            or not isinstance(artifact.get("sha256"), str)
        ):
            raise ReleaseError(f"Manifest does not name a valid camera-stream release {label}.")
        if artifact["sha256"] != current_hash:
            if mode != "verify":
                raise ReleaseError(f"Manifest does not name the pinned camera-stream release {label}.")
            historical = GitRepository(root).file_at(commit, path)
            if (
                historical is None
                or historical[0] != expected_mode
                or hashlib.sha256(historical[1]).hexdigest() != artifact["sha256"]
            ):
                raise ReleaseError(f"Manifest camera-stream release {label} does not match its source commit.")
    wrapper_path = root / CAMERA_STREAM_DEPLOYER
    engine_path = root / CAMERA_STREAM_ENGINE
    if (
        hashlib.sha256(wrapper_path.read_bytes()).hexdigest() != APPROVED_CAMERA_STREAM_DEPLOYER_SHA256
        or hashlib.sha256(engine_path.read_bytes()).hexdigest() != APPROVED_CAMERA_STREAM_ENGINE_SHA256
    ):
        raise ReleaseError("Local camera-stream release adapter files differ from their reviewed hashes.")
    release_id = _release_id(component, commit)
    if mode == "rollback":
        if not backup:
            raise ReleaseError("Camera-stream rollback requires its recorded backup directory.")
        command = ["bash", str(wrapper_path), mode, release_id, "--backup", backup]
    else:
        pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
        command = ["bash", str(wrapper_path), mode, release_id, commit, *pairs]
    completed = subprocess.run(
        command,
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(
            f"Camera-stream adapter returned malformed JSON: {stderr.strip() or stdout.strip()}"
        ) from error
    if not isinstance(payload, dict):
        raise ReleaseError("Camera-stream adapter result must be a JSON object.")
    allowed_exit_codes = {0, 1} if mode in {"preflight", "verify"} else {0}
    if completed.returncode not in allowed_exit_codes:
        raise ReleaseError("Camera-stream adapter failed: " + str(payload.get("error") or stderr.strip()))
    return payload


def _run_control_runtime_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
    *,
    release_id_override: str | None = None,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify", "recover"}:
        raise ReleaseError("Unsupported gimbal control-runtime adapter operation.")
    deployer = component.get("deployer")
    engine = component.get("adapter_engine")
    for artifact, path, expected_mode, expected_hash, label in (
        (deployer, CONTROL_RUNTIME_DEPLOYER, "100755", APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256, "wrapper"),
        (engine, CONTROL_RUNTIME_ENGINE, "100644", APPROVED_CONTROL_RUNTIME_ENGINE_SHA256, "engine"),
    ):
        if (
            not isinstance(artifact, dict)
            or artifact.get("path") != path
            or artifact.get("mode") != expected_mode
            or (mode != "recover" and artifact.get("sha256") != expected_hash)
        ):
            raise ReleaseError(f"Manifest does not name the pinned control-runtime release {label}.")
    wrapper_path = root / CONTROL_RUNTIME_DEPLOYER
    engine_path = root / CONTROL_RUNTIME_ENGINE
    if (
        hashlib.sha256(wrapper_path.read_bytes()).hexdigest() != APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256
        or hashlib.sha256(engine_path.read_bytes()).hexdigest() != APPROVED_CONTROL_RUNTIME_ENGINE_SHA256
    ):
        raise ReleaseError("Local control-runtime adapter files differ from their reviewed hashes.")
    release_id = release_id_override or _release_id(component, commit)
    pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
    completed = subprocess.run(
        ["bash", str(wrapper_path), mode, release_id, commit, *pairs],
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        timeout=180 if mode in {"apply", "recover"} else 30,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(
            f"Lyra control-runtime adapter returned malformed JSON: {stderr.strip() or stdout.strip()}"
        ) from error
    if not isinstance(payload, dict):
        raise ReleaseError("Lyra control-runtime adapter result must be a JSON object.")
    if completed.returncode not in {0, 1}:
        raise ReleaseError("Lyra control-runtime adapter failed: " + str(payload.get("error") or stderr.strip()))
    if mode == "recover" and ((completed.returncode == 0) != (payload.get("status") == "recovered")):
        raise ReleaseError("Control-runtime recovery adapter result and exit status disagree.")
    return payload
