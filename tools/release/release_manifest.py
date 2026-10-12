"""Manifest construction, sealing, runtime-component selection and validation."""

from __future__ import annotations

import hashlib
import json
import tomllib
from pathlib import Path
from typing import Any, Callable
if __package__:
    from .release_components import (
        COMPONENTS,
        COMPONENT_ANCILLARY_SERVICE_EFFECTS,
        MANIFEST_SCHEMA,
        REPOSITORY_NAME,
        validate_component_map,
    )
    from .release_firmware import firmware_bytes_from_source
    from .release_git import GitRepository, _artifact_record, _file_record
    from .release_helpers import ReleaseError, _canonical_json, _manifest_digest, _now_utc
    from .release_host_journal import HOST_JOURNAL_PATHS, host_journal_records, host_journal_refusals
    from .release_paths import (
        CAMERA_STREAM_ARTIFACTS,
        CONTROL_RUNTIME_ARTIFACTS,
        FAN_CONTROL_ARTIFACTS,
        IMU_OBSERVER_ARTIFACTS,
        MIGRATION_ARTIFACTS,
        RETIRED_CONTROL_RUNTIME_PATHS,
        TAILNET_PANEL_ARTIFACTS,
        TFT_STATUS_ARTIFACTS,
        component_for_path,
    )
    from .release_pins import (
        APPROVED_CAMERA_STREAM_DEPLOYER_SHA256,
        APPROVED_CAMERA_STREAM_ENGINE_SHA256,
        APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256,
        APPROVED_CONTROL_RUNTIME_ENGINE_SHA256,
        APPROVED_FAN_CONTROL_DEPLOYER_SHA256,
        APPROVED_FAN_CONTROL_ENGINE_SHA256,
        APPROVED_IMU_OBSERVER_DEPLOYER_SHA256,
        APPROVED_MIGRATION_DEPLOYER_SHA256,
        APPROVED_TAILNET_PANEL_DEPLOYER_SHA256,
        APPROVED_TFT_STATUS_DEPLOYER_SHA256,
        CAMERA_STREAM_DEPLOYER,
        CAMERA_STREAM_ENGINE,
        COMMIT_RE,
        CONTROL_RUNTIME_DEPLOYER,
        CONTROL_RUNTIME_ENGINE,
        FAN_CONTROL_DEPLOYER,
        FAN_CONTROL_ENGINE,
        GENERATED_FIRMWARE_PATH,
        IMU_OBSERVER_DEPLOYER,
        MIGRATION_DEPLOYER,
        SHA256_RE,
        TAILNET_PANEL_DEPLOYER,
        TFT_STATUS_DEPLOYER,
    )
    from .retired_paths import RETIRED_PATH_COMPONENTS
else:
    from release_components import (
        COMPONENTS,
        COMPONENT_ANCILLARY_SERVICE_EFFECTS,
        MANIFEST_SCHEMA,
        REPOSITORY_NAME,
        validate_component_map,
    )
    from release_firmware import firmware_bytes_from_source
    from release_git import GitRepository, _artifact_record, _file_record
    from release_helpers import ReleaseError, _canonical_json, _manifest_digest, _now_utc
    from release_host_journal import HOST_JOURNAL_PATHS, host_journal_records, host_journal_refusals
    from release_paths import (
        CAMERA_STREAM_ARTIFACTS,
        CONTROL_RUNTIME_ARTIFACTS,
        FAN_CONTROL_ARTIFACTS,
        IMU_OBSERVER_ARTIFACTS,
        MIGRATION_ARTIFACTS,
        RETIRED_CONTROL_RUNTIME_PATHS,
        TAILNET_PANEL_ARTIFACTS,
        TFT_STATUS_ARTIFACTS,
        component_for_path,
    )
    from release_pins import (
        APPROVED_CAMERA_STREAM_DEPLOYER_SHA256,
        APPROVED_CAMERA_STREAM_ENGINE_SHA256,
        APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256,
        APPROVED_CONTROL_RUNTIME_ENGINE_SHA256,
        APPROVED_FAN_CONTROL_DEPLOYER_SHA256,
        APPROVED_FAN_CONTROL_ENGINE_SHA256,
        APPROVED_IMU_OBSERVER_DEPLOYER_SHA256,
        APPROVED_MIGRATION_DEPLOYER_SHA256,
        APPROVED_TAILNET_PANEL_DEPLOYER_SHA256,
        APPROVED_TFT_STATUS_DEPLOYER_SHA256,
        CAMERA_STREAM_DEPLOYER,
        CAMERA_STREAM_ENGINE,
        COMMIT_RE,
        CONTROL_RUNTIME_DEPLOYER,
        CONTROL_RUNTIME_ENGINE,
        FAN_CONTROL_DEPLOYER,
        FAN_CONTROL_ENGINE,
        GENERATED_FIRMWARE_PATH,
        IMU_OBSERVER_DEPLOYER,
        MIGRATION_DEPLOYER,
        SHA256_RE,
        TAILNET_PANEL_DEPLOYER,
        TFT_STATUS_DEPLOYER,
    )
    from retired_paths import RETIRED_PATH_COMPONENTS


def _seal_manifest(manifest: dict[str, Any]) -> dict[str, Any]:
    sealed = dict(manifest)
    sealed["manifest_sha256"] = _manifest_digest(sealed)
    return sealed


def _runtime_selection_record(components: list[dict[str, Any]], component_id: str | None) -> dict[str, Any]:
    component = next((item for item in components if item["id"] == component_id), None) if component_id else None
    component_digest = hashlib.sha256(_canonical_json(component)).hexdigest() if component is not None else None
    selector = {"component_id": component_id, "component_sha256": component_digest}
    return {**selector, "selection_sha256": hashlib.sha256(_canonical_json(selector)).hexdigest()}


def _validate_runtime_selection(manifest: dict[str, Any], *, allow_legacy: bool = False) -> str | None:
    selection = manifest.get("runtime_selection")
    if selection is None and allow_legacy:
        return None
    if not isinstance(selection, dict) or set(selection) != {"component_id", "component_sha256", "selection_sha256"}:
        raise ReleaseError("Manifest has no valid sealed runtime component selection.")
    component_id = selection.get("component_id")
    component_digest = selection.get("component_sha256")
    if component_id is None:
        if component_digest is not None:
            raise ReleaseError("Empty runtime selection must not name a component digest.")
        expected = hashlib.sha256(_canonical_json({"component_id": None, "component_sha256": None})).hexdigest()
        if selection.get("selection_sha256") != expected:
            raise ReleaseError("Runtime component selector digest mismatch.")
        return None
    if not isinstance(component_id, str) or component_id not in COMPONENTS:
        raise ReleaseError("Runtime selection names an unknown component.")
    matches = [
        item for item in manifest.get("components", []) if isinstance(item, dict) and item.get("id") == component_id
    ]
    if len(matches) != 1:
        raise ReleaseError("Selected runtime component is not changed in this manifest.")
    component = matches[0]
    if not component.get("services"):
        raise ReleaseError("Selected component is not a runtime component.")
    if component.get("apply_supported") is not True:
        raise ReleaseError("Selected runtime component is unsupported for release apply.")
    expected_component_digest = hashlib.sha256(_canonical_json(component)).hexdigest()
    if component_digest != expected_component_digest:
        raise ReleaseError("Selected runtime component digest mismatch.")
    expected_selector_digest = hashlib.sha256(
        _canonical_json({"component_id": component_id, "component_sha256": component_digest})
    ).hexdigest()
    if selection.get("selection_sha256") != expected_selector_digest:
        raise ReleaseError("Runtime component selector digest mismatch.")
    return component_id


def _runtime_components_for_operation(
    manifest: dict[str, Any], *, require_selection: bool = False
) -> list[dict[str, Any]]:
    selected_id = _validate_runtime_selection(manifest, allow_legacy=not require_selection)
    if selected_id is not None:
        return [next(item for item in manifest["components"] if item["id"] == selected_id)]
    if require_selection:
        runtime_components = [item for item in manifest.get("components", []) if item.get("services")]
        if len(runtime_components) == 1 and runtime_components[0].get("apply_supported") is not True:
            raise ReleaseError("Runtime component is unsupported for release apply: " + runtime_components[0]["id"])
        raise ReleaseError("Runtime release requires a sealed --component selection.")
    # Selector-less v1 manifests remain useful for historical read-only verify.
    return [item for item in manifest.get("components", []) if item.get("services")]


def _selected_runtime_component(manifest: dict[str, Any]) -> dict[str, Any]:
    selected_id = _validate_runtime_selection(manifest)
    if selected_id is None:
        raise ReleaseError("Operation requires a sealed runtime component selection.")
    return next(item for item in manifest["components"] if item["id"] == selected_id)


def _file_at_base(git: Any, base: str, path: str, component_id: str) -> tuple[str, bytes] | None:
    """Read a file at the base commit even if the repository has since moved it.

    The base describes what is installed, so its bytes must not depend on today's layout. A
    path moved after the base is found under the retired location registered for the same
    component and file name.
    """
    found = git.file_at(base, path)
    if found is not None:
        return found
    name = Path(path).name
    for old_path in sorted(RETIRED_PATH_COMPONENTS):
        if RETIRED_PATH_COMPONENTS[old_path] == component_id and Path(old_path).name == name:
            found = git.file_at(base, old_path)
            if found is not None:
                return found
    return None


def _component_supported(
    component_id: str,
    commit: str,
    head_at_plan: str,
    changed: list[dict[str, Any]],
    artifacts: list[dict[str, Any]],
    deployer: dict[str, Any] | None,
    firmware_hash: str | None,
    adapter_engine_record: dict[str, Any] | None = None,
    *,
    expected_current_renderer_sha256: str | None = None,
    expected_current_unit_sha256: str | None = None,
    allow_historical_camera_engine: bool = False,
    is_pure_move: Callable[[str], bool] = lambda _path: False,
) -> tuple[bool, list[str]]:
    spec = COMPONENTS[component_id]
    reasons: list[str] = []

    def closure_changes() -> set[str]:
        """Changed paths that can alter deployed bytes: registered deletions and byte-identical moves do not."""
        return {
            item["path"]
            for item in changed
            if item["path"] not in RETIRED_PATH_COMPONENTS
            and not (item["change"] == "A" and is_pure_move(item["path"]))
        }

    if not spec["supported"]:
        reasons.append(spec["reason"])
    if component_id == "legacy-tft-migration":
        if commit != head_at_plan:
            reasons.append("The dedicated migration deployer reads the checked-out HEAD; candidate must be HEAD.")
        if deployer is None:
            reasons.append("The dedicated migration deployer is absent from the selected commit.")
        elif deployer["sha256"] != APPROVED_MIGRATION_DEPLOYER_SHA256:
            reasons.append("The dedicated migration deployer hash is not in the reviewed allowlist.")
        elif deployer["mode"] != "100755":
            reasons.append("The dedicated migration deployer is not executable in the selected commit.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The migration deployer does not support deleting runtime artifacts.")
        if len(artifacts) != len(MIGRATION_ARTIFACTS) or any(item.get("sha256") is None for item in artifacts):
            reasons.append("The complete five-file migration artifact set is unavailable.")
        if firmware_hash is None:
            reasons.append("A deterministic generated firmware hash could not be established.")
    elif component_id == "fan-control":
        if commit != head_at_plan:
            reasons.append("The fan-control adapter reads checked-out HEAD; candidate must be HEAD.")
        if (
            deployer is None
            or deployer.get("path") != FAN_CONTROL_DEPLOYER
            or deployer.get("sha256") != APPROVED_FAN_CONTROL_DEPLOYER_SHA256
            or deployer.get("mode") != "100755"
        ):
            reasons.append("The shared fan-control release wrapper is absent or does not match its pinned hash.")
        if (
            adapter_engine_record is None
            or adapter_engine_record.get("path") != FAN_CONTROL_ENGINE
            or adapter_engine_record.get("sha256") != APPROVED_FAN_CONTROL_ENGINE_SHA256
            or adapter_engine_record.get("mode") != "100644"
        ):
            reasons.append("The shared fan-control release engine is absent or does not match its pinned hash.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The shared fan-control adapter does not support deleting runtime artifacts.")
        if [item.get("path") for item in artifacts] != list(FAN_CONTROL_ARTIFACTS) or any(
            item.get("sha256") is None for item in artifacts
        ):
            reasons.append("The exact shared fan-control artifact closure is unavailable.")
        changed_paths = closure_changes()
        if not changed_paths.issubset(set(FAN_CONTROL_ARTIFACTS) | {FAN_CONTROL_DEPLOYER}):
            reasons.append("The fan-control release contains paths outside its reviewed runtime closure.")
    elif component_id == "tailnet-panel":
        if commit != head_at_plan:
            reasons.append("The tailnet panel deployer reads the checked-out HEAD; candidate must be HEAD.")
        if deployer is None:
            reasons.append("The dedicated Lyra panel deployer is absent from the selected commit.")
        elif deployer["sha256"] != APPROVED_TAILNET_PANEL_DEPLOYER_SHA256:
            reasons.append("The Lyra panel deployer hash is not in the reviewed allowlist.")
        elif deployer["mode"] != "100755":
            reasons.append("The Lyra panel deployer is not executable in the selected commit.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The Lyra panel deployer does not support deleting runtime artifacts.")
        if len(artifacts) != len(TAILNET_PANEL_ARTIFACTS) or any(item.get("sha256") is None for item in artifacts):
            reasons.append("The complete Lyra panel artifact set is unavailable.")
    elif component_id == "imu-observer":
        if commit != head_at_plan:
            reasons.append("The IMU observer deploy adapter reads the checked-out HEAD; candidate must be HEAD.")
        if deployer is None:
            reasons.append("The dedicated IMU observer release wrapper is absent from the selected commit.")
        elif deployer["path"] != IMU_OBSERVER_DEPLOYER or deployer["sha256"] != APPROVED_IMU_OBSERVER_DEPLOYER_SHA256:
            reasons.append("The dedicated IMU observer release wrapper hash is not in the reviewed allowlist.")
        elif deployer["mode"] != "100755":
            reasons.append("The dedicated IMU observer release wrapper is not executable in the selected commit.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The IMU observer release adapter does not support deleting runtime artifacts.")
        if len(artifacts) != len(IMU_OBSERVER_ARTIFACTS) or any(item.get("sha256") is None for item in artifacts):
            reasons.append("The complete seven-file IMU observer artifact set is unavailable.")
        changed_paths = closure_changes()
        if not changed_paths.issubset(set(IMU_OBSERVER_ARTIFACTS) | {IMU_OBSERVER_DEPLOYER}):
            reasons.append("The IMU observer release contains paths outside its reviewed runtime closure.")
    elif component_id == "tft-status-deployer":
        if commit != head_at_plan:
            reasons.append("The TFT status adapter reads the checked-out HEAD; candidate must be HEAD.")
        if deployer is None or deployer.get("path") != TFT_STATUS_DEPLOYER:
            reasons.append("The dedicated TFT status release adapter is absent from the selected commit.")
        elif deployer.get("sha256") != APPROVED_TFT_STATUS_DEPLOYER_SHA256:
            reasons.append("The dedicated TFT status release adapter hash is not in the reviewed allowlist.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The TFT status release adapter does not support deleting runtime artifacts.")
        if len(artifacts) != len(TFT_STATUS_ARTIFACTS) or any(item.get("sha256") is None for item in artifacts):
            reasons.append("The complete TFT renderer release artifact set is unavailable.")
        changed_paths = closure_changes()
        if not changed_paths.issubset(set(TFT_STATUS_ARTIFACTS)):
            reasons.append("The TFT status release contains paths outside its reviewed runtime closure.")
        if expected_current_renderer_sha256 is None:
            reasons.append("The source-base renderer hash required for a safe in-place update is unavailable.")
        if expected_current_unit_sha256 is None:
            reasons.append("The source-base TFT unit hash required for a safe in-place update is unavailable.")
    elif component_id == "gimbal-control-runtime":
        if commit != head_at_plan:
            reasons.append("The control-runtime release adapter reads the checked-out HEAD; candidate must be HEAD.")
        if (
            deployer is None
            or deployer.get("path") != CONTROL_RUNTIME_DEPLOYER
            or deployer.get("sha256") != APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256
            or deployer.get("mode") != "100755"
        ):
            reasons.append("The control-runtime release wrapper is absent or does not match its pinned hash.")
        if (
            adapter_engine_record is None
            or adapter_engine_record.get("path") != CONTROL_RUNTIME_ENGINE
            or adapter_engine_record.get("sha256") != APPROVED_CONTROL_RUNTIME_ENGINE_SHA256
            or adapter_engine_record.get("mode") != "100644"
        ):
            reasons.append("The control-runtime release engine is absent or does not match its pinned hash.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_CONTROL_RUNTIME_PATHS for item in changed):
            reasons.append("The control-runtime release adapter does not support deleting runtime artifacts.")
        if [item.get("path") for item in artifacts] != list(CONTROL_RUNTIME_ARTIFACTS) or any(
            item.get("sha256") is None for item in artifacts
        ):
            reasons.append("The exact monolithic control-runtime artifact set is unavailable.")
        changed_paths = {item["path"] for item in changed}
        if not changed_paths.issubset(set(CONTROL_RUNTIME_ARTIFACTS) | RETIRED_CONTROL_RUNTIME_PATHS):
            reasons.append("The control-runtime release contains paths outside its reviewed monolithic runtime closure.")
    elif component_id == "camera-stream":
        if commit != head_at_plan:
            reasons.append("The camera-stream adapter reads the checked-out HEAD; candidate must be HEAD.")
        if (
            deployer is None
            or deployer.get("path") != CAMERA_STREAM_DEPLOYER
            or deployer.get("sha256") != APPROVED_CAMERA_STREAM_DEPLOYER_SHA256
            or deployer.get("mode") != "100755"
        ):
            reasons.append("The camera-stream release wrapper is absent or does not match its pinned hash.")
        if (
            adapter_engine_record is None
            or adapter_engine_record.get("path") != CAMERA_STREAM_ENGINE
            or (
                not allow_historical_camera_engine
                and adapter_engine_record.get("sha256") != APPROVED_CAMERA_STREAM_ENGINE_SHA256
            )
            or adapter_engine_record.get("mode") != "100644"
        ):
            reasons.append("The camera-stream release engine is absent or does not match its approved source.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The camera-stream adapter does not support deleting runtime artifacts.")
        if [item.get("path") for item in artifacts] != list(CAMERA_STREAM_ARTIFACTS) or any(
            item.get("sha256") is None for item in artifacts
        ):
            reasons.append("The exact camera unit and MediaMTX configuration artifact set is unavailable.")
        changed_paths = closure_changes()
        allowed_paths = set(CAMERA_STREAM_ARTIFACTS) | {CAMERA_STREAM_DEPLOYER, CAMERA_STREAM_ENGINE}
        if not changed_paths.issubset(allowed_paths):
            reasons.append("The camera-stream release contains paths outside its reviewed runtime closure.")
    elif component_id == "host-journal":
        reasons += host_journal_refusals(
            commit, head_at_plan, changed, artifacts, deployer, adapter_engine_record, closure_changes()
        )
    return not reasons, reasons


def _pure_move_checker(
    git: GitRepository, base: str, commit: str, changes: list[tuple[str, str]]
) -> Callable[[str], bool]:
    """Return a predicate for added paths whose bytes equal a registered retired path at the base.

    A restructuring shows up as a delete of the old path plus an add of the new one; when the bytes are
    unchanged nothing deployable changed, so it must not trip a component's runtime-closure check.
    """
    retired = [path for status, path in changes if status == "D" and path in RETIRED_PATH_COMPONENTS]
    base_digests: set[str] = set()
    loaded = False

    def is_pure_move(path: str) -> bool:
        nonlocal loaded
        if not retired:
            return False
        if not loaded:
            for old_path in retired:
                entry = git.file_at(base, old_path)
                if entry is not None:
                    base_digests.add(hashlib.sha256(entry[1]).hexdigest())
            loaded = True
        entry = git.file_at(commit, path)
        return entry is not None and hashlib.sha256(entry[1]).hexdigest() in base_digests

    return is_pure_move


def build_manifest(
    root: Path,
    base_revision: str,
    commit_revision: str = "HEAD",
    *,
    allow_non_head: bool = False,
    check_dirty: bool = True,
    created_at_utc: str | None = None,
    head_at_plan: str | None = None,
    git: GitRepository | None = None,
    allow_historical_camera_engine: bool = False,
    selected_component: str | None = None,
) -> dict[str, Any]:
    root = root.resolve()
    if root.name != REPOSITORY_NAME:
        try:
            project = tomllib.loads((root / "pyproject.toml").read_text(encoding="utf-8")).get("project")
        except (OSError, tomllib.TOMLDecodeError) as error:
            raise ReleaseError(f"Expected project {REPOSITORY_NAME}; repository identity is unavailable.") from error
        if not isinstance(project, dict) or project.get("name") != REPOSITORY_NAME:
            actual = project.get("name") if isinstance(project, dict) else None
            raise ReleaseError(f"Expected project {REPOSITORY_NAME}, found {actual or root.name}.")
    validate_component_map()
    git = git or GitRepository(root)
    base = git.resolve_commit(base_revision)
    commit = git.resolve_commit(commit_revision)
    current_head = head_at_plan or git.head()
    if not head_at_plan and commit != current_head and not allow_non_head:
        raise ReleaseError(
            f"Candidate {commit[:12]} is not HEAD {current_head[:12]}; use --allow-non-head for a read-only plan."
        )

    changes = sorted(git.changed_paths(base, commit), key=lambda entry: entry[1])
    changed_records = [_file_record(git, commit, path, status) for status, path in changes]
    pure_move_checker = _pure_move_checker(git, base, commit, changes)
    path_components: dict[str, str] = {record["path"]: component_for_path(record["path"]) for record in changed_records}
    component_ids = sorted(set(path_components.values()))
    for record in changed_records:
        component_id = path_components[record["path"]]
        spec = COMPONENTS[component_id]
        record["component_id"] = component_id
        record["host"] = spec["host"]
        record["service_actions"] = [dict(service) for service in spec["services"]]
    dirty = git.dirty_paths() if check_dirty else set()
    candidate_paths = {record["path"] for record in changed_records}
    dirty_candidates = sorted(candidate_paths.intersection(dirty))
    if dirty_candidates:
        raise ReleaseError("Dirty candidate path(s): " + ", ".join(dirty_candidates))

    component_records: list[dict[str, Any]] = []
    for component_id in component_ids:
        spec = COMPONENTS[component_id]
        component_changes = [record for record in changed_records if path_components[record["path"]] == component_id]
        artifact_records: list[dict[str, Any]] = []
        deployer_record: dict[str, Any] | None = None
        adapter_engine_record: dict[str, Any] | None = None
        firmware_hash: str | None = None
        expected_current_renderer_sha256: str | None = None
        expected_current_unit_sha256: str | None = None
        refusal_reasons: list[str] = []

        if component_id == "legacy-tft-migration":
            closure = set(spec["artifact_paths"]) | {spec["deployer"]}
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                rendered = ", ".join(dirty_closure)
                raise ReleaseError(f"Dirty candidate or migration artifact path(s): {rendered}")
            for path in MIGRATION_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, MIGRATION_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": MIGRATION_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
            source = git.file_at(commit, "tools/gimbal_tft_display.py")
            if source is not None:
                firmware = firmware_bytes_from_source(source[1])
                firmware_hash = hashlib.sha256(firmware).hexdigest()
            if firmware_hash is not None:
                artifact_records.append(
                    {
                        "path": GENERATED_FIRMWARE_PATH,
                        "mode": "generated",
                        "sha256": firmware_hash,
                        "derived_from": "tools/gimbal_tft_display.py",
                    }
                )
        elif component_id == "fan-control":
            closure = set(FAN_CONTROL_ARTIFACTS) | {FAN_CONTROL_DEPLOYER}
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                raise ReleaseError("Dirty candidate or shared fan-control artifact path(s): " + ", ".join(dirty_closure))
            for path in FAN_CONTROL_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, FAN_CONTROL_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": FAN_CONTROL_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
            engine_file = git.file_at(commit, FAN_CONTROL_ENGINE)
            if engine_file is not None:
                mode, content = engine_file
                adapter_engine_record = {
                    "path": FAN_CONTROL_ENGINE,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
        elif component_id == "tailnet-panel":
            closure = set(TAILNET_PANEL_ARTIFACTS) | {TAILNET_PANEL_DEPLOYER}
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                rendered = ", ".join(dirty_closure)
                raise ReleaseError(f"Dirty candidate or Lyra panel artifact path(s): {rendered}")
            for path in TAILNET_PANEL_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, TAILNET_PANEL_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": TAILNET_PANEL_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
        elif component_id == "imu-observer":
            closure = set(IMU_OBSERVER_ARTIFACTS) | {IMU_OBSERVER_DEPLOYER}
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                raise ReleaseError("Dirty candidate or IMU observer artifact path(s): " + ", ".join(dirty_closure))
            for path in IMU_OBSERVER_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, IMU_OBSERVER_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": IMU_OBSERVER_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
        elif component_id == "tft-status-deployer":
            closure = set(TFT_STATUS_ARTIFACTS)
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                raise ReleaseError("Dirty candidate or TFT status artifact path(s): " + ", ".join(dirty_closure))
            for path in TFT_STATUS_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, TFT_STATUS_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": TFT_STATUS_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
            base_renderer = _file_at_base(git, base, "tools/gimbal_tft_display.py", component_id)
            if base_renderer is not None:
                expected_current_renderer_sha256 = hashlib.sha256(base_renderer[1]).hexdigest()
            base_unit = _file_at_base(git, base, "deploy/units/pan-tilt-gimbal-tft-display.service", component_id)
            if base_unit is not None:
                expected_current_unit_sha256 = hashlib.sha256(base_unit[1]).hexdigest()
        elif component_id == "gimbal-control-runtime":
            closure = set(CONTROL_RUNTIME_ARTIFACTS)
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                raise ReleaseError("Dirty candidate or control-runtime artifact path(s): " + ", ".join(dirty_closure))
            for path in CONTROL_RUNTIME_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, CONTROL_RUNTIME_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": CONTROL_RUNTIME_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
            engine_file = git.file_at(commit, CONTROL_RUNTIME_ENGINE)
            if engine_file is not None:
                mode, content = engine_file
                adapter_engine_record = {
                    "path": CONTROL_RUNTIME_ENGINE,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
        elif component_id == "camera-stream":
            closure = set(CAMERA_STREAM_ARTIFACTS) | {CAMERA_STREAM_DEPLOYER, CAMERA_STREAM_ENGINE}
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                raise ReleaseError("Dirty candidate or camera-stream artifact path(s): " + ", ".join(dirty_closure))
            for path in CAMERA_STREAM_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, CAMERA_STREAM_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": CAMERA_STREAM_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
            engine_file = git.file_at(commit, CAMERA_STREAM_ENGINE)
            if engine_file is not None:
                mode, content = engine_file
                adapter_engine_record = {
                    "path": CAMERA_STREAM_ENGINE,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
        elif component_id == "host-journal":
            artifact_records, deployer_record, adapter_engine_record = host_journal_records(
                git, commit, dirty.intersection(candidate_paths | HOST_JOURNAL_PATHS)
            )

        supported, refusal_reasons = _component_supported(
            component_id,
            commit,
            current_head,
            component_changes,
            artifact_records[: len(MIGRATION_ARTIFACTS)]
            if component_id == "legacy-tft-migration"
            else artifact_records,
            deployer_record,
            firmware_hash,
            adapter_engine_record,
            expected_current_renderer_sha256=expected_current_renderer_sha256,
            expected_current_unit_sha256=expected_current_unit_sha256,
            allow_historical_camera_engine=allow_historical_camera_engine,
            is_pure_move=pure_move_checker,
        )
        service_actions = [dict(item) for item in spec["services"]]
        component_record = {
                "id": component_id,
                "description": spec["description"],
                "host": spec["host"],
                "target": spec["target"],
                "changed_paths": [item["path"] for item in component_changes],
                "services": service_actions,
                "ancillary_service_effects": [
                    dict(effect) for effect in COMPONENT_ANCILLARY_SERVICE_EFFECTS[component_id]
                ],
                "restart_set": [
                    {"host": item["host"], "unit": item["unit"]}
                    for item in service_actions
                    if item["action"] in {"restart", "start", "enable-and-start"}
                ],
                "deployer": deployer_record,
                "expected_current_renderer_sha256": expected_current_renderer_sha256,
                "expected_current_unit_sha256": expected_current_unit_sha256,
                "transfer_artifacts": artifact_records
                if component_id in {"legacy-tft-migration", "gimbal-control-runtime", "tailnet-panel", "imu-observer", "camera-stream", "fan-control", "tft-status-deployer", "host-journal"}
                else [],
                "apply_supported": supported,
                "refusal_reasons": refusal_reasons,
                "introduced_by": spec.get("introduced_by"),
            }
        if component_id in {"gimbal-control-runtime", "camera-stream", "fan-control", "host-journal"}:
            component_record["adapter_engine"] = adapter_engine_record
        component_records.append(component_record)

    runtime_components = [item for item in component_records if item["services"]]
    if selected_component is not None:
        matching = [item for item in runtime_components if item["id"] == selected_component]
        if not matching:
            if selected_component not in COMPONENTS:
                raise ReleaseError(f"Unknown runtime component selection: {selected_component}")
            raise ReleaseError(f"Selected runtime component is not changed in this candidate: {selected_component}")
        if matching[0]["apply_supported"] is not True:
            raise ReleaseError("Selected runtime component is unsupported for release apply: " + selected_component)
        selected_id = selected_component
    elif len(runtime_components) == 1 and runtime_components[0]["apply_supported"] is True:
        # Keep the common single-component workflow concise. Mixed runtime
        # changes require an explicit selector so the intended service owner is
        # never inferred from manifest ordering.
        selected_id = runtime_components[0]["id"]
    else:
        selected_id = None

    manifest = {
        "schema": MANIFEST_SCHEMA,
        "repository": REPOSITORY_NAME,
        "base_commit": base,
        "commit": commit,
        "head_at_plan": current_head,
        "non_head_override": commit != current_head,
        "created_at_utc": created_at_utc or _now_utc(),
        "changed_files": changed_records,
        "components": component_records,
        "runtime_selection": _runtime_selection_record(component_records, selected_id),
        "restart_set": sorted(
            {(item["host"], item["unit"]) for component in component_records for item in component["restart_set"]}
        ),
    }
    manifest["restart_set"] = [{"host": host, "unit": unit} for host, unit in manifest["restart_set"]]
    return _seal_manifest(manifest)


def _read_json(path: Path, label: str) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise ReleaseError(f"Cannot read {label} {path}: {error}") from error
    if not isinstance(value, dict):
        raise ReleaseError(f"{label} must contain a JSON object.")
    return value


def load_manifest(path: Path) -> dict[str, Any]:
    manifest = _read_json(path, "manifest")
    if manifest.get("schema") != MANIFEST_SCHEMA:
        raise ReleaseError("Unsupported release manifest schema.")
    supplied = manifest.get("manifest_sha256")
    if not isinstance(supplied, str) or not SHA256_RE.fullmatch(supplied):
        raise ReleaseError("Manifest has no valid SHA-256 seal.")
    if _manifest_digest(manifest) != supplied:
        raise ReleaseError("Manifest SHA-256 mismatch; refusing modified manifest.")
    return manifest


def revalidate_manifest(
    root: Path,
    manifest: dict[str, Any],
    *,
    check_dirty: bool,
    git: GitRepository | None = None,
    for_verify: bool = False,
) -> None:
    if manifest.get("schema") != MANIFEST_SCHEMA or manifest.get("repository") != REPOSITORY_NAME:
        raise ReleaseError("Manifest repository or schema is not recognized.")
    supplied_digest = manifest.get("manifest_sha256")
    if not isinstance(supplied_digest, str) or _manifest_digest(manifest) != supplied_digest:
        raise ReleaseError("Manifest SHA-256 mismatch; refusing modified manifest.")
    _validate_runtime_selection(manifest, allow_legacy=for_verify)
    base = manifest.get("base_commit")
    commit = manifest.get("commit")
    head_at_plan = manifest.get("head_at_plan")
    if not all(isinstance(value, str) and COMMIT_RE.fullmatch(value) for value in (base, commit, head_at_plan)):
        raise ReleaseError("Manifest has invalid Git commit identities.")
    created = manifest.get("created_at_utc")
    if not isinstance(created, str):
        raise ReleaseError("Manifest has no creation time.")
    if for_verify:
        _validate_manifest_against_pinned_git(root, manifest, git=git)
        return
    try:
        expected = build_manifest(
            root,
            base,
            commit,
            allow_non_head=True,
            check_dirty=check_dirty,
            created_at_utc=created,
            head_at_plan=head_at_plan,
            git=git,
            allow_historical_camera_engine=for_verify,
            selected_component=(
                manifest.get("runtime_selection", {}).get("component_id")
                if isinstance(manifest.get("runtime_selection"), dict)
                else None
            ),
        )
    except ReleaseError as error:
        raise ReleaseError("Manifest paths, hashes, component mapping, or service set no longer match Git.") from error
    if expected != manifest:
        # Older sealed v1 manifests predate explicit selection. Preserve their
        # read-only verification path; preflight/apply separately require a
        # current manifest with the sealed selection record.
        legacy_expected = dict(expected)
        legacy_expected.pop("runtime_selection", None)
        legacy_expected["manifest_sha256"] = _manifest_digest(legacy_expected)
        if manifest.get("runtime_selection") is not None or legacy_expected != manifest:
            raise ReleaseError("Manifest paths, hashes, component mapping, or service set no longer match Git.")


def _validate_manifest_against_pinned_git(
    root: Path, manifest: dict[str, Any], *, git: GitRepository | None = None
) -> None:
    """Validate a read-only receipt without reclassifying paths using today's map."""
    git = git or GitRepository(root)
    base = git.resolve_commit(str(manifest["base_commit"]))
    commit = git.resolve_commit(str(manifest["commit"]))
    actual_changes = sorted(git.changed_paths(base, commit), key=lambda entry: entry[1])
    records = manifest.get("changed_files")
    if not isinstance(records, list) or [(item.get("change"), item.get("path")) for item in records if isinstance(item, dict)] != actual_changes:
        raise ReleaseError("Manifest changed paths do not match its pinned Git commits.")
    record_by_path = {item["path"]: item for item in records if isinstance(item, dict) and isinstance(item.get("path"), str)}
    if len(record_by_path) != len(records):
        raise ReleaseError("Manifest contains duplicate or malformed changed-file records.")
    for status, path in actual_changes:
        expected_record = _file_record(git, commit, path, status)
        supplied = record_by_path[path]
        if any(supplied.get(key) != expected_record.get(key) for key in ("change", "mode", "sha256")):
            raise ReleaseError(f"Manifest content hash does not match its pinned commit: {path}")
    components = manifest.get("components")
    if not isinstance(components, list):
        raise ReleaseError("Manifest has no component list.")
    component_ids: set[str] = set()
    assigned_paths: set[str] = set()
    restart_pairs: set[tuple[str, str]] = set()
    for component in components:
        if not isinstance(component, dict) or component.get("id") not in COMPONENTS:
            raise ReleaseError("Manifest contains an unknown component.")
        component_id = component["id"]
        if component_id in component_ids:
            raise ReleaseError("Manifest contains a duplicate component.")
        component_ids.add(component_id)
        changed_paths = component.get("changed_paths")
        if not isinstance(changed_paths, list):
            raise ReleaseError("Manifest component has malformed changed paths.")
        for path in changed_paths:
            record = record_by_path.get(path)
            if record is None or record.get("component_id") != component_id or path in assigned_paths:
                raise ReleaseError("Manifest component path assignments are inconsistent.")
            assigned_paths.add(path)
        spec = COMPONENTS[component_id]
        if component.get("services") != spec["services"]:
            raise ReleaseError("Manifest service actions differ from the read-only allowlist.")
        expected_ancillary_effects = COMPONENT_ANCILLARY_SERVICE_EFFECTS[component_id]
        if "runtime_selection" in manifest or "ancillary_service_effects" in component:
            if component.get("ancillary_service_effects") != expected_ancillary_effects:
                raise ReleaseError("Manifest ancillary service effects differ from the read-only allowlist.")
        for service in component["services"]:
            if service["action"] in {"restart", "start", "enable-and-start"}:
                restart_pairs.add((service["host"], service["unit"]))
        for artifact in component.get("transfer_artifacts", []):
            if not isinstance(artifact, dict):
                raise ReleaseError("Manifest has a malformed artifact record.")
            path = artifact.get("path")
            if path == GENERATED_FIRMWARE_PATH and component_id == "legacy-tft-migration":
                source = git.file_at(commit, "tools/gimbal_tft_display.py")
                actual_hash = hashlib.sha256(firmware_bytes_from_source(source[1])).hexdigest() if source else None
            else:
                entry = git.file_at(commit, path) if isinstance(path, str) else None
                actual_hash = hashlib.sha256(entry[1]).hexdigest() if entry else None
                if entry and artifact.get("mode") != entry[0]:
                    raise ReleaseError(f"Manifest artifact mode differs from its pinned commit: {path}")
            if actual_hash is None or artifact.get("sha256") != actual_hash:
                raise ReleaseError(f"Manifest artifact hash differs from its pinned commit: {path}")
        for key in ("deployer", "adapter_engine"):
            artifact = component.get(key)
            if artifact is None:
                continue
            if not isinstance(artifact, dict) or not isinstance(artifact.get("path"), str):
                raise ReleaseError(f"Manifest has a malformed {key} record.")
            entry = git.file_at(commit, artifact["path"])
            if entry is None or artifact.get("mode") != entry[0] or artifact.get("sha256") != hashlib.sha256(entry[1]).hexdigest():
                raise ReleaseError(f"Manifest {key} hash differs from its pinned commit.")
    if assigned_paths != set(record_by_path):
        raise ReleaseError("Manifest changed-file records are not fully assigned to components.")
    _validate_runtime_selection(manifest, allow_legacy=True)
    expected_restart = [{"host": host, "unit": unit} for host, unit in sorted(restart_pairs)]
    if manifest.get("restart_set") != expected_restart:
        raise ReleaseError("Manifest restart set differs from its component services.")
