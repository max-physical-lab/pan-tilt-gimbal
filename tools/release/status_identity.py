"""Resolve release-status source identity from sealed evidence or Git history."""

from __future__ import annotations

import ast
import hashlib
import re
from typing import Any, Protocol


SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
ARTIFACT_VARIABLES = {
    "tailnet-panel": "TAILNET_PANEL_ARTIFACTS",
    "gimbal-control-runtime": "CONTROL_RUNTIME_ARTIFACTS",
    "imu-observer": "IMU_OBSERVER_ARTIFACTS",
    "fan-control": "FAN_CONTROL_ARTIFACTS",
    "camera-stream": "CAMERA_STREAM_ARTIFACTS",
}
# Modules that have held the artifact tuples and the constants they name, oldest layout first.
ARTIFACT_INVENTORY_SOURCES = (
    "tools/release/gimbal_release.py",
    "tools/release/release_pins.py",
    "tools/release/release_paths.py",
)


class GitIdentityReader(Protocol):
    def commits(self) -> list[str]: ...
    def commits_touching(self, *paths: str) -> list[str]: ...
    def file_at(self, commit: str, path: str) -> tuple[str, bytes] | None: ...
    def blob_sha256(self, commit: str, path: str) -> str | None: ...
    def find_commit(self, revision: str) -> str | None: ...


def _static_python_value(node: ast.AST, names: dict[str, Any]) -> Any:
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, ast.Name):
        return names[node.id]
    if isinstance(node, ast.Starred):
        return _static_python_value(node.value, names)
    if isinstance(node, (ast.Tuple, ast.List)):
        values: list[Any] = []
        for item in node.elts:
            value = _static_python_value(item, names)
            if isinstance(item, ast.Starred):
                values.extend(value)
            else:
                values.append(value)
        return tuple(values) if isinstance(node, ast.Tuple) else values
    raise ValueError("non-literal adapter artifact list")


def artifact_order_from_source(
    source_bytes: bytes, component: str, *companion_sources: bytes
) -> tuple[str, ...] | None:
    """Read only literal top-level artifact tuples from a historical release CLI.

    Companion sources supply constants the tuples name once the CLI is split across modules.
    """
    variable = ARTIFACT_VARIABLES.get(component)
    if variable is None:
        return None
    assignments: dict[str, ast.AST] = {}
    for blob in (*companion_sources, source_bytes):
        try:
            module = ast.parse(blob.decode("utf-8"))
        except (UnicodeDecodeError, SyntaxError):
            return None
        for node in module.body:
            if isinstance(node, ast.Assign):
                for target in node.targets:
                    if isinstance(target, ast.Name):
                        assignments[target.id] = node.value
            elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.value is not None:
                assignments[node.target.id] = node.value
    values: dict[str, Any] = {}
    for _ in range(len(assignments) + 1):
        changed = False
        for name, expression in assignments.items():
            try:
                value = _static_python_value(expression, values)
            except (KeyError, ValueError):
                continue
            if values.get(name) != value:
                values[name] = value
                changed = True
        if not changed:
            break
    value = values.get(variable)
    if isinstance(value, (tuple, list)) and all(isinstance(item, str) for item in value):
        return tuple(value)
    return None


def _artifact_order_candidates(
    git: GitIdentityReader,
    component: str,
    hashes: dict[str, str],
    current_artifacts: dict[str, tuple[str, ...]],
) -> list[tuple[str, ...]]:
    candidates: set[tuple[str, ...]] = set()
    for commit in git.commits_touching(*ARTIFACT_INVENTORY_SOURCES):
        blobs = [item[1] for item in (git.file_at(commit, path) for path in ARTIFACT_INVENTORY_SOURCES) if item]
        if not blobs:
            continue
        paths = artifact_order_from_source(blobs[-1], component, *blobs[:-1])
        if paths is not None and set(paths) == set(hashes):
            candidates.add(paths)
    current_paths = current_artifacts.get(component, ())
    if set(current_paths) == set(hashes):
        candidates.add(tuple(current_paths))
    return sorted(candidates)


def status_release_id(commit: str, paths: tuple[str, ...], hashes: dict[str, str]) -> str | None:
    if set(paths) != set(hashes) or any(
        not isinstance(value, str) or not SHA256_RE.fullmatch(value) for value in hashes.values()
    ):
        return None
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    for path in paths:
        digest.update(f"{path}={hashes[path]}\n".encode())
    return digest.hexdigest()


def verified_status_commit(
    git: GitIdentityReader,
    component: dict[str, Any],
    current_artifacts: dict[str, tuple[str, ...]],
) -> tuple[str | None, str, str | None]:
    """Reconcile a host release identity without guessing from file hashes alone."""
    release_id = component.get("release_id")
    raw_hashes = component.get("artifact_hashes")
    hashes = raw_hashes if isinstance(raw_hashes, dict) else {}
    source_commit = component.get("source_commit")
    if component.get("source_proof") == "sealed-release-record" and isinstance(source_commit, str):
        resolved = git.find_commit(source_commit)
        if resolved is not None and all(
            git.blob_sha256(resolved, path) == digest for path, digest in hashes.items()
        ):
            return resolved, "sealed-release-record-and-local-artifacts", None
    if not isinstance(release_id, str) or not SHA256_RE.fullmatch(release_id) or not hashes:
        return None, "unknown", str(component.get("source_reason") or "release record lacks a complete identity")
    try:
        candidates = _artifact_order_candidates(git, str(component.get("component")), hashes, current_artifacts)
    except (KeyError, ValueError):
        candidates = []
    matches: list[str] = []
    for commit in git.commits():
        if any(status_release_id(commit, paths, hashes) == release_id for paths in candidates):
            if all(git.blob_sha256(commit, path) == digest for path, digest in hashes.items()):
                matches.append(commit)
                if len(matches) > 1:
                    break
    if len(matches) == 1:
        return matches[0], "unique-release-id-and-artifact-match", None
    if not matches:
        return None, "unknown", "no local Git commit reproduces the release id and complete artifact hashes"
    return None, "unknown", "multiple local Git commits reproduce the recorded release identity"
