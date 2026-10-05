"""Read-only access to archived legacy speed-ladder sessions.

This module deliberately has no motor, CAN, runner, or session-lifecycle
dependencies. It exists so historical evidence can remain retrievable after
the obsolete speed-cap experiment runner is retired.
"""

from __future__ import annotations

import json
import stat
import uuid
from pathlib import Path, PurePosixPath
from typing import Any


class MotionSpeedLadderArchiveReader:
    """Resolve finalized speed-ladder manifests and allowlisted artifacts."""

    def __init__(self, experiment_root: Path) -> None:
        self.experiment_root = Path(experiment_root)

    def find_session_dir(self, session_id: str) -> Path:
        try:
            canonical_id = str(uuid.UUID(session_id))
        except (ValueError, TypeError, AttributeError) as exc:
            raise ValueError("session_id must be a UUID") from exc
        if canonical_id != session_id:
            raise ValueError("session_id must be a canonical UUID")
        matches = list(self.experiment_root.glob(f"motion-speed-ladder-*-{canonical_id}"))
        if len(matches) != 1 or matches[0].is_symlink():
            raise FileNotFoundError("motion speed-ladder session was not found")
        resolved_root = self.experiment_root.resolve(strict=True)
        resolved = matches[0].resolve(strict=True)
        if resolved.parent != resolved_root or not resolved.is_dir():
            raise FileNotFoundError("motion speed-ladder session path is unsafe")
        return resolved

    def read_manifest(self, session_id: str) -> dict[str, Any]:
        directory = self.find_session_dir(session_id)
        manifest_path = directory / "manifest.json"
        if not manifest_path.is_file() or manifest_path.is_symlink():
            raise FileNotFoundError("session manifest is not finalized yet")
        return json.loads(manifest_path.read_text(encoding="utf-8"))

    def artifact_path(self, session_id: str, relative_path: str) -> Path:
        if not isinstance(relative_path, str) or not relative_path or "\\" in relative_path:
            raise ValueError("artifact path must be a non-empty relative POSIX path")
        rel = PurePosixPath(relative_path)
        if rel.is_absolute() or any(part in {"", ".", ".."} for part in rel.parts):
            raise ValueError("artifact path must stay within its session")
        directory = self.find_session_dir(session_id)
        manifest_path = directory / "manifest.json"
        if not manifest_path.is_file() or manifest_path.is_symlink():
            raise FileNotFoundError("session manifest is not finalized yet")
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        allowed = {
            item.get("path")
            for item in manifest.get("files", [])
            if isinstance(item, dict)
        }
        if relative_path not in allowed and relative_path not in {
            "manifest.json",
            "manifest.sha256",
            "SHA256SUMS",
        }:
            raise FileNotFoundError("artifact is not listed in the session manifest")
        candidate = directory.joinpath(*rel.parts)
        try:
            info = candidate.lstat()
        except OSError as exc:
            raise FileNotFoundError("session artifact is not a regular file") from exc
        if candidate.is_symlink() or not stat.S_ISREG(info.st_mode):
            raise FileNotFoundError("session artifact is not a regular file")
        if info.st_nlink != 1:
            raise FileNotFoundError("hard-linked session artifacts are not allowed")
        resolved = candidate.resolve(strict=True)
        if resolved.parent != directory and directory not in resolved.parents:
            raise FileNotFoundError("artifact path escaped its session")
        return resolved
