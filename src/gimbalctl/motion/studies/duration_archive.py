"""Read-only access to archived legacy motion-duration-study sessions.

This module deliberately has no motor, CAN, runner, or session-lifecycle
dependencies. It exists so historical evidence can remain retrievable after
the obsolete duration-study runner is retired. The manifest schema and the
artifact allowlist are unchanged from the retired runner.
"""

from __future__ import annotations

import json
import stat
import uuid
from pathlib import Path
from typing import Any


class MotionDurationStudyArchiveReader:
    """Resolve finalized duration-study manifests and listed artifacts."""

    def __init__(self, experiment_root: Path) -> None:
        self.experiment_root = Path(experiment_root)

    def read_manifest(self, session_id: str | None) -> dict[str, Any]:
        directory = self._session_path(session_id)
        manifest_path = directory / "manifest.json"
        if not manifest_path.is_file() or manifest_path.is_symlink():
            raise FileNotFoundError("session manifest is not finalized yet")
        return json.loads(manifest_path.read_text(encoding="utf-8"))

    def artifact_path(self, session_id: str, relative_path: str) -> Path:
        if not isinstance(relative_path, str) or not relative_path:
            raise FileNotFoundError("artifact path is required")
        directory = self._session_path(session_id)
        candidate = directory / relative_path
        try:
            info = candidate.lstat()
        except OSError as exc:
            raise FileNotFoundError("artifact is not in the selected session") from exc
        resolved = candidate.resolve()
        if (
            directory not in resolved.parents
            or candidate.is_symlink()
            or not stat.S_ISREG(info.st_mode)
            or info.st_nlink != 1
        ):
            raise FileNotFoundError("artifact is not in the selected session")
        if relative_path not in self.read_manifest(session_id).get("artifacts", {}):
            raise FileNotFoundError("artifact is not listed in the session manifest")
        return resolved

    def _session_path(self, session_id: str | None) -> Path:
        if not isinstance(session_id, str):
            raise FileNotFoundError("session_id is required")
        try:
            session_id = str(uuid.UUID(session_id))
        except ValueError as exc:
            raise FileNotFoundError("invalid session UUID") from exc
        matches = list(self.experiment_root.glob(f"motion-duration-*-{session_id}"))
        if len(matches) != 1 or matches[0].is_symlink() or not matches[0].is_dir():
            raise FileNotFoundError("motion-duration session was not found")
        resolved = matches[0].resolve(strict=True)
        if resolved.parent != self.experiment_root.resolve(strict=True):
            raise FileNotFoundError("motion-duration session path is unsafe")
        return resolved
