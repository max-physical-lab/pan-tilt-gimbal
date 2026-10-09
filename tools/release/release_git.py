"""Git repository access and file/artifact records."""

from __future__ import annotations

import hashlib
import subprocess
from pathlib import Path
from typing import Any
if __package__:
    from .release_helpers import ReleaseError, _decode
    from .release_paths import _validate_relative_path
    from .release_pins import COMMIT_RE
else:
    from release_helpers import ReleaseError, _decode
    from release_paths import _validate_relative_path
    from release_pins import COMMIT_RE


class GitRepository:
    """Small, shell-free interface to the Git data used by release planning."""

    def __init__(self, root: Path, runner: Any | None = None) -> None:
        self.root = root.resolve()
        self.runner = runner or subprocess.run

    def _run(self, args: list[str]) -> bytes:
        completed = self.runner(
            ["git", *args],
            cwd=self.root,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            check=False,
        )
        if completed.returncode:
            detail = _decode(completed.stderr).strip()
            raise ReleaseError(f"git {' '.join(args)} failed: {detail}")
        return completed.stdout

    def resolve_commit(self, revision: str) -> str:
        if not revision or "\x00" in revision:
            raise ReleaseError("A non-empty Git revision is required.")
        resolved = _decode(self._run(["rev-parse", "--verify", "--end-of-options", f"{revision}^{{commit}}"])).strip()
        if not COMMIT_RE.fullmatch(resolved):
            raise ReleaseError(f"Git returned an invalid commit id for {revision!r}.")
        return resolved

    def head(self) -> str:
        return self.resolve_commit("HEAD")

    def changed_paths(self, base: str, commit: str) -> list[tuple[str, str]]:
        raw = self._run(["diff", "--no-ext-diff", "--no-renames", "--name-status", "-z", base, commit, "--"])
        fields = raw.split(b"\0")
        if fields and fields[-1] == b"":
            fields.pop()
        changes: list[tuple[str, str]] = []
        index = 0
        while index < len(fields):
            status = _decode(fields[index])
            index += 1
            if index >= len(fields) or len(status) != 1 or status not in {"A", "M", "D", "T"}:
                raise ReleaseError("Git returned an unsupported change record.")
            path = _validate_relative_path(_decode(fields[index]))
            index += 1
            changes.append((status, path))
        return sorted(changes, key=lambda entry: entry[1])

    def dirty_paths(self) -> set[str]:
        paths: set[str] = set()
        commands = (
            ["diff", "--name-only", "-z"],
            ["diff", "--cached", "--name-only", "-z"],
            ["ls-files", "--others", "--exclude-standard", "-z"],
        )
        for command in commands:
            raw = self._run(command)
            paths.update(_validate_relative_path(_decode(item)) for item in raw.split(b"\0") if item)
        return paths

    def file_at(self, commit: str, path: str) -> tuple[str, bytes] | None:
        path = _validate_relative_path(path)
        raw = self._run(["ls-tree", "-r", "-z", "--full-tree", commit, "--", path])
        for record in raw.split(b"\0"):
            if not record:
                continue
            try:
                metadata, entry_path = record.split(b"\t", 1)
                mode, object_type, object_id = metadata.decode("ascii").split()
            except (ValueError, UnicodeDecodeError) as error:
                raise ReleaseError(f"Malformed Git tree entry for {path}: {error}") from error
            if _decode(entry_path) != path:
                continue
            if object_type != "blob" or mode not in {"100644", "100755"}:
                raise ReleaseError(f"Refusing non-regular Git artifact: {path} (mode {mode})")
            contents = self._run(["cat-file", "blob", object_id])
            return mode, contents
        return None


def _file_record(git: GitRepository, commit: str, path: str, change: str) -> dict[str, Any]:
    entry = git.file_at(commit, path)
    if change == "D":
        if entry is not None:
            raise ReleaseError(f"Git reports {path} deleted, but it exists at the candidate commit.")
        return {"path": path, "change": change, "mode": None, "sha256": None}
    if entry is None:
        raise ReleaseError(f"Changed file is absent from candidate commit: {path}")
    mode, contents = entry
    return {
        "path": path,
        "change": change,
        "mode": mode,
        "sha256": hashlib.sha256(contents).hexdigest(),
    }


def _artifact_record(git: GitRepository, commit: str, path: str) -> dict[str, Any]:
    entry = git.file_at(commit, path)
    if entry is None:
        raise ReleaseError(f"Required migration artifact is missing at {commit[:12]}: {path}")
    mode, contents = entry
    return {"path": path, "mode": mode, "sha256": hashlib.sha256(contents).hexdigest()}
