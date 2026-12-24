"""Which code flew a run: the client's git commit and the runtime's release, kept in every record so that two runs can be compared.

Standard library only.
"""

from __future__ import annotations

import platform
import subprocess
from pathlib import Path
from typing import Any

REPOSITORY = Path(__file__).resolve().parents[2]
SHOWN = 12  # characters of a commit or release id that are printed; the record keeps all of them


def _git(folder: Path, *args: str) -> str | None:
    try:
        return subprocess.run(["git", "-C", str(folder), *args], check=True, capture_output=True, text=True, timeout=10.0).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return None


def client(folder: Path = REPOSITORY) -> dict[str, Any]:
    """This interpreter, this host and the checkout at ``folder``: ``commit`` and ``dirty`` are None where git cannot say."""
    commit, changes = _git(folder, "rev-parse", "HEAD"), _git(folder, "status", "--porcelain")
    return {"python": platform.python_version(), "host": platform.node(), "commit": commit, "dirty": None if changes is None else bool(changes)}


def describe(software: dict[str, Any] | None) -> str:
    """One line for a report; what the record does not hold (an older one, or a run that ended before the runtime answered) is "unknown"."""
    software = software or {}
    runtime = software.get("runtime") or {}
    core, facade = (((runtime.get(name) or {}).get("release_id") or "unknown")[:SHOWN] for name in ("control_core", "facade"))
    edited = " (edited)" if software.get("dirty") else ""
    return f"client commit {(software.get('commit') or 'unknown')[:SHOWN]}{edited}; runtime core {core}, facade {facade}"
