"""Which commit a service runs, and which process it is."""

from __future__ import annotations

from datetime import datetime, timezone
import os
from pathlib import Path
import time
from typing import Any
import uuid


COMMIT_FILE = Path(__file__).resolve().parents[3] / "COMMIT"  # deploy/deploy.py writes it into a release; a checkout has none
# Unlike the commit, this changes on every process start. Mutations bind their
# idempotency key to it, so a stale request from a previous process cannot
# become a new CAN command after a restart.
PROCESS_INSTANCE_ID = uuid.uuid4().hex


def _process_started_at() -> str:
    try:
        fields = Path("/proc/self/stat").read_text(encoding="ascii").rsplit(")", 1)[1].split()
        start_ticks = int(fields[19])
        uptime_seconds = float(Path("/proc/uptime").read_text(encoding="ascii").split()[0])
        started_epoch = time.time() - uptime_seconds + start_ticks / os.sysconf("SC_CLK_TCK")
        return datetime.fromtimestamp(started_epoch, timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")
    except (OSError, IndexError, ValueError, ZeroDivisionError):
        return datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")


def runtime_release_identity() -> dict[str, Any]:
    return {
        "commit": COMMIT_FILE.read_text(encoding="ascii").strip() if COMMIT_FILE.is_file() else "dev",
        "process_instance_id": PROCESS_INSTANCE_ID,
        "process_id": os.getpid(),
        "process_started_at": _process_started_at(),
    }
