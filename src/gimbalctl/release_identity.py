"""Runtime release identity derived and checked by each managed process."""

from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import time
from typing import Any, Mapping
import uuid


ARTIFACTS_SCHEMA = "pan-tilt-gimbal.runtime-artifacts.v1"
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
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


def runtime_release_identity(
    entrypoint: Path,
    *,
    component: str,
    artifact_paths: tuple[Path, ...] | list[Path] = (),
    loaded_artifacts: Mapping[Path, bytes] | None = None,
) -> dict[str, Any]:
    """Hash the executing release files and fail startup if a sealed set drifts.

    A service drop-in may point ``GIMBAL_RELEASE_ARTIFACTS_FILE`` at a
    root-owned JSON file with the expected per-component paths and hashes.
    During development, the entrypoint hash is still reported without claiming
    that it belongs to an approved release.
    """
    entrypoint = entrypoint.resolve()
    release_id = os.environ.get("GIMBAL_RELEASE_ID") or None
    artifact_file = os.environ.get("GIMBAL_RELEASE_ARTIFACTS_FILE")
    loaded = {str(Path(path).resolve()): content for path, content in (loaded_artifacts or {}).items()}
    required_paths = {str(entrypoint), *(str(Path(path).resolve()) for path in artifact_paths), *loaded}
    expected: dict[str, str] = {}
    if artifact_file:
        record = json.loads(Path(artifact_file).read_text(encoding="utf-8"))
        if not isinstance(record, dict) or record.get("schema") != ARTIFACTS_SCHEMA:
            raise RuntimeError("unsupported runtime artifact manifest")
        if record.get("component") != component:
            raise RuntimeError("runtime artifact manifest component mismatch")
        if record.get("release_id") != release_id:
            raise RuntimeError("runtime artifact manifest release id mismatch")
        supplied_manifest_digest = record.get("manifest_sha256")
        if supplied_manifest_digest is not None:
            unsigned_manifest = {key: value for key, value in record.items() if key != "manifest_sha256"}
            expected_manifest_digest = hashlib.sha256(
                json.dumps(unsigned_manifest, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
            ).hexdigest()
            if supplied_manifest_digest != expected_manifest_digest:
                raise RuntimeError("runtime artifact manifest digest mismatch")
            source_commit = record.get("source_commit")
            if not isinstance(source_commit, str) or not re.fullmatch(r"(?:[0-9a-f]{40}|[0-9a-f]{64})", source_commit):
                raise RuntimeError("runtime artifact manifest source commit is invalid")
        raw_artifacts = record.get("artifacts")
        if not isinstance(raw_artifacts, dict) or not raw_artifacts:
            raise RuntimeError("runtime artifact manifest contains no artifact hashes")
        for raw_path, digest in raw_artifacts.items():
            path = Path(raw_path)
            if not path.is_absolute() or not isinstance(digest, str) or not SHA256_RE.fullmatch(digest):
                raise RuntimeError("runtime artifact manifest contains an invalid path or SHA-256")
            expected[str(path)] = digest
        if not required_paths.issubset(expected):
            missing = sorted(required_paths - set(expected))
            raise RuntimeError("runtime artifact manifest does not cover required service artifacts: " + ", ".join(missing))

    actual: dict[str, str] = {}
    for raw_path, expected_hash in expected.items():
        path = Path(raw_path)
        content = loaded.get(raw_path)
        digest = hashlib.sha256(content if content is not None else path.read_bytes()).hexdigest()
        if digest != expected_hash:
            raise RuntimeError(f"runtime artifact hash mismatch for {path}")
        actual[raw_path] = digest
    if not expected:
        for raw_path in sorted(required_paths):
            path = Path(raw_path)
            content = loaded.get(raw_path)
            actual[raw_path] = hashlib.sha256(content if content is not None else path.read_bytes()).hexdigest()
        environment_hash = os.environ.get("GIMBAL_RELEASE_ARTIFACT_SHA256")
        if environment_hash and actual[str(entrypoint)] != environment_hash:
            raise RuntimeError("runtime entrypoint SHA-256 differs from the service release environment")

    actual = dict(sorted(actual.items()))
    if release_id is None:
        identity_payload = json.dumps(
            {"component": component, "artifacts": actual},
            sort_keys=True,
            separators=(",", ":"),
        ).encode("utf-8")
        release_id = hashlib.sha256(identity_payload).hexdigest()

    return {
        "release_id": release_id,
        "component": component,
        # Unlike release_id, this changes on every process start. Mutations
        # bind their idempotency key to this value so a stale request from a
        # previous core instance cannot become a new CAN command after restart.
        "process_instance_id": PROCESS_INSTANCE_ID,
        "process_id": os.getpid(),
        "artifact": str(entrypoint),
        "artifact_sha256": actual[str(entrypoint)],
        "artifacts": actual,
        "process_started_at": _process_started_at(),
    }
