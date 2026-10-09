"""Release error type and small hashing/JSON/decoding helpers shared by every release module."""

from __future__ import annotations

import hashlib
import json
import os
from datetime import datetime, timezone
from typing import Any
if __package__:
    from .release_pins import LYRA_HOST
else:
    from release_pins import LYRA_HOST


class ReleaseError(Exception):
    """A fail-closed release validation or execution error."""


def _service(unit: str, action: str) -> dict[str, str]:
    return {"host": LYRA_HOST, "unit": unit, "action": action}


def _canonical_json(value: Any) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")


def _manifest_digest(manifest: dict[str, Any]) -> str:
    unsigned = {key: value for key, value in manifest.items() if key != "manifest_sha256"}
    return hashlib.sha256(_canonical_json(unsigned)).hexdigest()


def _record_digest(record: dict[str, Any], digest_key: str) -> str:
    unsigned = {key: value for key, value in record.items() if key != digest_key}
    return hashlib.sha256(_canonical_json(unsigned)).hexdigest()


def _now_utc() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")


def _decode(data: bytes) -> str:
    return os.fsdecode(data)


def _print_json(value: Any) -> None:
    print(json.dumps(value, indent=2, sort_keys=True, ensure_ascii=False))
