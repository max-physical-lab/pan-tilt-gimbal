"""Read and integrity-check a sealed Phase 1 archive without hardware access."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from gimbalctl.phase1.archive.verification import inspect_phase1_study_archive


EXPECTED_FILES = {"event": "events.jsonl", "sample": "samples.jsonl"}
MAX_DIAGNOSTICS = 100
MAX_MANIFEST_BYTES = 1024 * 1024
# Records are bounded by the writer; the reader enforces the same limit before
# decoding so one malformed multi-gigabyte line cannot exhaust memory.
MAX_JSONL_RECORD_BYTES = 1024 * 1024


def diagnostic(diagnostics: list[dict[str, Any]], file: str, line: int, reason: str) -> None:
    if len(diagnostics) < MAX_DIAGNOSTICS:
        diagnostics.append({"file": file, "line": line, "reason": reason})


def _reject_json_constant(value: str) -> None:
    raise ValueError(f"non-standard JSON constant {value}")


def _read_json(path: Path, diagnostics: list[dict[str, Any]]) -> dict[str, Any] | None:
    try:
        if path.is_symlink() or not path.is_file() or path.stat().st_size > MAX_MANIFEST_BYTES:
            raise OSError("missing or non-regular file")
        value = json.loads(path.read_text(encoding="utf-8"), parse_constant=_reject_json_constant)
    except (OSError, UnicodeError, json.JSONDecodeError, ValueError) as error:
        diagnostic(diagnostics, path.name, 0, f"cannot read valid JSON: {error}")
        return None
    if not isinstance(value, dict):
        diagnostic(diagnostics, path.name, 0, "JSON root is not an object")
        return None
    return value


def _read_jsonl(
    path: Path,
    diagnostics: list[dict[str, Any]],
    *,
    collect_rows: bool,
) -> tuple[list[tuple[int, Any]], int, int]:
    rows: list[tuple[int, Any]] = []
    line_count = 0
    malformed_count = 0
    try:
        if path.is_symlink() or not path.is_file():
            raise OSError("missing or non-regular file")
        with path.open("rb") as stream:
            line_number = 0
            while True:
                raw = stream.readline(MAX_JSONL_RECORD_BYTES + 1)
                if not raw:
                    break
                line_number += 1
                line_count += 1
                if len(raw) > MAX_JSONL_RECORD_BYTES:
                    malformed_count += 1
                    while not raw.endswith(b"\n"):
                        raw = stream.readline(MAX_JSONL_RECORD_BYTES + 1)
                        if not raw:
                            break
                    diagnostic(diagnostics, path.name, line_number,
                               f"JSONL record exceeds {MAX_JSONL_RECORD_BYTES} bytes")
                    continue
                try:
                    value = json.loads(raw.decode("utf-8"), parse_constant=_reject_json_constant)
                except (UnicodeError, json.JSONDecodeError, ValueError) as error:
                    malformed_count += 1
                    diagnostic(diagnostics, path.name, line_number, f"malformed JSONL row: {error}")
                    continue
                if collect_rows:
                    rows.append((line_number, value))
    except (OSError, UnicodeError) as error:
        diagnostic(diagnostics, path.name, 0, f"cannot read JSONL: {error}")
    return rows, line_count, malformed_count


def read_phase1_archive(
    directory: Path,
    diagnostics: list[dict[str, Any]],
    *,
    include_rows: bool = True,
) -> tuple[
    dict[str, Any] | None,
    dict[str, list[tuple[int, Any]]],
    dict[str, int],
    dict[str, int],
    dict[str, Any],
]:
    """Read the fixed Phase 1 files and return a separate integrity result."""

    manifest = _read_json(directory / "manifest.json", diagnostics)
    rows_by_kind: dict[str, list[tuple[int, Any]]] = {}
    line_counts: dict[str, int] = {}
    malformed_counts: dict[str, int] = {}
    for kind, name in EXPECTED_FILES.items():
        rows_by_kind[kind], line_counts[name], malformed_counts[name] = _read_jsonl(
            directory / name, diagnostics, collect_rows=include_rows
        )
    expected_state = manifest.get("state") if isinstance(manifest, dict) else None
    if not isinstance(expected_state, str) or expected_state not in {"complete", "partial"}:
        expected_state = "<invalid>"
    session_id = manifest.get("session_id") if isinstance(manifest, dict) else None
    if not isinstance(session_id, str):
        session_id = "<missing>"
    verification = inspect_phase1_study_archive(
        manifest,
        session_id=session_id,
        directory=directory,
        capture_result=None,
        expected_state=expected_state,
    )
    verification_issues = [*verification.integrity_failures, *verification.completeness_issues]
    malformed_files = sorted(name for name, count in malformed_counts.items() if count)
    if malformed_files:
        verification_issues.append(
            "archive contains malformed JSONL records in " + ", ".join(malformed_files)
        )
    if manifest is None:
        status = "unsealed"
    elif verification.integrity_failures:
        status = "failed"
    elif verification.completeness_issues or malformed_files or manifest.get("state") == "partial":
        status = "partial"
    elif manifest.get("state") == "complete":
        status = "verified"
    else:
        status = "unsealed"
        verification_issues.append("manifest state is not complete or partial")
    integrity = {"status": status, "issues": verification_issues}
    for issue in integrity["issues"]:
        diagnostic(diagnostics, "manifest.json", 0, issue)
    return manifest, rows_by_kind, line_counts, malformed_counts, integrity
