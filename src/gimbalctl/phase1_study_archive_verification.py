"""Verify that Phase 1 archive metadata matches durable files and capture counts."""

from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Any, Mapping

from .phase1_study_archive import MANIFEST_SCHEMA
from .phase1_study_encoder_capture import EncoderCaptureResult


_EXPECTED_ARTIFACTS = frozenset({"events.jsonl", "samples.jsonl"})


def verify_phase1_study_archive(
    manifest: Mapping[str, Any] | None,
    *,
    session_id: str,
    directory: Path,
    capture_result: EncoderCaptureResult | None,
    expected_state: str,
) -> tuple[str, ...]:
    """Return all structural, count, checksum, and persisted-file mismatches."""

    failures: list[str] = []
    if manifest is None:
        return ("archive finalization did not produce a readable manifest",)
    if manifest.get("schema") != MANIFEST_SCHEMA:
        failures.append("archive manifest schema is unsupported")
    if manifest.get("session_id") != session_id:
        failures.append("archive manifest session_id does not match the study session")
    if manifest.get("state") != expected_state:
        failures.append(
            f"archive manifest state {manifest.get('state')!r} does not match {expected_state!r}"
        )
    if expected_state == "complete" and manifest.get("data_loss_detected") is not False:
        failures.append("archive manifest reports data loss or omits data_loss_detected")

    records = manifest.get("records")
    if not isinstance(records, Mapping):
        return (*failures, "archive manifest has no record counts")
    accepted = records.get("accepted")
    written = records.get("written")
    written_by_kind = records.get("written_by_kind")
    if (
        not _nonnegative_integer(accepted)
        or not _nonnegative_integer(written)
        or not isinstance(written_by_kind, Mapping)
        or any(not _nonnegative_integer(written_by_kind.get(kind)) for kind in ("event", "sample"))
    ):
        failures.append("archive manifest record counts are malformed")
        return tuple(failures)
    if accepted != written:
        failures.append("archive manifest accepted and written record counts differ")
    if written != written_by_kind["event"] + written_by_kind["sample"]:
        failures.append("archive manifest per-kind counts do not sum to written records")
    if capture_result is not None and written_by_kind["sample"] != capture_result.samples_accepted_by_archive:
        failures.append("durable Encoder sample count differs from capture queue acceptance")

    artifacts = manifest.get("artifacts")
    if not isinstance(artifacts, Mapping):
        return (*failures, "archive manifest has no artifact metadata")
    if set(artifacts) != _EXPECTED_ARTIFACTS:
        failures.append("archive manifest artifact set does not match the Phase 1 archive schema")
    expected_checksums: list[str] = []
    for name, metadata in sorted(artifacts.items()):
        if not isinstance(name, str) or not isinstance(metadata, Mapping):
            failures.append("archive manifest artifact metadata is malformed")
            continue
        digest = metadata.get("sha256")
        if not isinstance(digest, str):
            failures.append(f"archive manifest checksum is malformed for {name}")
            continue
        expected_checksums.append(f"{digest}  {name}")

    for kind, name in (("event", "events.jsonl"), ("sample", "samples.jsonl")):
        metadata = artifacts.get(name)
        if not isinstance(metadata, Mapping):
            failures.append(f"archive manifest omits {name}")
            continue
        try:
            raw = (directory / name).read_bytes()
        except OSError:
            failures.append(f"archive artifact {name} is not readable after finalization")
            continue
        digest = hashlib.sha256(raw).hexdigest()
        if metadata.get("sha256") != digest or metadata.get("size_bytes") != len(raw):
            failures.append(f"archive artifact {name} does not match its manifest hash and size")
        if raw and not raw.endswith(b"\n"):
            failures.append(f"archive artifact {name} ends with an incomplete JSONL record")
        if len(raw.splitlines()) != written_by_kind[kind]:
            failures.append(f"archive artifact {name} line count differs from manifest")

    try:
        checksum_lines = (directory / "SHA256SUMS").read_text(encoding="ascii").splitlines()
    except (OSError, UnicodeError):
        failures.append("archive SHA256SUMS is not readable after finalization")
    else:
        if checksum_lines != expected_checksums:
            failures.append("archive SHA256SUMS does not match manifest artifact hashes")
    return tuple(failures)


def _nonnegative_integer(value: object) -> bool:
    return type(value) is int and value >= 0
