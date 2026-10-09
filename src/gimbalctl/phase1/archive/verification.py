"""Single source of truth for Phase 1 archive integrity and completeness checks."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
from pathlib import Path
import re
from typing import Any, Mapping

from gimbalctl.phase1.archive.store import MANIFEST_SCHEMA
from gimbalctl.phase1.encoder.capture import EncoderCaptureResult


_EXPECTED_ARTIFACTS = frozenset({"events.jsonl", "samples.jsonl"})


@dataclass(frozen=True, slots=True)
class Phase1StudyArchiveVerification:
    """Separate byte/structure failures from known capture incompleteness."""

    integrity_failures: tuple[str, ...]
    completeness_issues: tuple[str, ...]

    @property
    def failures(self) -> tuple[str, ...]:
        return (*self.integrity_failures, *self.completeness_issues)


def inspect_phase1_study_archive(
    manifest: Mapping[str, Any] | None,
    *,
    session_id: str,
    directory: Path,
    capture_result: EncoderCaptureResult | None,
    expected_state: str,
) -> Phase1StudyArchiveVerification:
    """Verify the Phase 1 manifest and files for both sealer and offline tools."""

    failures: list[str] = []
    completeness: list[str] = []
    if manifest is None:
        return Phase1StudyArchiveVerification(
            ("archive finalization did not produce a readable manifest",), ()
        )
    if manifest.get("schema") != MANIFEST_SCHEMA:
        failures.append("archive manifest schema is unsupported")
    if manifest.get("session_id") != session_id:
        failures.append("archive manifest session_id does not match the study session")
    if manifest.get("state") != expected_state:
        failures.append(
            f"archive manifest state {manifest.get('state')!r} does not match {expected_state!r}"
        )
    data_loss_detected = manifest.get("data_loss_detected")
    if "data_loss_detected" not in manifest:
        if expected_state == "complete":
            completeness.append("archive manifest omits data_loss_detected")
    elif type(data_loss_detected) is not bool:
        failures.append("archive manifest data_loss_detected field is malformed")
    elif data_loss_detected:
        completeness.append("archive manifest reports data loss")

    records = manifest.get("records")
    if not isinstance(records, Mapping):
        failures.append("archive manifest has no record counts")
        return Phase1StudyArchiveVerification(tuple(failures), tuple(completeness))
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
        return Phase1StudyArchiveVerification(tuple(failures), tuple(completeness))
    if accepted != written:
        completeness.append("archive manifest accepted and written record counts differ")
    if written != written_by_kind["event"] + written_by_kind["sample"]:
        failures.append("archive manifest per-kind counts do not sum to written records")
    if capture_result is not None and written_by_kind["sample"] != capture_result.samples_accepted_by_archive:
        completeness.append("durable Encoder sample count differs from capture queue acceptance")

    artifacts = manifest.get("artifacts")
    if not isinstance(artifacts, Mapping):
        failures.append("archive manifest has no artifact metadata")
        return Phase1StudyArchiveVerification(tuple(failures), tuple(completeness))
    if set(artifacts) != _EXPECTED_ARTIFACTS:
        failures.append("archive manifest artifact set does not match the Phase 1 archive schema")
    expected_checksums: list[str] = []
    for name, metadata in sorted(artifacts.items(), key=lambda item: str(item[0])):
        if not isinstance(name, str) or not isinstance(metadata, Mapping):
            failures.append("archive manifest artifact metadata is malformed")
            continue
        digest = metadata.get("sha256")
        if not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest):
            failures.append(f"archive manifest checksum is malformed for {name}")
            continue
        expected_checksums.append(f"{digest}  {name}")

    root = Path(directory)
    if root.is_symlink() or not root.is_dir():
        failures.append("archive directory is missing or is a symbolic link")
        return Phase1StudyArchiveVerification(tuple(failures), tuple(completeness))
    for kind, name in (("event", "events.jsonl"), ("sample", "samples.jsonl")):
        metadata = artifacts.get(name)
        if not isinstance(metadata, Mapping):
            failures.append(f"archive manifest omits {name}")
            continue
        try:
            path = root / name
            if path.is_symlink() or not path.is_file():
                raise OSError("missing or non-regular file")
            digest_builder = hashlib.sha256()
            size_bytes_actual = 0
            newline_count = 0
            last_byte = b""
            with path.open("rb") as source:
                while chunk := source.read(1024 * 1024):
                    digest_builder.update(chunk)
                    size_bytes_actual += len(chunk)
                    newline_count += chunk.count(b"\n")
                    last_byte = chunk[-1:]
        except OSError:
            failures.append(f"archive artifact {name} is not readable after finalization")
            continue
        digest = digest_builder.hexdigest()
        size_bytes = metadata.get("size_bytes")
        if metadata.get("sha256") != digest or not _nonnegative_integer(size_bytes) or size_bytes != size_bytes_actual:
            failures.append(f"archive artifact {name} does not match its manifest hash and size")
        if size_bytes_actual and last_byte != b"\n":
            failures.append(f"archive artifact {name} ends with an incomplete JSONL record")
        if newline_count != written_by_kind[kind]:
            failures.append(f"archive artifact {name} line count differs from manifest")

    try:
        sums_path = root / "SHA256SUMS"
        if sums_path.is_symlink() or not sums_path.is_file():
            raise OSError("missing or non-regular file")
        checksum_lines = sums_path.read_text(encoding="ascii").splitlines()
    except (OSError, UnicodeError):
        failures.append("archive SHA256SUMS is not readable after finalization")
    else:
        if checksum_lines != expected_checksums:
            failures.append("archive SHA256SUMS does not match manifest artifact hashes")
    return Phase1StudyArchiveVerification(tuple(failures), tuple(completeness))


def verify_phase1_study_archive(
    manifest: Mapping[str, Any] | None,
    *,
    session_id: str,
    directory: Path,
    capture_result: EncoderCaptureResult | None,
    expected_state: str,
) -> tuple[str, ...]:
    """Compatibility wrapper used by the archive sealer."""

    return inspect_phase1_study_archive(
        manifest,
        session_id=session_id,
        directory=directory,
        capture_result=capture_result,
        expected_state=expected_state,
    ).failures


def _nonnegative_integer(value: object) -> bool:
    return type(value) is int and value >= 0
