from __future__ import annotations

import hashlib
from pathlib import Path

from gimbalctl.phase1_study_archive import Phase1StudyArchive
from gimbalctl.phase1_study_archive_verification import verify_phase1_study_archive
from gimbalctl.phase1_study_archive_reader import MAX_JSONL_RECORD_BYTES, _read_jsonl


def test_verifier_rejects_unknown_schema_and_extra_artifact(tmp_path: Path) -> None:
    archive = Phase1StudyArchive.create(tmp_path, session_id="verify-contract")
    archive.append_event("started", monotonic_ns=archive._anchor.monotonic_ns, data={})
    manifest = archive.finalize()

    valid_failures = verify_phase1_study_archive(
        manifest,
        session_id="verify-contract",
        directory=archive.directory,
        capture_result=None,
        expected_state="complete",
    )
    assert valid_failures == ()

    unknown_schema = {**manifest, "schema": "pan-tilt-gimbal.unknown.v2"}
    schema_failures = verify_phase1_study_archive(
        unknown_schema,
        session_id="verify-contract",
        directory=archive.directory,
        capture_result=None,
        expected_state="complete",
    )
    assert "archive manifest schema is unsupported" in schema_failures

    extra_path = archive.directory / "unexpected.jsonl"
    extra_bytes = b"{}\n"
    extra_path.write_bytes(extra_bytes)
    extra_manifest = {**manifest, "artifacts": dict(manifest["artifacts"])}
    extra_manifest["artifacts"]["unexpected.jsonl"] = {
        "sha256": hashlib.sha256(extra_bytes).hexdigest(),
        "size_bytes": len(extra_bytes),
    }
    checksum_lines = [
        f"{metadata['sha256']}  {name}"
        for name, metadata in sorted(extra_manifest["artifacts"].items())
    ]
    (archive.directory / "SHA256SUMS").write_text("\n".join(checksum_lines) + "\n", encoding="ascii")
    artifact_failures = verify_phase1_study_archive(
        extra_manifest,
        session_id="verify-contract",
        directory=archive.directory,
        capture_result=None,
        expected_state="complete",
    )
    assert "archive manifest artifact set does not match the Phase 1 archive schema" in artifact_failures
    assert "archive SHA256SUMS does not match manifest artifact hashes" not in artifact_failures


def test_verifier_rejects_symlinked_archive_artifacts(tmp_path: Path) -> None:
    archive = Phase1StudyArchive.create(tmp_path, session_id="verify-symlink")
    manifest = archive.finalize()
    sample_path = archive.directory / "samples.jsonl"
    external_path = tmp_path / "samples-outside.jsonl"
    external_path.write_bytes(sample_path.read_bytes())
    sample_path.unlink()
    sample_path.symlink_to(external_path)

    failures = verify_phase1_study_archive(
        manifest,
        session_id="verify-symlink",
        directory=archive.directory,
        capture_result=None,
        expected_state="complete",
    )

    assert "archive artifact samples.jsonl is not readable after finalization" in failures


def test_jsonl_reader_bounds_oversized_row_then_continues(tmp_path: Path) -> None:
    path = tmp_path / "oversized.jsonl"
    path.write_bytes(b"{" + b"x" * (MAX_JSONL_RECORD_BYTES * 3) + b"}\n{\"ok\":true}\n")
    diagnostics = []

    rows, line_count, malformed = _read_jsonl(path, diagnostics, collect_rows=True)

    assert rows == [(2, {"ok": True})]
    assert line_count == 2
    assert malformed == 1
    assert diagnostics[0]["line"] == 1
    assert "exceeds" in diagnostics[0]["reason"]
