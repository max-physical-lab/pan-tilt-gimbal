from __future__ import annotations

import hashlib
import json
from datetime import datetime, timezone

from gimbalctl.phase1_study_archive import ClockAnchor, Phase1StudyArchive
from gimbalctl.phase1_study_archive_reader import read_phase1_archive


def _anchor() -> ClockAnchor:
    return ClockAnchor(datetime(2026, 10, 5, tzinfo=timezone.utc), 10_000_000_000)


def test_malformed_row_downgrades_self_consistent_archive_to_partial(tmp_path) -> None:
    archive = Phase1StudyArchive.create(
        tmp_path, session_id="malformed-self-consistent", anchor=_anchor()
    )
    archive.append_sample("valid", monotonic_ns=10_000_000_001, data={"x": 1})
    archive.finalize()

    sample_path = archive.directory / "samples.jsonl"
    sample_path.write_bytes(b"{malformed}\n")
    manifest_path = archive.directory / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    sample_digest = hashlib.sha256(sample_path.read_bytes()).hexdigest()
    manifest["artifacts"]["samples.jsonl"] = {
        "sha256": sample_digest,
        "size_bytes": sample_path.stat().st_size,
    }
    manifest_path.write_text(json.dumps(manifest, sort_keys=True) + "\n", encoding="utf-8")
    checksums = "".join(
        f"{item['sha256']}  {name}\n"
        for name, item in sorted(manifest["artifacts"].items())
    )
    (archive.directory / "SHA256SUMS").write_text(checksums, encoding="ascii")

    diagnostics = []
    recovered, _rows, _counts, malformed, integrity = read_phase1_archive(
        archive.directory, diagnostics, include_rows=False
    )

    assert recovered["state"] == "complete"
    assert malformed["samples.jsonl"] == 1
    assert integrity["status"] == "partial"
    assert any("malformed JSONL records" in issue for issue in integrity["issues"])
    assert any("malformed JSONL row" in row["reason"] for row in diagnostics)
