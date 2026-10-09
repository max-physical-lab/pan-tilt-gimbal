from __future__ import annotations

import json
import os
import sys
import uuid
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.motion.studies.duration_archive import MotionDurationStudyArchiveReader  # noqa: E402

MANIFEST = {
    "schema": "pan-tilt-gimbal.motion-duration-study.manifest.v1",
    "artifacts": {"summary.json": {"sha256": "x"}},
}


def _session(root: Path) -> tuple[MotionDurationStudyArchiveReader, str, Path]:
    session_id = str(uuid.uuid4())
    directory = root / f"motion-duration-20261005T000000Z-{session_id}"
    directory.mkdir(parents=True)
    (directory / "summary.json").write_text('{"result":"legacy"}\n', encoding="utf-8")
    (directory / "manifest.json").write_text(json.dumps(MANIFEST), encoding="utf-8")
    return MotionDurationStudyArchiveReader(root), session_id, directory


def test_reader_serves_manifest_and_only_manifest_listed_artifacts(tmp_path: Path) -> None:
    reader, session_id, directory = _session(tmp_path)

    assert reader.read_manifest(session_id) == MANIFEST
    assert reader.artifact_path(session_id, "summary.json") == (directory / "summary.json").resolve()
    (directory / "unlisted.json").write_text("{}", encoding="utf-8")
    for bad in ("unlisted.json", "../outside.json", "", "missing.json"):
        with pytest.raises(FileNotFoundError):
            reader.artifact_path(session_id, bad)


@pytest.mark.parametrize("session_id", [None, "not-a-uuid", str(uuid.uuid4())])
def test_reader_rejects_missing_or_malformed_session_ids(tmp_path: Path, session_id: object) -> None:
    reader, _real_id, _directory = _session(tmp_path)
    with pytest.raises(FileNotFoundError):
        reader.read_manifest(session_id)  # type: ignore[arg-type]


def test_reader_rejects_symlinked_session_and_artifact(tmp_path: Path) -> None:
    reader, session_id, directory = _session(tmp_path)
    alias_id = str(uuid.uuid4())
    (tmp_path / f"motion-duration-20261005T000000Z-{alias_id}").symlink_to(
        directory, target_is_directory=True
    )
    with pytest.raises(FileNotFoundError):
        reader.read_manifest(alias_id)

    outside = tmp_path / "outside.json"
    outside.write_text("{}", encoding="utf-8")
    (directory / "linked.json").symlink_to(outside)
    (directory / "manifest.json").write_text(
        json.dumps({"artifacts": {"linked.json": {}}}), encoding="utf-8"
    )
    with pytest.raises(FileNotFoundError):
        reader.artifact_path(session_id, "linked.json")


@pytest.mark.skipif(not hasattr(os, "link"), reason="hard links are unavailable")
def test_reader_rejects_hard_linked_artifact(tmp_path: Path) -> None:
    reader, session_id, directory = _session(tmp_path)
    outside = tmp_path / "outside.json"
    outside.write_text("{}", encoding="utf-8")
    os.link(outside, directory / "linked.json")
    (directory / "manifest.json").write_text(
        json.dumps({"artifacts": {"linked.json": {}}}), encoding="utf-8"
    )
    with pytest.raises(FileNotFoundError):
        reader.artifact_path(session_id, "linked.json")
