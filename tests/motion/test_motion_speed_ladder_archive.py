from __future__ import annotations

import json
import os
import sys
import uuid
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.motion.studies.speed_ladder_archive import MotionSpeedLadderArchiveReader  # noqa: E402


def _session(root: Path) -> tuple[MotionSpeedLadderArchiveReader, str, Path]:
    session_id = str(uuid.uuid4())
    directory = root / f"motion-speed-ladder-20261005T000000Z-{session_id}"
    directory.mkdir(parents=True)
    artifact = directory / "summary.json"
    artifact.write_text('{"result":"legacy"}\n', encoding="utf-8")
    (directory / "manifest.json").write_text(
        json.dumps({"files": [{"path": "summary.json"}]}), encoding="utf-8"
    )
    return MotionSpeedLadderArchiveReader(root), session_id, directory


def test_reader_resolves_only_canonical_session_and_manifest_allowlisted_files(
    tmp_path: Path,
) -> None:
    reader, session_id, directory = _session(tmp_path)

    assert reader.read_manifest(session_id) == {"files": [{"path": "summary.json"}]}
    assert reader.artifact_path(session_id, "summary.json") == directory / "summary.json"
    assert reader.artifact_path(session_id, "manifest.json") == directory / "manifest.json"

    with pytest.raises(ValueError, match="canonical UUID"):
        reader.find_session_dir(session_id.upper())
    with pytest.raises(FileNotFoundError, match="not listed"):
        reader.artifact_path(session_id, "unlisted.json")
    with pytest.raises(ValueError, match="within its session"):
        reader.artifact_path(session_id, "../outside.json")


def test_reader_rejects_symlinked_session_and_artifact(tmp_path: Path) -> None:
    reader, session_id, directory = _session(tmp_path)
    alias_id = str(uuid.uuid4())
    (tmp_path / f"motion-speed-ladder-20261005T000000Z-{alias_id}").symlink_to(
        directory, target_is_directory=True
    )
    with pytest.raises(FileNotFoundError, match="not found"):
        reader.find_session_dir(alias_id)

    outside = tmp_path / "outside.json"
    outside.write_text("{}", encoding="utf-8")
    (directory / "linked.json").symlink_to(outside)
    manifest = {"files": [{"path": "linked.json"}]}
    (directory / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    with pytest.raises(FileNotFoundError, match="regular file"):
        reader.artifact_path(session_id, "linked.json")


@pytest.mark.skipif(not hasattr(os, "link"), reason="hard links are unavailable")
def test_reader_rejects_hard_linked_artifact(tmp_path: Path) -> None:
    reader, session_id, directory = _session(tmp_path)
    outside = tmp_path / "outside.json"
    outside.write_text("{}", encoding="utf-8")
    os.link(outside, directory / "linked.json")
    (directory / "manifest.json").write_text(
        json.dumps({"files": [{"path": "linked.json"}]}), encoding="utf-8"
    )

    with pytest.raises(FileNotFoundError, match="hard-linked"):
        reader.artifact_path(session_id, "linked.json")
