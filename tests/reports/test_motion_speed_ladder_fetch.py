from __future__ import annotations

import hashlib
import json
from pathlib import Path
import sys
from urllib.parse import parse_qs, urlsplit
import uuid

import pytest

sys.path.insert(0, str(Path(__file__).parents[2] / "tools"))

import reports.motion_speed_ladder_fetch as fetch  # noqa: E402


def _archive_fixture(session_id: str) -> tuple[dict, dict[str, bytes]]:
    files = {
        "plan.json": b'{"seed":7}\n',
        "groups/pan/imu.jsonl": b'{"gyro_dps":[0,0,0]}\n',
    }
    entries = [
        {
            "path": name,
            "bytes": len(data),
            "sha256": hashlib.sha256(data).hexdigest(),
        }
        for name, data in sorted(files.items())
    ]
    sums = "".join(
        f"{item['sha256']}  {item['path']}  {item['bytes']} bytes\n"
        for item in entries
    ).encode()
    manifest = {
        "schema": fetch.MANIFEST_SCHEMA,
        "session_id": session_id,
        "state": "completed",
        "files": entries,
        "sha256sums_sha256": hashlib.sha256(sums).hexdigest(),
    }
    raw_manifest = (
        json.dumps(manifest, ensure_ascii=False, sort_keys=True, indent=2) + "\n"
    ).encode()
    files.update({
        "manifest.json": raw_manifest,
        "manifest.sha256": f"{hashlib.sha256(raw_manifest).hexdigest()}  manifest.json\n".encode(),
        "SHA256SUMS": sums,
    })
    return manifest, files


def _patch_remote(monkeypatch: pytest.MonkeyPatch, manifest: dict, files: dict[str, bytes]) -> None:
    monkeypatch.setattr(fetch, "_read_json_url", lambda _url, _timeout: manifest)

    def download(url: str, destination: Path, _timeout: float) -> tuple[int, str]:
        relative = parse_qs(urlsplit(url).query)["path"][0]
        payload = files[relative]
        destination.write_bytes(payload)
        return len(payload), hashlib.sha256(payload).hexdigest()

    monkeypatch.setattr(fetch, "_download_file", download)


def test_fetch_writes_verified_archive_without_replacing_existing_data(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    session_id = str(uuid.uuid4())
    manifest, files = _archive_fixture(session_id)
    _patch_remote(monkeypatch, manifest, files)

    archive = fetch.fetch_session("http://lyra:8765", session_id, tmp_path / "research")

    assert archive == (tmp_path / "research" / session_id).resolve()
    assert (archive / "groups/pan/imu.jsonl").read_bytes() == files["groups/pan/imu.jsonl"]
    assert json.loads((archive / "fetch-receipt.json").read_text())["verified_file_count"] == 2
    with pytest.raises(FileExistsError, match="refusing to overwrite"):
        fetch.fetch_session("http://lyra:8765", session_id, tmp_path / "research")


def test_fetch_preserves_partial_download_but_does_not_publish_unverified_session(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    session_id = str(uuid.uuid4())
    manifest, files = _archive_fixture(session_id)
    files["plan.json"] = b'{"seed":8}\n'
    _patch_remote(monkeypatch, manifest, files)
    output_root = tmp_path / "research"

    with pytest.raises(fetch.ArchiveFetchError, match="SHA-256 mismatch"):
        fetch.fetch_session("http://lyra:8765", session_id, output_root)

    assert not (output_root / session_id).exists()
    partial = list(output_root.glob(f".{session_id}.partial-*"))
    assert len(partial) == 1
    assert (partial[0] / "plan.json").read_bytes() == b'{"seed":8}\n'


@pytest.mark.parametrize("bad_path", (".", "../outside", "/absolute", "a\\b", "groups//file.jsonl"))
def test_fetch_rejects_unsafe_manifest_paths(bad_path: str) -> None:
    session_id = str(uuid.uuid4())
    manifest, _files = _archive_fixture(session_id)
    manifest["files"][0]["path"] = bad_path

    with pytest.raises(fetch.ArchiveFetchError, match="artifact path"):
        fetch._validate_manifest(manifest, session_id)


@pytest.mark.parametrize(
    "reserved_path",
    ("fetch-receipt.json", "fetch-receipt.json/child.bin", "FETCH-RECEIPT.JSON/child.bin"),
)
def test_fetch_receipt_path_is_reserved_and_cannot_replace_an_archive_artifact(
    reserved_path: str,
) -> None:
    session_id = str(uuid.uuid4())
    manifest, _files = _archive_fixture(session_id)
    manifest["files"][0]["path"] = reserved_path

    with pytest.raises(fetch.ArchiveFetchError, match="reserved path"):
        fetch._validate_manifest(manifest, session_id)


@pytest.mark.parametrize(
    ("replace_index", "collision_path"),
    (
        (0, "Plan.json/child.bin"),
        (1, "groups/pan"),
    ),
)
def test_fetch_rejects_manifest_file_and_directory_prefix_collisions(
    replace_index: int,
    collision_path: str,
) -> None:
    session_id = str(uuid.uuid4())
    manifest, _files = _archive_fixture(session_id)
    manifest["files"][replace_index]["path"] = collision_path

    with pytest.raises(fetch.ArchiveFetchError, match="overlap|duplicate path"):
        fetch._validate_manifest(manifest, session_id)
