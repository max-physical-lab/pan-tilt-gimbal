from __future__ import annotations

import hashlib
import io
import os
from pathlib import Path, PurePosixPath
import sys
import tarfile
import time

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))

from tools import gimbal_tailnet_panel_deploy as deploy


def _hashes() -> dict[str, str]:
    return {path: hashlib.sha256(f"artifact:{path}".encode()).hexdigest() for path in deploy.ARTIFACT_PATHS}


def test_release_identity_is_commit_and_ordered_artifact_bound() -> None:
    hashes = _hashes()
    release_id = deploy.release_identity("a" * 40, hashes)

    assert release_id == deploy.release_identity("a" * 40, dict(reversed(list(hashes.items()))))
    assert release_id != deploy.release_identity("b" * 40, hashes)
    with pytest.raises(deploy.DeployError, match="exact reviewed file set"):
        deploy.release_identity("a" * 40, {key: value for key, value in hashes.items() if key != deploy.UNIT_RELATIVE_PATH})


def test_deployer_only_accepts_exact_release_artifact_set() -> None:
    hashes = _hashes()
    pairs = [f"{path}={hashes[path]}" for path in deploy.ARTIFACT_PATHS]

    assert deploy._parse_artifacts(pairs) == hashes
    with pytest.raises(deploy.DeployError, match="exact reviewed file set"):
        deploy._parse_artifacts(pairs[:-1])
    with pytest.raises(deploy.DeployError, match="unapproved panel artifact"):
        deploy._parse_artifacts([*pairs[:-1], f"../unsafe={hashes[deploy.UNIT_RELATIVE_PATH]}"])


def test_tailscale_serve_ownership_is_exact_and_never_accepts_funnel() -> None:
    managed = {
        "Web": {
            f"{deploy.TAILNET_DOMAIN}:443": {
                "Handlers": {"/": {"Proxy": "http://127.0.0.1:8787"}}
            }
        }
    }

    assert deploy._serve_kind({}) == "empty"
    assert deploy._serve_kind(managed) == "managed"
    https_status_shape = {
        **managed,
        "TCP": {"443": {"HTTPS": True}},
        "AllowFunnel": {f"{deploy.TAILNET_DOMAIN}:443": False},
    }
    assert deploy._serve_kind(https_status_shape) == "managed"
    assert deploy._serve_kind({**managed, "TCP": {"443": {"Proxy": "tcp://localhost:22"}}}) == "conflict"
    assert deploy._serve_kind({**managed, "AllowFunnel": {f"{deploy.TAILNET_DOMAIN}:443": True}}) == "conflict"
    second_route = {"Web": {**managed["Web"], "other.example:443": managed["Web"][f"{deploy.TAILNET_DOMAIN}:443"]}}
    assert deploy._serve_kind(second_route) == "conflict"
    wrong_backend = {
        "Web": {
            f"{deploy.TAILNET_DOMAIN}:443": {
                "Handlers": {"/": {"Proxy": "http://127.0.0.1:9999"}}
            }
        }
    }
    assert deploy._serve_kind(wrong_backend) == "conflict"


def test_archive_extraction_checks_all_hashes_before_accepting_artifacts(tmp_path: Path) -> None:
    hashes = _hashes()
    release_id = "a" * 64
    archive_path = Path("/tmp") / f"pan-tilt-gimbal-panel-{release_id}-{os.getpid()}{time.time_ns()}.tar"
    try:
        with tarfile.open(archive_path, "w") as archive:
            directories = {
                parent.as_posix()
                for path in deploy.ARTIFACT_PATHS
                for parent in PurePosixPath(path).parents
                if parent.as_posix() != "."
            }
            for directory in sorted(directories, key=lambda item: (item.count("/"), item)):
                info = tarfile.TarInfo(directory + "/")
                info.type = tarfile.DIRTYPE
                archive.addfile(info)
            for path in deploy.ARTIFACT_PATHS:
                content = f"artifact:{path}".encode()
                info = tarfile.TarInfo(PurePosixPath(path).as_posix())
                info.size = len(content)
                archive.addfile(info, io.BytesIO(content))

        destination = tmp_path / "payload"
        deploy._extract_archive(str(archive_path), destination, hashes)

        assert {path for path in deploy.ARTIFACT_PATHS if (destination / path).is_file()} == set(deploy.ARTIFACT_PATHS)
        with pytest.raises(deploy.DeployError, match="transferred artifact hash mismatch"):
            deploy._extract_archive(
                str(archive_path), tmp_path / "second", hashes | {deploy.RUNTIME_PATHS[0]: "f" * 64}
            )
        with tarfile.open(archive_path, "a") as archive:
            extra_directory = tarfile.TarInfo("unapproved/")
            extra_directory.type = tarfile.DIRTYPE
            archive.addfile(extra_directory)
        with pytest.raises(deploy.DeployError, match="unapproved directory"):
            deploy._extract_archive(str(archive_path), tmp_path / "third", hashes)
    finally:
        archive_path.unlink(missing_ok=True)
