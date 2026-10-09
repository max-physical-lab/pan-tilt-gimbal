"""Fixtures shared by the release tests."""

from __future__ import annotations

import hashlib
from pathlib import Path

import pytest
from gimbal_release_support import make_migration_git
from release_namespace import set_release
from tools.release import release_components, release_manifest


@pytest.fixture
def migration_release(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    root = tmp_path / release_components.REPOSITORY_NAME
    root.mkdir()
    git, deployer_bytes = make_migration_git()
    set_release(monkeypatch, "APPROVED_MIGRATION_DEPLOYER_SHA256",
        hashlib.sha256(deployer_bytes).hexdigest(),
    )
    manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-09-28T00:00:00Z")
    return root, git, manifest
