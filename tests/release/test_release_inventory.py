"""Every tracked path maps to a release component; artifact closures stay complete."""

from __future__ import annotations

import os
import stat
import subprocess
from pathlib import Path, PurePosixPath
from unittest.mock import patch

import pytest
from gimbal_release_support import (
    COMMIT,
    _load_control_runtime_remote_helpers,
    make_imu_observer_git,
    make_tailnet_panel_git,
)
from tools.release import (
    release_components,
    release_git,
    release_helpers,
    release_manifest,
    release_paths,
    retired_paths,
)


def test_read_only_plan_does_not_use_subprocess(migration_release):
    root, git, _manifest = migration_release
    with patch.object(release_git.subprocess, "run", side_effect=AssertionError("unexpected subprocess")):
        plan = release_manifest.build_manifest(root, "base", git=git)
    assert plan["commit"] == COMMIT


def test_every_tracked_path_is_assigned_to_a_release_component() -> None:
    """A new file without a component would make every later release plan fail closed."""
    root = Path(__file__).parents[2]
    tracked = subprocess.run(
        ["git", "ls-files", "-z"], cwd=root, check=True, stdout=subprocess.PIPE
    ).stdout.decode("utf-8").split("\0")
    unmapped = []
    for path in filter(None, tracked):
        try:
            release_paths.component_for_path(path)
        except release_helpers.ReleaseError:
            unmapped.append(path)
    assert not unmapped, f"tracked paths without a release component: {unmapped}"


@pytest.mark.parametrize(
    "artifacts_name",
    [
        "FAN_CONTROL_ARTIFACTS",
        "CONTROL_RUNTIME_ARTIFACTS",
        "IMU_OBSERVER_ARTIFACTS",
        "TAILNET_PANEL_RUNTIME_ARTIFACTS",
        "TFT_STATUS_ARTIFACTS",
    ],
)
def test_artifact_lists_ship_the_package_initialisers_of_every_python_module(artifacts_name: str) -> None:
    """Deployed trees must contain each package's __init__.py, not rely on namespace packages."""
    root = Path(__file__).parents[2]
    artifacts = set(getattr(release_paths, artifacts_name))
    missing = set()
    for artifact in artifacts:
        path = PurePosixPath(artifact)
        if path.suffix != ".py" or path.parts[0] not in {"src", "tools"}:
            continue
        if path.parts[:2] == ("tools", "release"):
            continue  # deployers run as standalone scripts on the Pi, never imported as a package
        package_root = 2 if path.parts[0] == "src" else 1
        for depth in range(package_root + 1, len(path.parts)):
            initialiser = PurePosixPath(*path.parts[:depth], "__init__.py").as_posix()
            if (root / initialiser).is_file() and initialiser not in artifacts:
                missing.add(initialiser)
    assert not missing, f"{artifacts_name} lacks package initialisers: {sorted(missing)}"


@pytest.mark.parametrize(
    ("factory", "component_id", "live_path"),
    [
        (make_imu_observer_git, "imu-observer", "deploy/installers/deploy-gimbal-imu-observer.sh"),
        (make_tailnet_panel_git, "tailnet-panel", None),
    ],
)
def test_staged_release_adapters_tolerate_retired_path_deletions_only(
    tmp_path: Path, factory, component_id: str, live_path: str | None
) -> None:
    """Fresh-directory adapters never inherit old files, so a historical move must not block them."""
    retired = sorted(path for path, owner in retired_paths.RETIRED_PATH_COMPONENTS.items() if owner == component_id)
    assert retired, f"no retired paths recorded for {component_id}"

    def plan(deleted: list[str]) -> dict:
        root = tmp_path / f"{component_id}-{len(deleted)}-{deleted[0][-10:]}" / release_components.REPOSITORY_NAME
        root.mkdir(parents=True)
        git, _deployer = factory()
        for path in deleted:
            git.files.pop(path, None)
        git.changes[:] = [change for change in git.changes if change[1] not in deleted]
        git.changes.extend(("D", path) for path in deleted)
        manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-10-05T00:00:00Z")
        return next(item for item in manifest["components"] if item["id"] == component_id)

    assert plan(retired)["apply_supported"] is True
    if live_path is not None:  # a component-owned path that is not a recorded move still blocks apply
        refused = plan([live_path])
        assert refused["apply_supported"] is False
        assert any("deleting runtime artifacts" in reason for reason in refused["refusal_reasons"])


def test_byte_identical_move_of_a_component_file_does_not_leave_the_runtime_closure(tmp_path: Path) -> None:
    moved = "deploy/units/pan-tilt-gimbal-imu-observer.service"  # owned by imu-observer, not a deployed artifact
    old_path = "deploy/pan-tilt-gimbal-imu-observer.service"
    assert retired_paths.RETIRED_PATH_COMPONENTS[old_path] == "imu-observer"
    assert moved not in release_paths.IMU_OBSERVER_ARTIFACTS

    def plan(new_bytes: bytes) -> dict:
        root = tmp_path / f"move-{len(new_bytes)}" / release_components.REPOSITORY_NAME
        root.mkdir(parents=True)
        git, _deployer = make_imu_observer_git()
        git.base_files = dict(git.files)
        git.base_files[old_path] = ("100644", b"[Service]\nExecStart=/observer\n")
        git.files[moved] = ("100644", new_bytes)
        git.changes.extend([("D", old_path), ("A", moved)])
        manifest = release_manifest.build_manifest(root, "base", git=git, created_at_utc="2026-10-05T00:00:00Z")
        return next(item for item in manifest["components"] if item["id"] == "imu-observer")

    assert plan(b"[Service]\nExecStart=/observer\n")["apply_supported"] is True
    edited = plan(b"[Service]\nExecStart=/observer --changed\n")
    assert edited["apply_supported"] is False
    assert any("outside its reviewed runtime closure" in reason for reason in edited["refusal_reasons"])


def test_control_runtime_staging_creates_new_package_directories_but_never_follows_links(tmp_path: Path) -> None:
    namespace = _load_control_runtime_remote_helpers("write_staged_artifact")
    namespace.update(
        {"os": os, "stat": stat, "tempfile": __import__("tempfile"), "Path": Path, "PurePosixPath": PurePosixPath}
    )
    write = namespace["write_staged_artifact"]
    root = tmp_path / "release"
    (root / "src" / "gimbalctl").mkdir(parents=True)

    write(root, "src/gimbalctl/can/bus.py", b"new package directory")

    assert (root / "src" / "gimbalctl" / "can" / "bus.py").read_bytes() == b"new package directory"
    assert stat.S_IMODE((root / "src" / "gimbalctl" / "can").stat().st_mode) == 0o755
    outside = tmp_path / "outside"
    outside.mkdir()
    (root / "src" / "gimbalctl" / "motion").symlink_to(outside)
    with pytest.raises(RuntimeError, match="not a real directory"):
        write(root, "src/gimbalctl/motion/runtime.py", b"escapes")
    assert not (outside / "runtime.py").exists()


def test_control_api_starts_from_a_tree_holding_only_its_release_artifacts(tmp_path: Path) -> None:
    """The deployed tree is exactly the artifact list, so anything missing from it fails on Lyra."""
    import shutil
    import sys

    root = Path(__file__).parents[2]
    for artifact in release_paths.CONTROL_RUNTIME_ARTIFACTS:
        destination = tmp_path / artifact
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(root / artifact, destination)

    result = subprocess.run(
        [sys.executable, "-E", "-s", "tools/gimbal_control_api.py", "--help"],
        cwd=tmp_path, capture_output=True, text=True, check=False,
    )

    assert result.returncode == 0, result.stderr[-1500:]
    assert result.stdout.startswith("usage: gimbal_control_api.py")
