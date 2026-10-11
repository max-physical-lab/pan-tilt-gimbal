"""A release must stay plannable from every baseline that is still installed on Lyra.

A path restructuring that forgets to register the old locations only breaks the components
that were not released since, so it stays invisible until someone tries to release one of
them. This pins the oldest installed baseline and fails the moment any path changed after it
cannot be classified.
"""

from __future__ import annotations

from pathlib import Path
import subprocess

import pytest

from tools.release.release_helpers import ReleaseError
from tools.release.release_paths import component_for_path

ROOT = Path(__file__).parents[2]
# Oldest commit any component on Lyra still runs (the TFT display; see `release-gimbal.sh
# status --compare HEAD`). Raise it only after that component has been released again.
OLDEST_DEPLOYED_BASELINE = "cfa67784ac5877d1fa44b8d4d90952f4d09968d3"


def _git(*args: str) -> bytes:
    return subprocess.run(["git", *args], cwd=ROOT, check=True, capture_output=True).stdout


def _changed_since(baseline: str) -> set[str]:
    """Paths a plan from `baseline` would list, as the planner computes them."""
    raw = _git("diff", "--name-status", "--no-renames", "-z", baseline, "HEAD").split(b"\0")
    items = [item.decode() for item in raw if item]
    return set(items[1::2])


@pytest.fixture(scope="module")
def baseline() -> str:
    try:
        _git("cat-file", "-e", f"{OLDEST_DEPLOYED_BASELINE}^{{commit}}")
        _git("merge-base", "--is-ancestor", OLDEST_DEPLOYED_BASELINE, "HEAD")
    except subprocess.CalledProcessError:
        pytest.skip("deployed baseline is not in this clone's history")
    return OLDEST_DEPLOYED_BASELINE


def test_every_path_changed_since_the_oldest_deployed_baseline_is_classified(baseline: str) -> None:
    unmapped = []
    for path in sorted(_changed_since(baseline)):
        try:
            component_for_path(path)
        except ReleaseError:
            unmapped.append(path)

    assert unmapped == [], (
        "register these in tools/release/retired_paths.py or release_paths.py so releases "
        f"from the installed baselines keep planning: {unmapped}"
    )


def test_installed_tft_unit_is_found_at_the_baseline_even_though_the_unit_has_moved(baseline: str) -> None:
    from tools.release.release_manifest import _file_at_base
    from tools.release.status import StatusGitRepository

    git = StatusGitRepository(ROOT)
    unit = "deploy/units/pan-tilt-gimbal-tft-display.service"

    assert git.file_at(baseline, unit) is None, "the baseline predates the deploy/ restructuring"
    found = _file_at_base(git, baseline, unit, "tft-status-deployer")
    assert found is not None
    assert found[1] == git.file_at(baseline, "deploy/pan-tilt-gimbal-tft-display.service")[1]
