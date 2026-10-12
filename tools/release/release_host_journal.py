"""Host-journal component: its reviewed artifact, check sets, registry entry and manifest-side gates.

A leaf of the release modules: ``release_paths`` and ``release_components`` import it, so it must not
import them (or ``release_git``) back.
"""

from __future__ import annotations

import hashlib
from typing import Any
if __package__:
    from .release_helpers import ReleaseError, _service
    from .release_pins import (
        APPROVED_HOST_JOURNAL_DEPLOYER_SHA256,
        APPROVED_HOST_JOURNAL_ENGINE_SHA256,
        HOST_JOURNAL_DEPLOYER,
        HOST_JOURNAL_ENGINE,
        LYRA_HOST,
        LYRA_TARGET,
    )
    from .retired_paths import RETIRED_PATH_COMPONENTS
else:
    from release_helpers import ReleaseError, _service
    from release_pins import (
        APPROVED_HOST_JOURNAL_DEPLOYER_SHA256,
        APPROVED_HOST_JOURNAL_ENGINE_SHA256,
        HOST_JOURNAL_DEPLOYER,
        HOST_JOURNAL_ENGINE,
        LYRA_HOST,
        LYRA_TARGET,
    )
    from retired_paths import RETIRED_PATH_COMPONENTS


HOST_JOURNAL_ARTIFACTS = ("deploy/config/pan-tilt-gimbal-journald.conf",)
HOST_JOURNAL_PATHS = {*HOST_JOURNAL_ARTIFACTS, HOST_JOURNAL_DEPLOYER, HOST_JOURNAL_ENGINE}
HOST_JOURNAL_BACKUP_ROOT = "/var/backups/pan-tilt-gimbal-host-journal"
HOST_JOURNAL_PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_pi4",
        "privileged_execution_available",
        "journal_tools_available",
        "journald_active",
        "journald_keeps_stdout_streams",
        "gpio17_state_is_readable",
        "candidate_policy_is_valid",
        "config_search_is_readable",
        "vendor_volatile_file_as_expected",
        "config_dir_is_safe",
        "config_is_absent_or_from_a_release",
        "no_later_dropin_overrides_policy",
        "journal_directory_is_safe",
        "free_space_covers_policy",
        "backup_root_is_safe",
        "release_lock_path_is_safe",
        "preserved_services_are_readable",
    }
)
HOST_JOURNAL_RUNTIME_CHECKS = frozenset(
    {
        "journald_active",
        "config_installed",
        "config_hash_matches",
        "config_ownership_and_mode",
        "config_listed_by_systemd_cat_config",
        "effective_storage_is_persistent",
        "effective_policy_matches_config",
        "no_later_dropin_overrides_policy",
        "persistent_journal_directory_present",
        "persistent_journal_file_written",
        "journal_disk_usage_readable",
        "preserved_services_unchanged",
        "gpio17_state_is_readable",
    }
)
HOST_JOURNAL_PRESERVED_SERVICES = frozenset(
    {
        "pan-tilt-gimbal-api.service",
        "pan-tilt-gimbal-control.service",
        "pan-tilt-gimbal-panel.service",
        "pan-tilt-gimbal-imu-observer.service",
        "pan-tilt-gimbal-fan-api.service",
        "pan-tilt-gimbal-tft-display.service",
        "pan-tilt-gimbal-tft-backlight.service",
        "pan-tilt-gimbal-camera.service",
        "p900-gpio-safe-off.service",
        "p900-network-watchdog.timer",
        "p900-tailscale-watchdog.timer",
    }
)
HOST_JOURNAL_SAFETY_RECEIPTS = {
    "pan_tilt_services_unchanged": True,
    "gpio17_unchanged": True,
    "can_or_motor_commands_sent": False,
}
# The only unit the release touches is journald itself; every pan-tilt service is checked, never acted on.
HOST_JOURNAL_COMPONENT: dict[str, Any] = {
    "description": "Persistent systemd journal for Lyra",
    "host": LYRA_HOST,
    "target": LYRA_TARGET,
    "services": [_service("systemd-journald.service", "restart")],
    "deployer": HOST_JOURNAL_DEPLOYER,
    "artifact_paths": list(HOST_JOURNAL_ARTIFACTS),
    "generated_artifacts": [],
    "deployer_sha256": APPROVED_HOST_JOURNAL_DEPLOYER_SHA256,
    "adapter_engine": HOST_JOURNAL_ENGINE,
    "adapter_engine_sha256": APPROVED_HOST_JOURNAL_ENGINE_SHA256,
    "supported": True,
    "reason": None,
}


def host_journal_records(
    git: Any, commit: str, dirty_closure: set[str]
) -> tuple[list[dict[str, Any]], dict[str, Any] | None, dict[str, Any] | None]:
    """Artifact, wrapper and engine records at ``commit``; a dirty closure path aborts the plan."""
    if dirty_closure:
        raise ReleaseError("Dirty candidate or host-journal artifact path(s): " + ", ".join(sorted(dirty_closure)))

    def record(path: str) -> dict[str, Any] | None:
        entry = git.file_at(commit, path)
        return None if entry is None else {"path": path, "mode": entry[0], "sha256": hashlib.sha256(entry[1]).hexdigest()}

    artifacts = []
    for path in HOST_JOURNAL_ARTIFACTS:
        item = record(path)
        if item is None:
            raise ReleaseError(f"Required host-journal artifact is missing at {commit[:12]}: {path}")
        artifacts.append(item)
    return artifacts, record(HOST_JOURNAL_DEPLOYER), record(HOST_JOURNAL_ENGINE)


def host_journal_refusals(
    commit: str,
    head_at_plan: str,
    changed: list[dict[str, Any]],
    artifacts: list[dict[str, Any]],
    deployer: dict[str, Any] | None,
    engine: dict[str, Any] | None,
    closure_changes: set[str],
) -> list[str]:
    """Why the manifest cannot apply this component; empty when it may."""
    reasons: list[str] = []
    if commit != head_at_plan:
        reasons.append("The host-journal adapter reads the checked-out HEAD; candidate must be HEAD.")
    if (
        deployer is None
        or deployer.get("path") != HOST_JOURNAL_DEPLOYER
        or deployer.get("sha256") != APPROVED_HOST_JOURNAL_DEPLOYER_SHA256
        or deployer.get("mode") != "100755"
    ):
        reasons.append("The host-journal release wrapper is absent or does not match its pinned hash.")
    if (
        engine is None
        or engine.get("path") != HOST_JOURNAL_ENGINE
        or engine.get("sha256") != APPROVED_HOST_JOURNAL_ENGINE_SHA256
        or engine.get("mode") != "100644"
    ):
        reasons.append("The host-journal release engine is absent or does not match its pinned hash.")
    if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
        reasons.append("The host-journal adapter does not support deleting runtime artifacts.")
    if [item.get("path") for item in artifacts] != list(HOST_JOURNAL_ARTIFACTS) or any(
        item.get("sha256") is None for item in artifacts
    ):
        reasons.append("The exact journald drop-in artifact is unavailable.")
    if not closure_changes.issubset(HOST_JOURNAL_PATHS):
        reasons.append("The host-journal release contains paths outside its reviewed runtime closure.")
    return reasons
