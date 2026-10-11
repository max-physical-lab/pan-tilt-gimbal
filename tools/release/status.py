"""Read-only Lyra runtime status client, Git comparison, and terminal view."""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import subprocess
from typing import Any

if __package__:
    from .status_identity import verified_status_commit
else:
    from status_identity import verified_status_commit


LYRA_TARGET = "chenliangyu@100.99.30.38"
RUNTIME_STATUS_HELPER = "tools/release/runtime_status.py"
# Privileged status queries execute only this reviewed source payload. Updating
# the helper requires a deliberate content-pin review in the same change.
RUNTIME_STATUS_HELPER_SHA256 = "ccf79493b92d2b7eae3cbd0bf9e366d5c15fc9cb6d940375a279e042794fdb3a"
# Status component ids that the release planner names differently.
PLAN_COMPONENT_IDS = {"tft-status": "tft-status-deployer"}
STATUS_SCHEMA = "pan-tilt-gimbal.release-status.v1"
REMOTE_SCHEMA = "pan-tilt-gimbal.runtime-status.v1"
COMMIT_RE = re.compile(r"^(?:[0-9a-f]{40}|[0-9a-f]{64})$")


class RuntimeStatusError(Exception):
    """A read-only runtime status query or evidence-resolution error."""


class StatusGitRepository:
    """The Git history operations needed only by the status comparison view."""

    def __init__(self, root: Path, runner: Any = subprocess.run) -> None:
        self.root = root.resolve()
        self.runner = runner

    def _run(self, args: list[str]) -> bytes:
        completed = self.runner(
            ["git", *args], cwd=self.root, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False
        )
        if completed.returncode:
            detail = os.fsdecode(completed.stderr).strip()
            raise RuntimeStatusError(f"git {' '.join(args)} failed: {detail}")
        return completed.stdout

    def resolve_commit(self, revision: str) -> str:
        if not revision or "\x00" in revision:
            raise RuntimeStatusError("A non-empty Git revision is required.")
        resolved = os.fsdecode(
            self._run(["rev-parse", "--verify", "--end-of-options", f"{revision}^{{commit}}"])
        ).strip()
        if not COMMIT_RE.fullmatch(resolved):
            raise RuntimeStatusError(f"Git returned an invalid commit id for {revision!r}.")
        return resolved

    def find_commit(self, revision: str) -> str | None:
        try:
            return self.resolve_commit(revision)
        except RuntimeStatusError:
            return None

    def commits(self) -> list[str]:
        return [item for item in os.fsdecode(self._run(["rev-list", "--all", "--"])).splitlines() if COMMIT_RE.fullmatch(item)]

    def commits_touching(self, *paths: str) -> list[str]:
        raw = self._run(["log", "--all", "--format=%H", "--", *paths])
        return [item for item in dict.fromkeys(os.fsdecode(raw).splitlines()) if COMMIT_RE.fullmatch(item)]

    def is_ancestor(self, ancestor: str, descendant: str) -> bool:
        completed = self.runner(
            ["git", "merge-base", "--is-ancestor", ancestor, descendant],
            cwd=self.root,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            check=False,
        )
        if completed.returncode not in {0, 1}:
            detail = os.fsdecode(completed.stderr).strip()
            raise RuntimeStatusError(f"git merge-base failed: {detail}")
        return completed.returncode == 0

    def commit_distance(self, running: str, target: str) -> dict[str, Any]:
        if running == target:
            return {"relation": "same", "running_only": 0, "target_only": 0}
        if self.is_ancestor(running, target):
            count = int(os.fsdecode(self._run(["rev-list", "--count", f"{running}..{target}"])).strip())
            return {"relation": "behind", "running_only": 0, "target_only": count}
        if self.is_ancestor(target, running):
            count = int(os.fsdecode(self._run(["rev-list", "--count", f"{target}..{running}"])).strip())
            return {"relation": "ahead", "running_only": count, "target_only": 0}
        merge_base = self.runner(
            ["git", "merge-base", running, target],
            cwd=self.root,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            check=False,
        )
        left, right = os.fsdecode(
            self._run(["rev-list", "--left-right", "--count", f"{running}...{target}"])
        ).split()
        return {
            "relation": "diverged" if merge_base.returncode == 0 else "unrelated",
            "running_only": int(left),
            "target_only": int(right),
        }

    def file_at(self, commit: str, path: str) -> tuple[str, bytes] | None:
        relative = PurePosixPath(path)
        if relative.is_absolute() or not path or ".." in relative.parts:
            raise RuntimeStatusError(f"Refusing unsafe status artifact path: {path!r}")
        raw = self._run(["ls-tree", "-r", "-z", "--full-tree", commit, "--", path])
        for record in raw.split(b"\0"):
            if not record:
                continue
            try:
                metadata, entry_path = record.split(b"\t", 1)
                mode, object_type, object_id = metadata.decode("ascii").split()
            except (ValueError, UnicodeDecodeError) as error:
                raise RuntimeStatusError(f"Malformed Git tree entry for {path}: {error}") from error
            if os.fsdecode(entry_path) != path:
                continue
            if object_type != "blob" or mode not in {"100644", "100755"}:
                raise RuntimeStatusError(f"Refusing non-regular Git artifact: {path} (mode {mode})")
            return mode, self._run(["cat-file", "blob", object_id])
        return None

    def blob_sha256(self, commit: str, path: str) -> str | None:
        entry = self.file_at(commit, path)
        return hashlib.sha256(entry[1]).hexdigest() if entry is not None else None


def _artifact_diff(git: StatusGitRepository, target: str, hashes: dict[str, str]) -> dict[str, Any]:
    changed = []
    for path, deployed_digest in sorted(hashes.items()):
        target_digest = git.blob_sha256(target, path)
        if target_digest != deployed_digest:
            changed.append({
                "path": path,
                "deployed_sha256": deployed_digest,
                "target_sha256": target_digest,
            })
    return {"compared_files": len(hashes), "different_files": len(changed), "changed_paths": changed}


def _distance_label(distance: dict[str, Any] | None, reason: str | None = None) -> str:
    if distance is None:
        return "未知" + (f"（{reason}）" if reason else "")
    relation = distance["relation"]
    running_only = distance["running_only"]
    target_only = distance["target_only"]
    if relation == "same":
        return "相同提交"
    if relation == "behind":
        return f"落後 {target_only} 個提交"
    if relation == "ahead":
        return f"超前 {running_only} 個提交"
    if relation == "diverged":
        return f"分岔：運行獨有 {running_only}／目標獨有 {target_only}"
    return f"無共同祖先：運行獨有 {running_only}／目標獨有 {target_only}"


def collect_runtime_status(
    root: Path,
    target_revision: str,
    *,
    current_artifacts: dict[str, tuple[str, ...]],
    runner: Any = subprocess.run,
) -> dict[str, Any]:
    """Run only the exact pinned helper, then reconcile its evidence locally."""
    git = StatusGitRepository(root, runner=runner)
    target = git.resolve_commit(target_revision)
    helper = root / RUNTIME_STATUS_HELPER
    try:
        source = helper.read_bytes()
    except OSError as error:
        raise RuntimeStatusError(f"Cannot read the pinned Lyra runtime status helper: {error}") from error
    digest = hashlib.sha256(source).hexdigest()
    if digest != RUNTIME_STATUS_HELPER_SHA256:
        raise RuntimeStatusError(
            "Runtime status helper source is not approved; refusing privileged execution "
            f"(expected {RUNTIME_STATUS_HELPER_SHA256}, got {digest})."
        )
    try:
        remote = runner(
            [
                "ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8",
                "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2",
                LYRA_TARGET, "sudo", "-n", "/usr/bin/python3", "-",
            ],
            input=source,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=35,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        raise RuntimeStatusError(f"Lyra runtime status query failed: {error}") from error
    try:
        snapshot = json.loads(os.fsdecode(remote.stdout))
    except json.JSONDecodeError as error:
        detail = os.fsdecode(remote.stderr).strip()
        raise RuntimeStatusError(
            f"Lyra returned invalid runtime status JSON: {detail or os.fsdecode(remote.stdout)}"
        ) from error
    if remote.returncode or not isinstance(snapshot, dict) or snapshot.get("schema") != REMOTE_SCHEMA:
        raise RuntimeStatusError(
            str(snapshot.get("error") if isinstance(snapshot, dict) else "Lyra runtime status response is invalid")
        )
    components = snapshot.get("components")
    if not isinstance(components, list):
        raise RuntimeStatusError("Lyra runtime status response has no component list")
    for component in components:
        if not isinstance(component, dict):
            continue
        commit, proof, reason = verified_status_commit(git, component, current_artifacts)
        component["resolved_source_commit"] = commit
        component["source_proof"] = proof
        component["source_reason"] = reason
        service = component.get("service") if isinstance(component.get("service"), dict) else {}
        process_active = service.get("ActiveState") == "active"
        component["running_commit"] = commit if process_active else None
        component["distance_subject"] = "running_process" if process_active else "installed_release"
        component["distance"] = (
            {"relation": "same", "running_only": 0, "target_only": 0}
            if commit == target
            else git.commit_distance(commit, target) if commit else None
        )
        component["distance_text"] = _distance_label(component["distance"], reason)
        if not process_active and commit:
            component["distance_text"] = f"未運行；已安裝版本：{component['distance_text']}"
        hashes = component.get("artifact_hashes")
        component["artifact_diff"] = _artifact_diff(
            git, target, hashes if isinstance(hashes, dict) else {}
        )
    return {
        "schema": STATUS_SCHEMA,
        "observed_at_utc": snapshot.get("observed_at_utc"),
        "target_commit": target,
        "host": snapshot.get("host"),
        "components": components,
    }


def print_status_table(result: dict[str, Any], *, verbose: bool) -> None:
    labels = {
        "tailnet-panel": "tailnet-panel",
        "gimbal-control-runtime": "gimbal-control",
        "imu-observer": "imu-observer",
        "fan-control": "fan-control",
        "camera-stream": "camera-stream",
        "tft-status": "tft-status",
    }
    print(f"Lyra 運行版本（目標 {result['target_commit'][:7]}；觀測 {result['observed_at_utc']}）")
    print(f"{'元件':<20} {'運行提交':<12} {'與目標距離':<32} {'程序／健康／一致性'}")
    for component in result["components"]:
        service = component.get("service", {})
        process = component.get("process", {})
        health = component.get("health", {})
        running = component.get("running_commit")
        if isinstance(running, str):
            commit_label = running[:7]
        else:
            installed = component.get("resolved_source_commit")
            commit_label = (
                "未知"
                if service.get("ActiveState") == "active"
                else f"未運行/{installed[:7]}" if isinstance(installed, str) else "未運行"
            )
        pid_label = f"PID {process['pid']}" if process.get("pid") else "無程序"
        print(
            f"{labels.get(component.get('component'), component.get('component')):<20} "
            f"{commit_label:<12} {component.get('distance_text', '未知'):<32} "
            f"{pid_label}／{health.get('status', '未知')}／"
            f"{'一致' if component.get('consistent') else '不一致'}"
        )
        if verbose:
            print(
                f"  release={component.get('release_id') or '未知'} "
                f"started={process.get('started_at') or '未知'} "
                f"service={service.get('ActiveState')}/{service.get('SubState')} "
                f"enabled={service.get('UnitFileState')} "
                f"artifact-diff={component.get('artifact_diff', {}).get('different_files', 0)}"
            )
            if component.get("source_reason"):
                print(f"  來源判定：{component['source_reason']}")
            print(f"  交叉核對：{json.dumps(component.get('consistency', {}), ensure_ascii=False, sort_keys=True)}")
            for path, digest in sorted(component.get("artifact_hashes", {}).items()):
                print(f"  SHA256 {path} {digest}")
            for difference in component.get("artifact_diff", {}).get("changed_paths", []):
                print(
                    f"  {difference['path']}: deployed={difference['deployed_sha256']} "
                    f"target={difference['target_sha256'] or 'missing'}"
                )
    behind = [
        component for component in result["components"]
        if isinstance(component.get("resolved_source_commit"), str)
        and (component.get("distance") or {}).get("relation") == "behind"
    ]
    if behind:
        print("重新發布時以已安裝提交為 base：")
        for component in behind:
            name = component["component"]
            print(
                f"  release-gimbal.sh plan --base {component['resolved_source_commit'][:12]} "
                f"--component {PLAN_COMPONENT_IDS.get(name, name)}"
            )
