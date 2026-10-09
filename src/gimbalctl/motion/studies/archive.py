"""Read and checksum-verify archived motion-duration sessions."""

from __future__ import annotations

import hashlib
import json
import math
from collections.abc import Mapping
from pathlib import Path
from typing import Any

from gimbalctl.motion.studies.metrics import analyze_move


SESSION_SCHEMA = "pan-tilt-gimbal.motion-duration-study.session.v1"
MANIFEST_SCHEMA = "pan-tilt-gimbal.motion-duration-study.manifest.v1"


def build_report(archive: Path) -> dict[str, Any]:
    """Load an archived session and recompute available metrics without writes."""

    root = archive.resolve()
    if not root.is_dir():
        raise ValueError(f"archive directory does not exist: {archive}")
    session_path = _inside(root, "session.json")
    if not session_path.is_file():
        raise ValueError("archive is missing session.json")
    session = _read_json(session_path)
    if not isinstance(session, dict):
        raise ValueError("session.json must contain a JSON object")
    if session.get("schema") != SESSION_SCHEMA:
        raise ValueError(f"unsupported session schema: {session.get('schema')!r}")

    integrity, integrity_warnings = _verify_manifest(root)
    groups, group_source = _read_groups(root)
    t_ref = _finite_number(session.get("t_ref_seconds"))
    analyzed_groups = []
    warnings = list(integrity_warnings)
    if not groups:
        warnings.append("archive has no readable group results")

    for group in groups:
        group_id = group.get("group_id")
        if not isinstance(group_id, str) or not group_id:
            warnings.append("a group record has no valid group_id and was skipped")
            continue
        moves = group.get("moves")
        if not isinstance(moves, list):
            warnings.append(f"group {group_id} has no move list")
            moves = []
        _inside(root, "groups", group_id)
        current_pose = _initial_pose(session)
        analyzed_moves = []
        for ordinal, move in enumerate(moves, 1):
            if not isinstance(move, dict):
                warnings.append(f"group {group_id} move {ordinal} is not an object")
                continue
            move_index = move.get("move_index")
            if (
                isinstance(move_index, bool)
                or not isinstance(move_index, int)
                or not 1 <= move_index <= len(moves)
                or move_index != ordinal
            ):
                raise ValueError(
                    f"group {group_id} move {ordinal} has invalid move_index; "
                    f"expected integer {ordinal} in the 1..{len(moves)} range"
                )
            traces = _read_move_traces(root, group_id, move_index, warnings)
            computed = analyze_move(
                move,
                start_pose=current_pose,
                position_samples=traces["position"],
                encoder_samples=traces["encoder"],
                t_ref_seconds=t_ref,
            )
            computed["requested_duration_seconds"] = _available(
                _finite_number(group.get("requested_duration_seconds")),
                "groups.jsonl requested_duration_seconds",
            )
            analyzed_moves.append(computed)
            destinations = _coordinate_waypoints(move.get("waypoints"))
            if destinations:
                current_pose = destinations[-1]
            else:
                current_pose = None
        analyzed_groups.append({
            "group_id": group_id,
            "phase": group.get("phase"),
            "repetition": group.get("repetition"),
            "accepted": group.get("accepted"),
            "reason": group.get("reason"),
            "update_rate_hz": group.get(
                "requested_update_rate_hz", group.get("update_rate_hz")
            ),
            "moves": analyzed_moves,
        })

    return {
        "schema": "pan-tilt-gimbal.motion-duration-study-report.v1",
        "session": {
            "session_id": session.get("session_id"),
            "created_at_utc": session.get("created_at_utc"),
            "mode": session.get("mode"),
            "archive_state": integrity.get("archive_state"),
        },
        "integrity": integrity,
        "groups_source": group_source,
        "groups": analyzed_groups,
        "warnings": warnings,
        "scope_note": (
            "Computed metrics use archived monotonic command and Encoder samples. "
            "Path length is the nominal captured-reference Pan/Tilt coordinate-sphere metric, not calibrated "
            "world-frame optical motion. An equivalent T_ref derived from a legacy planned duration is not a "
            "recorded operator input."
        ),
    }


def _verify_manifest(root: Path) -> tuple[dict[str, Any], list[str]]:
    path = _inside(root, "manifest.json")
    if not path.is_file():
        return ({"status": "unavailable", "archive_state": None, "verified_file_count": 0},
                ["manifest.json is missing; archive integrity is unavailable"])
    manifest = _read_json(path)
    if not isinstance(manifest, dict) or manifest.get("schema") != MANIFEST_SCHEMA:
        raise ValueError("manifest.json has an unsupported schema")
    artifacts = manifest.get("artifacts")
    if not isinstance(artifacts, dict):
        raise ValueError("manifest.json artifacts must be an object")
    listed_paths = set()
    for relative, metadata in artifacts.items():
        if not isinstance(relative, str) or not isinstance(metadata, dict):
            raise ValueError("manifest.json contains an invalid artifact entry")
        if relative in {"manifest.json", "SHA256SUMS"}:
            raise ValueError(f"root archive metadata must not be listed as an artifact: {relative}")
        artifact = _inside(root, relative)
        if not artifact.is_file():
            raise ValueError(f"manifest artifact is missing: {relative}")
        expected = metadata.get("sha256")
        size = metadata.get("size_bytes")
        if (
            not isinstance(expected, str)
            or len(expected) != 64
            or any(char not in "0123456789abcdef" for char in expected.lower())
            or isinstance(size, bool)
            or not isinstance(size, int)
            or size < 0
        ):
            raise ValueError(f"manifest artifact metadata is invalid: {relative}")
        digest = _sha256_file(artifact)
        if digest != expected or artifact.stat().st_size != size:
            raise ValueError(f"manifest verification failed for {relative}")
        listed_paths.add(Path(relative).as_posix())
    actual_paths = {
        relative
        for path in root.rglob("*")
        if path.is_file()
        and (relative := path.relative_to(root).as_posix()) not in {"manifest.json", "SHA256SUMS"}
    }
    if actual_paths != listed_paths:
        missing = sorted(listed_paths - actual_paths)
        unlisted = sorted(actual_paths - listed_paths)
        details = []
        if missing:
            details.append("manifest entries missing from archive: " + ", ".join(missing[:5]))
        if unlisted:
            details.append("archive files not covered by manifest: " + ", ".join(unlisted[:5]))
        raise ValueError("manifest does not cover the archive exactly: " + "; ".join(details))
    return ({
        "status": "verified",
        "archive_state": manifest.get("state"),
        "verified_file_count": len(artifacts),
    }, [])


def _read_groups(root: Path) -> tuple[list[dict[str, Any]], str | None]:
    jsonl_path = _inside(root, "groups.jsonl")
    rows: list[dict[str, Any]] = []
    if jsonl_path.is_file():
        for item in _read_jsonl(jsonl_path):
            if not isinstance(item, dict):
                raise ValueError("groups.jsonl contains a non-object JSON value")
            rows.append(item)

    known_by_id: dict[str, dict[str, Any]] = {}
    for row in rows:
        group_id = row.get("group_id")
        if not isinstance(group_id, str):
            continue
        if group_id in known_by_id:
            if row != known_by_id[group_id]:
                raise ValueError(f"groups.jsonl contains conflicting records for group_id {group_id!r}")
            raise ValueError(f"groups.jsonl contains duplicate records for group_id {group_id!r}")
        known_by_id[group_id] = row

    groups_dir = _inside(root, "groups")
    if not groups_dir.is_dir():
        return rows, "groups.jsonl" if jsonl_path.is_file() else None
    recovered = 0
    for result_path in sorted(groups_dir.glob("*/result.json")):
        result_path = _inside(root, result_path.relative_to(root).as_posix())
        item = _read_json(result_path)
        if not isinstance(item, dict) or not isinstance(item.get("group_id"), str):
            continue
        group_id = item["group_id"]
        if group_id in known_by_id:
            if item != known_by_id[group_id]:
                raise ValueError(
                    f"groups.jsonl and {result_path.relative_to(root).as_posix()} "
                    f"conflict for group_id {group_id!r}"
                )
            continue
        rows.append(item)
        known_by_id[group_id] = item
        recovered += 1
    if jsonl_path.is_file():
        source = "groups.jsonl" + (" + unlisted group result files" if recovered else "")
        return rows, source
    return rows, "groups/*/result.json" if rows else None


def _read_move_traces(
    root: Path,
    group_id: str,
    move_index: int,
    warnings: list[str],
) -> dict[str, dict[str, list[dict[str, Any]]]]:
    result: dict[str, dict[str, list[dict[str, Any]]]] = {"position": {}, "encoder": {}}
    for trace_kind in result:
        for axis in ("1", "2"):
            relative = Path("groups") / group_id / f"move-{move_index}" / f"{trace_kind}-axis-{axis}.jsonl"
            path = _inside(root, relative.as_posix())
            if not path.is_file():
                continue
            rows = []
            for item in _read_jsonl(path):
                if not isinstance(item, dict):
                    raise ValueError(f"{relative.as_posix()} contains a non-object JSON value")
                rows.append(item)
            result[trace_kind][axis] = rows
    if not any(result[kind] for kind in result):
        warnings.append(f"group {group_id} move {move_index} has no archived position or Encoder traces")
    return result


def _initial_pose(session: Mapping[str, Any]) -> dict[int, float] | None:
    recorded = _coordinate_waypoints([session.get("captured_reference_pose_degrees")])
    if recorded:
        return recorded[0]
    if (
        session.get("schema") == SESSION_SCHEMA
        and session.get("mode") == "update_rate_then_duration_compression"
        and isinstance(session.get("waypoints_relative_to_captured_encoder"), list)
    ):
        return {1: 0.0, 2: 0.0}
    return None


def _coordinate_waypoints(value: Any) -> list[dict[int, float]]:
    if not isinstance(value, list):
        return []
    points = []
    for item in value:
        if not isinstance(item, Mapping):
            return []
        pan = _finite_number(item.get(1, item.get("1")))
        tilt = _finite_number(item.get(2, item.get("2")))
        if pan is None or tilt is None:
            return []
        points.append({1: pan, 2: tilt})
    return points


def _inside(root: Path, *parts: str) -> Path:
    unresolved = root
    for part in parts:
        for component in Path(part).parts:
            unresolved = unresolved / component
            if unresolved.is_symlink():
                raise ValueError(f"archive path must not traverse symlinks: {'/'.join(parts)}")
    candidate = unresolved.resolve()
    if root.resolve() != candidate and root.resolve() not in candidate.parents:
        raise ValueError(f"archive path escapes its root: {'/'.join(parts)}")
    return candidate


def _read_json(path: Path) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise ValueError(f"invalid JSON in {path.name}: {exc}") from exc


def _read_jsonl(path: Path):
    with path.open(encoding="utf-8") as source:
        for line_number, line in enumerate(source, 1):
            if not line.strip():
                continue
            try:
                yield json.loads(line)
            except json.JSONDecodeError as exc:
                raise ValueError(f"invalid JSON at {path.name}:{line_number}: {exc}") from exc


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _available(value: Any, source: str) -> dict[str, Any]:
    return (
        {"status": "available", "value": value, "source": source}
        if value is not None
        else {"status": "unavailable", "reason": "archive has no finite requested duration"}
    )


def _finite_number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError as exc:
        raise ValueError("numeric value exceeds the supported floating-point range") from exc
    return number if math.isfinite(number) else None
