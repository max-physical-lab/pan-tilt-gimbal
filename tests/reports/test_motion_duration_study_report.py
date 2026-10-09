from __future__ import annotations

import hashlib
import json
import shutil
from pathlib import Path

import pytest

from gimbalctl.motion.studies.archive import build_report
from reports.motion_duration_study_report import main, render_markdown


def _write_json(path: Path, value: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, sort_keys=True) + "\n", encoding="utf-8")


def _write_jsonl(path: Path, rows: list[object]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(row, sort_keys=True) + "\n" for row in rows), encoding="utf-8")


def _seal(root: Path, paths: list[Path]) -> None:
    artifacts = {}
    for path in paths:
        relative = path.relative_to(root).as_posix()
        raw = path.read_bytes()
        artifacts[relative] = {"sha256": hashlib.sha256(raw).hexdigest(), "size_bytes": len(raw)}
    _write_json(root / "manifest.json", {
        "schema": "pan-tilt-gimbal.motion-duration-study.manifest.v1",
        "session_id": "study-fixture",
        "state": "complete",
        "artifacts": artifacts,
    })


def _reseal(root: Path) -> None:
    paths = [
        path
        for path in root.rglob("*")
        if path.is_file() and path.relative_to(root).as_posix() not in {"manifest.json", "SHA256SUMS"}
    ]
    _seal(root, paths)


def _archive(root: Path, *, include_trace: bool = True, include_plan: bool = True) -> None:
    session = root / "session.json"
    _write_json(session, {
        "schema": "pan-tilt-gimbal.motion-duration-study.session.v1",
        "session_id": "study-fixture",
        "created_at_utc": "2026-10-03T00:00:00Z",
        "mode": "update_rate_then_duration_compression",
        "waypoints_relative_to_captured_encoder": [{"1": 90.0, "2": 0.0}],
    })
    move: dict[str, object] = {
        "move_index": 1,
        "waypoints": [{"1": 90.0, "2": 0.0}],
        "motion_started_at_utc": "2026-10-03T00:00:01Z",
        "motion_started_monotonic": 1.0,
        "endpoint": {
            "monotonic": 1.03,
            "axes": {
                "1": {
                    "tracking_error_degrees": 0.2,
                    "tracking_speed_degrees_per_second": 0.1,
                    "stationary_feedback_samples": 3,
                },
            },
        },
    }
    if include_plan:
        move["plan"] = {"duration_seconds": 0.6}
    group = {
        "group_id": "screen-hz100-r1",
        "phase": "duration",
        "repetition": 1,
        "requested_update_rate_hz": 100,
        "requested_duration_seconds": 0.6,
        "accepted": True,
        "moves": [move],
    }
    groups = root / "groups.jsonl"
    _write_jsonl(groups, [group])
    result_path = root / "groups" / "screen-hz100-r1" / "result.json"
    _write_json(result_path, group)
    archived_paths = [session, groups, result_path]
    if include_trace:
        position = root / "groups" / "screen-hz100-r1" / "move-1" / "position-axis-1.jsonl"
        _write_jsonl(position, [
            {"sequence": 1, "monotonic": 1.0, "position_degrees": 0.0, "can_write_duration_ms": 0.15, "hold": False},
            {"sequence": 2, "monotonic": 1.01, "position_degrees": 45.0, "can_write_duration_ms": 0.20, "hold": False},
            {"sequence": 3, "monotonic": 1.02, "position_degrees": 90.0, "can_write_duration_ms": 0.25, "hold": False},
            {"sequence": 4, "monotonic": 1.03, "position_degrees": 90.0, "can_write_duration_ms": 0.30, "hold": True},
        ])
        encoder = root / "groups" / "screen-hz100-r1" / "move-1" / "encoder-axis-1.jsonl"
        _write_jsonl(encoder, [
            {
                "sequence": 1,
                "sample_kind": "motion_encoder",
                "status": "ok",
                "monotonic": 1.005,
                "relative_position_degrees": 2.0,
                "planned_position_degrees": 3.2,
                "tracking_error_degrees": 1.2,
            },
            {
                "sequence": 2,
                "sample_kind": "motion_encoder",
                "status": "ok",
                "monotonic": 1.025,
                "relative_position_degrees": 89.8,
                "planned_position_degrees": 90.0,
                "tracking_error_degrees": 0.2,
            },
        ])
        archived_paths.extend([position, encoder])
    _seal(root, archived_paths)


def test_report_recomputes_geometry_time_scale_command_timing_and_encoder_error(tmp_path: Path) -> None:
    _archive(tmp_path)

    report = build_report(tmp_path)

    assert report["integrity"] == {
        "status": "verified",
        "archive_state": "complete",
        "verified_file_count": 5,
    }
    move = report["groups"][0]["moves"][0]
    assert move["path"]["length_radians"]["value"] == pytest.approx(1.57079632679)
    assert move["path"]["t_ref"]["kind"] == "derived_scale_equivalent"
    assert move["path"]["t_ref"]["value_seconds"] == pytest.approx(1.2)
    assert move["elapsed_to_encoder_settle_seconds"]["value"] == pytest.approx(0.03)
    pan = move["axes"]["1"]
    assert pan["position_commands"]["stream_span_seconds"]["value"] == pytest.approx(0.02)
    assert pan["position_commands"]["measured_rate_hz"]["value"] == pytest.approx(100)
    assert pan["position_commands"]["interval_seconds"]["p95"] == pytest.approx(0.01)
    assert pan["position_commands"]["can_write_duration_ms"]["p95"] == pytest.approx(0.25)
    assert pan["encoder"]["endpoint"]["error_degrees"] == pytest.approx(0.2)
    assert pan["encoder"]["peak_abs_tracking_error_degrees"]["value"] == pytest.approx(1.2)
    assert "T_ref (s; see JSON provenance)" in render_markdown(report)


def test_missing_plan_and_traces_are_explicitly_unavailable(tmp_path: Path) -> None:
    _archive(tmp_path, include_trace=False, include_plan=False)

    move = build_report(tmp_path)["groups"][0]["moves"][0]

    assert move["path"]["length_radians"]["status"] == "available"
    assert move["path"]["t_ref"]["status"] == "unavailable"
    assert move["axes"]["1"]["position_commands"]["stream_span_seconds"]["status"] == "unavailable"
    assert move["axes"]["1"]["encoder"]["endpoint"]["status"] == "unavailable"
    assert move["axes"]["1"]["recorded_settle_snapshot"]["tracking_error_degrees"] == pytest.approx(0.2)


def test_report_refuses_changed_manifest_artifact(tmp_path: Path) -> None:
    _archive(tmp_path)
    trace_path = tmp_path / "groups" / "screen-hz100-r1" / "move-1" / "position-axis-1.jsonl"
    trace_path.write_text(trace_path.read_text(encoding="utf-8") + "{}\n", encoding="utf-8")

    with pytest.raises(ValueError, match="manifest verification failed"):
        build_report(tmp_path)


def test_missing_manifest_does_not_claim_integrity(tmp_path: Path) -> None:
    _archive(tmp_path)
    (tmp_path / "manifest.json").unlink()

    report = build_report(tmp_path)

    assert report["integrity"]["status"] == "unavailable"
    assert any("integrity is unavailable" in warning for warning in report["warnings"])


def test_partial_group_log_recovers_sealed_result_without_overwriting_archive(tmp_path: Path) -> None:
    _archive(tmp_path)
    _write_jsonl(tmp_path / "groups.jsonl", [])
    _seal(tmp_path, [
        tmp_path / "session.json",
        tmp_path / "groups.jsonl",
        tmp_path / "groups" / "screen-hz100-r1" / "result.json",
        tmp_path / "groups" / "screen-hz100-r1" / "move-1" / "position-axis-1.jsonl",
        tmp_path / "groups" / "screen-hz100-r1" / "move-1" / "encoder-axis-1.jsonl",
    ])

    report = build_report(tmp_path)

    assert report["groups_source"] == "groups.jsonl + unlisted group result files"
    assert report["groups"][0]["group_id"] == "screen-hz100-r1"


def test_manifest_must_cover_every_archive_file(tmp_path: Path) -> None:
    _archive(tmp_path)
    (tmp_path / "unlisted.jsonl").write_text("{}\n", encoding="utf-8")

    with pytest.raises(ValueError, match="does not cover the archive exactly"):
        build_report(tmp_path)


def test_only_root_metadata_is_excluded_from_manifest_coverage(tmp_path: Path) -> None:
    _archive(tmp_path)
    nested_manifest = tmp_path / "groups" / "screen-hz100-r1" / "move-1" / "manifest.json"
    nested_sums = nested_manifest.with_name("SHA256SUMS")
    nested_manifest.write_text("nested manifest artifact\n", encoding="utf-8")
    nested_sums.write_text("nested checksum artifact\n", encoding="utf-8")
    (tmp_path / "SHA256SUMS").write_text("root metadata\n", encoding="utf-8")
    _reseal(tmp_path)

    report = build_report(tmp_path)

    assert report["integrity"]["status"] == "verified"
    assert report["integrity"]["verified_file_count"] == 7


def test_group_id_cannot_escape_archive_root(tmp_path: Path) -> None:
    _archive(tmp_path)
    groups_file = tmp_path / "groups.jsonl"
    group = json.loads(groups_file.read_text(encoding="utf-8").splitlines()[0])
    group["group_id"] = "../../outside"
    _write_jsonl(groups_file, [group])
    _write_json(tmp_path / "groups" / "screen-hz100-r1" / "result.json", group)
    _reseal(tmp_path)

    with pytest.raises(ValueError, match="escapes its root"):
        build_report(tmp_path)


@pytest.mark.parametrize("invalid_index", [True, 1.0, "1", 0, -1, 2, None])
def test_invalid_move_index_is_rejected_without_ordinal_fallback(
    tmp_path: Path, invalid_index: object
) -> None:
    _archive(tmp_path)
    groups_file = tmp_path / "groups.jsonl"
    group = json.loads(groups_file.read_text(encoding="utf-8").splitlines()[0])
    group["moves"][0]["move_index"] = invalid_index
    _write_jsonl(groups_file, [group])
    _write_json(tmp_path / "groups" / "screen-hz100-r1" / "result.json", group)
    _reseal(tmp_path)

    with pytest.raises(ValueError, match="invalid move_index"):
        build_report(tmp_path)


def test_missing_move_index_is_rejected(tmp_path: Path) -> None:
    _archive(tmp_path)
    groups_file = tmp_path / "groups.jsonl"
    group = json.loads(groups_file.read_text(encoding="utf-8").splitlines()[0])
    del group["moves"][0]["move_index"]
    _write_jsonl(groups_file, [group])
    _write_json(tmp_path / "groups" / "screen-hz100-r1" / "result.json", group)
    _reseal(tmp_path)

    with pytest.raises(ValueError, match="invalid move_index"):
        build_report(tmp_path)


def test_move_index_must_match_its_one_based_position(tmp_path: Path) -> None:
    _archive(tmp_path)
    groups_file = tmp_path / "groups.jsonl"
    group = json.loads(groups_file.read_text(encoding="utf-8").splitlines()[0])
    first_move = dict(group["moves"][0])
    second_move = dict(first_move)
    first_move["move_index"] = 2
    second_move["move_index"] = 2
    group["moves"] = [first_move, second_move]
    _write_jsonl(groups_file, [group])
    _write_json(tmp_path / "groups" / "screen-hz100-r1" / "result.json", group)
    _reseal(tmp_path)

    with pytest.raises(ValueError, match="expected integer 1 in the 1..2 range"):
        build_report(tmp_path)


def test_conflicting_result_and_group_log_records_are_rejected(tmp_path: Path) -> None:
    _archive(tmp_path)
    result_path = tmp_path / "groups" / "screen-hz100-r1" / "result.json"
    group = json.loads(result_path.read_text(encoding="utf-8"))
    group["accepted"] = False
    _write_json(result_path, group)
    _reseal(tmp_path)

    with pytest.raises(ValueError, match="conflict for group_id"):
        build_report(tmp_path)


@pytest.mark.parametrize(
    ("duplicate_kind", "expected_error"),
    [
        ("duplicate", "duplicate records for group_id"),
        ("conflict", "conflicting records for group_id"),
    ],
)
def test_group_log_duplicate_ids_are_rejected_without_groups_directory(
    tmp_path: Path, duplicate_kind: str, expected_error: str
) -> None:
    _archive(tmp_path)
    groups_file = tmp_path / "groups.jsonl"
    group = json.loads(groups_file.read_text(encoding="utf-8").splitlines()[0])
    second = dict(group)
    if duplicate_kind == "conflict":
        second["accepted"] = not group["accepted"]
    _write_jsonl(groups_file, [group, second])
    shutil.rmtree(tmp_path / "groups")
    _reseal(tmp_path)

    with pytest.raises(ValueError, match=expected_error):
        build_report(tmp_path)


def test_overflowing_numeric_input_is_a_friendly_cli_error(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    _archive(tmp_path)
    session_path = tmp_path / "session.json"
    session = json.loads(session_path.read_text(encoding="utf-8"))
    session["t_ref_seconds"] = 10**1000
    _write_json(session_path, session)
    _reseal(tmp_path)

    with pytest.raises(SystemExit) as exit_info:
        main([str(tmp_path), "--format", "json"])

    captured = capsys.readouterr()
    assert exit_info.value.code == 2
    assert "numeric value exceeds the supported floating-point range" in captured.err
    assert "Traceback" not in captured.err


def test_cli_emits_machine_readable_json(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    _archive(tmp_path)

    assert main([str(tmp_path), "--format", "json"]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["schema"] == "pan-tilt-gimbal.motion-duration-study-report.v1"
