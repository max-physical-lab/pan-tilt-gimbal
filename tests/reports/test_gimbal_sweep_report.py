from __future__ import annotations

import csv
import hashlib
import json
import uuid
from dataclasses import asdict
from pathlib import Path
from xml.etree import ElementTree

import pytest

from reports.sweep_report import ReportError, verify_session, write_report
from gimbalctl.sweep.analysis import make_sweep_plan


def _sealed_session(
    root: Path,
    *,
    missing_last_summary: bool = False,
    include_invalid_run: bool = True,
    partial_last_run: bool = False,
) -> Path:
    session = root / "session-test"
    session.mkdir()
    session_id = str(uuid.uuid4())
    rows = [
        {"index": index, "run_id": str(uuid.uuid4()), **asdict(cell)}
        for index, cell in enumerate(make_sweep_plan(20260927), start=1)
    ]
    (session / "plan.json").write_text(json.dumps({
        "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.plan.v1",
        "session_id": session_id,
        "seed": 20260927,
        "planned_runs": rows,
    }), encoding="utf-8")
    (session / "session.json").write_text(json.dumps({"session_id": session_id}), encoding="utf-8")
    (session / "events.jsonl").write_text('{"event":"session_created"}\n', encoding="utf-8")
    finished = valid = failed = cancelled = 0
    for row in rows:
        if missing_last_summary and row["index"] == len(rows):
            if partial_last_run:
                run_dir = session / "runs" / f"{row['index']:03d}-{row['run_id']}"
                run_dir.mkdir(parents=True)
                (run_dir / "run.json").write_text("{}", encoding="utf-8")
            continue
        run_dir = session / "runs" / f"{row['index']:03d}-{row['run_id']}"
        run_dir.mkdir(parents=True)
        outcome = "invalid_imu_fit" if include_invalid_run and row["index"] == 1 else "valid"
        fit_state = "insufficient_samples" if outcome != "valid" else "ok"
        fit = {
            "state": fit_state,
            "tracking_residual_rms_dps": None if outcome != "valid" else 1.25,
            "phase_lag_degrees": None if outcome != "valid" else -3.5,
            "amplitude_ratio": None if outcome != "valid" else 0.92,
        }
        summary = {
            "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.summary.v1",
            "session_id": session_id,
            "run_id": row["run_id"],
            "index": row["index"],
            "outcome": outcome,
            "error": "synthetic invalid fit" if outcome != "valid" else None,
            "plan": row,
            "requested_update_rate_hz": row["update_rate_hz"],
            "achieved_tty_write_rate_hz": row["update_rate_hz"] * 0.8,
            "tty_write_success_count": 100,
            "missed_deadline_slot_count": 3,
            "late_by_at_least_one_period_count": 5,
            "imu_sample_count": 260,
            "encoder_sample_count": 8,
            "imu_gyro_tracking_fit": fit,
            "stop": {"confirmed": True},
        }
        (run_dir / "summary.json").write_text(json.dumps(summary), encoding="utf-8")
        finished += 1
        if outcome == "valid":
            valid += 1
        else:
            failed += 1

    final = {
        "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.archive.v1",
        "session_id": session_id,
        "state": "failed" if missing_last_summary or failed else "completed",
        "completed_runs": finished,
        "finished_runs": finished,
        "planned_runs": 96,
        "valid_runs": valid,
        "failed_runs": failed,
        "cancelled_runs": cancelled,
        "files": [],
        "sha256sums_sha256": "",
    }
    _reseal_archive(session, final)
    return session


def _reseal_archive(session: Path, final: dict[str, object] | None = None) -> None:
    final_path = session / "session-final.json"
    if final is None:
        final = json.loads(final_path.read_text(encoding="utf-8"))
    excluded = {"SHA256SUMS", "session-final.json", "manifest.sha256"}
    files = []
    sums_lines = []
    for path in sorted(item for item in session.rglob("*") if item.is_file() and item.name not in excluded):
        relative = path.relative_to(session).as_posix()
        data = path.read_bytes()
        digest = hashlib.sha256(data).hexdigest()
        files.append({"path": relative, "bytes": len(data), "sha256": digest})
        sums_lines.append(f"{digest}  {relative}  {len(data)} bytes")
    sums_path = session / "SHA256SUMS"
    sums_path.write_text("\n".join(sums_lines) + "\n", encoding="utf-8")
    final["files"] = files
    final["sha256sums_sha256"] = hashlib.sha256(sums_path.read_bytes()).hexdigest()
    final_bytes = (json.dumps(final, sort_keys=True, indent=2) + "\n").encode()
    final_path.write_bytes(final_bytes)
    (session / "manifest.sha256").write_text(
        f"{hashlib.sha256(final_bytes).hexdigest()}  session-final.json\n",
        encoding="utf-8",
    )


def test_report_uses_valid_runs_and_exports_all_planned_rows(tmp_path: Path) -> None:
    session = _sealed_session(tmp_path)

    final, runs = verify_session(session)
    assert final["state"] == "failed"
    assert len(runs) == 96
    assert sum(run["outcome"] == "valid" for run in runs) == 95

    output = tmp_path / "report"
    report = write_report(session, output)
    assert report["valid_runs"] == 95
    assert report["invalid_or_failed_runs"] == 1
    assert report["archive_trust"] == "self_consistent_only"
    with (output / "gimbal-sine-matrix-runs.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 96
    assert rows[0]["outcome"] == "invalid_imu_fit"
    svg = (output / "gimbal-sine-matrix.svg").read_text(encoding="utf-8")
    assert "A = 5°" in svg
    assert "約 52 Hz" in svg
    assert "有效 run：95/96" in svg
    assert "追蹤幅值比" in svg
    assert "綠=較佳、紅=較差" in svg
    ElementTree.fromstring(svg)
    assert not (session / "gimbal-sine-matrix.svg").exists()


def test_partial_archived_session_is_reported_without_fabricating_missing_runs(tmp_path: Path) -> None:
    session = _sealed_session(tmp_path, missing_last_summary=True)

    final, runs = verify_session(session)
    assert final["state"] == "failed"
    assert runs[-1]["outcome"] == "not_run"
    output = tmp_path / "partial-report"
    result = write_report(session, output)
    assert result["not_run"] == 1
    assert result["valid_runs"] == 94


def test_started_run_without_summary_is_not_mislabeled_as_not_run(tmp_path: Path) -> None:
    session = _sealed_session(tmp_path, missing_last_summary=True, partial_last_run=True)

    _final, runs = verify_session(session)
    assert runs[-1]["outcome"] == "incomplete_no_summary"
    result = write_report(session, tmp_path / "incomplete-report")
    assert result["not_run"] == 0
    assert result["incomplete_no_summary"] == 1


def test_complete_session_requires_all_96_valid_runs(tmp_path: Path) -> None:
    session = _sealed_session(tmp_path, include_invalid_run=False)

    final, runs = verify_session(session)
    assert final["state"] == "completed"
    assert all(run["outcome"] == "valid" for run in runs)


def test_report_refuses_any_post_archive_raw_data_tampering(tmp_path: Path) -> None:
    session = _sealed_session(tmp_path)
    summary_path = next((session / "runs").glob("*/summary.json"))
    summary_path.write_text(summary_path.read_text(encoding="utf-8") + " ", encoding="utf-8")

    with pytest.raises(ReportError, match="byte-count mismatch|SHA-256 mismatch"):
        verify_session(session)


def test_report_refuses_unlisted_summary_that_could_hide_a_started_run(tmp_path: Path) -> None:
    session = _sealed_session(tmp_path, missing_last_summary=True)
    last_row = json.loads((session / "plan.json").read_text(encoding="utf-8"))["planned_runs"][-1]
    run_dir = session / "runs" / f"{last_row['index']:03d}-{last_row['run_id']}"
    run_dir.mkdir()
    (run_dir / "summary.json").write_text('{"outcome":"valid"}\n', encoding="utf-8")

    with pytest.raises(ReportError, match="unlisted=.*summary.json"):
        verify_session(session)


def test_report_output_must_not_modify_sealed_source_session(tmp_path: Path) -> None:
    session = _sealed_session(tmp_path)

    with pytest.raises(ReportError, match="outside the sealed source session"):
        write_report(session, session / "report")


def test_external_manifest_digest_distinguishes_archival_consistency_from_trust(tmp_path: Path) -> None:
    session = _sealed_session(tmp_path)
    trusted_digest = hashlib.sha256((session / "manifest.sha256").read_bytes()).hexdigest()

    assert verify_session(session, trusted_manifest_sha256=trusted_digest)[0]["state"] == "failed"
    with pytest.raises(ReportError, match="externally trusted digest"):
        verify_session(session, trusted_manifest_sha256="0" * 64)
    with pytest.raises(ReportError, match="64 hexadecimal"):
        verify_session(session, trusted_manifest_sha256="not-a-digest")


def test_plan_run_id_cannot_escape_session_directory(tmp_path: Path) -> None:
    session = _sealed_session(tmp_path)
    plan_path = session / "plan.json"
    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    plan["planned_runs"][0]["run_id"] = "../../outside"
    plan_path.write_text(json.dumps(plan), encoding="utf-8")
    _reseal_archive(session)

    with pytest.raises(ReportError, match="unsafe run ID"):
        verify_session(session)


def test_csv_escapes_spreadsheet_formula_like_error_text(tmp_path: Path) -> None:
    session = _sealed_session(tmp_path)
    summary_path = next(
        path for path in (session / "runs").glob("*/summary.json")
        if json.loads(path.read_text(encoding="utf-8"))["index"] == 1
    )
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    summary["error"] = " =HYPERLINK(\"https://example.invalid\")"
    summary_path.write_text(json.dumps(summary), encoding="utf-8")
    _reseal_archive(session)

    output = tmp_path / "formula-safe-report"
    write_report(session, output)
    with (output / "gimbal-sine-matrix-runs.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert rows[0]["error"].startswith("' =HYPERLINK")


def test_report_states_the_observer_rate_recorded_in_the_archived_runs() -> None:
    from reports.sweep_report import imu_rate_hz

    recorded = [{"hardware_configuration": {"imu_model_and_odr": "LSM6DS3; configured observer sampling about 208 Hz"}}]
    assert imu_rate_hz(recorded) == 208
    assert imu_rate_hz([{}, {"hardware_configuration": {"imu_model_and_odr": "unparseable"}}]) == 52
    assert imu_rate_hz([]) == 52  # archives from before the setting existed were 52 Hz
