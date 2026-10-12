#!/usr/bin/env python3
"""Verify an archived Pan sine-sweep session and render its measured results.

The report is deliberately offline and standard-library-only. It never reads
hardware state, changes files inside the source session, or invents values for
missing/invalid runs.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import html
import json
import math
import re
import sys
import uuid
from collections import Counter
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.sweep.analysis import (  # noqa: E402
    AMPLITUDES_DEG,
    ANGULAR_FREQUENCIES_RAD_S,
    COMMAND_UPDATE_RATES_HZ,
    REPEAT_COUNT,
)


class ReportError(ValueError):
    """Input session is incomplete, inconsistent, or failed integrity checks."""


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _read_json(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ReportError(f"cannot read valid JSON from {path}: {exc}") from exc
    if not isinstance(value, dict):
        raise ReportError(f"expected a JSON object: {path}")
    return value


def _safe_session_file(root: Path, relative: str) -> Path:
    candidate = Path(relative)
    if candidate.is_absolute() or not candidate.parts or ".." in candidate.parts:
        raise ReportError(f"unsafe archive path: {relative!r}")
    path = root / candidate
    if path.is_symlink() or not path.is_file():
        raise ReportError(f"archive entry is missing or is not a regular file: {relative}")
    try:
        path.resolve(strict=True).relative_to(root.resolve(strict=True))
    except (OSError, ValueError) as exc:
        raise ReportError(f"archive entry escapes the session directory: {relative}") from exc
    return path


def _parse_sums(path: Path) -> dict[str, tuple[str, int]]:
    sums: dict[str, tuple[str, int]] = {}
    for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        match = re.fullmatch(r"([0-9a-f]{64})  (.+)  ([0-9]+) bytes", line)
        if not match:
            raise ReportError(f"malformed SHA256SUMS line {line_number}")
        digest, relative, size_text = match.groups()
        if relative in sums:
            raise ReportError(f"duplicate SHA256SUMS entry: {relative}")
        sums[relative] = (digest, int(size_text))
    if not sums:
        raise ReportError("SHA256SUMS is empty")
    return sums


def verify_session(
    session_dir: Path,
    *,
    trusted_manifest_sha256: str | None = None,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    root = session_dir.resolve(strict=True)
    if not root.is_dir():
        raise ReportError(f"not a session directory: {session_dir}")
    final_path = root / "session-final.json"
    sums_path = root / "SHA256SUMS"
    manifest_path = root / "manifest.sha256"
    for required in (final_path, sums_path, manifest_path):
        if not required.is_file() or required.is_symlink():
            raise ReportError(f"session archive is not sealed; required file missing: {required.name}")

    final_hash = sha256_file(final_path)
    manifest = manifest_path.read_text(encoding="utf-8").strip().split()
    if len(manifest) != 2 or manifest[0] != final_hash or manifest[1] != "session-final.json":
        raise ReportError("manifest.sha256 does not verify session-final.json")
    if trusted_manifest_sha256 is not None:
        if not re.fullmatch(r"[0-9a-fA-F]{64}", trusted_manifest_sha256):
            raise ReportError("trusted manifest SHA-256 must be exactly 64 hexadecimal characters")
        if sha256_file(manifest_path) != trusted_manifest_sha256.lower():
            raise ReportError("manifest.sha256 does not match the externally trusted digest")
    final = _read_json(final_path)
    if final.get("schema") != "pan-tilt-gimbal.fixed-frequency-sine-matrix.archive.v1":
        raise ReportError(f"unsupported archive schema: {final.get('schema')!r}")
    if final.get("sha256sums_sha256") != sha256_file(sums_path):
        raise ReportError("session-final.json does not verify SHA256SUMS")

    sums = _parse_sums(sums_path)
    listed_files = final.get("files")
    if not isinstance(listed_files, list):
        raise ReportError("session-final.json has no file inventory")
    inventory: dict[str, tuple[str, int]] = {}
    for item in listed_files:
        if not isinstance(item, dict):
            raise ReportError("session file inventory contains a non-object")
        relative = item.get("path")
        digest = item.get("sha256")
        size = item.get("bytes")
        if not isinstance(relative, str) or not isinstance(digest, str) or not isinstance(size, int):
            raise ReportError("session file inventory has malformed path/hash/size")
        if relative in inventory:
            raise ReportError(f"duplicate session inventory entry: {relative}")
        inventory[relative] = (digest, size)
    if inventory != sums:
        raise ReportError("SHA256SUMS and session-final.json file inventories differ")

    generated_files: set[str] = set()
    for path in root.rglob("*"):
        if path.is_symlink():
            raise ReportError(f"symbolic link found inside sealed session: {path.relative_to(root)}")
        if path.is_file() and path.name not in {"SHA256SUMS", "session-final.json", "manifest.sha256"}:
            generated_files.add(path.relative_to(root).as_posix())
    if generated_files != set(sums):
        missing = sorted(generated_files - set(sums))
        absent = sorted(set(sums) - generated_files)
        raise ReportError(f"sealed inventory does not cover exact session contents; unlisted={missing}, absent={absent}")

    for relative, (expected_hash, expected_size) in sums.items():
        path = _safe_session_file(root, relative)
        if path.stat().st_size != expected_size:
            raise ReportError(f"byte-count mismatch: {relative}")
        if sha256_file(path) != expected_hash:
            raise ReportError(f"SHA-256 mismatch: {relative}")

    plan = _read_json(root / "plan.json")
    if plan.get("schema") != "pan-tilt-gimbal.fixed-frequency-sine-matrix.plan.v1":
        raise ReportError("plan.json has an unsupported schema")
    if plan.get("session_id") != final.get("session_id"):
        raise ReportError("plan and archive session IDs do not match")
    planned = plan.get("planned_runs")
    if not isinstance(planned, list):
        raise ReportError("plan.json has no planned_runs list")
    expected = Counter(
        (amplitude, omega, rate, repeat)
        for amplitude in AMPLITUDES_DEG
        for omega in ANGULAR_FREQUENCIES_RAD_S
        for rate in COMMAND_UPDATE_RATES_HZ
        for repeat in range(1, REPEAT_COUNT + 1)
    )
    observed: Counter[tuple[float, float, int, int]] = Counter()
    seen_ids: set[str] = set()
    seen_indexes: set[int] = set()
    for row in planned:
        if not isinstance(row, dict):
            raise ReportError("plan contains a non-object run")
        try:
            key = (
                float(row["amplitude_deg"]),
                float(row["omega_rad_s"]),
                int(row["update_rate_hz"]),
                int(row["repeat"]),
            )
            run_id = str(row["run_id"])
            run_index = int(row["index"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ReportError(f"plan run has missing or invalid fields: {row!r}") from exc
        try:
            if str(uuid.UUID(run_id)) != run_id:
                raise ValueError("run ID must use canonical lowercase UUID syntax")
        except ValueError as exc:
            raise ReportError(f"plan contains an unsafe run ID: {run_id!r}") from exc
        observed[key] += 1
        if run_index in seen_indexes:
            raise ReportError(f"duplicate run index in plan: {run_index}")
        seen_indexes.add(run_index)
        if run_id in seen_ids:
            raise ReportError(f"duplicate run ID in plan: {run_id}")
        seen_ids.add(run_id)
    if len(planned) != 96 or observed != expected or seen_indexes != set(range(1, 97)):
        raise ReportError(f"plan is not the declared balanced 96-run matrix: {len(planned)} rows")

    if final.get("state") == "completed":
        if final.get("valid_runs") != 96 or final.get("finished_runs") != 96:
            raise ReportError("session is marked completed but does not contain 96 valid finished runs")

    runs: list[dict[str, Any]] = []
    for row in planned:
        run_prefix = f"runs/{int(row['index']):03d}-{row['run_id']}/"
        summary_relative = f"{run_prefix}summary.json"
        summary_path = root / summary_relative
        has_run_artifacts = any(path.startswith(run_prefix) for path in sums)
        missing_outcome = "incomplete_no_summary" if has_run_artifacts else "not_run"
        missing_error = "run data exists but no summary was sealed" if has_run_artifacts else ""
        result: dict[str, Any] = {
            **row,
            "outcome": missing_outcome,
            "error": missing_error,
            "summary": None,
        }
        if summary_relative in sums:
            summary_path = _safe_session_file(root, summary_relative)
            summary = _read_json(summary_path)
            if summary.get("run_id") != row["run_id"] or summary.get("index") != row["index"]:
                raise ReportError(f"run summary does not match plan: {summary_relative}")
            if summary.get("plan") != row:
                raise ReportError(f"run summary factors do not match plan: {summary_relative}")
            result["outcome"] = str(summary.get("outcome", "unknown"))
            result["error"] = str(summary.get("error") or "")
            result["summary"] = summary
            result["summary_path"] = summary_relative
        runs.append(result)

    if final.get("finished_runs") is not None:
        actually_finished = sum(run["summary"] is not None for run in runs)
        if final.get("finished_runs") != actually_finished:
            raise ReportError("session-final finished_runs does not match sealed run summaries")
        if final.get("valid_runs") != sum(run["outcome"] == "valid" for run in runs):
            raise ReportError("session-final valid_runs does not match run summaries")
        if final.get("failed_runs") != sum(
            run["summary"] is not None and run["outcome"] not in {"valid", "cancelled"}
            for run in runs
        ):
            raise ReportError("session-final failed_runs does not match run summaries")
        if final.get("cancelled_runs") != sum(run["outcome"] == "cancelled" for run in runs):
            raise ReportError("session-final cancelled_runs does not match run summaries")
    if final.get("state") == "completed" and any(run["outcome"] != "valid" for run in runs):
        raise ReportError("session is marked completed but its 96 run summaries are not all valid")
    return final, runs


def _finite_metric(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return float(value)


def _metrics(run: dict[str, Any]) -> dict[str, float | None]:
    summary = run.get("summary")
    if run.get("outcome") != "valid" or not isinstance(summary, dict):
        return {
            "residual_rms_dps": None,
            "phase_lag_degrees": None,
            "amplitude_ratio": None,
            "achieved_rate_percent": None,
        }
    fit = summary.get("imu_gyro_tracking_fit")
    fit = fit if isinstance(fit, dict) and fit.get("state") == "ok" else {}
    residual = _finite_metric(fit.get("tracking_residual_rms_dps"))
    phase = _finite_metric(fit.get("phase_lag_degrees"))
    amplitude_ratio = _finite_metric(fit.get("amplitude_ratio"))
    achieved = _finite_metric(summary.get("achieved_tty_write_rate_hz"))
    requested = _finite_metric(summary.get("requested_update_rate_hz"))
    achieved_percent = 100.0 * achieved / requested if achieved is not None and requested else None
    return {
        "residual_rms_dps": residual,
        "phase_lag_degrees": phase,
        "amplitude_ratio": amplitude_ratio,
        "achieved_rate_percent": achieved_percent,
    }


def _blend(first: str, second: str, amount: float) -> str:
    a = tuple(int(first[index:index + 2], 16) for index in (1, 3, 5))
    b = tuple(int(second[index:index + 2], 16) for index in (1, 3, 5))
    values = tuple(round(left + (right - left) * amount) for left, right in zip(a, b, strict=True))
    return "#" + "".join(f"{value:02x}" for value in values)


def _goodness_color(value: float, values: list[float], *, higher_is_better: bool = False) -> str:
    low = min(values)
    high = max(values)
    position = 0.5 if high == low else (value - low) / (high - low)
    if higher_is_better:
        position = 1.0 - position
    # Green is best, red is worst.
    return _blend("#43b581", "#d95c52", min(1.0, max(0.0, position)))


def _phase_color(value: float, values: list[float]) -> str:
    scale = max((abs(item) for item in values), default=1.0) or 1.0
    position = min(1.0, abs(value) / scale)
    return _blend("#e8eef8", "#e3a447" if value >= 0 else "#6e9ee8", position)


def _csv_safe(value: Any) -> Any:
    if isinstance(value, str) and value.lstrip(" \t\r\n").startswith(("=", "+", "-", "@")):
        return "'" + value
    return value


def _cell_value(rows: list[dict[str, Any]], metric_name: str) -> tuple[float | None, int, int]:
    valid_values = [
        value for row in rows
        if row["outcome"] == "valid"
        and (value := _metrics(row)[metric_name]) is not None
    ]
    nonvalid = sum(row["outcome"] != "valid" for row in rows)
    if not valid_values:
        return None, 0, nonvalid
    if metric_name == "phase_lag_degrees":
        mean = math.degrees(math.atan2(
            sum(math.sin(math.radians(value)) for value in valid_values),
            sum(math.cos(math.radians(value)) for value in valid_values),
        ))
    else:
        mean = sum(valid_values) / len(valid_values)
    return mean, len(valid_values), nonvalid


def render_svg(final: dict[str, Any], runs: list[dict[str, Any]]) -> str:
    width = 1590
    group_height = 248
    top = 98
    height = top + len(AMPLITUDES_DEG) * group_height + 46
    escaped_state = html.escape(str(final.get("state", "unknown")))
    imu_hz = imu_rate_hz(runs)
    elements = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#f7f8fb"/>',
        '<style>text{font-family:Arial,"Noto Sans CJK TC",sans-serif;fill:#182238}.small{font-size:12px}.tiny{font-size:10px}.title{font-size:24px;font-weight:700}.section{font-size:18px;font-weight:700}.metric{font-size:14px;font-weight:700}</style>',
        '<text x="24" y="34" class="title">Pan 雲台正弦追蹤：更新率 × ω × 振幅</text>',
        f'<text x="24" y="58" class="small">封存狀態：{escaped_state}　有效 run：{sum(run["outcome"] == "valid" for run in runs)}/96　IMU：LSM6DS3 約 {imu_hz} Hz（不是高頻振動量測）</text>',
        '<text x="24" y="79" class="small">色彩只比較本次有效結果；綠=較佳、紅=較差；相位藍=負、橘=正，顏色越深代表絕對值越大；灰=無有效值。括號為有效次數/2。</text>',
    ]
    metric_specs = [
        ("residual_rms_dps", "陀螺儀追蹤殘差 RMS（°/s）", False),
        ("phase_lag_degrees", "相位差（°；正值/負值分色）", None),
        ("amplitude_ratio", "追蹤幅值比（越接近 1 越好）", None),
        ("achieved_rate_percent", "實際命令寫入率 / 目標（%）", None),
    ]
    panel_width = 384
    panel_gap = 10
    grid_x_offset = 76
    grid_y_offset = 75
    col_width = 70
    row_height = 30
    for amplitude_index, amplitude in enumerate(AMPLITUDES_DEG):
        group_y = top + amplitude_index * group_height
        elements.append(f'<text x="24" y="{group_y + 22}" class="section">平台振幅 A = {amplitude:g}°</text>')
        for metric_index, (metric_key, label, higher_is_better) in enumerate(metric_specs):
            panel_x = 20 + metric_index * (panel_width + panel_gap)
            panel_y = group_y + 30
            elements.append(f'<rect x="{panel_x}" y="{panel_y}" width="{panel_width}" height="205" rx="10" fill="#ffffff" stroke="#d8deea"/>')
            elements.append(f'<text x="{panel_x + 12}" y="{panel_y + 23}" class="metric">{html.escape(label)}</text>')
            for column, rate in enumerate(COMMAND_UPDATE_RATES_HZ):
                x = panel_x + grid_x_offset + column * col_width
                elements.append(f'<text x="{x + col_width / 2:.1f}" y="{panel_y + 48}" text-anchor="middle" class="tiny">{rate} Hz</text>')
            for row_index, omega in enumerate(ANGULAR_FREQUENCIES_RAD_S):
                y = panel_y + grid_y_offset + row_index * row_height
                elements.append(f'<text x="{panel_x + 9}" y="{y + 17}" class="tiny">ω {omega:g}</text>')
                for column, rate in enumerate(COMMAND_UPDATE_RATES_HZ):
                    x = panel_x + grid_x_offset + column * col_width
                    group_runs = [
                        run for run in runs
                        if float(run["amplitude_deg"]) == amplitude
                        and float(run["omega_rad_s"]) == omega
                        and int(run["update_rate_hz"]) == rate
                    ]
                    mean, valid_count, failed_count = _cell_value(group_runs, metric_key)
                    fill = "#edf0f5"
                    if mean is not None:
                        if metric_key == "phase_lag_degrees":
                            plotted = _cell_value(group_runs, metric_key)[0] or 0.0
                            fill = _phase_color(plotted, [
                                _metrics(item)[metric_key]
                                for item in runs
                                if _metrics(item)[metric_key] is not None
                            ])
                        elif metric_key in {"achieved_rate_percent", "amplitude_ratio"}:
                            all_values = [
                                metric_value
                                for item in runs
                                if (metric_value := _metrics(item)[metric_key]) is not None
                            ]
                            target = 100.0 if metric_key == "achieved_rate_percent" else 1.0
                            deviations = [abs(metric_value - target) for metric_value in all_values]
                            fill = _goodness_color(abs(mean - target), deviations)
                        else:
                            all_values = [
                                metric_value
                                for item in runs
                                if (metric_value := _metrics(item)[metric_key]) is not None
                            ]
                            fill = _goodness_color(mean, all_values, higher_is_better=bool(higher_is_better))
                    outline = f'<rect x="{x + 1}" y="{y}" width="{col_width - 3}" height="{row_height - 3}" rx="4" fill="{fill}" stroke="#c9d1df"/>'
                    elements.append(outline)
                    if mean is None:
                        value_text = "—"
                    elif metric_key == "achieved_rate_percent":
                        value_text = f"{mean:.0f}%"
                    elif metric_key == "phase_lag_degrees":
                        value_text = f"{mean:+.2f}"
                    elif metric_key == "amplitude_ratio":
                        value_text = f"{mean:.2f}"
                    else:
                        value_text = f"{mean:.2f}"
                    fail_suffix = f" !{failed_count}" if failed_count else ""
                    elements.append(f'<text x="{x + (col_width - 3) / 2 + 1:.1f}" y="{y + 12}" text-anchor="middle" class="tiny">{value_text}</text>')
                    elements.append(f'<text x="{x + (col_width - 3) / 2 + 1:.1f}" y="{y + 24}" text-anchor="middle" class="tiny">{valid_count}/2{fail_suffix}</text>')
    elements.append(f'<text x="24" y="{height - 15}" class="small">!n 標記：失敗、無效或未執行 run 數。每個 run 的 IMU、CAN 寫入與 Encoder 原始 JSONL 仍保存在封存資料夾。</text>')
    elements.append("</svg>")
    return "\n".join(elements) + "\n"


CSV_FIELDS = (
    "index", "run_id", "repeat", "outcome", "amplitude_deg", "omega_rad_s",
    "update_rate_hz", "achieved_tty_write_rate_hz", "achieved_rate_percent",
    "gyro_tracking_residual_rms_dps", "phase_lag_degrees", "amplitude_ratio",
    "tty_write_success_count", "missed_deadline_slot_count",
    "late_by_at_least_one_period_count", "imu_sample_count", "encoder_sample_count",
    "stop_confirmed", "error", "summary_path",
)


def imu_rate_hz(runs: list[dict[str, Any]]) -> int:
    """Observer stream rate recorded in the archived runs; archives that predate the setting were 52 Hz."""
    for run in runs:
        configuration = run.get("hardware_configuration")
        text = configuration.get("imu_model_and_odr") if isinstance(configuration, dict) else None
        match = re.search(r"about (\d+) Hz", text) if isinstance(text, str) else None
        if match:
            return int(match.group(1))
    return 52


def write_report(
    session_dir: Path,
    output_dir: Path,
    *,
    trusted_manifest_sha256: str | None = None,
) -> dict[str, Any]:
    session_root = session_dir.resolve(strict=True)
    output = output_dir.resolve()
    if output == session_root or session_root in output.parents:
        raise ReportError("report output must be outside the sealed source session")
    final, runs = verify_session(
        session_dir,
        trusted_manifest_sha256=trusted_manifest_sha256,
    )
    output.mkdir(parents=True, exist_ok=False)
    rows: list[dict[str, Any]] = []
    for run in runs:
        summary = run.get("summary") or {}
        fit = summary.get("imu_gyro_tracking_fit") if isinstance(summary, dict) else {}
        fit = fit if isinstance(fit, dict) else {}
        metrics = _metrics(run)
        rows.append({
            "index": run["index"],
            "run_id": run["run_id"],
            "repeat": run["repeat"],
            "outcome": run["outcome"],
            "amplitude_deg": run["amplitude_deg"],
            "omega_rad_s": run["omega_rad_s"],
            "update_rate_hz": run["update_rate_hz"],
            "achieved_tty_write_rate_hz": summary.get("achieved_tty_write_rate_hz"),
            "achieved_rate_percent": metrics["achieved_rate_percent"],
            "gyro_tracking_residual_rms_dps": metrics["residual_rms_dps"],
            "phase_lag_degrees": metrics["phase_lag_degrees"],
            "amplitude_ratio": fit.get("amplitude_ratio"),
            "tty_write_success_count": summary.get("tty_write_success_count"),
            "missed_deadline_slot_count": summary.get("missed_deadline_slot_count"),
            "late_by_at_least_one_period_count": summary.get("late_by_at_least_one_period_count"),
            "imu_sample_count": summary.get("imu_sample_count"),
            "encoder_sample_count": summary.get("encoder_sample_count"),
            "stop_confirmed": (summary.get("stop") or {}).get("confirmed") if isinstance(summary.get("stop"), dict) else None,
            "error": run["error"],
            "summary_path": run.get("summary_path", ""),
        })
    with (output / "gimbal-sine-matrix-runs.csv").open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=CSV_FIELDS)
        writer.writeheader()
        writer.writerows({key: _csv_safe(value) for key, value in row.items()} for row in rows)
    svg_path = output / "gimbal-sine-matrix.svg"
    svg_path.write_text(render_svg(final, runs), encoding="utf-8")
    report = {
        "schema": "pan-tilt-gimbal.sine-matrix-report.v1",
        "session_id": final.get("session_id"),
        "session_state": final.get("state"),
        "planned_runs": len(runs),
        "valid_runs": sum(run["outcome"] == "valid" for run in runs),
        "invalid_or_failed_runs": sum(run["outcome"] not in {"valid", "not_run"} for run in runs),
        "not_run": sum(run["outcome"] == "not_run" for run in runs),
        "incomplete_no_summary": sum(run["outcome"] == "incomplete_no_summary" for run in runs),
        "source_session": str(session_root),
        "source_manifest_sha256": sha256_file(session_root / "manifest.sha256"),
        "archive_trust": "externally_anchored" if trusted_manifest_sha256 else "self_consistent_only",
        "svg": svg_path.name,
        "csv": "gimbal-sine-matrix-runs.csv",
        "notes": [
            "Only outcome=valid runs contribute to cell averages.",
            "Internal checksums establish archive self-consistency, not authenticity; an out-of-band manifest digest is required for external tamper evidence.",
            f"IMU sample frequency is about {imu_rate_hz(runs)} Hz and cannot characterize high-frequency structural vibration.",
        ],
    }
    (output / "report.json").write_text(
        json.dumps(report, ensure_ascii=False, sort_keys=True, indent=2) + "\n",
        encoding="utf-8",
    )
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path, help="sealed session-* directory")
    parser.add_argument("--output", type=Path, help="new, separate report directory")
    parser.add_argument(
        "--trusted-manifest-sha256",
        help="optional 64-hex digest of manifest.sha256 recorded outside the archive",
    )
    args = parser.parse_args()
    output = args.output or args.session.with_name(f"{args.session.name}-report")
    try:
        result = write_report(
            args.session,
            output,
            trusted_manifest_sha256=args.trusted_manifest_sha256,
        )
    except (OSError, ReportError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
