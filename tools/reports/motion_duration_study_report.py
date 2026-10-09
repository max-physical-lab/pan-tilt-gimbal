#!/usr/bin/env -S uv run --script
"""Render a read-only report from a saved motion-duration study archive.

Usage: ``uv run python tools/reports/motion_duration_study_report.py ARCHIVE_DIR``
"""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Mapping
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.motion.studies.archive import build_report  # noqa: E402


def render_markdown(report: Mapping[str, Any]) -> str:
    session = report.get("session", {})
    integrity = report.get("integrity", {})
    if integrity.get("status") == "verified":
        integrity_text = f"verified ({integrity.get('verified_file_count', 0)} artifacts)"
    else:
        integrity_text = "unavailable"
    lines = [
        f"# Motion duration study report — {session.get('session_id') or 'unknown session'}",
        "",
        f"- Archive state: {session.get('archive_state') or 'unavailable'}",
        f"- Integrity: {integrity_text}",
        f"- Groups loaded from: {report.get('groups_source') or 'unavailable'}",
        "",
        "| Group | Phase | Rate (Hz) | Accepted | Move | Path (rad) | Planned (s) | T_ref (s; see JSON provenance) | F5 span (s), axis 1 | Encoder endpoint error (°), axis 1 |",
        "|---|---|---:|---|---:|---:|---:|---:|---:|---:|",
    ]
    for group in report.get("groups", []):
        for move in group.get("moves", []):
            path = move.get("path", {})
            axis = move.get("axes", {}).get("1", {})
            lines.append("| " + " | ".join((
                _cell(group.get("group_id")),
                _cell(group.get("phase")),
                _cell(group.get("update_rate_hz")),
                _cell(group.get("accepted")),
                _cell(move.get("move_index")),
                _metric_cell(path.get("length_radians"), "value"),
                _metric_cell(path.get("planned_duration_seconds"), "value"),
                _metric_cell(path.get("t_ref"), "value_seconds"),
                _metric_cell(axis.get("position_commands", {}).get("stream_span_seconds"), "value"),
                _metric_cell(axis.get("encoder", {}).get("endpoint"), "error_degrees"),
            )) + " |")
    lines.extend(("", "## Notes", "", str(report.get("scope_note", "")), ""))
    warnings = report.get("warnings", [])
    if warnings:
        lines.extend(("## Warnings", ""))
        lines.extend(f"- {warning}" for warning in warnings)
    return "\n".join(lines).rstrip() + "\n"


def _metric_cell(record: Any, field: str) -> str:
    if not isinstance(record, Mapping) or record.get("status") != "available":
        return "unavailable"
    value = record.get(field)
    return "unavailable" if value is None else str(value)


def _cell(value: Any) -> str:
    if value is None:
        return "unavailable"
    return str(value).replace("|", "\\|").replace("\n", " ")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="archived motion-duration session directory")
    parser.add_argument("--format", choices=("markdown", "json"), default="markdown")
    args = parser.parse_args(argv)
    try:
        report = build_report(args.archive)
    except (OSError, ValueError) as exc:
        parser.exit(2, f"error: {exc}\n")
    if args.format == "json":
        sys.stdout.write(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True) + "\n")
    else:
        sys.stdout.write(render_markdown(report))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
