#!/usr/bin/env -S uv run --script
"""Report saved Phase 1 full-frame 0x35 Encoder evidence without hardware access."""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Mapping
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.phase1_study_encoder_report import build_report  # noqa: E402


def render_markdown(report: Mapping[str, Any]) -> str:
    session = report.get("session", {})
    integrity = report.get("integrity", {})
    evidence = report.get("archive_evidence", {})
    input_summary = report.get("input", {})
    lines = [
        f"# Phase 1 Encoder evidence — {session.get('session_id') or 'unknown session'}",
        "",
        f"- Archive state: {session.get('archive_state') or 'unavailable'}",
        f"- File integrity: {integrity.get('status') or 'unavailable'}",
        f"- Archive evidence completeness: {evidence.get('status') or 'unavailable'}",
        f"- Invalid / incomplete sample rows: {input_summary.get('invalid_sample_rows', 0)} / {input_summary.get('incomplete_sample_rows', 0)}",
        "- Rates describe archived software observations, not the complete CAN receive stream.",
        "- Process sequence numbers are assigned by this process; they are not device frame counters.",
        "",
        "| Axis | Node IDs | Samples | RX intervals (status; p50 / p95 / p99 / max ms) | Archived observation rate (Hz; status) | Count velocity (status; p50 / p95 / p99 / max counts/s) | Seq gaps |",
        "|---:|---|---:|---|---:|---|---:|",
    ]
    for axis, values in report.get("axes", {}).items():
        timing = values.get("receive_timing", {}).get("interval_seconds", {})
        timing_percentiles = timing.get("percentiles") or {}
        rate = values.get("receive_timing", {}).get("archived_observation_rate_hz", {})
        velocity = values.get("count_velocity", {}).get("counts_per_second") or {}
        sequence = values.get("software_sequence", {})
        lines.append(
            "| " + " | ".join(
                (
                    str(axis),
                    _cell(values.get("node_ids", [])),
                    str(values.get("rows", 0)),
                    _percentile_cell(timing_percentiles, scale=1000.0, status=timing.get("status")),
                    _metric_cell(rate.get("value_hz"), rate.get("status")),
                    _percentile_cell(velocity, status=values.get("count_velocity", {}).get("status")),
                    str(sequence.get("missing_sequence_count_in_archive", 0)),
                )
            )
            + " |"
        )
    lines.extend(("", "## Matched software poll request-to-receive latency", ""))
    lines.append(
        "Latency uses the matched software poll ticket creation timestamp before bus send and the process RX timestamp. "
        "SERVO42D 0x35 responses carry no query sequence, so this is not a wire-level exact RTT; auto-return samples are excluded."
    )
    lines.append("")
    lines.append("| Axis | Status | Valid matched responses | p50 / p95 / p99 / max (ms) | Missing request timestamps | Request-sequence gaps | Duplicate request sequences |")
    lines.append("|---:|---|---:|---|---:|---:|---:|")
    for axis, values in report.get("axes", {}).items():
        latency = values.get("matched_poll_request_receive_latency", {})
        lines.append(
            "| " + " | ".join(
                (
                    str(axis),
                    str(latency.get("status", "unavailable")),
                    str(latency.get("valid_response_count", 0)),
                    _percentile_cell(latency.get("latency_ms") or {}, status=latency.get("status")),
                    str(latency.get("missing_request_timestamp_rows", 0)),
                    str(latency.get("missing_request_sequence_count_in_archive", 0)),
                    str(latency.get("duplicate_request_sequence_rows", 0)),
                )
            )
            + " |"
        )
    lines.extend(("", "## Capture and archive gaps", ""))
    gaps = report.get("gaps", {})
    process_gaps = gaps.get("process_receive", {}).get("explicit_events", {})
    lines.append(f"- Explicit ring-gap events: {len(process_gaps.get('explicit_ring_gap_events', []))}")
    lines.append(f"- Capture/archive incomplete events: {process_gaps.get('archive_incomplete_event_count', 0)}")
    archive_gaps = gaps.get("archive_sequence", {})
    lines.append(
        "- Missing archive sequence numbers between readable records: "
        f"{archive_gaps.get('missing_sequence_count_between_archived_rows', 0)}"
    )
    lines.append(
        "- Manifest accepted-but-not-written records: "
        f"{archive_gaps.get('manifest_accepted_not_written_count') if archive_gaps.get('manifest_accepted_not_written_count') is not None else 'unavailable'}"
    )
    lines.append("- Sequence and gap evidence describes software capture/persistence, not CAN wire loss; overlapping gap categories must not be summed.")
    for reason in evidence.get("reasons", []):
        lines.append(f"- Archive evidence note: {reason}")
    lines.extend(("", "## Raw frame validation", ""))
    for axis, values in report.get("axes", {}).items():
        statuses = values.get("frame_validation", {}).get("counts_by_status", {})
        lines.append(f"- Axis {axis}: {_cell(statuses)}")
    if report.get("frame_validation_scope"):
        lines.append(f"- {_cell(report['frame_validation_scope'])}")
    diagnostics = report.get("diagnostics", [])
    if diagnostics:
        lines.extend(("", "## Diagnostics", ""))
        lines.extend(
            f"- {item.get('file')}:{item.get('line')}: {item.get('reason')}"
            for item in diagnostics
        )
    return "\n".join(lines).rstrip() + "\n"


def _percentile_cell(
    values: Mapping[str, Any],
    *,
    scale: float = 1.0,
    status: str | None = None,
) -> str:
    fields = ("p50", "p95", "p99", "max")
    if any(values.get(field) is None for field in fields):
        return f"{status}: unavailable" if status else "unavailable"
    summary = " / ".join(f"{float(values[field]) * scale:.3f}" for field in fields)
    return f"{status}: {summary}" if status else summary


def _metric_cell(value: Any, status: Any) -> str:
    if status not in {"available", "partial"} or value is None:
        return "unavailable"
    return f"{status}: {float(value):.3f}"


def _cell(value: Any) -> str:
    if value is None:
        return "unavailable"
    return str(value).replace("|", "\\|").replace("\n", " ")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="Phase 1 encoder-evidence/<session-id> archive directory")
    parser.add_argument("--format", choices=("markdown", "json"), default="markdown")
    args = parser.parse_args(argv)
    try:
        report = build_report(args.archive)
    except (OSError, ValueError) as error:
        parser.exit(2, f"error: {error}\n")
    rendered = (
        json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True) + "\n"
        if args.format == "json"
        else render_markdown(report)
    )
    sys.stdout.write(rendered)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
