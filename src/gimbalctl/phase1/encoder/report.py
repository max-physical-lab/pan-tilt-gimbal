"""Compose an offline report from a Phase 1 full-frame Encoder archive."""

from __future__ import annotations

from collections import defaultdict
from pathlib import Path
from typing import Any

from gimbalctl.phase1.archive.reader import diagnostic, read_phase1_archive
from gimbalctl.phase1.encoder.metrics import axis_report, sequence_gap_ranges
from gimbalctl.phase1.encoder.sample import SEQUENCE_SEMANTICS, sample_candidate


REPORT_SCHEMA = "pan-tilt-gimbal.phase1-study-encoder-report.v1"


def _gap_report(events: list[tuple[int, Any]]) -> dict[str, Any]:
    ring_events: list[dict[str, Any]] = []
    invalid_ring_events = 0
    archive_incomplete_events: list[dict[str, Any]] = []
    rejected_records = 0
    rejected_samples_by_axis: dict[str, int] = defaultdict(int)
    ring_missing_by_axis: dict[str, int] = defaultdict(int)
    for _line, event in events:
        if not isinstance(event, dict) or event.get("kind") != "event":
            continue
        data = event.get("data")
        if not isinstance(data, dict):
            continue
        if event.get("name") == "encoder_ring_gap":
            axis = data.get("axis")
            start = data.get("missing_sequence_start")
            end = data.get("missing_sequence_end")
            count = data.get("missing_count")
            if (
                not _is_int(axis)
                or axis < 1
                or not _is_int(start)
                or not _is_int(end)
                or not _is_int(count)
                or start < 1
                or end < start
                or count != end - start + 1
                or data.get("software_sequence_semantics") != SEQUENCE_SEMANTICS
            ):
                invalid_ring_events += 1
                continue
            ring_events.append(
                {
                    "axis": axis,
                    "start": start,
                    "end": end,
                    "count": count,
                    "archive_sequence": event.get("sequence"),
                    "monotonic_ns": event.get("monotonic_ns"),
                }
            )
        elif event.get("name") == "encoder_archive_incomplete":
            archive_incomplete_events.append(
                {
                    "archive_sequence": event.get("sequence"),
                    "monotonic_ns": event.get("monotonic_ns"),
                    "failure_type": data.get("failure_type"),
                    "failure_message": data.get("failure_message"),
                    "rejected_record_count": data.get("rejected_record_count"),
                    "unarchived_ring_gap_events": data.get("unarchived_ring_gap_events"),
                    "rejected_samples_by_axis": data.get("rejected_samples_by_axis"),
                    "ring_missing_sequences_by_axis": data.get("ring_missing_sequences_by_axis"),
                }
            )
            if _nonnegative_int(data.get("rejected_record_count")):
                rejected_records += data["rejected_record_count"]
            for field, target in (
                ("rejected_samples_by_axis", rejected_samples_by_axis),
                ("ring_missing_sequences_by_axis", ring_missing_by_axis),
            ):
                reported = data.get(field)
                if isinstance(reported, dict):
                    for axis, count in reported.items():
                        if isinstance(axis, str) and axis.isdigit() and _nonnegative_int(count):
                            target[axis] += count

    counts_by_axis: dict[str, int] = defaultdict(int)
    for record in ring_events:
        counts_by_axis[str(record["axis"])] += record["count"]
    return {
        "explicit_ring_gap_events": ring_events,
        "explicit_ring_gap_count_by_axis": dict(sorted(counts_by_axis.items())),
        "invalid_ring_gap_events": invalid_ring_events,
        "archive_incomplete_event_count": len(archive_incomplete_events),
        "archive_incomplete_events": archive_incomplete_events,
        "archive_rejected_record_count_reported_by_capture": rejected_records,
        "rejected_samples_by_axis_reported_by_capture": dict(sorted(rejected_samples_by_axis.items())),
        "ring_missing_sequences_by_axis_reported_by_capture": dict(sorted(ring_missing_by_axis.items())),
        "meaning": "ring/archive events describe software capture and persistence gaps, not CAN wire loss; event and sequence-gap categories can describe the same missing samples and must not be added together",
    }


def _is_int(value: object) -> bool:
    return type(value) is int


def _nonnegative_int(value: object) -> bool:
    return _is_int(value) and value >= 0


def _archive_sequence_gaps(rows_by_kind: dict[str, list[tuple[int, Any]]]) -> dict[str, Any]:
    sequences: list[int] = []
    invalid = 0
    for rows in rows_by_kind.values():
        for _line, row in rows:
            if not isinstance(row, dict) or not _is_int(row.get("sequence")) or row["sequence"] < 1:
                invalid += 1
            else:
                sequences.append(row["sequence"])
    ordered = sorted(sequences)
    duplicates = len(ordered) - len(set(ordered))
    ranges, missing = sequence_gap_ranges(sorted(set(ordered)))
    return {
        "missing_sequence_count_between_archived_rows": missing,
        "missing_sequence_ranges": ranges,
        "duplicate_archive_sequence_rows": duplicates,
        "rows_without_valid_archive_sequence": invalid,
        "meaning": "archive ingestion sequence holes among readable rows; inspect manifest losses and row diagnostics",
    }


def _degrade_unverified_metrics(axes: dict[str, dict[str, Any]], integrity_status: str) -> None:
    """Prevent unsealed or checksum-invalid files from yielding complete metrics."""

    if integrity_status == "verified":
        return
    for axis in axes.values():
        timing = axis["receive_timing"]["interval_seconds"]
        if timing["percentiles"] is not None:
            timing["status"] = "partial"
        rate = axis["receive_timing"]["archived_observation_rate_hz"]
        if rate["value_hz"] is not None:
            rate["status"] = "partial"
            rate["reason"] = f"archive manifest integrity is {integrity_status}"
        velocity = axis["count_velocity"]
        if velocity["counts_per_second"] is not None:
            velocity["status"] = "partial"
            velocity["reason"] = f"archive manifest integrity is {integrity_status}"


def build_report(archive_directory: Path) -> dict[str, Any]:
    """Build a JSON-serializable report from one Phase 1 evidence directory."""

    root = Path(archive_directory).expanduser()
    if root.is_symlink() or not root.is_dir():
        raise ValueError(f"not an archive directory: {archive_directory}")
    root = root.absolute()
    diagnostics: list[dict[str, Any]] = []
    manifest, rows_by_kind, line_counts, malformed_counts, integrity = read_phase1_archive(
        root, diagnostics
    )

    candidates_by_axis: dict[int, list[dict[str, Any]]] = defaultdict(list)
    incomplete_sample_rows = 0
    invalid_sample_envelopes = 0
    for line, row in rows_by_kind["sample"]:
        candidate, error = sample_candidate(row)
        if candidate is None:
            invalid_sample_envelopes += 1
            diagnostic(diagnostics, "samples.jsonl", line, error or "invalid sample envelope")
            continue
        if candidate["schema_incomplete"]:
            incomplete_sample_rows += 1
            for reason in candidate["schema_reasons"]:
                diagnostic(diagnostics, "samples.jsonl", line, reason)
        candidates_by_axis[candidate["axis"]].append(candidate)

    invalid_event_envelopes = 0
    for line, row in rows_by_kind["event"]:
        if not isinstance(row, dict) or row.get("kind") != "event" or not isinstance(row.get("data"), dict):
            invalid_event_envelopes += 1
            diagnostic(diagnostics, "events.jsonl", line, "event envelope is incomplete or malformed")
        elif not _is_int(row.get("sequence")) or row["sequence"] < 1:
            invalid_event_envelopes += 1
            diagnostic(diagnostics, "events.jsonl", line, "archive sequence is missing or invalid")

    axes = {
        str(axis): axis_report(axis, samples)
        for axis, samples in sorted(candidates_by_axis.items())
    }
    _degrade_unverified_metrics(axes, integrity["status"])
    explicit_gaps = _gap_report(rows_by_kind["event"])
    archive_sequences = _archive_sequence_gaps(rows_by_kind)
    records = manifest.get("records") if isinstance(manifest, dict) else None
    accepted = records.get("accepted") if isinstance(records, dict) else None
    written = records.get("written") if isinstance(records, dict) else None
    accepted_not_written = (
        accepted - written
        if _nonnegative_int(accepted) and _nonnegative_int(written) and accepted >= written
        else None
    )
    accepted_written_difference = (
        accepted - written
        if _nonnegative_int(accepted) and _nonnegative_int(written)
        else None
    )
    archive_status_reasons: list[str] = []
    if integrity["status"] != "verified":
        archive_status_reasons.append(f"manifest and artifact integrity is {integrity['status']}")
    if malformed_counts.get("events.jsonl", 0) or malformed_counts.get("samples.jsonl", 0):
        archive_status_reasons.append("one or more JSONL rows are malformed")
    if invalid_sample_envelopes or incomplete_sample_rows:
        archive_status_reasons.append("one or more Encoder sample rows are invalid or incomplete")
    if invalid_event_envelopes:
        archive_status_reasons.append("one or more event rows are invalid or incomplete")
    if archive_sequences["missing_sequence_count_between_archived_rows"]:
        archive_status_reasons.append("archive ingestion sequence has gaps")
    if explicit_gaps["explicit_ring_gap_events"] or explicit_gaps["archive_incomplete_event_count"]:
        archive_status_reasons.append("capture reported a ring or archive gap")
    if explicit_gaps["invalid_ring_gap_events"]:
        archive_status_reasons.append("one or more ring-gap events have invalid fields")
    if any(axis["software_sequence"]["missing_sequence_count_in_archive"] for axis in axes.values()):
        archive_status_reasons.append("one or more axes have software receive sequence gaps")
    if any(axis["software_sequence"]["duplicate_rows"] for axis in axes.values()):
        archive_status_reasons.append("one or more axes have duplicate software receive sequences")
    archive_status = (
        "unverified"
        if integrity["status"] in {"failed", "unsealed"}
        else "partial"
        if archive_status_reasons
        else "complete"
    )
    return {
        "schema": REPORT_SCHEMA,
        "session": {
            "session_id": manifest.get("session_id") if isinstance(manifest, dict) else None,
            "archive_state": manifest.get("state") if isinstance(manifest, dict) else None,
            "archive_reason": manifest.get("reason") if isinstance(manifest, dict) else None,
            "data_loss_detected": manifest.get("data_loss_detected") if isinstance(manifest, dict) else None,
        },
        "integrity": integrity,
        "archive_evidence": {
            "status": archive_status,
            "reasons": archive_status_reasons,
            "scope": "software archive completeness only; does not prove that the process received every frame sent on CAN",
        },
        "input": {
            "directory": str(root),
            "event_lines": line_counts.get("events.jsonl", 0),
            "sample_lines": line_counts.get("samples.jsonl", 0),
            "malformed_event_rows": malformed_counts.get("events.jsonl", 0),
            "malformed_sample_rows": malformed_counts.get("samples.jsonl", 0),
            "invalid_sample_rows": invalid_sample_envelopes + malformed_counts.get("samples.jsonl", 0),
            "invalid_sample_envelopes": invalid_sample_envelopes,
            "incomplete_sample_rows": incomplete_sample_rows,
            "invalid_event_rows": invalid_event_envelopes + malformed_counts.get("events.jsonl", 0),
        },
        "axes": axes,
        "gaps": {
            "process_receive": {
                "semantics": SEQUENCE_SEMANTICS,
                "per_axis": {axis: values["software_sequence"] for axis, values in axes.items()},
                "explicit_events": explicit_gaps,
            },
            "archive_sequence": {
                **archive_sequences,
                "manifest_accepted_not_written_count": accepted_not_written,
                "manifest_accepted_minus_written_count": accepted_written_difference,
                "manifest_rejected_records": (
                    manifest.get("rejected_records") if isinstance(manifest, dict) else None
                ),
            },
        },
        "diagnostics": diagnostics,
        "scope_note": (
            "All frequencies describe archived software observations. Process sequences are not device counters; "
            "sequence gaps, ring gaps, and archive loss do not by themselves prove CAN packet loss or complete CAN RX rate."
        ),
        "frame_validation_scope": (
            "Raw 0x35 data is checked with the MKS checksum and signed-48 decoder using the archived node_id, "
            "then compared with archived raw_counts. The archive does not include CAN arbitration ID inside "
            "raw_frame_data_hex, so this cannot independently authenticate the sender."
        ),
    }
