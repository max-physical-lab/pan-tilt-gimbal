#!/usr/bin/env python3
"""Summarize archived 0x35 Encoder observations without accessing hardware.

This reader targets ``gimbalctl.sweep.runtime``'s ``encoder.jsonl`` wrapper. It
does not accept 0x31 motion-trace archives and never modifies its input.
Reported rates describe distinct samples present in this archive, not the
motor's complete CAN receive rate.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable

REPORT_SCHEMA = "pan-tilt-gimbal.encoder-observation-report.v1"
MAX_DIAGNOSTICS = 100


def _is_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _finite_number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError:
        return None
    return number if math.isfinite(number) else None


def _valid_monotonic_ns(value: Any) -> int | None:
    if _is_int(value) and 0 <= value <= (1 << 63) - 1:
        return value
    return None


def _summary(values: list[float]) -> dict[str, float | int] | None:
    if not values:
        return None
    ordered = sorted(values)

    def percentile(q: float) -> float:
        location = (len(ordered) - 1) * q
        low = math.floor(location)
        high = math.ceil(location)
        if low == high:
            return ordered[low]
        return ordered[low] + (ordered[high] - ordered[low]) * (location - low)

    return {
        "count": len(ordered),
        "min": ordered[0],
        "mean": statistics.fmean(ordered),
        "p50": percentile(0.50),
        "p95": percentile(0.95),
        "p99": percentile(0.99),
        "max": ordered[-1],
    }


def _new_group(node_id: int | None, source: str | None) -> dict[str, Any]:
    return {
        "node_id": node_id,
        "source": source,
        "rows": 0,
        "valid_sample_rows": 0,
        "unavailable_rows": 0,
        "incomplete_rows": 0,
        "timestamp_invalid_rows": 0,
        "saved_age_invalid_rows": 0,
        "valid_unique_sequences": 0,
        "repeated_observation_rows": 0,
        "stale_observation_rows": 0,
        "saved_sample_age_seconds": [],
        "recomputed_sample_age_seconds": [],
        "age_difference_seconds": [],
        "receive_samples": {},
        "observation_monotonic_ns": [],
    }


def _valid_node_id(row: dict[str, Any]) -> int | None:
    value = row.get("node_id")
    if _is_int(value) and 0 <= value <= 0x7FF:
        return value
    return None


def _valid_sample_identity(row: dict[str, Any]) -> tuple[int, int, str] | None:
    sequence = row.get("raw_encoder_sample_sequence")
    counts = row.get("raw_encoder_counts_0x35")
    source = row.get("raw_encoder_sample_source")
    if not _is_int(sequence) or sequence < 1:
        return None
    if not _is_int(counts):
        return None
    if not isinstance(source, str) or not source.strip():
        return None
    return sequence, counts, source


def _row_diagnostic(
    diagnostics: list[dict[str, Any]],
    *,
    line: int,
    reason: str,
    example_limit: int = MAX_DIAGNOSTICS,
) -> None:
    if len(diagnostics) < example_limit:
        diagnostics.append({"line": line, "reason": reason})


def analyze_rows(rows: Iterable[Any], *, stale_after_ms: float) -> dict[str, Any]:
    """Analyze decoded JSONL rows using only saved observations and timestamps."""

    threshold_ms = _finite_number(stale_after_ms)
    if threshold_ms is None or threshold_ms <= 0:
        raise ValueError("stale_after_ms must be positive and finite")
    threshold_seconds = threshold_ms / 1000.0

    groups: dict[tuple[int | None, str | None], dict[str, Any]] = {}
    node_sequences: dict[int, list[tuple[int, int, int | None, str]]] = defaultdict(list)
    node_sequence_payloads: dict[int, dict[int, tuple[int, int | None, str]]] = defaultdict(dict)
    counts = {
        "input_rows": 0,
        "non_object_rows": 0,
        "incomplete_rows": 0,
        "unavailable_rows": 0,
        "timestamp_invalid_rows": 0,
        "saved_age_invalid_rows": 0,
        "conflicting_duplicate_rows": 0,
        "valid_sample_rows": 0,
    }
    diagnostics: list[dict[str, Any]] = []
    diagnostics_omitted = 0

    def group_for(node_id: int | None, source: str | None) -> dict[str, Any]:
        key = (node_id, source)
        if key not in groups:
            groups[key] = _new_group(node_id, source)
        return groups[key]

    for ordinal, item in enumerate(rows, start=1):
        if isinstance(item, _InputRow):
            line_number, value = item.line_number, item.value
        else:
            line_number, value = ordinal, item
        counts["input_rows"] += 1
        if not isinstance(value, dict):
            counts["non_object_rows"] += 1
            if len(diagnostics) < MAX_DIAGNOSTICS:
                _row_diagnostic(diagnostics, line=line_number, reason="row is not a JSON object")
            else:
                diagnostics_omitted += 1
            continue

        node_id = _valid_node_id(value)
        availability = value.get("raw_encoder_sample_available")
        identity = _valid_sample_identity(value) if availability is True else None
        raw_source = value.get("raw_encoder_sample_source")
        source_value = (
            identity[2]
            if identity is not None
            else raw_source.strip()
            if isinstance(raw_source, str) and raw_source.strip()
            else None
        )
        group = group_for(node_id, source_value)
        group["rows"] += 1

        if availability is False:
            counts["unavailable_rows"] += 1
            group["unavailable_rows"] += 1
            continue
        if availability is not True:
            counts["incomplete_rows"] += 1
            group["incomplete_rows"] += 1
            if len(diagnostics) < MAX_DIAGNOSTICS:
                _row_diagnostic(
                    diagnostics,
                    line=line_number,
                    reason="raw_encoder_sample_available must be a boolean",
                )
            else:
                diagnostics_omitted += 1
            continue
        if node_id is None or identity is None:
            counts["incomplete_rows"] += 1
            group["incomplete_rows"] += 1
            missing = []
            if node_id is None:
                missing.append("node_id")
            if not _is_int(value.get("raw_encoder_sample_sequence")) or value.get(
                "raw_encoder_sample_sequence", 0
            ) < 1:
                missing.append("raw_encoder_sample_sequence")
            if not _is_int(value.get("raw_encoder_counts_0x35")):
                missing.append("raw_encoder_counts_0x35")
            if not isinstance(value.get("raw_encoder_sample_source"), str) or not value.get(
                "raw_encoder_sample_source", ""
            ).strip():
                missing.append("raw_encoder_sample_source")
            reason = "incomplete raw sample fields: " + ", ".join(missing)
            if len(diagnostics) < MAX_DIAGNOSTICS:
                _row_diagnostic(diagnostics, line=line_number, reason=reason)
            else:
                diagnostics_omitted += 1
            continue

        sequence, raw_counts, source = identity
        # Re-key if source was not normalized by the identity parser (it is
        # currently guaranteed to be a non-empty string, kept for clarity).
        group = group_for(node_id, source)
        group["valid_sample_rows"] += 1
        counts["valid_sample_rows"] += 1

        observed_ns_value = value.get("observed_monotonic_ns")
        received_ns_value = value.get("raw_encoder_received_monotonic_ns")
        observed_ns = _valid_monotonic_ns(observed_ns_value)
        received_ns = _valid_monotonic_ns(received_ns_value)
        if observed_ns is not None:
            group["observation_monotonic_ns"].append(observed_ns)

        saved_age = _finite_number(value.get("raw_encoder_age_seconds"))
        if saved_age is not None and saved_age >= 0:
            group["saved_sample_age_seconds"].append(saved_age)
        else:
            if "raw_encoder_age_seconds" in value:
                counts["saved_age_invalid_rows"] += 1
                group["saved_age_invalid_rows"] += 1
                if len(diagnostics) < MAX_DIAGNOSTICS:
                    _row_diagnostic(
                        diagnostics,
                        line=line_number,
                        reason="saved raw_encoder_age_seconds is invalid",
                    )
                else:
                    diagnostics_omitted += 1
            saved_age = None

        recomputed_age: float | None = None
        if observed_ns is not None and received_ns is not None:
            age_ns = observed_ns - received_ns
            if age_ns >= 0:
                recomputed_age = age_ns / 1_000_000_000.0
                group["recomputed_sample_age_seconds"].append(recomputed_age)
                if saved_age is not None:
                    group["age_difference_seconds"].append(recomputed_age - saved_age)

        if observed_ns is None or received_ns is None or (
            observed_ns is not None and received_ns is not None and observed_ns < received_ns
        ):
            counts["timestamp_invalid_rows"] += 1
            group["timestamp_invalid_rows"] += 1
            if len(diagnostics) < MAX_DIAGNOSTICS:
                _row_diagnostic(
                    diagnostics,
                    line=line_number,
                    reason="missing, invalid, or reversed monotonic timestamps",
                )
            else:
                diagnostics_omitted += 1

        age_for_staleness = recomputed_age if recomputed_age is not None else saved_age
        if age_for_staleness is not None and age_for_staleness > threshold_seconds:
            group["stale_observation_rows"] += 1

        by_sequence = group["receive_samples"]
        prior = by_sequence.get(sequence)
        if prior is None:
            by_sequence[sequence] = {
                "sequence": sequence,
                "raw_counts": raw_counts,
                "received_monotonic_ns": received_ns,
                "line": line_number,
            }
        else:
            group["repeated_observation_rows"] += 1

        payload = (raw_counts, received_ns, source)
        prior_payload = node_sequence_payloads[node_id].get(sequence)
        if prior_payload is None:
            node_sequence_payloads[node_id][sequence] = payload
        elif prior_payload != payload:
            counts["conflicting_duplicate_rows"] += 1
            if len(diagnostics) < MAX_DIAGNOSTICS:
                _row_diagnostic(
                    diagnostics,
                    line=line_number,
                    reason=f"node {node_id} sequence {sequence} conflicts with an earlier observation",
                )
            else:
                diagnostics_omitted += 1
        node_sequences[node_id].append((sequence, line_number, received_ns, source))

    groups_report: list[dict[str, Any]] = []
    for key in sorted(groups, key=lambda item: (item[0] is None, item[0] or -1, item[1] or "")):
        group = groups[key]
        samples = sorted(group.pop("receive_samples").values(), key=lambda sample: sample["sequence"])
        group["valid_unique_sequences"] = len(samples)
        timed_unique_samples = [sample for sample in samples if sample["received_monotonic_ns"] is not None]
        group["timed_unique_sequence_count"] = len(timed_unique_samples)
        group["missing_receive_timestamp_count"] = len(samples) - len(timed_unique_samples)
        intervals: list[float] = []
        invalid_receive_intervals = 0
        missing_timestamp_pairs = 0
        for previous, current in zip(samples, samples[1:]):
            previous_ns = previous["received_monotonic_ns"]
            current_ns = current["received_monotonic_ns"]
            if previous_ns is None or current_ns is None:
                missing_timestamp_pairs += 1
                continue
            delta_ns = current_ns - previous_ns
            if delta_ns > 0:
                intervals.append(delta_ns / 1_000_000_000.0)
            else:
                invalid_receive_intervals += 1
        rate_hz = None
        if (
            len(samples) >= 2
            and len(timed_unique_samples) == len(samples)
            and invalid_receive_intervals == 0
            and missing_timestamp_pairs == 0
        ):
            span_ns = samples[-1]["received_monotonic_ns"] - samples[0]["received_monotonic_ns"]
            if span_ns > 0:
                rate_hz = (len(samples) - 1) * 1_000_000_000.0 / span_ns

        observation_times = sorted(set(group.pop("observation_monotonic_ns")))
        observation_rate_hz = None
        if len(observation_times) >= 2 and observation_times[-1] > observation_times[0]:
            observation_rate_hz = (len(observation_times) - 1) * 1_000_000_000.0 / (
                observation_times[-1] - observation_times[0]
            )

        saved_ages = group.pop("saved_sample_age_seconds")
        recomputed_ages = group.pop("recomputed_sample_age_seconds")
        age_differences = group.pop("age_difference_seconds")
        group["archived_observation_intervals_seconds"] = _summary(intervals)
        group["archived_observation_rate_hz"] = rate_hz
        group["sample_age_saved_seconds"] = _summary(saved_ages)
        group["sample_age_recomputed_seconds"] = _summary(recomputed_ages)
        group["recomputed_minus_saved_age_seconds"] = _summary(age_differences)
        group["snapshot_observation_rate_hz"] = observation_rate_hz
        group["invalid_receive_interval_count"] = invalid_receive_intervals
        group["missing_timestamp_interval_pair_count"] = missing_timestamp_pairs
        group["stale_after_ms"] = threshold_ms
        groups_report.append(group)

    node_report: list[dict[str, Any]] = []
    for node_id in sorted(node_sequences):
        encountered: set[int] = set()
        repeated = 0
        backwards = 0
        max_seen: int | None = None
        for sequence, _line, _received_ns, _source in node_sequences[node_id]:
            if sequence in encountered:
                repeated += 1
                continue
            encountered.add(sequence)
            if max_seen is not None and sequence < max_seen:
                backwards += 1
            max_seen = sequence if max_seen is None else max(max_seen, sequence)
        ordered = sorted(encountered)
        gaps = [
            {"after_sequence": left, "before_sequence": right, "unrecorded_count": right - left - 1}
            for left, right in zip(ordered, ordered[1:])
            if right - left > 1
        ]
        node_report.append({
            "node_id": node_id,
            "unique_sequences": len(ordered),
            "repeated_observation_rows": repeated,
            "backwards_sequence_rows": backwards,
            "archive_unrecorded_sequence_count": sum(gap["unrecorded_count"] for gap in gaps),
            "archive_unrecorded_sequence_gaps": gaps,
        })

    return {
        "schema": REPORT_SCHEMA,
        "input_rows": counts["input_rows"],
        "valid_sample_rows": counts["valid_sample_rows"],
        "unavailable_rows": counts["unavailable_rows"],
        "incomplete_rows": counts["incomplete_rows"],
        "non_object_rows": counts["non_object_rows"],
        "timestamp_invalid_rows": counts["timestamp_invalid_rows"],
        "saved_age_invalid_rows": counts["saved_age_invalid_rows"],
        "conflicting_duplicate_rows": counts["conflicting_duplicate_rows"],
        "stale_after_ms": threshold_ms,
        "node_sequence_summaries": node_report,
        "node_source_summaries": groups_report,
        "diagnostics": diagnostics,
        "diagnostics_omitted": diagnostics_omitted,
        "interpretation": {
            "rate": "archived-observation rate from distinct sample sequences; not the true CAN RX rate",
            "sequence_gaps": "sequence values absent from this archive between observed values; not proof of CAN frame loss",
            "stale": "recomputed age is used when valid; otherwise saved sample age is compared with stale_after_ms",
            "motion_trace": "0x31 motion-trace archives are not accepted as 0x35 raw Encoder evidence",
        },
    }


@dataclass(frozen=True)
class _InputRow:
    line_number: int
    value: Any


def read_jsonl(path: Path) -> tuple[list[_InputRow], list[dict[str, Any]], int, int]:
    rows: list[_InputRow] = []
    diagnostics: list[dict[str, Any]] = []
    omitted = 0
    malformed = 0
    with path.open("r", encoding="utf-8") as source:
        for line_number, raw_line in enumerate(source, start=1):
            if not raw_line.strip():
                continue
            try:
                rows.append(_InputRow(line_number, json.loads(raw_line)))
            except json.JSONDecodeError as error:
                malformed += 1
                if len(diagnostics) < MAX_DIAGNOSTICS:
                    diagnostics.append({"line": line_number, "reason": f"invalid JSON: {error.msg}"})
                else:
                    omitted += 1
    return rows, diagnostics, omitted, malformed


def build_report(path: Path, *, stale_after_ms: float) -> dict[str, Any]:
    rows, parse_diagnostics, parse_omitted, malformed_rows = read_jsonl(path)
    for item in rows:
        value = item.value
        if isinstance(value, dict) and "sample_kind" in value and "raw_encoder_sample_available" not in value:
            raise ValueError("0x31 motion-trace JSONL is not a 0x35 raw Encoder archive")
    report = analyze_rows(rows, stale_after_ms=stale_after_ms)
    report["source_file"] = path.name
    report["input_rows"] += malformed_rows
    report["malformed_rows"] = malformed_rows
    combined_diagnostics = sorted(
        parse_diagnostics + report["diagnostics"],
        key=lambda item: item["line"],
    )
    report["diagnostics"] = combined_diagnostics[:MAX_DIAGNOSTICS]
    report["diagnostics_omitted"] = (
        parse_omitted
        + report["diagnostics_omitted"]
        + max(0, len(combined_diagnostics) - MAX_DIAGNOSTICS)
    )
    return report


def render_markdown(report: dict[str, Any]) -> str:
    lines = [
        "# Encoder archive report",
        "",
        f"- Input: `{report.get('source_file', '<rows>')}`",
        f"- Rows: {report['input_rows']} total; {report['valid_sample_rows']} valid samples; "
        f"{report['unavailable_rows']} unavailable; {report['incomplete_rows']} incomplete; "
        f"{report['malformed_rows']} malformed JSON; "
        f"{report['saved_age_invalid_rows']} invalid saved ages",
        f"- Stale threshold: {report['stale_after_ms']:g} ms",
        "",
        "## Per node and source",
        "",
        "| Node | Source | Valid rows | Unavailable | Incomplete | Bad timestamps | Bad ages | "
        "Unique sequences | Timed unique | Missing receive time | Skipped interval pairs | "
        "Repeat rows | Stale rows | "
        "Archived-observation rate (Hz) | Receive interval p50/p95/p99/max (ms) |",
        "|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for item in report["node_source_summaries"]:
        intervals = item["archived_observation_intervals_seconds"]
        interval_text = "unavailable" if intervals is None else "/".join(
            f"{intervals[key] * 1000:.3f}" for key in ("p50", "p95", "p99", "max")
        )
        rate = item["archived_observation_rate_hz"]
        rate_text = "unavailable" if rate is None else f"{rate:.3f}"
        lines.append(
            f"| {item['node_id'] if item['node_id'] is not None else 'unknown'} | "
            f"{item['source'] if item['source'] is not None else 'unavailable'} | "
            f"{item['valid_sample_rows']} | {item['unavailable_rows']} | {item['incomplete_rows']} | "
            f"{item['timestamp_invalid_rows']} | {item['saved_age_invalid_rows']} | "
            f"{item['valid_unique_sequences']} | {item['timed_unique_sequence_count']} | "
            f"{item['missing_receive_timestamp_count']} | {item['missing_timestamp_interval_pair_count']} | "
            f"{item['repeated_observation_rows']} | {item['stale_observation_rows']} | "
            f"{rate_text} | {interval_text} |"
        )

    lines.extend(["", "## Sequence continuity by node", ""])
    if not report["node_sequence_summaries"]:
        lines.append("No valid sequenced raw samples were available.")
    else:
        for node in report["node_sequence_summaries"]:
            lines.append(
                f"- Node {node['node_id']}: {node['unique_sequences']} unique sequences, "
                f"{node['repeated_observation_rows']} repeated observations, "
                f"{node['backwards_sequence_rows']} backwards rows, "
                f"{node['archive_unrecorded_sequence_count']} archive-unrecorded sequence values."
            )
            for gap in node["archive_unrecorded_sequence_gaps"]:
                lines.append(
                    f"  - Archive gap between {gap['after_sequence']} and {gap['before_sequence']}: "
                    f"{gap['unrecorded_count']} sequence value(s) not recorded."
                )

    lines.extend(["", "## Sample age", ""])
    for item in report["node_source_summaries"]:
        saved = item["sample_age_saved_seconds"]
        recomputed = item["sample_age_recomputed_seconds"]
        if saved is None and recomputed is None:
            continue
        def age_text(summary: dict[str, Any] | None) -> str:
            return "unavailable" if summary is None else (
                f"count={summary['count']}, p50={summary['p50'] * 1000:.3f} ms, "
                f"p95={summary['p95'] * 1000:.3f} ms, max={summary['max'] * 1000:.3f} ms"
            )
        lines.append(f"- Node {item['node_id']} / {item['source']}: saved age {age_text(saved)}; recomputed age {age_text(recomputed)}.")

    lines.extend([
        "",
        "## Interpretation limits",
        "",
        "- Rates describe unique 0x35 samples represented in this archive, not the complete CAN receive rate.",
        "- Sequence gaps mean sequence values were not recorded in this archive; they do not prove CAN frame loss.",
        "- Stale rows use the explicit threshold above; recomputed age is used when valid, otherwise saved age is used.",
        "- 0x31 motion-trace `encoder-readbacks.jsonl` files are not inputs to this report.",
        "- Monotonic timestamps are comparable only within the same host boot/session.",
    ])
    if report["diagnostics"]:
        lines.extend(["", "## Input diagnostics", ""])
        for diagnostic in report["diagnostics"]:
            lines.append(f"- Line {diagnostic['line']}: {diagnostic['reason']}")
        if report["diagnostics_omitted"]:
            lines.append(f"- {report['diagnostics_omitted']} further diagnostics omitted.")
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="gimbalctl.sweep.runtime encoder.jsonl")
    parser.add_argument("--stale-after-ms", type=float, required=True)
    parser.add_argument("--format", choices=("markdown", "json"), default="markdown")
    parser.add_argument("--output", type=Path, help="write outside the source directory")
    args = parser.parse_args(argv)
    try:
        source = args.input.resolve(strict=True)
        if not source.is_file():
            raise ValueError(f"input is not a regular file: {source}")
        if args.output is not None:
            output = args.output.resolve()
            if output == source or source.parent == output or source.parent in output.parents:
                raise ValueError("output must be outside the source directory")
        report = build_report(source, stale_after_ms=args.stale_after_ms)
    except (OSError, UnicodeError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2

    rendered = (
        render_markdown(report)
        if args.format == "markdown"
        else json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True)
    )
    try:
        if args.output is None:
            print(rendered, end="")
        else:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(rendered, encoding="utf-8")
    except OSError as error:
        print(f"error: cannot write report: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
