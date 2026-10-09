"""Pure per-axis timing, sequence-gap, and count-slope calculations."""

from __future__ import annotations

import math
import statistics
from collections import defaultdict
from typing import Any

from gimbalctl.phase1.encoder.sample import SEQUENCE_SEMANTICS


def _percentiles(values: list[float]) -> dict[str, float | int] | None:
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


def _ranges_from_gaps(sequences: list[int]) -> tuple[list[dict[str, int]], int]:
    ranges: list[dict[str, int]] = []
    missing_total = 0
    for previous, current in zip(sequences, sequences[1:]):
        if current > previous + 1:
            start = previous + 1
            end = current - 1
            missing_total += end - start + 1
            if len(ranges) < 50:
                ranges.append({"start": start, "end": end, "count": end - start + 1})
    return ranges, missing_total


def sequence_gap_ranges(sequences: list[int]) -> tuple[list[dict[str, int]], int]:
    """Expose range detection for archive-wide and per-axis sequences."""

    return _ranges_from_gaps(sequences)


def axis_report(axis: int, candidates: list[dict[str, Any]]) -> dict[str, Any]:
    """Calculate metrics without substituting bad timestamps or counts."""

    by_sequence: dict[int, list[dict[str, Any]]] = defaultdict(list)
    for sample in candidates:
        by_sequence[sample["sequence"]].append(sample)
    duplicate_rows = sum(len(rows) - 1 for rows in by_sequence.values() if len(rows) > 1)
    conflicted_sequences = sum(
        1
        for rows in by_sequence.values()
        if len({(row["raw_counts"], row["monotonic_ns"]) for row in rows}) > 1
    )
    unique_samples = [rows[0] for _sequence, rows in sorted(by_sequence.items()) if len(rows) == 1]
    sequences = sorted(by_sequence)
    sequence_gaps, missing_sequences = _ranges_from_gaps(sequences)
    ingestion_order = [sample["sequence"] for sample in candidates]
    out_of_order_steps = sum(
        current <= previous for previous, current in zip(ingestion_order, ingestion_order[1:])
    )

    valid_intervals: list[float] = []
    count_velocities: list[float] = []
    timestamp_invalid = sum(sample["monotonic_ns"] is None for sample in unique_samples)
    timestamp_invalid_rows = sum(sample["monotonic_ns"] is None for sample in candidates)
    schema_incomplete = any(sample["schema_incomplete"] for sample in unique_samples)
    duplicate_timestamps = 0
    nonmonotonic_timestamps = 0
    invalid_interval_count = 0
    invalid_velocity_count = 0
    interval_sequence_gaps = 0
    for previous, current in zip(unique_samples, unique_samples[1:]):
        if current["sequence"] > previous["sequence"] + 1:
            interval_sequence_gaps += 1
        earlier = previous["monotonic_ns"]
        later = current["monotonic_ns"]
        if earlier is None or later is None:
            invalid_interval_count += 1
            invalid_velocity_count += 1
            continue
        if later == earlier:
            duplicate_timestamps += 1
            invalid_interval_count += 1
            invalid_velocity_count += 1
            continue
        if later < earlier:
            nonmonotonic_timestamps += 1
            invalid_interval_count += 1
            invalid_velocity_count += 1
            continue
        delta_seconds = (later - earlier) / 1_000_000_000.0
        valid_intervals.append(delta_seconds)
        if not _is_int(previous["raw_counts"]) or not _is_int(current["raw_counts"]):
            invalid_velocity_count += 1
            continue
        delta_counts = current["raw_counts"] - previous["raw_counts"]
        count_velocities.append(delta_counts / delta_seconds)

    all_timestamps_strict = (
        len(unique_samples) >= 2
        and timestamp_invalid == 0
        and duplicate_timestamps == 0
        and nonmonotonic_timestamps == 0
        and len(valid_intervals) == len(unique_samples) - 1
    )
    if not all_timestamps_strict or duplicate_rows:
        reason = "fewer than two unambiguous, strictly increasing receive timestamps"
        if duplicate_rows:
            reason = "duplicate software receive sequences make the archive sample set ambiguous"
        archived_rate = {"status": "unavailable", "value_hz": None, "reason": reason}
    else:
        span = (unique_samples[-1]["monotonic_ns"] - unique_samples[0]["monotonic_ns"]) / 1_000_000_000.0
        archived_rate = {
            "status": "partial"
            if missing_sequences or any(sample["schema_incomplete"] for sample in unique_samples)
            else "available",
            "value_hz": (len(unique_samples) - 1) / span if span > 0 else None,
            "reason": "process sequence or sample-field gaps exist"
            if missing_sequences or any(sample["schema_incomplete"] for sample in unique_samples)
            else None,
        }

    interval_status = "unavailable" if not valid_intervals else (
        "partial"
        if invalid_interval_count or missing_sequences or schema_incomplete or duplicate_rows
        else "available"
    )
    velocity_status = "unavailable" if not count_velocities else (
        "partial"
        if invalid_velocity_count or missing_sequences or schema_incomplete or duplicate_rows
        else "available"
    )
    nodes = sorted({sample["node_id"] for sample in candidates if _is_int(sample["node_id"])})
    sources: dict[str, int] = defaultdict(int)
    frame_statuses: dict[str, int] = defaultdict(int)
    for sample in candidates:
        if isinstance(sample["source"], str):
            sources[sample["source"]] += 1
        frame_statuses[sample["frame_status"]] += 1
    count_velocity_report = {
        "status": velocity_status,
        "valid_intervals": len(count_velocities),
        "unavailable_intervals": invalid_velocity_count,
        "sequence_gap_spanning_intervals": interval_sequence_gaps,
        "counts_per_second": _percentiles(count_velocities),
        "conversion": "raw 0x35 count difference / receive-time difference; reports motor-encoder counts/s only",
        "method": "endpoint average slope between adjacent archived samples; not instantaneous velocity",
        "reason": None if count_velocities else "no adjacent archived samples have valid counts and increasing timestamps",
    }
    return {
        "axis": axis,
        "node_ids": nodes,
        "sources": dict(sorted(sources.items())),
        "rows": len(candidates),
        "invalid_or_incomplete_rows": sum(sample["schema_incomplete"] for sample in candidates),
        "schema_incomplete_unique_samples": sum(sample["schema_incomplete"] for sample in unique_samples),
        "invalid_timestamp_rows": timestamp_invalid_rows,
        "frame_validation": {
            "counts_by_status": dict(sorted(frame_statuses.items())),
            "meaning": (
                "MKS 0x35 checksum and decoded signed-48 value are checked against archived raw_counts "
                "using the archived node_id; raw frame data does not independently authenticate the CAN sender"
            ),
        },
        "software_sequence": {
            "semantics": SEQUENCE_SEMANTICS,
            "unique_sequences": len(sequences),
            "duplicate_rows": duplicate_rows,
            "conflicted_duplicate_sequences": conflicted_sequences,
            "missing_sequence_count_in_archive": missing_sequences,
            "missing_sequence_ranges": sequence_gaps,
            "nonincreasing_ingestion_steps": out_of_order_steps,
            "meaning": "software-assigned receive samples absent from this archive; not a device counter or proof of CAN loss",
        },
        "receive_timing": {
            "interval_seconds": {
                "status": interval_status,
                "valid_intervals": len(valid_intervals),
                "unavailable_intervals": invalid_interval_count,
                "duplicate_timestamp_pairs": duplicate_timestamps,
                "nonmonotonic_timestamp_pairs": nonmonotonic_timestamps,
                "ambiguous_duplicate_sequences_excluded": duplicate_rows,
                "sequence_gap_spanning_intervals": interval_sequence_gaps,
                "percentiles": _percentiles(valid_intervals),
            },
            "archived_observation_rate_hz": archived_rate,
            "scope": "rate of distinct archived process observations only; not complete CAN receive frequency",
        },
        "count_velocity": count_velocity_report,
        "matched_poll_request_receive_latency": poll_request_receive_latency_report(candidates),
    }


def poll_request_receive_latency_report(candidates: list[dict[str, Any]]) -> dict[str, Any]:
    """Summarize matched software poll request-to-receive latency.

    Request sequence is assigned only to the one outstanding poll ticket consumed
    by the RX dispatcher. Duplicate archived request sequences are ambiguous and
    excluded. Missing timestamps in older archives remain compatible, but cannot
    contribute latency samples.
    """

    poll_rows = [sample for sample in candidates if sample["source"] == "poll"]
    non_poll_timestamps = sum(
        sample["source"] != "poll" and sample["poll_requested_at_monotonic_ns"] is not None
        for sample in candidates
    )
    by_request_sequence: dict[int, list[dict[str, Any]]] = defaultdict(list)
    missing_request_sequence = 0
    for sample in poll_rows:
        request_sequence = sample["request_sequence"]
        if not _is_int(request_sequence) or request_sequence < 1:
            missing_request_sequence += 1
            continue
        by_request_sequence[request_sequence].append(sample)

    duplicate_request_sequence_count = sum(len(rows) > 1 for rows in by_request_sequence.values())
    ambiguous_request_rows = sum(len(rows) for rows in by_request_sequence.values() if len(rows) > 1)
    conflicted_sequences = sum(
        1
        for rows in by_request_sequence.values()
        if len({(row["poll_requested_at_monotonic_ns"], row["monotonic_ns"]) for row in rows}) > 1
    )
    unique_rows = [
        rows[0]
        for _sequence, rows in sorted(by_request_sequence.items())
        if len(rows) == 1
    ]
    request_sequences = sorted(by_request_sequence)
    missing_ranges, missing_total = _ranges_from_gaps(request_sequences)
    valid_latencies_ms: list[float] = []
    missing_request_timestamp = 0
    invalid_request_timestamp = 0
    missing_receive_timestamp = 0
    nonmonotonic_pairs = 0
    for sample in unique_rows:
        request_ns = sample["poll_requested_at_monotonic_ns"]
        response_ns = sample["monotonic_ns"]
        if request_ns is None:
            if sample["poll_request_timestamp_invalid"]:
                invalid_request_timestamp += 1
            else:
                missing_request_timestamp += 1
            continue
        if response_ns is None:
            missing_receive_timestamp += 1
            continue
        if request_ns >= response_ns:
            nonmonotonic_pairs += 1
            continue
        valid_latencies_ms.append((response_ns - request_ns) / 1_000_000.0)

    excluded_count = (
        missing_request_sequence
        + ambiguous_request_rows
        + missing_request_timestamp
        + invalid_request_timestamp
        + missing_receive_timestamp
        + nonmonotonic_pairs
    )
    has_gaps = bool(missing_total)
    if not valid_latencies_ms:
        status = "unavailable"
        reason = "no uniquely matched poll response has valid request and receive monotonic timestamps"
    elif excluded_count or has_gaps or non_poll_timestamps:
        status = "partial"
        reason = "poll request sequence or timestamp evidence is incomplete or ambiguous"
    else:
        status = "available"
        reason = None
    return {
        "status": status,
        "valid_response_count": len(valid_latencies_ms),
        "poll_sample_count": len(poll_rows),
        "latency_ms": _percentiles(valid_latencies_ms),
        "missing_request_sequence_rows": missing_request_sequence,
        "missing_request_timestamp_rows": missing_request_timestamp,
        "invalid_request_timestamp_rows": invalid_request_timestamp,
        "missing_receive_timestamp_rows": missing_receive_timestamp,
        "nonmonotonic_timestamp_pairs": nonmonotonic_pairs,
        "duplicate_request_sequences": duplicate_request_sequence_count,
        "duplicate_request_sequence_rows": ambiguous_request_rows,
        "conflicted_duplicate_request_sequences": conflicted_sequences,
        "missing_request_sequence_count_in_archive": missing_total,
        "missing_request_sequence_ranges": missing_ranges,
        "non_poll_rows_with_request_timestamp": non_poll_timestamps,
        "reason": reason,
        "scope": (
            "matched software poll ticket creation timestamp before bus send to process RX timestamp; "
            "not wire-level exact RTT because 0x35 carries no query sequence; excludes auto-return and ambiguous matches"
        ),
    }


def _is_int(value: object) -> bool:
    return type(value) is int
