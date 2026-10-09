"""Append normalized Phase 1 evidence windows to an existing archive sink.

The writer owns record encoding and bounded append-only storage. Window
validation and reducer replay live in the paired archive reader module.
"""

from __future__ import annotations

from collections.abc import Mapping
import math
from typing import Any, Protocol

from gimbalctl.phase1.archive.evidence_schema import (
    DEFAULT_ROWS_PER_CHUNK,
    ROW_FAMILIES,
    WINDOW_RECORD_NAME,
    WINDOW_ROWS_RECORD_NAME,
    WINDOW_SCHEMA,
    validate_window_id,
)
from gimbalctl.phase1.evidence.window import (
    Phase1EvidenceWindowBuild,
    Phase1EvidenceWindowRequest,
    TraceProvenance,
)


class EvidenceSampleWriter(Protocol):
    """Minimal append-only sample sink implemented by the evidence session."""

    def append_sample(
        self, name: str, *, monotonic_ns: int, data: dict[str, object]
    ) -> int: ...


def archive_phase1_evidence_window(
    writer: EvidenceSampleWriter,
    build: Phase1EvidenceWindowBuild,
    *,
    window_id: str,
    archived_at_monotonic_ns: int,
    rows_per_chunk: int = DEFAULT_ROWS_PER_CHUNK,
) -> tuple[int, ...]:
    """Append one normalized evidence window and its row chunks.

    The manifest is appended first. A failed/partial append therefore remains
    detectable during replay because its declared chunk inventory will not be
    present. The archive timestamp records when the captured window was
    committed; each source row retains its own measurement timestamp.
    """

    if not isinstance(build, Phase1EvidenceWindowBuild):
        raise TypeError("build must be Phase1EvidenceWindowBuild")
    validate_window_id(window_id)
    _validate_monotonic_ns(archived_at_monotonic_ns)
    if (
        isinstance(rows_per_chunk, bool)
        or not isinstance(rows_per_chunk, int)
        or rows_per_chunk < 1
    ):
        raise ValueError("rows_per_chunk must be a positive integer")

    window = build.window
    if not isinstance(build.request, Phase1EvidenceWindowRequest):
        raise ValueError("evidence window build must retain its original request")
    provenance_by_source = dict(build.source_provenance)
    expected_sources = ("f5", "encoder_0x35", "settle")
    if tuple(name for name, _ in build.source_provenance) != expected_sources or any(
        not isinstance(value, TraceProvenance) for value in provenance_by_source.values()
    ):
        raise ValueError("evidence window build must retain all source provenance")
    rows_by_family = {
        "f5_rows": window.f5_rows,
        "encoder_0x35_rows": window.encoder_0x35_rows,
        "settle_rows": window.settle_rows,
        "speed_rows": window.speed_rows,
    }
    chunks_by_family = {
        family: (len(rows) + rows_per_chunk - 1) // rows_per_chunk
        for family, rows in rows_by_family.items()
    }
    metadata = {
        "schema": WINDOW_SCHEMA,
        "window_id": window_id,
        "window": {
            "schema": window.schema,
            "axis": window.axis.value,
            "target_rate_hz": window.target_rate_hz,
            "maximum_absolute_target_offset_degrees": window.maximum_absolute_target_offset_degrees,
            "owner_instance_id": window.owner_instance_id,
            "expected_owner_instance_id": window.expected_owner_instance_id,
            "path_id": window.path_id,
            "expected_encoder_source": window.expected_encoder_source,
            "runtime_settled": window.runtime_settled,
            "f5_dropped_rows": window.f5_dropped_rows,
            "encoder_0x35_dropped_rows": window.encoder_0x35_dropped_rows,
            "settle_dropped_rows": window.settle_dropped_rows,
            "speed_dropped_rows": window.speed_dropped_rows,
        },
        "request": _request_to_json(build.request),
        "source_provenance": {
            name: _provenance_to_json(provenance_by_source[name])
            for name in ("f5", "encoder_0x35", "settle")
        },
        # The request window describes moving F5/0x35 capture. Paired settle
        # cycles can occur later because the control loop deliberately avoids
        # synchronous reads during the trajectory. Preserve both measured
        # intervals explicitly in the append-only v1 manifest.
        "phase_timing": _phase_timing(window),
        "capture_integrity_gaps": list(build.integrity_gaps),
        "row_counts": {family: len(rows) for family, rows in rows_by_family.items()},
        "chunk_counts": chunks_by_family,
        "rows_per_chunk": rows_per_chunk,
    }
    _ensure_json_value(metadata)

    sequences = [
        writer.append_sample(
            WINDOW_RECORD_NAME,
            monotonic_ns=archived_at_monotonic_ns,
            data=metadata,
        )
    ]
    for family in ROW_FAMILIES:
        rows = rows_by_family[family]
        chunk_count = chunks_by_family[family]
        for chunk_index in range(chunk_count):
            first = chunk_index * rows_per_chunk
            chunk_rows = rows[first : first + rows_per_chunk]
            data: dict[str, object] = {
                "schema": WINDOW_SCHEMA,
                "window_id": window_id,
                "family": family,
                "chunk_index": chunk_index,
                "chunk_count": chunk_count,
                "first_row_index": first,
                "rows": [_ensure_json_value(row) for row in chunk_rows],
            }
            sequences.append(
                writer.append_sample(
                    WINDOW_ROWS_RECORD_NAME,
                    monotonic_ns=archived_at_monotonic_ns,
                    data=data,
                )
            )
    return tuple(sequences)


def _phase_timing(window: Any) -> dict[str, object]:
    moving_times = [
        _finite_row_time(row, "write_completed_monotonic_seconds", "attempt_completed_monotonic_seconds")
        for row in window.f5_rows
        if row.get("hold") is not True
        and row.get("write_status") == "success"
        and row.get("velocity_degrees_per_second") != 0
    ]
    moving_times = [value for value in moving_times if value is not None]
    settle_times = [
        value
        for row in window.settle_rows
        if (value := _finite_row_time(row, "monotonic")) is not None
    ]
    return {
        "moving_f5_receipt_start_monotonic_seconds": min(moving_times) if moving_times else None,
        "moving_f5_receipt_end_monotonic_seconds": max(moving_times) if moving_times else None,
        "post_motion_0x31_start_monotonic_seconds": min(settle_times) if settle_times else None,
        "post_motion_0x31_end_monotonic_seconds": max(settle_times) if settle_times else None,
    }


def _finite_row_time(row: Mapping[str, Any], primary: str, fallback: str | None = None) -> float | None:
    value = row.get(primary)
    if value is None and fallback is not None:
        value = row.get(fallback)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _request_to_json(request: Phase1EvidenceWindowRequest) -> dict[str, object]:
    return {
        "axis": request.axis.value,
        "target_rate_hz": request.target_rate_hz,
        "path_id": request.path_id,
        "expected_reference_generation": request.expected_reference_generation,
        "expected_owner_instance_id": request.expected_owner_instance_id,
        "expected_encoder_source": request.expected_encoder_source,
        "window_start_monotonic_seconds": request.window_start_monotonic_seconds,
        "window_end_monotonic_seconds": request.window_end_monotonic_seconds,
        "maximum_absolute_target_offset_degrees": request.maximum_absolute_target_offset_degrees,
        "runtime_settled": request.runtime_settled,
    }


def _provenance_to_json(provenance: TraceProvenance) -> dict[str, object]:
    return {
        "owner_start_instance_id": provenance.owner_start_instance_id,
        "owner_end_instance_id": provenance.owner_end_instance_id,
        "owner_pinned_for_window": provenance.owner_pinned_for_window,
        "monotonic_clock_anchor_id": provenance.monotonic_clock_anchor_id,
        "path_id": provenance.path_id,
        "reference_generation": provenance.reference_generation,
    }


def _ensure_json_value(value: Any) -> Any:
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("evidence window cannot archive non-finite numbers")
        return value
    if isinstance(value, Mapping):
        if any(not isinstance(key, str) for key in value):
            raise ValueError("evidence window archive object keys must be strings")
        return {key: _ensure_json_value(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_ensure_json_value(item) for item in value]
    raise ValueError(f"unsupported evidence window archive value: {type(value).__name__}")


def _validate_monotonic_ns(value: object) -> None:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError("archived_at_monotonic_ns must be a non-negative integer")
