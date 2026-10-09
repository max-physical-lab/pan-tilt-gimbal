"""Validate and replay archived Phase 1 evidence windows.

The reader owns archive schema checks, partial-window detection, typed
reconstruction, and reducer replay. It has no archive writer or hardware
responsibility.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import replace
import math
from typing import Any

from gimbalctl.phase1.archive.evidence_schema import (
    ROW_FAMILIES,
    WINDOW_RECORD_NAME,
    WINDOW_ROWS_RECORD_NAME,
    WINDOW_SCHEMA,
    validate_window_id,
)
from gimbalctl.phase1.evidence.reducer import (
    Phase1AxisEvidenceWindow,
    reduce_axis_evidence,
)
from gimbalctl.phase1.evidence.window import (
    Phase1EvidenceWindowBuild,
    Phase1EvidenceWindowRequest,
    TraceProvenance,
)
from gimbalctl.phase1.motion_acceptance import MotionAxis

def replay_phase1_evidence_window(
    window_id: str,
    archive_records: Iterable[Mapping[str, Any] | tuple[int, Any]],
) -> Phase1EvidenceWindowBuild:
    """Rebuild a reducer input from archive records and rerun the reducer.

    Missing/duplicated chunks fail closed as integrity gaps. Malformed record
    schemas raise ``ValueError`` because they cannot be interpreted safely.
    Archive envelopes may be dictionaries or ``(line_number, dictionary)``
    pairs returned by ``read_phase1_archive``; unrelated events/windows are
    ignored.
    """

    validate_window_id(window_id)
    manifests: list[Mapping[str, Any]] = []
    chunks: list[Mapping[str, Any]] = []
    for archived_record in archive_records:
        record = archived_record
        if (
            isinstance(archived_record, tuple)
            and len(archived_record) == 2
            and _nonnegative_int(archived_record[0]) is not None
        ):
            record = archived_record[1]
        if not isinstance(record, Mapping):
            raise ValueError("archive record must be an object")
        name = record.get("name")
        data = record.get("data")
        if name not in {WINDOW_RECORD_NAME, WINDOW_ROWS_RECORD_NAME}:
            continue
        if not isinstance(data, Mapping):
            raise ValueError("evidence window archive data must be an object")
        if data.get("schema") != WINDOW_SCHEMA:
            raise ValueError("evidence window archive schema mismatch")
        if data.get("window_id") != window_id:
            continue
        (manifests if name == WINDOW_RECORD_NAME else chunks).append(data)
    if len(manifests) != 1:
        raise ValueError("archive must contain exactly one manifest for the requested window")

    manifest = manifests[0]
    window_data = manifest.get("window")
    request_data = manifest.get("request")
    provenance_data = manifest.get("source_provenance")
    capture_gaps = manifest.get("capture_integrity_gaps")
    row_counts = manifest.get("row_counts")
    chunk_counts = manifest.get("chunk_counts")
    rows_per_chunk = manifest.get("rows_per_chunk")
    if not isinstance(window_data, Mapping):
        raise ValueError("evidence window manifest is missing window metadata")
    if not isinstance(request_data, Mapping) or not isinstance(provenance_data, Mapping):
        raise ValueError("evidence window manifest is missing capture request/provenance")
    if not _string_list(capture_gaps):
        raise ValueError("evidence window manifest has invalid capture integrity gaps")
    if not isinstance(row_counts, Mapping) or not isinstance(chunk_counts, Mapping):
        raise ValueError("evidence window manifest is missing row/chunk counts")
    if set(row_counts) != set(ROW_FAMILIES) or set(chunk_counts) != set(ROW_FAMILIES):
        raise ValueError("evidence window manifest has unknown or missing row families")
    if (
        isinstance(rows_per_chunk, bool)
        or not isinstance(rows_per_chunk, int)
        or rows_per_chunk < 1
    ):
        raise ValueError("evidence window manifest has invalid rows_per_chunk")

    integrity_gaps: list[str] = list(capture_gaps)
    unknown_families = [
        chunk.get("family")
        for chunk in chunks
        if chunk.get("family") not in ROW_FAMILIES
    ]
    if unknown_families:
        integrity_gaps.append("archive_unknown_row_family")
    rows_by_family: dict[str, tuple[Mapping[str, Any], ...]] = {}
    dropped_by_family: dict[str, int] = {}
    for family in ROW_FAMILIES:
        expected_rows = _nonnegative_int(row_counts.get(family))
        expected_chunks = _nonnegative_int(chunk_counts.get(family))
        if expected_rows is None or expected_chunks is None:
            raise ValueError(f"evidence window manifest has invalid {family} counts")
        family_chunks = [
            _validated_chunk(chunk, family, expected_chunks, expected_rows, rows_per_chunk)
            for chunk in chunks
            if chunk.get("family") == family
        ]
        by_index: dict[int, Mapping[str, Any]] = {}
        family_issue = False
        for chunk in family_chunks:
            index = chunk["chunk_index"]
            assert isinstance(index, int)
            if index in by_index:
                integrity_gaps.append(f"archive_{family}_duplicate_chunk")
                family_issue = True
            by_index[index] = chunk
        if len(by_index) != expected_chunks or set(by_index) != set(range(expected_chunks)):
            integrity_gaps.append(f"archive_{family}_chunk_missing_or_unexpected")
            family_issue = True
        rows: list[Mapping[str, Any]] = []
        for index in range(expected_chunks):
            chunk = by_index.get(index)
            if chunk is None:
                continue
            chunk_rows = chunk["rows"]
            assert isinstance(chunk_rows, list)
            rows.extend(chunk_rows)
        if len(rows) != expected_rows:
            integrity_gaps.append(f"archive_{family}_row_count_mismatch")
            family_issue = True
        rows_by_family[family] = tuple(rows)
        dropped_by_family[family] = int(family_issue or bool(unknown_families))

    for chunk in chunks:
        family = chunk.get("family")
        if family not in ROW_FAMILIES:
            continue
        expected_chunks = _nonnegative_int(chunk_counts.get(family))
        expected_rows = _nonnegative_int(row_counts.get(family))
        assert expected_chunks is not None and expected_rows is not None
        _validated_chunk(chunk, family, expected_chunks, expected_rows, rows_per_chunk)

    window = _restore_window(window_data, rows_by_family)
    request = _request_from_json(request_data)
    source_provenance = _provenance_from_json(provenance_data)
    if (
        request.axis is not window.axis
        or request.target_rate_hz != window.target_rate_hz
        or request.path_id != window.path_id
        or request.expected_owner_instance_id != window.expected_owner_instance_id
        or request.expected_encoder_source != window.expected_encoder_source
        or request.maximum_absolute_target_offset_degrees
        != window.maximum_absolute_target_offset_degrees
        or request.runtime_settled != window.runtime_settled
    ):
        raise ValueError("evidence window request and normalized window metadata disagree")
    integrity_gaps.extend(_revalidate_provenance(request, source_provenance))
    for row in (*window.settle_rows, *window.speed_rows):
        owner_instance_id = row.get("owner_instance_id")
        if owner_instance_id not in (None, request.expected_owner_instance_id):
            integrity_gaps.append("feedback_cycle_owner_mismatch")
    window = replace(
        window,
        f5_dropped_rows=window.f5_dropped_rows + dropped_by_family["f5_rows"],
        encoder_0x35_dropped_rows=(
            window.encoder_0x35_dropped_rows + dropped_by_family["encoder_0x35_rows"]
        ),
        settle_dropped_rows=window.settle_dropped_rows + dropped_by_family["settle_rows"],
        speed_dropped_rows=window.speed_dropped_rows + dropped_by_family["speed_rows"],
    )
    policy = reduce_axis_evidence(window)
    combined_gaps = tuple(
        dict.fromkeys((*integrity_gaps, *policy.integrity_gaps))
    )
    return Phase1EvidenceWindowBuild(
        window=window,
        policy_evidence=policy,
        integrity_gaps=combined_gaps,
        request=request,
        source_provenance=source_provenance,
    )


def _revalidate_provenance(
    request: Phase1EvidenceWindowRequest,
    source_provenance: tuple[tuple[str, TraceProvenance], ...],
) -> tuple[str, ...]:
    gaps: list[str] = []
    anchors: set[str] = set()
    for name, provenance in source_provenance:
        if (
            provenance.owner_start_instance_id != request.expected_owner_instance_id
            or provenance.owner_end_instance_id != request.expected_owner_instance_id
            or provenance.owner_pinned_for_window is not True
        ):
            gaps.append(f"{name}_owner_provenance_unproven_or_changed")
        if not provenance.monotonic_clock_anchor_id:
            gaps.append(f"{name}_monotonic_anchor_missing")
        else:
            anchors.add(provenance.monotonic_clock_anchor_id)
        if provenance.path_id != request.path_id:
            gaps.append(f"{name}_path_identity_mismatch")
        if provenance.reference_generation != request.expected_reference_generation:
            gaps.append(f"{name}_reference_generation_mismatch")
    if len(anchors) != 1:
        gaps.append("cross_trace_monotonic_anchor_mismatch")
    return tuple(gaps)


def _request_from_json(data: Mapping[str, Any]) -> Phase1EvidenceWindowRequest:
    try:
        request = Phase1EvidenceWindowRequest(
            axis=MotionAxis(data["axis"]),
            target_rate_hz=data["target_rate_hz"],
            path_id=data["path_id"],
            expected_reference_generation=data["expected_reference_generation"],
            expected_owner_instance_id=data["expected_owner_instance_id"],
            expected_encoder_source=data["expected_encoder_source"],
            window_start_monotonic_seconds=data["window_start_monotonic_seconds"],
            window_end_monotonic_seconds=data["window_end_monotonic_seconds"],
            maximum_absolute_target_offset_degrees=data[
                "maximum_absolute_target_offset_degrees"
            ],
            runtime_settled=data["runtime_settled"],
        )
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("evidence window archive has invalid request metadata") from error
    if (
        isinstance(request.target_rate_hz, bool)
        or not isinstance(request.target_rate_hz, int)
        or not isinstance(request.expected_reference_generation, int)
        or isinstance(request.expected_reference_generation, bool)
        or request.expected_reference_generation < 0
        or not isinstance(request.path_id, str)
        or not request.path_id
        or not isinstance(request.expected_owner_instance_id, str)
        or not request.expected_owner_instance_id
        or request.expected_encoder_source not in {"poll", "auto_return"}
        or not _finite_number(request.window_start_monotonic_seconds)
        or not _finite_number(request.window_end_monotonic_seconds)
        or request.window_end_monotonic_seconds <= request.window_start_monotonic_seconds
        or not _finite_nonnegative(request.maximum_absolute_target_offset_degrees)
        or (
            request.runtime_settled is not None
            and not isinstance(request.runtime_settled, bool)
        )
    ):
        raise ValueError("evidence window archive has invalid request metadata")
    return request


def _provenance_from_json(
    data: Mapping[str, Any],
) -> tuple[tuple[str, TraceProvenance], ...]:
    expected_sources = ("f5", "encoder_0x35", "settle")
    if set(data) != set(expected_sources):
        raise ValueError("evidence window archive has missing or unknown provenance sources")
    provenance: list[tuple[str, TraceProvenance]] = []
    for name in expected_sources:
        value = data[name]
        if not isinstance(value, Mapping):
            raise ValueError(f"evidence window archive has invalid {name} provenance")
        try:
            source = TraceProvenance(
                owner_start_instance_id=value["owner_start_instance_id"],
                owner_end_instance_id=value["owner_end_instance_id"],
                owner_pinned_for_window=value["owner_pinned_for_window"],
                monotonic_clock_anchor_id=value["monotonic_clock_anchor_id"],
                path_id=value["path_id"],
                reference_generation=value["reference_generation"],
            )
        except KeyError as error:
            raise ValueError(f"evidence window archive has incomplete {name} provenance") from error
        if not (
            _optional_string(source.owner_start_instance_id)
            and _optional_string(source.owner_end_instance_id)
            and _optional_bool(source.owner_pinned_for_window)
            and _optional_string(source.monotonic_clock_anchor_id)
            and _optional_string(source.path_id)
            and _optional_nonnegative_int(source.reference_generation)
        ):
            raise ValueError(f"evidence window archive has invalid {name} provenance")
        provenance.append((name, source))
    return tuple(provenance)


def _validated_chunk(
    chunk: Mapping[str, Any],
    family: str,
    expected_chunk_count: int,
    expected_row_count: int,
    rows_per_chunk: int,
) -> Mapping[str, Any]:
    if (
        chunk.get("schema") != WINDOW_SCHEMA
        or chunk.get("family") != family
        or _nonnegative_int(chunk.get("chunk_index")) is None
        or _nonnegative_int(chunk.get("chunk_count")) != expected_chunk_count
        or _nonnegative_int(chunk.get("first_row_index")) is None
        or not isinstance(chunk.get("rows"), list)
        or any(not isinstance(row, Mapping) for row in chunk["rows"])
    ):
        raise ValueError(f"malformed evidence window {family} chunk")
    index = chunk["chunk_index"]
    first = chunk["first_row_index"]
    chunk_rows = chunk["rows"]
    assert isinstance(index, int) and isinstance(first, int) and isinstance(chunk_rows, list)
    if first != index * rows_per_chunk:
        raise ValueError(f"evidence window {family} chunk has a noncontiguous row offset")
    expected_size = min(rows_per_chunk, max(0, expected_row_count - first))
    if len(chunk_rows) != expected_size:
        raise ValueError(f"evidence window {family} chunk has an unexpected row count")
    return chunk


def _restore_window(
    data: Mapping[str, Any],
    rows_by_family: Mapping[str, tuple[Mapping[str, Any], ...]],
) -> Phase1AxisEvidenceWindow:
    try:
        window = Phase1AxisEvidenceWindow(
            axis=MotionAxis(data["axis"]),
            target_rate_hz=data["target_rate_hz"],
            maximum_absolute_target_offset_degrees=data["maximum_absolute_target_offset_degrees"],
            owner_instance_id=data["owner_instance_id"],
            expected_owner_instance_id=data["expected_owner_instance_id"],
            path_id=data["path_id"],
            expected_encoder_source=data["expected_encoder_source"],
            f5_rows=rows_by_family["f5_rows"],
            encoder_0x35_rows=rows_by_family["encoder_0x35_rows"],
            settle_rows=rows_by_family["settle_rows"],
            speed_rows=rows_by_family["speed_rows"],
            runtime_settled=data["runtime_settled"],
            f5_dropped_rows=data["f5_dropped_rows"],
            encoder_0x35_dropped_rows=data["encoder_0x35_dropped_rows"],
            settle_dropped_rows=data["settle_dropped_rows"],
            speed_dropped_rows=data["speed_dropped_rows"],
            schema=data["schema"],
        )
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("evidence window archive has invalid normalized metadata") from error
    return window


def _nonnegative_int(value: object) -> int | None:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        return None
    return value


def _finite_number(value: object) -> bool:
    return (
        not isinstance(value, bool)
        and isinstance(value, (int, float))
        and math.isfinite(float(value))
    )


def _finite_nonnegative(value: object) -> bool:
    return _finite_number(value) and value >= 0


def _optional_string(value: object) -> bool:
    return value is None or isinstance(value, str)


def _optional_bool(value: object) -> bool:
    return value is None or isinstance(value, bool)


def _optional_nonnegative_int(value: object) -> bool:
    return value is None or _nonnegative_int(value) is not None


def _string_list(value: object) -> bool:
    return isinstance(value, list) and all(isinstance(item, str) for item in value)
