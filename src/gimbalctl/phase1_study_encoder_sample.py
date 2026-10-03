"""Validate Phase 1 raw 0x35 sample-envelope fields."""

from __future__ import annotations

import math
from typing import Any


SEQUENCE_SEMANTICS = "process_receive_sequence_not_device_frame_sequence"
SIGNED_48_MIN = -(1 << 47)
SIGNED_48_MAX = (1 << 47) - 1
_ALLOWED_SOURCES = {"poll", "auto_return", "unknown", "late_poll_response", "unsolicited"}


def _is_int(value: object) -> bool:
    return type(value) is int


def _nonnegative_int(value: object) -> bool:
    return _is_int(value) and value >= 0


def _finite_number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError:
        return None
    return number if math.isfinite(number) else None


def sample_candidate(row: Any) -> tuple[dict[str, Any] | None, str | None]:
    """Validate an archive row and retain axis/sequence when payload is partial."""

    if not isinstance(row, dict):
        return None, "sample envelope is not an object"
    data = row.get("data")
    if row.get("kind") != "sample" or row.get("name") != "encoder_0x35":
        return None, "sample envelope kind/name is not sample/encoder_0x35"
    if not isinstance(data, dict):
        return None, "sample payload is not an object"

    axis = data.get("axis")
    sequence = data.get("software_receive_sequence")
    if not _is_int(axis) or axis < 1:
        return None, "sample axis is missing or invalid"
    if not _is_int(sequence) or sequence < 1:
        return None, "software_receive_sequence is missing or invalid"

    schema_reasons: list[str] = []
    node_id = data.get("node_id")
    if not _is_int(node_id) or not 0 <= node_id <= 0x7FF:
        node_id = None
        schema_reasons.append("sample node_id is missing or invalid")
    if data.get("software_sequence_semantics") != SEQUENCE_SEMANTICS:
        schema_reasons.append("software receive sequence semantics are missing or unsupported")
    raw_counts = data.get("raw_counts")
    if not _is_int(raw_counts) or not SIGNED_48_MIN <= raw_counts <= SIGNED_48_MAX:
        raw_counts = None
        schema_reasons.append("raw_counts is missing or outside signed 48-bit range")
    source = data.get("source")
    if not isinstance(source, str) or source not in _ALLOWED_SOURCES:
        source = None
        schema_reasons.append("sample source is missing or unsupported")

    archive_sequence = row.get("sequence")
    if not _is_int(archive_sequence) or archive_sequence < 1:
        archive_sequence = None
        schema_reasons.append("archive sequence is missing or invalid")

    monotonic_ns = row.get("monotonic_ns")
    timestamp_problem: str | None = None
    if not _nonnegative_int(monotonic_ns) or monotonic_ns > (1 << 63) - 1:
        monotonic_ns = None
        timestamp_problem = "archive monotonic_ns is missing or invalid"
    received_seconds = _finite_number(data.get("received_at_monotonic_seconds"))
    if received_seconds is None or received_seconds < 0:
        timestamp_problem = "received_at_monotonic_seconds is missing or invalid"
    else:
        scaled_received_ns = received_seconds * 1_000_000_000
        if not math.isfinite(scaled_received_ns):
            timestamp_problem = "received_at_monotonic_seconds is outside the supported range"
        elif monotonic_ns is not None and int(scaled_received_ns) != monotonic_ns:
            timestamp_problem = "payload receive time differs from the envelope monotonic_ns"
    if timestamp_problem is not None:
        monotonic_ns = None
        schema_reasons.append(timestamp_problem)

    period_seconds = _finite_number(data.get("period_seconds"))
    provenance_valid = (
        data.get("request_sequence") is None or _nonnegative_int(data.get("request_sequence"))
    ) and (
        data.get("period_seconds") is None or (period_seconds is not None and period_seconds >= 0)
    ) and _finite_number(data.get("received_at_utc_unix_seconds")) is not None
    frame_hex = data.get("raw_frame_data_hex")
    provenance_valid = provenance_valid and isinstance(frame_hex, str) and len(frame_hex) == 16
    if isinstance(frame_hex, str):
        try:
            raw_frame = bytes.fromhex(frame_hex)
            if len(raw_frame) != 8 or raw_frame[0] != 0x35:
                provenance_valid = False
        except ValueError:
            provenance_valid = False
    if not provenance_valid:
        schema_reasons.append("sample has malformed protocol provenance fields")

    return {
        "archive_sequence": archive_sequence,
        "axis": axis,
        "node_id": node_id,
        "sequence": sequence,
        "raw_counts": raw_counts,
        "source": source,
        "monotonic_ns": monotonic_ns,
        "timestamp_problem": timestamp_problem,
        "schema_incomplete": bool(schema_reasons),
        "schema_reasons": schema_reasons,
    }, None
