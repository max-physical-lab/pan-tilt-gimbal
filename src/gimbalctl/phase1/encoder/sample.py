"""Validate Phase 1 raw 0x35 sample-envelope fields."""

from __future__ import annotations

import math
from typing import Any

from gimbalctl.can.bus import CanFrame, CanProtocolError, decode_raw_encoder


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
    if not provenance_valid:
        schema_reasons.append("sample has malformed protocol provenance fields")

    poll_requested_at_monotonic_ns = data.get("poll_requested_at_monotonic_ns")
    poll_request_timestamp_invalid = False
    if poll_requested_at_monotonic_ns is not None and (
        not _nonnegative_int(poll_requested_at_monotonic_ns)
        or poll_requested_at_monotonic_ns > (1 << 63) - 1
    ):
        poll_requested_at_monotonic_ns = None
        poll_request_timestamp_invalid = True
        schema_reasons.append("poll request monotonic timestamp is missing or invalid")
    elif source != "poll" and poll_requested_at_monotonic_ns is not None:
        schema_reasons.append("non-poll sample must not have a poll request timestamp")

    frame_hex = data.get("raw_frame_data_hex")
    raw_frame: bytes | None = None
    if not isinstance(frame_hex, str) or len(frame_hex) != 16:
        schema_reasons.append("sample raw_frame_data_hex is missing or malformed")
    else:
        try:
            raw_frame = bytes.fromhex(frame_hex)
        except ValueError:
            schema_reasons.append("sample raw_frame_data_hex is not valid hexadecimal")
    if raw_frame is not None and (len(raw_frame) != 8 or raw_frame[0] != 0x35):
        raw_frame = None
        schema_reasons.append("sample raw frame is not an 8-byte 0x35 response")

    frame_status = "unavailable"
    if raw_frame is not None:
        if node_id is None:
            schema_reasons.append("sample raw frame cannot be validated without a valid node_id")
        else:
            try:
                decoded_counts = decode_raw_encoder(CanFrame(node_id, raw_frame))
            except (CanProtocolError, ValueError) as error:
                frame_status = "invalid"
                schema_reasons.append(f"sample raw 0x35 frame failed MKS validation: {error}")
            else:
                if raw_counts is None:
                    frame_status = "decoded_without_count"
                elif decoded_counts != raw_counts:
                    frame_status = "count_mismatch"
                    schema_reasons.append(
                        "sample raw 0x35 frame decoded counts do not match raw_counts"
                    )
                else:
                    frame_status = "verified"
    if frame_status != "verified" and frame_status != "decoded_without_count":
        raw_counts = None

    return {
        "archive_sequence": archive_sequence,
        "axis": axis,
        "node_id": node_id,
        "sequence": sequence,
        "raw_counts": raw_counts,
        "frame_status": frame_status,
        "source": source,
        "request_sequence": data.get("request_sequence"),
        "poll_requested_at_monotonic_ns": poll_requested_at_monotonic_ns,
        "poll_request_timestamp_invalid": poll_request_timestamp_invalid,
        "monotonic_ns": monotonic_ns,
        "timestamp_problem": timestamp_problem,
        "schema_incomplete": bool(schema_reasons),
        "schema_reasons": schema_reasons,
    }, None
