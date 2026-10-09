"""Pure mapping from EncoderFeedback snapshots to ordered archive records."""

from __future__ import annotations

from dataclasses import dataclass
import math

from gimbalctl.encoder.feedback_models import EncoderAxisSampleWindow, EncoderSample


@dataclass(frozen=True)
class EncoderCaptureRecord:
    """One timestamped encoder sample or capture-quality event."""

    monotonic_ns: int
    priority: int
    axis: int
    sequence: int
    name: str
    data: dict[str, object]


def records_for_windows(
    windows: tuple[EncoderAxisSampleWindow, ...],
    *,
    observed_at_monotonic_ns: int,
) -> list[EncoderCaptureRecord]:
    """Convert one cross-axis snapshot and mark any ring losses explicitly."""

    records: list[EncoderCaptureRecord] = []
    for window in windows:
        if window.missing_sequences:
            first_missing = window.after_sequence + 1
            last_missing = first_missing + window.missing_sequences - 1
            first_sample = window.samples[0] if window.samples else None
            event_ns = (
                seconds_to_ns(first_sample.received_at_monotonic)
                if first_sample is not None
                else observed_at_monotonic_ns
            )
            records.append(
                EncoderCaptureRecord(
                    monotonic_ns=event_ns,
                    priority=0,
                    axis=window.axis,
                    sequence=first_missing,
                    name="encoder_ring_gap",
                    data={
                        "schema": "phase1.encoder_ring_gap.v1",
                        "axis": window.axis,
                        "node_id": window.node_id,
                        "software_sequence_semantics": "process_receive_sequence_not_device_frame_sequence",
                        "missing_sequence_start": first_missing,
                        "missing_sequence_end": last_missing,
                        "missing_count": window.missing_sequences,
                        "oldest_retained_sequence": window.oldest_sequence,
                        "latest_sequence_at_snapshot": window.latest_sequence,
                        "ring_overwrites_total": window.ring_overwrites,
                    },
                )
            )
        records.extend(sample_record(sample) for sample in window.samples)
    records.sort(key=record_order)
    return records


def sample_record(sample: EncoderSample) -> EncoderCaptureRecord:
    return EncoderCaptureRecord(
        monotonic_ns=seconds_to_ns(sample.received_at_monotonic),
        priority=1,
        axis=sample.axis,
        sequence=sample.sequence,
        name="encoder_0x35",
        data={
            "axis": sample.axis,
            "node_id": sample.node_id,
            "software_receive_sequence": sample.sequence,
            "software_sequence_semantics": "process_receive_sequence_not_device_frame_sequence",
            "raw_counts": sample.raw_counts,
            "source": sample.source,
            "request_sequence": sample.request_sequence,
            "poll_requested_at_monotonic_ns": sample.poll_requested_at_monotonic_ns,
            "period_seconds": sample.period_seconds,
            "received_at_utc_unix_seconds": sample.received_at_utc,
            "received_at_monotonic_seconds": sample.received_at_monotonic,
            "raw_frame_data_hex": sample.raw_frame.data.hex(),
        },
    )


def record_order(record: EncoderCaptureRecord) -> tuple[int, int, int, int]:
    """Order by receive time, then evidence event/sample and axis sequence."""

    return (record.monotonic_ns, record.priority, record.axis, record.sequence)


def seconds_to_ns(seconds: float) -> int:
    if not math.isfinite(seconds) or seconds < 0:
        raise ValueError("monotonic receive timestamp must be non-negative and finite")
    return int(seconds * 1_000_000_000)
