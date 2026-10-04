"""Reduce one axis of raw Phase 1 traces into existing policy inputs.

This module is deliberately an offline evidence boundary. It does not read a
clock, CAN, the API, or a running archive. In particular, the current motion
trace producer does not emit 0x31 read-cycle IDs or sample freshness, nor does
it correlate 0x32 rows by cycle. Such rows therefore remain insufficient; this
reducer never guesses those values from row order or repeated snapshots.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import math
from typing import Any

from .phase1_study_motion_acceptance import (
    ENDPOINT_MAX_SAMPLE_AGE_SECONDS,
    EndpointAxisEvidence,
    EndpointSample,
    MotionAcceptanceEvidence,
    MotionAxis,
)
from .phase1_study_rate_qualification import (
    MAX_ENCODER_AGE_PERIODS,
    QUALIFICATION_UPDATE_RATES_HZ,
    RateQualificationEvidence,
)


WINDOW_SCHEMA = "phase1.evidence-window.v1"


@dataclass(frozen=True, slots=True)
class Phase1AxisEvidenceWindow:
    """One axis' immutable trace window and capture provenance.

    The window-level owner IDs bind traces to the capture envelope; current
    per-row runtime traces do not carry owner IDs. ``settle_rows`` are expected
    to be normalized 0x31 rows containing ``read_cycle_id``, ``is_fresh`` and
    ``sample_age_seconds``. ``speed_rows`` are normalized 0x32 rows carrying
    the same cycle ID. Current snapshots lack these fields and fail closed.
    """

    axis: MotionAxis
    target_rate_hz: int
    maximum_absolute_target_offset_degrees: float
    owner_instance_id: str
    expected_owner_instance_id: str
    path_id: str
    expected_encoder_source: str
    f5_rows: tuple[Mapping[str, Any], ...]
    encoder_0x35_rows: tuple[Mapping[str, Any], ...]
    settle_rows: tuple[Mapping[str, Any], ...]
    speed_rows: tuple[Mapping[str, Any], ...]
    runtime_settled: bool | None
    f5_dropped_rows: int = 0
    encoder_0x35_dropped_rows: int = 0
    settle_dropped_rows: int = 0
    speed_dropped_rows: int = 0
    schema: str = WINDOW_SCHEMA


@dataclass(frozen=True, slots=True)
class Phase1AxisPolicyEvidence:
    """Typed policy inputs plus integrity gaps that explain unavailable data."""

    rate: RateQualificationEvidence
    motion: MotionAcceptanceEvidence
    expected_encoder_source: str
    observed_encoder_sources: tuple[str, ...]
    integrity_gaps: tuple[str, ...]


def reduce_axis_evidence(window: Phase1AxisEvidenceWindow) -> Phase1AxisPolicyEvidence:
    """Convert trace rows into frozen Phase 1 policy input types.

    Any integrity defect invalidates the affected metric family. Endpoint
    feedback requires three contiguous, fresh 0x31 read cycles each joined to
    one 0x32 row with that exact cycle ID.
    """

    if not isinstance(window, Phase1AxisEvidenceWindow):
        raise TypeError("window must be Phase1AxisEvidenceWindow")
    if (
        isinstance(window.target_rate_hz, bool)
        or not isinstance(window.target_rate_hz, int)
        or window.target_rate_hz not in QUALIFICATION_UPDATE_RATES_HZ
    ):
        raise ValueError("target_rate_hz must be one of the frozen qualification rates")
    if not isinstance(window.axis, MotionAxis):
        raise ValueError("axis must identify Pan or Tilt with MotionAxis")
    if not _finite_nonnegative(window.maximum_absolute_target_offset_degrees):
        raise ValueError("maximum target offset must be finite and non-negative")
    if not isinstance(window.expected_encoder_source, str) or window.expected_encoder_source not in {
        "poll",
        "auto_return",
    }:
        raise ValueError("expected_encoder_source must be poll or auto_return")
    gaps: list[str] = []
    envelope_ok = _validate_envelope(window, gaps)

    f5_errors: int | None
    f5_timing: tuple[float | None, float | None, float | None]
    if envelope_ok:
        f5_errors, f5_timing = _reduce_f5(window, gaps)
    else:
        f5_errors, f5_timing = None, (None, None, None)

    if envelope_ok:
        encoder_rate, encoder_age_p95, encoder_gap = _reduce_0x35(window, gaps)
    else:
        encoder_rate, encoder_age_p95, encoder_gap = None, None, None

    motion_axis = _reduce_motion_axis(window, envelope_ok, gaps)
    motion = MotionAcceptanceEvidence(
        runtime_settled=window.runtime_settled if envelope_ok else None,
        f5_write_error_count=f5_errors,
        axes=(motion_axis,),
    )
    rate = RateQualificationEvidence(
        target_rate_hz=window.target_rate_hz,
        moving_f5_average_rate_hz=f5_timing[0],
        write_interval_p95_seconds=f5_timing[1],
        late_interval_ratio=f5_timing[2],
        encoder_rate_hz=encoder_rate,
        encoder_sample_age_p95_seconds=encoder_age_p95,
        maximum_encoder_gap_seconds=encoder_gap,
    )
    observed_sources = tuple(
        sorted(
            {
                source
                for row in window.encoder_0x35_rows
                if isinstance(row, Mapping) and isinstance((source := row.get("source")), str)
            }
        )
    )
    return Phase1AxisPolicyEvidence(
        rate=rate,
        motion=motion,
        expected_encoder_source=window.expected_encoder_source,
        observed_encoder_sources=observed_sources,
        integrity_gaps=tuple(dict.fromkeys(gaps)),
    )


def _validate_envelope(window: Phase1AxisEvidenceWindow, gaps: list[str]) -> bool:
    valid = True
    if window.schema != WINDOW_SCHEMA:
        gaps.append("window_schema_mismatch")
        valid = False
    if not isinstance(window.axis, MotionAxis):
        gaps.append("axis_identity_missing_or_invalid")
        valid = False
    if (
        not isinstance(window.owner_instance_id, str)
        or not window.owner_instance_id
        or window.owner_instance_id != window.expected_owner_instance_id
    ):
        gaps.append("capture_owner_missing_or_mismatch")
        valid = False
    if not isinstance(window.path_id, str) or not window.path_id:
        gaps.append("path_identity_missing")
        valid = False
    if not _finite_nonnegative(window.maximum_absolute_target_offset_degrees):
        gaps.append("maximum_target_offset_invalid")
        valid = False
    if window.runtime_settled is not None and not isinstance(window.runtime_settled, bool):
        gaps.append("runtime_settled_invalid")
        valid = False
    for name in (
        "f5_dropped_rows",
        "encoder_0x35_dropped_rows",
        "settle_dropped_rows",
        "speed_dropped_rows",
    ):
        count = getattr(window, name)
        if isinstance(count, bool) or not isinstance(count, int) or count < 0:
            gaps.append(f"{name}_invalid")
            valid = False
        elif count:
            gaps.append(f"{name}_nonzero")
            valid = False
    for name in ("f5_rows", "encoder_0x35_rows", "settle_rows", "speed_rows"):
        rows = getattr(window, name)
        if not isinstance(rows, tuple) or any(not isinstance(row, Mapping) for row in rows):
            gaps.append(f"{name}_schema_mismatch")
            valid = False
    return valid


def _reduce_f5(
    window: Phase1AxisEvidenceWindow, gaps: list[str]
) -> tuple[int | None, tuple[float | None, float | None, float | None]]:
    rows = window.f5_rows
    errors = 0
    receipt_times: list[float] = []
    invalid = False
    prior_sequence: int | None = None
    for row in rows:
        sequence = row.get("sequence")
        if not _positive_int(sequence):
            gaps.append("f5_sequence_missing_or_invalid")
            invalid = True
        elif prior_sequence is not None and sequence != prior_sequence + 1:
            gaps.append("f5_sequence_gap_or_reorder")
            invalid = True
        if _positive_int(sequence):
            prior_sequence = sequence
        if row.get("path_id") != window.path_id:
            gaps.append("f5_path_identity_mismatch")
            invalid = True
        stale = row.get("stale_generation_at_completion")
        if not isinstance(stale, bool):
            gaps.append("f5_stale_generation_state_missing")
            invalid = True
        elif stale:
            gaps.append("f5_stale_generation")
            invalid = True
        if row.get("hold") is True:
            continue
        status = row.get("write_status")
        if status == "write_error":
            errors += 1
            continue
        if status != "success":
            gaps.append("f5_write_status_missing_or_invalid")
            invalid = True
            continue
        velocity = _finite_number(row.get("velocity_degrees_per_second"))
        if velocity is None:
            gaps.append("f5_planned_velocity_missing_or_invalid")
            invalid = True
            continue
        if velocity == 0.0:
            continue
        if row.get("write_timing_source") != "can_tx_receipt":
            gaps.append("f5_moving_success_without_tx_receipt")
            invalid = True
            continue
        completed = _finite_nonnegative_number(row.get("write_completed_monotonic_seconds"))
        if completed is None:
            gaps.append("f5_tx_receipt_time_missing_or_invalid")
            invalid = True
            continue
        receipt_times.append(completed)

    if len(receipt_times) < 2:
        gaps.append("f5_insufficient_moving_tx_receipts")
        invalid = True
    if len(receipt_times) >= 2 and any(later <= earlier for earlier, later in zip(receipt_times, receipt_times[1:])):
        gaps.append("f5_tx_receipt_time_nonmonotonic")
        invalid = True
    if invalid:
        return None, (None, None, None)

    intervals = [round(later - earlier, 9) for earlier, later in zip(receipt_times, receipt_times[1:])]
    period = 1.0 / window.target_rate_hz
    late_ratio = sum(interval > 1.5 * period for interval in intervals) / len(intervals)
    rate = round((len(receipt_times) - 1) / (receipt_times[-1] - receipt_times[0]), 9)
    return errors, (rate, _percentile95(intervals), late_ratio)


def _reduce_0x35(window: Phase1AxisEvidenceWindow, gaps: list[str]) -> tuple[float | None, float | None, float | None]:
    rows = window.encoder_0x35_rows
    sequences: list[int] = []
    times: list[float] = []
    ages: list[float] = []
    generations: list[int] = []
    sources: set[str] = set()
    invalid = False
    for row in rows:
        if row.get("sample_kind") != "raw_encoder_0x35_telemetry" or row.get("status") != "ok":
            gaps.append("encoder_0x35_schema_or_status_mismatch")
            invalid = True
            continue
        if row.get("planner_feedback") is not False or row.get("position_metrics_available") is not False:
            gaps.append("encoder_0x35_source_semantics_mismatch")
            invalid = True
        source = row.get("source")
        if not isinstance(source, str) or source not in {"poll", "auto_return"}:
            gaps.append("encoder_0x35_source_missing_or_ambiguous")
            invalid = True
        else:
            sources.add(source)
            if source != window.expected_encoder_source:
                gaps.append("encoder_0x35_source_mismatch")
                invalid = True
        sequence = row.get("source_sequence")
        timestamp = _finite_nonnegative_number(row.get("received_at_monotonic_seconds"))
        age = _finite_nonnegative_number(row.get("sample_age_seconds"))
        raw_counts = row.get("raw_encoder_counts_0x35")
        generation = row.get("stream_generation")
        if (
            not _positive_int(sequence)
            or timestamp is None
            or age is None
            or not _is_int(raw_counts)
            or not _is_int(generation)
            or generation < 0
        ):
            gaps.append("encoder_0x35_sample_fields_missing_or_invalid")
            invalid = True
            continue
        sequences.append(sequence)
        times.append(timestamp)
        ages.append(age)
        generations.append(generation)
        if age > MAX_ENCODER_AGE_PERIODS / window.target_rate_hz:
            gaps.append("encoder_0x35_stale_sample")
            invalid = True
    if len(set(generations)) > 1:
        gaps.append("encoder_0x35_stream_generation_mismatch")
        invalid = True
    if len(sources) > 1:
        gaps.append("encoder_0x35_mixed_sources")
        invalid = True
    if len(sequences) < 2:
        gaps.append("encoder_0x35_insufficient_samples")
        invalid = True
    if any(current != previous + 1 for previous, current in zip(sequences, sequences[1:])):
        gaps.append("encoder_0x35_sequence_gap_or_reorder")
        invalid = True
    if any(later <= earlier for earlier, later in zip(times, times[1:])):
        gaps.append("encoder_0x35_receive_time_nonmonotonic")
        invalid = True
    if invalid:
        return None, None, None
    intervals = [round(later - earlier, 9) for earlier, later in zip(times, times[1:])]
    rate = round((len(times) - 1) / (times[-1] - times[0]), 9)
    return rate, _percentile95(ages), max(intervals)


def _reduce_motion_axis(window: Phase1AxisEvidenceWindow, envelope_ok: bool, gaps: list[str]) -> EndpointAxisEvidence:
    if not envelope_ok:
        return EndpointAxisEvidence(
            axis=window.axis,
            maximum_absolute_target_offset_degrees=window.maximum_absolute_target_offset_degrees,
            peak_tracking_error_degrees=None,
            endpoint_samples=(),
        )
    encoder_rows = window.settle_rows
    speed_rows = window.speed_rows
    cycle_errors: list[str] = []
    if not encoder_rows:
        cycle_errors.append("settle_0x31_no_rows")
    if not speed_rows:
        cycle_errors.append("speed_0x32_no_rows")
    encoder_by_cycle: dict[int, Mapping[str, Any]] = {}
    previous_cycle: int | None = None
    previous_timestamp: float | None = None
    tracking_errors: list[float] = []
    for row in encoder_rows:
        if row.get("sample_kind") != "settle_feedback" or row.get("status") != "ok":
            cycle_errors.append("settle_0x31_schema_or_status_mismatch")
            continue
        cycle = row.get("read_cycle_id")
        age = _finite_nonnegative_number(row.get("sample_age_seconds"))
        fresh = row.get("is_fresh")
        error = _finite_number(row.get("tracking_error_degrees"))
        if not _positive_int(cycle) or age is None or not isinstance(fresh, bool) or error is None:
            cycle_errors.append("settle_0x31_cycle_freshness_or_error_missing")
            continue
        if not fresh:
            cycle_errors.append("settle_0x31_stale_sample")
        if age is not None and age > ENDPOINT_MAX_SAMPLE_AGE_SECONDS:
            cycle_errors.append("settle_0x31_sample_age_exceeded")
        timestamp = _finite_nonnegative_number(row.get("monotonic"))
        if timestamp is None:
            cycle_errors.append("settle_0x31_timestamp_missing_or_invalid")
        elif previous_timestamp is not None and timestamp <= previous_timestamp:
            cycle_errors.append("settle_0x31_timestamp_nonmonotonic")
        previous_timestamp = timestamp
        if previous_cycle is not None and cycle != previous_cycle + 1:
            cycle_errors.append("settle_0x31_cycle_gap_or_reorder")
        if cycle in encoder_by_cycle:
            cycle_errors.append("settle_0x31_duplicate_cycle")
        encoder_by_cycle[cycle] = row
        previous_cycle = cycle
        tracking_errors.append(abs(error))

    speed_by_cycle: dict[int, Mapping[str, Any]] = {}
    for row in speed_rows:
        cycle = row.get("read_cycle_id")
        velocity = _finite_number(row.get("velocity_degrees_per_second"))
        if (
            row.get("sample_kind") != "speed_feedback"
            or row.get("status") != "ok"
            or not _positive_int(cycle)
            or velocity is None
        ):
            cycle_errors.append("speed_0x32_kind_cycle_or_velocity_missing")
            continue
        if cycle in speed_by_cycle:
            cycle_errors.append("speed_0x32_duplicate_cycle")
        speed_by_cycle[cycle] = row

    if set(speed_by_cycle) - set(encoder_by_cycle):
        cycle_errors.append("speed_0x32_cycle_unmatched")

    samples: list[EndpointSample] = []
    for cycle, row in encoder_by_cycle.items():
        speed = speed_by_cycle.get(cycle)
        if speed is None:
            cycle_errors.append("speed_0x32_cycle_unmatched")
            continue
        monotonic = _finite_nonnegative_number(row.get("monotonic"))
        error = _finite_number(row.get("tracking_error_degrees"))
        age = _finite_nonnegative_number(row.get("sample_age_seconds"))
        velocity = _finite_number(speed.get("velocity_degrees_per_second"))
        if monotonic is None or error is None or age is None or velocity is None:
            cycle_errors.append("endpoint_0x31_0x32_fields_invalid")
            continue
        samples.append(
            EndpointSample(
                read_cycle_id=cycle,
                monotonic_seconds=monotonic,
                error_degrees=error,
                driver_speed_dps=velocity,
                sample_age_seconds=age,
                is_fresh=row.get("is_fresh") is True,
            )
        )

    if window.settle_dropped_rows or window.speed_dropped_rows:
        cycle_errors.append("endpoint_trace_rows_dropped")
    if cycle_errors:
        gaps.extend(cycle_errors)
        samples = []
    peak = max(tracking_errors) if tracking_errors and not cycle_errors else None
    return EndpointAxisEvidence(
        axis=window.axis,
        maximum_absolute_target_offset_degrees=window.maximum_absolute_target_offset_degrees,
        peak_tracking_error_degrees=peak,
        endpoint_samples=tuple(samples),
    )


def _percentile95(values: list[float]) -> float:
    ordered = sorted(values)
    return ordered[max(0, math.ceil(0.95 * len(ordered)) - 1)]


def _is_int(value: object) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _positive_int(value: object) -> bool:
    return _is_int(value) and value > 0


def _finite_number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _finite_nonnegative_number(value: object) -> float | None:
    number = _finite_number(value)
    return number if number is not None and number >= 0 else None


def _finite_nonnegative(value: object) -> bool:
    number = _finite_number(value)
    return number is not None and number >= 0
