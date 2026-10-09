"""Build the frozen Phase 1 reducer input from immutable trace snapshots.

Responsibility map:

* ``PositionSendTrace`` owns F5 attempt/write receipt rows and sequence/drop
  accounting. This adapter only copies rows into the candidate time window.
* ``EncoderFeedback.samples_since_sequences`` owns raw 0x35 per-axis samples
  and software receive-sequence loss. Device frames do not contain a sequence.
* ``MotionRuntime.feedback_cycle_snapshot`` owns paired 0x31/0x32 read cycles;
  settle/speed traces contribute the planner error and platform-speed values.
* ``gimbalctl.phase1.evidence.reducer`` remains the sole owner of qualification and
  endpoint policy. This module only normalizes source schemas, checks the
  capture envelope, and reports why a candidate window is incomplete.

The live API currently does not expose a common monotonic-clock anchor,
reference-generation envelope, or a pinned owner identity over the entire
capture. F5 and raw 0x35 rows also have no row-level CAN-owner ID. Therefore a
caller must supply these provenance facts from a capture coordinator; the
builder will fail closed when they are absent. Existing settle-only traces
cannot stand in for the moving F5/0x35 window.

``EncoderSample`` itself has no age or stream-generation field. The caller
must join it by software sequence to the existing motion telemetry row and
provide both values in ``sample_metadata_by_sequence``. A capture-end age
must not be applied retroactively to old samples.

The F5 row's ``generation`` is the motion-command invalidation generation,
not a captured-reference epoch. It is checked for consistency within the
candidate path, while the independent reference generation must come from the
capture envelope. The two values are never equated.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import math
from typing import Any

from gimbalctl.encoder.feedback import EncoderAxisSampleWindow
from gimbalctl.motion.feedback_cycle import MotionFeedbackCycle, MotionReadbackCycleStatus
from gimbalctl.phase1.evidence.reducer import (
    Phase1AxisEvidenceWindow,
    Phase1AxisPolicyEvidence,
    reduce_axis_evidence,
)
from gimbalctl.phase1.motion_acceptance import MotionAxis
from gimbalctl.phase1.rate.qualification import QUALIFICATION_UPDATE_RATES_HZ


@dataclass(frozen=True, slots=True)
class TraceProvenance:
    """Capture facts that source rows do not all carry themselves."""

    owner_start_instance_id: str | None
    owner_end_instance_id: str | None
    owner_pinned_for_window: bool | None
    monotonic_clock_anchor_id: str | None
    path_id: str | None
    reference_generation: int | None


@dataclass(frozen=True, slots=True)
class F5TraceSnapshot:
    axis: MotionAxis
    provenance: TraceProvenance
    after_sequence: int
    first_available_sequence: int | None
    latest_sequence: int
    dropped_rows_in_window: int | None
    rows: tuple[Mapping[str, Any], ...]


@dataclass(frozen=True, slots=True)
class RawEncoderSnapshot:
    axis: MotionAxis
    provenance: TraceProvenance
    sample_window: EncoderAxisSampleWindow
    observed_at_monotonic_seconds: float | None
    sample_metadata_by_sequence: Mapping[int, "EncoderSampleMetadata"] | None


@dataclass(frozen=True, slots=True)
class EncoderSampleMetadata:
    """Per-row values copied from the existing motion telemetry trace."""

    stream_generation: int
    sample_age_seconds: float


@dataclass(frozen=True, slots=True)
class SettleCycleSnapshot:
    axis: MotionAxis
    provenance: TraceProvenance
    after_read_cycle_id: int
    first_available_read_cycle_id: int | None
    latest_read_cycle_id: int
    dropped_cycles_in_window: int | None
    cycles: tuple[MotionFeedbackCycle, ...]
    settle_rows: tuple[Mapping[str, Any], ...]
    speed_rows: tuple[Mapping[str, Any], ...]


@dataclass(frozen=True, slots=True)
class Phase1EvidenceWindowRequest:
    axis: MotionAxis
    target_rate_hz: int
    path_id: str
    expected_reference_generation: int
    expected_owner_instance_id: str
    expected_encoder_source: str
    window_start_monotonic_seconds: float
    window_end_monotonic_seconds: float
    maximum_absolute_target_offset_degrees: float
    runtime_settled: bool | None


@dataclass(frozen=True, slots=True)
class Phase1EvidenceWindowBuild:
    window: Phase1AxisEvidenceWindow
    policy_evidence: Phase1AxisPolicyEvidence
    integrity_gaps: tuple[str, ...]
    request: Phase1EvidenceWindowRequest | None = None
    source_provenance: tuple[tuple[str, TraceProvenance], ...] = ()

    @property
    def complete(self) -> bool:
        return not self.integrity_gaps

    @property
    def status(self) -> str:
        return "complete" if self.complete else "insufficient"


def build_phase1_evidence_window(
    request: Phase1EvidenceWindowRequest,
    *,
    f5: F5TraceSnapshot,
    raw_encoder: RawEncoderSnapshot,
    settle: SettleCycleSnapshot,
) -> Phase1EvidenceWindowBuild:
    """Normalize source snapshots and reduce one candidate axis window.

    The function is deterministic and performs no I/O or clock reads. Missing
    provenance, incomplete source coverage, sequence loss, or an unpaired
    cycle is returned as an auditable gap; it never synthesizes measurements.
    """

    if not isinstance(request, Phase1EvidenceWindowRequest):
        raise TypeError("request must be Phase1EvidenceWindowRequest")
    if request.target_rate_hz not in QUALIFICATION_UPDATE_RATES_HZ:
        raise ValueError("target_rate_hz is outside the frozen Phase 1 candidate rates")
    if (
        _finite_number(request.window_start_monotonic_seconds) is None
        or _finite_number(request.window_end_monotonic_seconds) is None
        or request.window_end_monotonic_seconds <= request.window_start_monotonic_seconds
    ):
        raise ValueError("candidate window must have finite increasing monotonic bounds")
    gaps: list[str] = []
    _validate_request(request, gaps)
    sources = (("f5", f5), ("encoder_0x35", raw_encoder), ("settle", settle))
    for name, snapshot in sources:
        _check_provenance(name, snapshot.provenance, request, gaps)
        if snapshot.axis is not request.axis:
            gaps.append(f"{name}_axis_mismatch")
    anchors = {
        snapshot.provenance.monotonic_clock_anchor_id
        for _, snapshot in sources
        if snapshot.provenance.monotonic_clock_anchor_id
    }
    if len(anchors) != 1:
        gaps.append("cross_trace_monotonic_anchor_mismatch")

    f5_rows, f5_dropped = _f5_rows(request, f5, gaps)
    encoder_rows, encoder_dropped = _encoder_rows(request, raw_encoder, gaps)
    settle_rows, speed_rows, settle_dropped, speed_dropped = _settle_rows(
        request, settle, gaps
    )
    _validate_phase_causality(f5_rows, settle_rows, gaps)

    owner_id = f5.provenance.owner_end_instance_id or ""
    window = Phase1AxisEvidenceWindow(
        axis=request.axis,
        target_rate_hz=request.target_rate_hz,
        maximum_absolute_target_offset_degrees=request.maximum_absolute_target_offset_degrees,
        owner_instance_id=owner_id,
        expected_owner_instance_id=request.expected_owner_instance_id,
        path_id=request.path_id,
        expected_encoder_source=request.expected_encoder_source,
        f5_rows=f5_rows,
        encoder_0x35_rows=encoder_rows,
        settle_rows=settle_rows,
        speed_rows=speed_rows,
        runtime_settled=request.runtime_settled,
        f5_dropped_rows=f5_dropped,
        encoder_0x35_dropped_rows=encoder_dropped,
        settle_dropped_rows=settle_dropped,
        speed_dropped_rows=speed_dropped,
    )
    policy = reduce_axis_evidence(window)
    combined_gaps = tuple(dict.fromkeys((*gaps, *policy.integrity_gaps)))
    return Phase1EvidenceWindowBuild(
        window=window,
        policy_evidence=policy,
        integrity_gaps=combined_gaps,
        request=request,
        source_provenance=tuple((name, snapshot.provenance) for name, snapshot in sources),
    )


def _validate_phase_causality(
    f5_rows: tuple[Mapping[str, Any], ...],
    settle_rows: tuple[Mapping[str, Any], ...],
    gaps: list[str],
) -> None:
    """Ensure paired endpoint reads follow the last moving F5 receipt.

    The moving request window intentionally ends with F5/0x35 evidence. The
    controller performs synchronous 0x31/0x32 reads only after the trajectory
    finishes, so settle rows may legitimately be later than that request end.
    This checks source timestamps directly and never extends or rewrites the
    moving window to make later settle reads look concurrent.
    """
    moving_receipts = [
        value
        for row in f5_rows
        if row.get("hold") is not True
        if (value := _finite_number(
            row.get("write_completed_monotonic_seconds")
            if row.get("write_completed_monotonic_seconds") is not None
            else row.get("attempt_completed_monotonic_seconds")
        )) is not None
        and row.get("write_status") == "success"
        and row.get("velocity_degrees_per_second") != 0
    ]
    settle_times = [
        value
        for row in settle_rows
        if (value := _finite_number(row.get("monotonic"))) is not None
    ]
    if moving_receipts and settle_times and min(settle_times) < max(moving_receipts):
        gaps.append("settle_feedback_precedes_last_moving_f5_receipt")


def _validate_request(request: Phase1EvidenceWindowRequest, gaps: list[str]) -> None:
    if not isinstance(request.axis, MotionAxis):
        gaps.append("axis_identity_missing_or_invalid")
    if not isinstance(request.path_id, str) or not request.path_id:
        gaps.append("path_identity_missing")
    if not isinstance(request.expected_owner_instance_id, str) or not request.expected_owner_instance_id:
        gaps.append("expected_owner_identity_missing")
    if request.expected_encoder_source not in {"poll", "auto_return"}:
        gaps.append("encoder_source_missing_or_invalid")
    if (
        isinstance(request.expected_reference_generation, bool)
        or not isinstance(request.expected_reference_generation, int)
        or request.expected_reference_generation < 0
    ):
        gaps.append("path_reference_generation_missing_or_invalid")
    start = _finite_number(request.window_start_monotonic_seconds)
    end = _finite_number(request.window_end_monotonic_seconds)
    if start is None or end is None or end <= start:
        gaps.append("candidate_window_bounds_missing_or_invalid")
    if not _finite_nonnegative(request.maximum_absolute_target_offset_degrees):
        gaps.append("maximum_target_offset_invalid")


def _check_provenance(
    source: str,
    provenance: TraceProvenance,
    request: Phase1EvidenceWindowRequest,
    gaps: list[str],
) -> None:
    if (
        provenance.owner_start_instance_id != request.expected_owner_instance_id
        or provenance.owner_end_instance_id != request.expected_owner_instance_id
        or provenance.owner_pinned_for_window is not True
    ):
        gaps.append(f"{source}_owner_provenance_unproven_or_changed")
    if not provenance.monotonic_clock_anchor_id:
        gaps.append(f"{source}_monotonic_anchor_missing")
    if provenance.path_id != request.path_id:
        gaps.append(f"{source}_path_identity_mismatch")
    if provenance.reference_generation != request.expected_reference_generation:
        gaps.append(f"{source}_reference_generation_mismatch")


def _f5_rows(
    request: Phase1EvidenceWindowRequest,
    snapshot: F5TraceSnapshot,
    gaps: list[str],
) -> tuple[tuple[Mapping[str, Any], ...], int]:
    _check_sequence_envelope(
        "f5", snapshot.after_sequence, snapshot.first_available_sequence,
        snapshot.latest_sequence, snapshot.dropped_rows_in_window, gaps,
    )
    selected: list[Mapping[str, Any]] = []
    motion_generations: set[int] = set()
    for row in snapshot.rows:
        if not isinstance(row, Mapping):
            gaps.append("f5_rows_schema_mismatch")
            continue
        timestamp = _finite_number(
            row.get("write_completed_monotonic_seconds")
            if row.get("write_completed_monotonic_seconds") is not None
            else row.get("attempt_completed_monotonic_seconds")
        )
        if timestamp is None:
            gaps.append("f5_candidate_timestamp_missing")
        elif request.window_start_monotonic_seconds <= timestamp <= request.window_end_monotonic_seconds:
            generation = row.get("generation")
            if _is_nonnegative_int(generation):
                motion_generations.add(generation)
            else:
                gaps.append("f5_motion_generation_missing_or_invalid")
            selected.append(dict(row))
    if len(motion_generations) > 1:
        gaps.append("f5_motion_generation_changed_within_path")
    dropped = _nonnegative_int(snapshot.dropped_rows_in_window)
    _check_time_coverage(
        "f5", selected, "write_completed_monotonic_seconds",
        "attempt_completed_monotonic_seconds", request, 1.5, gaps,
    )
    return tuple(selected), dropped


def _encoder_rows(
    request: Phase1EvidenceWindowRequest,
    snapshot: RawEncoderSnapshot,
    gaps: list[str],
) -> tuple[tuple[Mapping[str, Any], ...], int]:
    capture = snapshot.sample_window
    if capture.axis != (1 if request.axis is MotionAxis.PAN else 2):
        gaps.append("encoder_0x35_axis_mismatch")
    if capture.missing_sequences:
        gaps.append("encoder_0x35_software_receive_sequence_loss")
    observed = _finite_number(snapshot.observed_at_monotonic_seconds)
    if observed is None:
        gaps.append("encoder_0x35_snapshot_monotonic_anchor_missing")
    rows: list[Mapping[str, Any]] = []
    times: list[float] = []
    for sample in capture.samples:
        if sample.axis != capture.axis or sample.node_id != capture.node_id:
            gaps.append("encoder_0x35_sample_axis_or_node_mismatch")
        received = _finite_number(sample.received_at_monotonic)
        if received is None:
            gaps.append("encoder_0x35_receive_timestamp_missing")
            continue
        if not request.window_start_monotonic_seconds <= received <= request.window_end_monotonic_seconds:
            continue
        metadata = (
            None
            if snapshot.sample_metadata_by_sequence is None
            else snapshot.sample_metadata_by_sequence.get(sample.sequence)
        )
        if not isinstance(metadata, EncoderSampleMetadata):
            gaps.append("encoder_0x35_receive_age_missing")
            gaps.append("encoder_0x35_stream_generation_missing")
            age = None
            generation = None
        else:
            age = _finite_number(metadata.sample_age_seconds)
            generation = metadata.stream_generation
        if age is None:
            gaps.append("encoder_0x35_receive_age_missing_or_invalid")
        if age is not None and age < 0:
            gaps.append("encoder_0x35_receive_age_invalid")
            age = None
        if not _is_nonnegative_int(generation):
            gaps.append("encoder_0x35_stream_generation_missing")
        if observed is None:
            gaps.append("encoder_0x35_snapshot_monotonic_anchor_missing")
        elif observed < received:
            gaps.append("encoder_0x35_snapshot_precedes_sample")
        times.append(received)
        rows.append({
            "sample_kind": "raw_encoder_0x35_telemetry",
            "status": "ok",
            "planner_feedback": False,
            "position_metrics_available": False,
            "source_sequence": sample.sequence,
            "stream_generation": generation,
            "source": sample.source,
            "request_sequence": sample.request_sequence,
            "poll_requested_at_monotonic_ns": sample.poll_requested_at_monotonic_ns,
            "period_seconds": sample.period_seconds,
            "received_at_utc_unix_seconds": sample.received_at_utc,
            "received_at_monotonic_seconds": received,
            "snapshot_observed_at_monotonic_seconds": observed,
            "sample_age_seconds": age,
            "raw_encoder_counts_0x35": sample.raw_counts,
            "raw_frame_data_hex": sample.raw_frame.data.hex(),
        })
    dropped = _nonnegative_int(capture.missing_sequences)
    if not rows or not times:
        gaps.append("encoder_0x35_candidate_window_empty")
    else:
        tolerance = 3.0 / request.target_rate_hz if request.target_rate_hz > 0 else 0.0
        if times[0] - request.window_start_monotonic_seconds > tolerance:
            gaps.append("encoder_0x35_candidate_window_start_uncovered")
        if request.window_end_monotonic_seconds - times[-1] > tolerance:
            gaps.append("encoder_0x35_candidate_window_end_uncovered")
    return tuple(rows), dropped


def _settle_rows(
    request: Phase1EvidenceWindowRequest,
    snapshot: SettleCycleSnapshot,
    gaps: list[str],
) -> tuple[tuple[Mapping[str, Any], ...], tuple[Mapping[str, Any], ...], int, int]:
    _check_sequence_envelope(
        "settle", snapshot.after_read_cycle_id,
        snapshot.first_available_read_cycle_id, snapshot.latest_read_cycle_id,
        snapshot.dropped_cycles_in_window, gaps,
    )
    settle_by_cycle = {
        row.get("read_cycle_id"): row
        for row in snapshot.settle_rows
        if isinstance(row, Mapping) and _positive_int(row.get("read_cycle_id"))
    }
    speed_by_cycle = {
        row.get("read_cycle_id"): row
        for row in snapshot.speed_rows
        if isinstance(row, Mapping) and _positive_int(row.get("read_cycle_id"))
    }
    normalized_31: list[Mapping[str, Any]] = []
    normalized_32: list[Mapping[str, Any]] = []
    cycle_ids: list[int] = []
    for cycle in snapshot.cycles:
        if not isinstance(cycle, MotionFeedbackCycle):
            gaps.append("feedback_cycle_schema_mismatch")
            continue
        if cycle.node_id != (1 if request.axis is MotionAxis.PAN else 2):
            gaps.append("feedback_cycle_axis_mismatch")
            continue
        timestamp_ns = cycle.encoder_received_monotonic_ns
        timestamp = None if timestamp_ns is None else timestamp_ns / 1_000_000_000
        if cycle.read_cycle_id not in settle_by_cycle and cycle.read_cycle_id not in speed_by_cycle:
            continue
        if cycle.owner_instance_id != request.expected_owner_instance_id:
            gaps.append("feedback_cycle_owner_mismatch")
        cycle_ids.append(cycle.read_cycle_id)
        feedback = settle_by_cycle.get(cycle.read_cycle_id)
        speed = speed_by_cycle.get(cycle.read_cycle_id)
        complete = cycle.status is MotionReadbackCycleStatus.COMPLETE
        if feedback is None:
            gaps.append("settle_0x31_cycle_row_missing")
        if speed is None:
            gaps.append("speed_0x32_cycle_row_missing")
        if feedback is not None and feedback.get("owner_instance_id") not in (None, cycle.owner_instance_id):
            gaps.append("settle_0x31_owner_mismatch")
        if speed is not None and speed.get("owner_instance_id") not in (None, cycle.owner_instance_id):
            gaps.append("speed_0x32_owner_mismatch")
        normalized_31.append({
            "sample_kind": "settle_feedback",
            "status": "ok" if complete and feedback is not None else "failed",
            "read_cycle_id": cycle.read_cycle_id,
            "owner_instance_id": cycle.owner_instance_id,
            "cycle_status": cycle.status.value,
            "cycle_started_monotonic_ns": cycle.cycle_started_monotonic_ns,
            "request_started_monotonic_ns": cycle.encoder_request_started_monotonic_ns,
            "received_monotonic_ns": cycle.encoder_received_monotonic_ns,
            "coordinate_counts": cycle.coordinate_counts,
            "cycle_error": cycle.error,
            "is_fresh": cycle.as_dict()["is_fresh"],
            "sample_age_seconds": cycle.encoder_sample_age_seconds,
            "monotonic": timestamp,
            "tracking_error_degrees": None if feedback is None else feedback.get("tracking_error_degrees"),
        })
        velocity = None if speed is None else speed.get("velocity_degrees_per_second")
        normalized_32.append({
            "sample_kind": "speed_feedback",
            "status": "ok" if complete and speed is not None else "failed",
            "read_cycle_id": cycle.read_cycle_id,
            "owner_instance_id": cycle.owner_instance_id,
            "cycle_status": cycle.status.value,
            "cycle_started_monotonic_ns": cycle.cycle_started_monotonic_ns,
            "request_started_monotonic_ns": cycle.speed_request_started_monotonic_ns,
            "received_monotonic_ns": cycle.speed_received_monotonic_ns,
            "speed_rpm": cycle.speed_rpm,
            "cycle_error": cycle.error,
            "velocity_degrees_per_second": velocity,
        })
        if timestamp is None:
            gaps.append("feedback_cycle_encoder_timestamp_missing")
    if not cycle_ids:
        gaps.append("settle_feedback_window_empty")
    elif any(later != earlier + 1 for earlier, later in zip(cycle_ids, cycle_ids[1:])):
        gaps.append("feedback_cycle_sequence_gap_or_reorder")
    return (
        tuple(normalized_31), tuple(normalized_32),
        _nonnegative_int(snapshot.dropped_cycles_in_window),
        _nonnegative_int(snapshot.dropped_cycles_in_window),
    )


def _check_sequence_envelope(
    name: str,
    after: int,
    first_available: int | None,
    latest: int,
    dropped: int | None,
    gaps: list[str],
) -> None:
    if any(isinstance(value, bool) or not isinstance(value, int) or value < 0 for value in (after, latest)):
        gaps.append(f"{name}_sequence_envelope_invalid")
        return
    if first_available is None or isinstance(first_available, bool) or not isinstance(first_available, int):
        gaps.append(f"{name}_first_available_sequence_missing")
    elif latest >= after + 1 and first_available > after + 1:
        gaps.append(f"{name}_sequence_window_overwritten")
    if not _is_nonnegative_int(dropped):
        gaps.append(f"{name}_window_drop_count_missing_or_invalid")
    elif dropped:
        gaps.append(f"{name}_window_rows_dropped")


def _check_time_coverage(
    name: str,
    rows: list[Mapping[str, Any]],
    primary_time_key: str,
    fallback_time_key: str,
    request: Phase1EvidenceWindowRequest,
    tolerance_periods: float,
    gaps: list[str],
) -> None:
    times = [
        value for row in rows
        if (value := _finite_number(row.get(primary_time_key, row.get(fallback_time_key)))) is not None
        and request.window_start_monotonic_seconds <= value <= request.window_end_monotonic_seconds
        and row.get("hold") is not True
    ]
    if not times:
        gaps.append(f"{name}_candidate_window_empty")
        return
    period = 1.0 / request.target_rate_hz if request.target_rate_hz > 0 else math.inf
    tolerance = tolerance_periods * period
    if times[0] - request.window_start_monotonic_seconds > tolerance:
        gaps.append(f"{name}_candidate_window_start_uncovered")
    if request.window_end_monotonic_seconds - times[-1] > tolerance:
        gaps.append(f"{name}_candidate_window_end_uncovered")


def _finite_number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _finite_nonnegative(value: object) -> bool:
    number = _finite_number(value)
    return number is not None and number >= 0


def _nonnegative_int(value: object) -> int:
    return value if isinstance(value, int) and not isinstance(value, bool) and value >= 0 else 0


def _is_nonnegative_int(value: object) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _positive_int(value: object) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value > 0
