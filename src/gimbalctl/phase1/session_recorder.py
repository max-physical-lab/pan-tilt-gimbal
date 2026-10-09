"""Persist explicitly versioned Phase 1 application events."""

from __future__ import annotations

import time
from collections.abc import Mapping, Sequence

from gimbalctl.phase1.coordinator_contracts import (
    AxisRateAssessment,
    CandidateAttempt,
    MotionCandidateCancelled,
    MotionCandidateCompleted,
    MotionCandidateFailed,
    MotionCandidatePortResult,
    MotionCandidateRequest,
    Phase1StudyPlan,
    Phase1StudyResult,
    RateTrialAssessment,
    RateTrialCancelled,
    RateTrialCompleted,
    RateTrialFailed,
    RateTrialPortResult,
    RateTrialRequest,
)
from gimbalctl.phase1.evidence.session import Phase1StudyEvidenceSession
from gimbalctl.phase1.motion_acceptance import (
    MotionAcceptanceResult,
    MotionFinding,
)
from gimbalctl.phase1.rate.qualification import RateQualificationEvidence, RateQualificationResult
from gimbalctl.phase1.search_policy import SampleResolutionDecision
from gimbalctl.phase1.path import CapturedEncoderReference, Phase1StudyPath


RAW_TRIAL_ARCHIVE_BACKPRESSURE_SECONDS = 30.0


class Phase1StudySessionRecorder:
    """Translate typed workflow results into stable JSONL event schemas."""

    def __init__(self, evidence: Phase1StudyEvidenceSession, session_id: str) -> None:
        self._evidence = evidence
        self._session_id = session_id

    def started(self, plan: Phase1StudyPlan) -> None:
        self._event(
            "study_session_started",
            "phase1.study_session_started.v3",
            {
                "session_id": self._session_id,
                "stage": plan.stage.value,
                "planner_minimum_seconds": plan.planner_minimum_seconds,
                "path_length_radians": plan.path_length_radians,
                "segment_fractions": list(plan.segment_fractions),
                "path": _study_path(plan.path),
            },
        )

    def assessments(self, result: Phase1StudyResult) -> None:
        for level in result.rate_levels:
            for trial in level.trials:
                self._event(
                    "rate_trial_assessed",
                    "phase1.rate_trial_assessed.v2",
                    {
                        "target_rate_hz": trial.target_rate_hz,
                        "trial_number": trial.trial_number,
                        "t_ref_seconds": result.planner_start_t_ref_seconds,
                        "verdict": trial.verdict.value,
                        "reason": trial.reason,
                        "successful_writes_per_segment": _counts(trial.successful_writes_per_segment),
                        "captured_reference_0x31": _captured_reference(trial.captured_reference),
                        "assessment": _trial_assessment(trial),
                    },
                )
        for attempt in (*result.candidate_attempts, *result.reproducibility_attempts):
            self._event(
                "candidate_attempt_assessed", "phase1.candidate_attempt_assessed.v2", _candidate_attempt_record(attempt)
            )

    def rate_trial_started(self, request: RateTrialRequest) -> None:
        self._event(
            "rate_trial_started",
            "phase1.rate_trial_started.v2",
            {
                "session_id": self._session_id,
                "target_rate_hz": request.target_rate_hz,
                "trial_number": request.trial_number,
                "t_ref_seconds": request.t_ref_seconds,
                "path": _study_path(request.path),
            },
        )

    def rate_trial_not_dispatched(self, request: RateTrialRequest, status: str, reason: str) -> None:
        self._event(
            "rate_trial_not_dispatched",
            "phase1.rate_trial_not_dispatched.v1",
            {
                "session_id": self._session_id,
                "target_rate_hz": request.target_rate_hz,
                "trial_number": request.trial_number,
                "t_ref_seconds": request.t_ref_seconds,
                "status": status,
                "reason": reason,
                "successful_writes_per_segment": None,
            },
        )

    def rate_trial_port_finished(
        self, request: RateTrialRequest, result: RateTrialPortResult | None, error: str | None
    ) -> None:
        status, reason, writes = _rate_trial_port_state(result, error)
        self._event(
            "rate_trial_port_finished",
            "phase1.rate_trial_port_finished.v3",
            {
                "session_id": self._session_id,
                "target_rate_hz": request.target_rate_hz,
                "trial_number": request.trial_number,
                "t_ref_seconds": request.t_ref_seconds,
                "status": status,
                "reason": reason,
                "successful_writes_per_segment": _counts(writes),
                "captured_reference_0x31": _captured_reference(
                    None if result is None else result.captured_reference
                ),
                "torque_release_evidence_by_axis": (
                    None if result is None else result.torque_release_evidence_by_axis
                ),
            },
        )
        if result is not None and result.raw_trace_evidence_by_axis:
            self._raw_rate_trial_evidence(request, result.raw_trace_evidence_by_axis)

    def candidate_port_finished(
        self,
        request: MotionCandidateRequest,
        result: MotionCandidatePortResult | None,
        error: str | None,
    ) -> None:
        """Persist each candidate's raw evidence before search advances."""
        status, reason = _candidate_port_state(result, error)
        raw_evidence = None if result is None else result.raw_trace_evidence_by_axis
        archived_raw_rows = self._raw_candidate_evidence(request, raw_evidence) if raw_evidence else 0
        torque_evidence = None if result is None else result.torque_release_evidence_by_axis
        self._event(
            "candidate_port_finished",
            "phase1.candidate_port_finished.v1",
            {
                "session_id": self._session_id,
                "target_rate_hz": request.update_rate_hz,
                "t_ref_seconds": request.t_ref_seconds,
                "purpose": request.purpose.value,
                "ordinal": request.ordinal,
                "status": status,
                "reason": reason,
                "successful_writes_per_segment": _counts(
                    None if result is None else result.successful_writes_per_segment
                ),
                "captured_reference_0x31": _captured_reference(None if result is None else result.captured_reference),
                "torque_release_evidence_by_axis": torque_evidence,
                "raw_trace_archive_status": (
                    "archived" if archived_raw_rows else "empty" if raw_evidence else "unavailable"
                ),
                "raw_trace_rows_archived": archived_raw_rows,
            },
        )

    def _raw_rate_trial_evidence(
        self, request: RateTrialRequest, raw_trace_evidence_by_axis: Mapping[str, object]
    ) -> None:
        """Persist a bounded raw trial batch with writer backpressure."""
        archive_deadline = time.monotonic() + RAW_TRIAL_ARCHIVE_BACKPRESSURE_SECONDS
        for axis, evidence in raw_trace_evidence_by_axis.items():
            if not isinstance(evidence, Mapping):
                raise ValueError("raw rate-trial evidence must be an object per axis")
            for family in ("f5_rows", "encoder_rows", "speed_rows", "feedback_cycles"):
                rows = evidence.get(family, ())
                if not isinstance(rows, (tuple, list)):
                    raise ValueError(f"raw rate-trial {family} must be an array")
                for row in rows:
                    if not isinstance(row, Mapping):
                        raise ValueError(f"raw rate-trial {family} row must be an object")
                    timestamp = _raw_row_monotonic_ns(family, row)
                    self._evidence.append_sample_with_backpressure(
                        "phase1_rate_trial_raw",
                        monotonic_ns=timestamp,
                        deadline_monotonic=archive_deadline,
                        data={
                            "schema": "phase1.rate_trial_raw.v1",
                            "target_rate_hz": request.target_rate_hz,
                            "trial_number": request.trial_number,
                            "axis": axis,
                            "family": family,
                            "owner_instance_id": evidence.get("owner_instance_id"),
                            "path_id": evidence.get("path_id"),
                            "reference_generation": evidence.get("reference_generation"),
                            "encoder_source": evidence.get("encoder_source"),
                            "row": dict(row),
                        },
                    )

    def _raw_candidate_evidence(
        self,
        request: MotionCandidateRequest,
        evidence_by_axis: Mapping[str, object],
    ) -> int:
        archived_rows = 0
        archive_deadline = time.monotonic() + RAW_TRIAL_ARCHIVE_BACKPRESSURE_SECONDS
        for axis, evidence in evidence_by_axis.items():
            if not isinstance(evidence, Mapping):
                raise ValueError("raw candidate evidence must be an object per axis")
            for family in ("f5_rows", "encoder_rows", "speed_rows", "feedback_cycles"):
                rows = evidence.get(family, ())
                if not isinstance(rows, (tuple, list)):
                    raise ValueError(f"raw candidate {family} must be an array")
                for row in rows:
                    if not isinstance(row, Mapping):
                        raise ValueError(f"raw candidate {family} row must be an object")
                    timestamp = _raw_row_monotonic_ns(family, row)
                    self._evidence.append_sample_with_backpressure(
                        "phase1_candidate_raw",
                        monotonic_ns=timestamp,
                        deadline_monotonic=archive_deadline,
                        data={
                            "schema": "phase1.candidate_raw.v1",
                            "target_rate_hz": request.update_rate_hz,
                            "t_ref_seconds": request.t_ref_seconds,
                            "ordinal": request.ordinal,
                            "purpose": request.purpose.value,
                            "axis": axis,
                            "family": family,
                            "owner_instance_id": evidence.get("owner_instance_id"),
                            "path_id": evidence.get("path_id"),
                            "reference_generation": evidence.get("reference_generation"),
                            "encoder_source": evidence.get("encoder_source"),
                            "row": dict(row),
                        },
                    )
                    archived_rows += 1
        return archived_rows

    def candidate_not_dispatched(self, request, status: str, reason: str) -> None:
        self._event(
            "candidate_not_dispatched",
            "phase1.candidate_not_dispatched.v1",
            {
                "session_id": self._session_id,
                "update_rate_hz": request.update_rate_hz,
                "t_ref_seconds": request.t_ref_seconds,
                "purpose": request.purpose.value,
                "ordinal": request.ordinal,
                "status": status,
                "reason": reason,
                "successful_writes_per_segment": None,
            },
        )

    def finished(self, result: Phase1StudyResult) -> None:
        self._event(
            "study_session_finished",
            "phase1.study_session_finished.v1",
            {
                "session_id": self._session_id,
                "outcome": result.outcome.value,
                "selected_update_rate_hz": result.selected_update_rate_hz,
                "best_reproducible_t_ref_seconds": result.best_reproducible_t_ref_seconds,
                "reason": result.reason,
                "rate_trial_count": sum(len(level.trials) for level in result.rate_levels),
                "candidate_attempt_count": len(result.candidate_attempts),
                "reproducibility_attempt_count": len(result.reproducibility_attempts),
            },
        )

    def failed(self, error: str) -> None:
        self._event(
            "study_session_error",
            "phase1.study_session_error.v1",
            {
                "session_id": self._session_id,
                "error": error,
            },
        )

    def power_cut_cleanup_fallback(
        self, pre_cut_can_results: Sequence[Mapping[str, object]] | None = None
    ) -> None:
        """Record physical isolation and the separate pre-cut CAN evidence."""
        raw_results = [dict(row) for row in pre_cut_can_results or ()]
        acknowledgements: dict[str, str] = {}
        for row in raw_results:
            node_id = row.get("node_id")
            if node_id not in (1, 2):
                continue
            statuses = row.get("disable_ack_statuses")
            if isinstance(statuses, list):
                acknowledgements[str(node_id)] = "acknowledged" if statuses else "unacknowledged"
            else:
                acknowledgements[str(node_id)] = "unknown"
        self._evidence.append_event_with_backpressure(
            "power_cut_cleanup_fallback",
            monotonic_ns=time.monotonic_ns(),
            deadline_monotonic=time.monotonic() + RAW_TRIAL_ARCHIVE_BACKPRESSURE_SECONDS,
            data={
                "schema": "phase1.power_cut_cleanup_fallback.v2",
                "session_id": self._session_id,
                "gpio17_off_readback": True,
                "phase1_trial_cleanup_evidence": "recorded_separately_on_trial_event",
                "power_off_pre_cut_can_results": raw_results,
                "power_off_pre_cut_disable_ack_by_axis": acknowledgements,
                "can_disable_acknowledged": (
                    True
                    if len(acknowledgements) == 2
                    and all(ack == "acknowledged" for ack in acknowledgements.values())
                    else False
                    if "unacknowledged" in acknowledgements.values()
                    else None
                ),
                "drive_enable_readback": "unknown",
                "owner_lease_release_basis": "confirmed_gpio17_power_isolation",
            },
        )

    def _event(self, name: str, schema: str, data: dict[str, object]) -> None:
        self._evidence.append_event(name, monotonic_ns=time.monotonic_ns(), data={"schema": schema, **data})


def _raw_row_monotonic_ns(family: str, row: Mapping[str, object]) -> int:
    nanosecond_keys = (
        ("encoder_received_monotonic_ns", "cycle_started_monotonic_ns")
        if family == "feedback_cycles"
        else (
            "received_monotonic_ns",
            "encoder_received_monotonic_ns",
            "speed_received_monotonic_ns",
        )
    )
    for key in nanosecond_keys:
        value = row.get(key)
        if isinstance(value, int) and not isinstance(value, bool) and value >= 0:
            return value
    for key in (
        "write_completed_monotonic_seconds",
        "attempt_completed_monotonic_seconds",
        "received_at_monotonic_seconds",
        "sampled_at_monotonic_seconds",
        "monotonic",
    ):
        value = row.get(key)
        if isinstance(value, (int, float)) and not isinstance(value, bool) and value >= 0:
            return int(value * 1_000_000_000)
    raise ValueError(f"raw {family} row has no monotonic timestamp")


def _candidate_attempt_record(attempt: CandidateAttempt) -> dict[str, object]:
    baseline = attempt.baseline_rate_trial
    return {
        "schema": "phase1.candidate_attempt_assessed.v2",
        "request": _candidate_request(attempt.request) if attempt.request is not None else None,
        "baseline_rate_trial": None
        if baseline is None
        else {
            "target_rate_hz": baseline.target_rate_hz,
            "t_ref_seconds": baseline.t_ref_seconds,
            "trial_number": baseline.assessment.trial_number,
        },
        "verdict": attempt.verdict.value,
        "reason": attempt.reason,
        "successful_writes_per_segment": _counts(attempt.successful_writes_per_segment),
        "captured_reference_0x31": _captured_reference(attempt.captured_reference),
        "motion_acceptance": _motion_result(attempt.motion_acceptance),
        "sample_resolution": _sample_resolution(attempt.sample_resolution),
        "axis_rate_results": [_axis_rate_assessment(item) for item in attempt.axis_rate_results],
    }


def _trial_assessment(trial: RateTrialAssessment) -> dict[str, object]:
    return {
        "target_rate_hz": trial.target_rate_hz,
        "trial_number": trial.trial_number,
        "axis_results": [_axis_rate_assessment(item) for item in trial.axis_results],
        "motion_acceptance": _motion_result(trial.motion_acceptance),
        "sample_resolution": _sample_resolution(trial.sample_resolution),
        "verdict": trial.verdict.value,
        "reason": trial.reason,
        "successful_writes_per_segment": _counts(trial.successful_writes_per_segment),
        "captured_reference_0x31": _captured_reference(trial.captured_reference),
    }


def _axis_rate_assessment(item: AxisRateAssessment) -> dict[str, object]:
    return {
        "axis": item.axis.value,
        "evidence": _rate_evidence(item.evidence),
        "result": _rate_result(item.result),
    }


def _rate_evidence(item: RateQualificationEvidence) -> dict[str, object]:
    return {
        "target_rate_hz": item.target_rate_hz,
        "moving_f5_average_rate_hz": item.moving_f5_average_rate_hz,
        "write_interval_p95_seconds": item.write_interval_p95_seconds,
        "late_interval_ratio": item.late_interval_ratio,
        "encoder_rate_hz": item.encoder_rate_hz,
        "encoder_sample_age_p95_seconds": item.encoder_sample_age_p95_seconds,
        "maximum_encoder_gap_seconds": item.maximum_encoder_gap_seconds,
    }


def _rate_result(item: RateQualificationResult) -> dict[str, object]:
    return {
        "timing_verdict": item.timing_verdict,
        "timing_missing": list(item.timing_missing),
        "timing_failed": list(item.timing_failed),
        "feedback_verdict": item.feedback_verdict,
        "feedback_missing": list(item.feedback_missing),
        "feedback_failed": list(item.feedback_failed),
    }


def _motion_result(item: MotionAcceptanceResult | None) -> dict[str, object] | None:
    if item is None:
        return None
    return {
        "motion_failures": [_finding(f) for f in item.motion_failures],
        "operational_failures": [_finding(f) for f in item.operational_failures],
        "feedback_gaps": list(item.feedback_gaps),
        "evidence_gaps": list(item.evidence_gaps),
    }


def _finding(item: MotionFinding) -> dict[str, object]:
    return {"category": item.category.value, "axis": item.axis.value if item.axis is not None else None}


def _sample_resolution(item: SampleResolutionDecision | None) -> dict[str, object] | None:
    if item is None:
        return None
    return {"status": item.status.value, "floor_seconds": item.floor_seconds}


def _candidate_request(item) -> dict[str, object]:
    return {
        "update_rate_hz": item.update_rate_hz,
        "t_ref_seconds": item.t_ref_seconds,
        "purpose": item.purpose.value,
        "ordinal": item.ordinal,
        "path": _study_path(item.path),
    }


def _study_path(path: Phase1StudyPath) -> dict[str, object]:
    def waypoint(point) -> dict[str, float]:
        return {"pan_degrees": float(point.pan_degrees), "tilt_degrees": float(point.tilt_degrees)}

    return {
        "waypoints": [waypoint(point) for point in path.waypoints],
        "round_trip_waypoints": [waypoint(point) for point in path.round_trip_waypoints],
        "operator_torque_release_canary_acknowledged": True,
        "operator_torque_release_canary_acknowledged_at_utc": (
            path.torque_release_canary.acknowledged_at_utc
        ),
    }


def _captured_reference(reference: CapturedEncoderReference | None) -> dict[str, object] | None:
    if reference is None:
        return None
    return {
        "pan_0x31_coordinate_counts": reference.pan_coordinate_counts,
        "tilt_0x31_coordinate_counts": reference.tilt_coordinate_counts,
        "captured_at_monotonic_seconds": reference.captured_at_monotonic_seconds,
        "captured_at_utc": reference.captured_at_utc,
    }


def _rate_trial_port_state(result: RateTrialPortResult | None, error: str | None):
    if error is not None:
        return "failed", error, None
    if isinstance(result, RateTrialCompleted):
        return "completed", None, result.successful_writes_per_segment
    if isinstance(result, RateTrialCancelled):
        return "cancelled", result.reason, result.successful_writes_per_segment
    if isinstance(result, RateTrialFailed):
        return "failed", result.reason, result.successful_writes_per_segment
    return "invalid_result", "rate trial port returned an unsupported result", None


def _candidate_port_state(result: MotionCandidatePortResult | None, error: str | None) -> tuple[str, str | None]:
    if error is not None:
        return "failed", error
    if isinstance(result, MotionCandidateCompleted):
        return "completed", None
    if isinstance(result, MotionCandidateCancelled):
        return "cancelled", result.reason
    if isinstance(result, MotionCandidateFailed):
        return "failed", result.reason
    return "invalid_result", "candidate port returned an unsupported result"


def _counts(value: tuple[int, ...] | None) -> list[int] | None:
    return None if value is None else list(value)
