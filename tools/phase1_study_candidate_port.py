"""Adapt T_ref search candidates to the already-leased study trial runtime."""

from __future__ import annotations

import math

from gimbalctl.monolithic_can_owner_control import CanOwnerBinding
from gimbalctl.phase1_study_control import Phase1StudyControlPort
from gimbalctl.phase1_study_coordinator_contracts import (
    MotionCandidateCancelled,
    MotionCandidateCompleted,
    MotionCandidateFailed,
    MotionCandidatePortResult,
    MotionCandidateRequest,
    RateTrialCancelled,
    RateTrialCompleted,
    RateTrialFailed,
    RateTrialRequest,
)
from gimbalctl.phase1_study_path import Phase1StudyPath
from gimbalctl.phase1_study_session_ports import MotionCandidateOperationPort
from phase1_rate_trial_operation import Phase1RateTrialOperation


class Phase1StudyCandidatePort(MotionCandidateOperationPort):
    """Run search trials through the study's pinned monolithic CAN owner.

    This adapter deliberately does not reserve, pin, or release a lease. The
    enclosing ``Phase1StudyApplication`` and service own that lifecycle.
    """

    def __init__(
        self,
        control: Phase1StudyControlPort,
        session_id: str,
        binding: CanOwnerBinding,
        path: Phase1StudyPath,
    ) -> None:
        if not isinstance(session_id, str) or not session_id.strip():
            raise ValueError("session_id must be a non-empty string")
        if not isinstance(binding, CanOwnerBinding):
            raise TypeError("a pinned CanOwnerBinding is required")
        if not isinstance(path, Phase1StudyPath):
            raise TypeError("a validated Phase1StudyPath is required")
        self._control = control
        self._session_id = session_id
        self._binding = binding
        self._path = path

    def start_candidate(self, request: MotionCandidateRequest) -> "_CandidateOperation":
        if not isinstance(request, MotionCandidateRequest):
            raise TypeError("request must be a MotionCandidateRequest")
        if request.path != self._path:
            raise ValueError("candidate path must match the immutable study path")
        if (
            isinstance(request.update_rate_hz, bool)
            or not isinstance(request.update_rate_hz, int)
            or request.update_rate_hz <= 0
        ):
            raise ValueError("candidate update_rate_hz must be a positive integer")
        if isinstance(request.ordinal, bool) or not isinstance(request.ordinal, int) or request.ordinal <= 0:
            raise ValueError("candidate ordinal must be a positive integer")
        if (
            isinstance(request.t_ref_seconds, bool)
            or not isinstance(request.t_ref_seconds, (int, float))
            or not math.isfinite(request.t_ref_seconds)
            or request.t_ref_seconds <= 0
        ):
            raise ValueError("candidate T_ref must be positive and finite")
        if not self._control.owner_is_current(self._binding.instance_id):
            raise RuntimeError("the pinned monolithic CAN owner is no longer current")

        waypoints = [{1: point.pan_degrees, 2: point.tilt_degrees} for point in self._path.round_trip_waypoints[1:]]
        metrics = self._control.planner_path_metrics(waypoints)
        path_length = metrics.curve_length_radians
        if not math.isfinite(path_length) or path_length <= 0:
            raise RuntimeError("configured planner returned an invalid runtime curve length")
        trial_request = RateTrialRequest(
            target_rate_hz=request.update_rate_hz,
            t_ref_seconds=float(request.t_ref_seconds),
            trial_number=request.ordinal,
            path=self._path,
            path_length_radians=path_length,
        )
        operation = Phase1RateTrialOperation(
            self._control,
            self._session_id,
            self._binding.instance_id,
            trial_request,
            self._binding.encoder_sources_by_axis,
        )
        return _CandidateOperation(operation)


class _CandidateOperation:
    """Translate one rate-trial result into the T_ref search contract."""

    def __init__(self, operation: Phase1RateTrialOperation) -> None:
        self._operation = operation

    def cancel(self) -> None:
        self._operation.cancel()

    def wait(self) -> MotionCandidatePortResult:
        result = self._operation.wait()
        if isinstance(result, RateTrialCompleted):
            if result.motion_evidence is None or result.successful_writes_per_segment is None:
                return MotionCandidateFailed(
                    "completed rate trial lacks motion or per-segment write evidence",
                    result.successful_writes_per_segment,
                    result.captured_reference,
                    result.raw_trace_evidence_by_axis,
                    result.torque_release_evidence_by_axis,
                )
            return MotionCandidateCompleted(
                motion_evidence=result.motion_evidence,
                successful_writes_per_segment=result.successful_writes_per_segment,
                captured_reference=result.captured_reference,
                axis_rate_evidence=result.axis_evidence,
                raw_trace_evidence_by_axis=result.raw_trace_evidence_by_axis,
                torque_release_evidence_by_axis=result.torque_release_evidence_by_axis,
            )
        if isinstance(result, RateTrialCancelled):
            return MotionCandidateCancelled(
                result.reason,
                result.successful_writes_per_segment,
                result.captured_reference,
                result.raw_trace_evidence_by_axis,
                result.torque_release_evidence_by_axis,
            )
        if isinstance(result, RateTrialFailed):
            return MotionCandidateFailed(
                result.reason,
                result.successful_writes_per_segment,
                result.captured_reference,
                result.raw_trace_evidence_by_axis,
                result.torque_release_evidence_by_axis,
            )
        raise TypeError(f"rate trial returned unsupported result: {type(result).__name__}")
