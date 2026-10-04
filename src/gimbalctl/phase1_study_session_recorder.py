"""Persist typed Phase 1 application events into the evidence archive."""

from __future__ import annotations

from dataclasses import fields, is_dataclass
from enum import Enum, StrEnum
import time

from .phase1_study_coordinator_contracts import (
    CandidateAttempt,
    Phase1StudyPlan,
    Phase1StudyResult,
)
from .phase1_study_evidence_session import Phase1StudyEvidenceSession


class Phase1StudySessionRecorder:
    """Translate coordinator assessments to the versioned JSONL event shape."""

    def __init__(self, evidence: Phase1StudyEvidenceSession) -> None:
        self._evidence = evidence

    def started(self, plan: Phase1StudyPlan) -> None:
        self._evidence.append_event(
            "study_session_started",
            monotonic_ns=time.monotonic_ns(),
            data={
                "planner_minimum_seconds": plan.planner_minimum_seconds,
                "path_length_radians": plan.path_length_radians,
                "segment_fractions": list(plan.segment_fractions),
            },
        )

    def assessments(self, result: Phase1StudyResult) -> None:
        for level in result.rate_levels:
            for trial in level.trials:
                self._evidence.append_event(
                    "rate_trial_assessed",
                    monotonic_ns=time.monotonic_ns(),
                    data={
                        "target_rate_hz": trial.target_rate_hz,
                        "trial_number": trial.trial_number,
                        "t_ref_seconds": result.planner_start_t_ref_seconds,
                        "verdict": trial.verdict.value,
                        "reason": trial.reason,
                        "successful_writes_per_segment": trial.successful_writes_per_segment,
                        "assessment": _json_value(trial),
                    },
                )
        for attempt in (*result.candidate_attempts, *result.reproducibility_attempts):
            self._evidence.append_event(
                "candidate_attempt_assessed",
                monotonic_ns=time.monotonic_ns(),
                data=_candidate_attempt_record(attempt),
            )

    def finished(self, result: Phase1StudyResult) -> None:
        self._evidence.append_event(
            "study_session_finished",
            monotonic_ns=time.monotonic_ns(),
            data={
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
        self._evidence.append_event(
            "study_session_error",
            monotonic_ns=time.monotonic_ns(),
            data={"error": error},
        )


def _candidate_attempt_record(attempt: CandidateAttempt) -> dict[str, object]:
    request = attempt.request
    baseline = attempt.baseline_rate_trial
    return {
        "request": _json_value(request),
        "baseline_rate_trial": (
            None
            if baseline is None
            else {
                "target_rate_hz": baseline.target_rate_hz,
                "t_ref_seconds": baseline.t_ref_seconds,
                "trial_number": baseline.assessment.trial_number,
            }
        ),
        "verdict": attempt.verdict.value,
        "reason": attempt.reason,
        "successful_writes_per_segment": attempt.successful_writes_per_segment,
        "motion_acceptance": _json_value(attempt.motion_acceptance),
        "sample_resolution": _json_value(attempt.sample_resolution),
        "axis_rate_results": _json_value(attempt.axis_rate_results),
    }


def _json_value(value: object) -> object:
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    if isinstance(value, StrEnum):
        return value.value
    if isinstance(value, Enum):
        return value.value
    if is_dataclass(value):
        return {item.name: _json_value(getattr(value, item.name)) for item in fields(value)}
    if isinstance(value, (tuple, list)):
        return [_json_value(item) for item in value]
    if isinstance(value, dict):
        return {str(key): _json_value(item) for key, item in value.items()}
    raise TypeError(f"cannot serialize Phase 1 evidence value of type {type(value).__name__}")
