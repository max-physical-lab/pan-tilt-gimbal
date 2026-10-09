"""Pure update-rate and Encoder-feedback qualification for Phase 1."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Literal


QUALIFICATION_UPDATE_RATES_HZ = (100, 200, 500)
RATE_TRIALS_PER_LEVEL = 3
MIN_COMMAND_RATE_FRACTION = 0.90
MAX_WRITE_INTERVAL_PERIODS = 1.5
MAX_LATE_INTERVAL_RATIO = 0.01
MIN_ENCODER_RATE_FRACTION = 0.80
MAX_ENCODER_AGE_PERIODS = 2.0
MAX_ENCODER_GAP_PERIODS = 3.0


@dataclass(frozen=True, slots=True)
class RateQualificationEvidence:
    """Precomputed per-axis observations for one update-rate qualification."""

    target_rate_hz: int
    moving_f5_average_rate_hz: float | None
    write_interval_p95_seconds: float | None
    late_interval_ratio: float | None
    encoder_rate_hz: float | None
    encoder_sample_age_p95_seconds: float | None
    maximum_encoder_gap_seconds: float | None

    def __post_init__(self) -> None:
        if (
            isinstance(self.target_rate_hz, bool)
            or not isinstance(self.target_rate_hz, int)
            or self.target_rate_hz not in QUALIFICATION_UPDATE_RATES_HZ
        ):
            raise ValueError("target_rate_hz must be one of the frozen qualification rates")
        for name in (
            "moving_f5_average_rate_hz",
            "write_interval_p95_seconds",
            "late_interval_ratio",
            "encoder_rate_hz",
            "encoder_sample_age_p95_seconds",
            "maximum_encoder_gap_seconds",
        ):
            value = getattr(self, name)
            if value is not None:
                _nonnegative_finite(name, value)
        if self.late_interval_ratio is not None and self.late_interval_ratio > 1.0:
            raise ValueError("late_interval_ratio must be between zero and one")


QualificationVerdict = Literal["qualified", "failed", "insufficient_data", "insufficient_feedback"]


@dataclass(frozen=True, slots=True)
class RateQualificationResult:
    timing_verdict: QualificationVerdict
    timing_missing: tuple[str, ...]
    timing_failed: tuple[str, ...]
    feedback_verdict: QualificationVerdict
    feedback_missing: tuple[str, ...]
    feedback_failed: tuple[str, ...]

    @property
    def qualified(self) -> bool:
        return self.timing_verdict == "qualified" and self.feedback_verdict == "qualified"


@dataclass(frozen=True, slots=True)
class RateQualificationTrialsResult:
    """Progress for one rate level; all three individual trials must pass."""

    target_rate_hz: int
    verdict: QualificationVerdict
    trial_results: tuple[RateQualificationResult, ...]
    first_insufficient_feedback_trial: int | None
    may_continue: bool

    @property
    def qualified(self) -> bool:
        return self.verdict == "qualified"


def assess_rate_qualification(evidence: RateQualificationEvidence) -> RateQualificationResult:
    """Apply the frozen command-timing and independent Encoder thresholds.

    Metrics and percentile conventions are supplied by the capture layer; this
    function only compares those metrics with the study limits.
    """

    period = 1.0 / evidence.target_rate_hz
    timing_values = {
        "moving_f5_average_rate_hz": evidence.moving_f5_average_rate_hz,
        "write_interval_p95_seconds": evidence.write_interval_p95_seconds,
        "late_interval_ratio": evidence.late_interval_ratio,
    }
    timing_missing = tuple(name for name, value in timing_values.items() if value is None)
    timing_failed = tuple(
        name
        for name, value, passes in (
            (
                "moving_f5_average_rate_hz",
                evidence.moving_f5_average_rate_hz,
                lambda value: value >= evidence.target_rate_hz * MIN_COMMAND_RATE_FRACTION,
            ),
            (
                "write_interval_p95_seconds",
                evidence.write_interval_p95_seconds,
                lambda value: value <= period * MAX_WRITE_INTERVAL_PERIODS,
            ),
            (
                "late_interval_ratio",
                evidence.late_interval_ratio,
                lambda value: value <= MAX_LATE_INTERVAL_RATIO,
            ),
        )
        if value is not None and not passes(value)
    )
    feedback_values = {
        "encoder_rate_hz": evidence.encoder_rate_hz,
        "encoder_sample_age_p95_seconds": evidence.encoder_sample_age_p95_seconds,
        "maximum_encoder_gap_seconds": evidence.maximum_encoder_gap_seconds,
    }
    feedback_missing = tuple(name for name, value in feedback_values.items() if value is None)
    feedback_failed = tuple(
        name
        for name, value, passes in (
            (
                "encoder_rate_hz",
                evidence.encoder_rate_hz,
                lambda value: value >= evidence.target_rate_hz * MIN_ENCODER_RATE_FRACTION,
            ),
            (
                "encoder_sample_age_p95_seconds",
                evidence.encoder_sample_age_p95_seconds,
                lambda value: value <= period * MAX_ENCODER_AGE_PERIODS,
            ),
            (
                "maximum_encoder_gap_seconds",
                evidence.maximum_encoder_gap_seconds,
                lambda value: value <= period * MAX_ENCODER_GAP_PERIODS,
            ),
        )
        if value is not None and not passes(value)
    )
    return RateQualificationResult(
        timing_verdict=_verdict(
            timing_missing,
            timing_failed,
            missing_verdict="insufficient_data",
            failed_verdict="failed",
        ),
        timing_missing=timing_missing,
        timing_failed=timing_failed,
        feedback_verdict=_verdict(
            feedback_missing,
            feedback_failed,
            missing_verdict="insufficient_feedback",
            failed_verdict="insufficient_feedback",
        ),
        feedback_missing=feedback_missing,
        feedback_failed=feedback_failed,
    )
def assess_rate_qualification_trials(
    *, target_rate_hz: int, trials: tuple[RateQualificationEvidence, ...]
) -> RateQualificationTrialsResult:
    """Qualify a rate only after three individually passing round trips.

    No averaging can hide a failed trial. Any Encoder feedback deficiency is a
    terminal data-quality result for this rate level; do not run another trial.
    Call after each trial and check ``may_continue`` before starting another.
    """

    if (
        isinstance(target_rate_hz, bool)
        or not isinstance(target_rate_hz, int)
        or target_rate_hz not in QUALIFICATION_UPDATE_RATES_HZ
    ):
        raise ValueError("target_rate_hz must be one of the frozen qualification rates")
    if len(trials) > RATE_TRIALS_PER_LEVEL:
        raise ValueError("trials exceed the frozen per-rate maximum")

    results: list[RateQualificationResult] = []
    feedback_failure_trial: int | None = None
    for index, evidence in enumerate(trials, start=1):
        if not isinstance(evidence, RateQualificationEvidence):
            raise ValueError("trials must contain RateQualificationEvidence values")
        if evidence.target_rate_hz != target_rate_hz:
            raise ValueError("all trials must use the requested qualification rate")
        if feedback_failure_trial is not None:
            raise ValueError("trials must stop after insufficient Encoder feedback")
        result = assess_rate_qualification(evidence)
        results.append(result)
        if result.feedback_verdict == "insufficient_feedback":
            feedback_failure_trial = index

    if feedback_failure_trial is not None:
        verdict: QualificationVerdict = "insufficient_feedback"
    elif any(result.timing_failed for result in results):
        verdict = "failed"
    elif len(results) < RATE_TRIALS_PER_LEVEL or any(
        not result.qualified for result in results
    ):
        verdict = "insufficient_data"
    else:
        verdict = "qualified"
    return RateQualificationTrialsResult(
        target_rate_hz=target_rate_hz,
        verdict=verdict,
        trial_results=tuple(results),
        first_insufficient_feedback_trial=feedback_failure_trial,
        may_continue=(
            feedback_failure_trial is None and len(results) < RATE_TRIALS_PER_LEVEL
        ),
    )


def _verdict(
    missing: tuple[str, ...],
    failed: tuple[str, ...],
    *,
    missing_verdict: Literal["insufficient_data", "insufficient_feedback"],
    failed_verdict: Literal["failed", "insufficient_feedback"],
) -> QualificationVerdict:
    if missing:
        return missing_verdict
    return failed_verdict if failed else "qualified"


def _nonnegative_finite(name: str, value: float) -> float:
    result = _finite(name, value)
    if result < 0.0:
        raise ValueError(f"{name} must be non-negative")
    return result


def _finite(name: str, value: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite number")
    return result
