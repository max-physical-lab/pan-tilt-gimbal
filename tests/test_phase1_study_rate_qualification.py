from __future__ import annotations

import pytest

from gimbalctl.phase1_study_rate_qualification import (
    RATE_TRIALS_PER_LEVEL,
    RateQualificationEvidence,
    assess_rate_qualification,
    assess_rate_qualification_trials,
)


@pytest.mark.parametrize("target_rate_hz", [100, 200, 500])
def test_rate_qualification_accepts_all_inclusive_thresholds(target_rate_hz: int) -> None:
    result = assess_rate_qualification(
        RateQualificationEvidence(
            target_rate_hz=target_rate_hz,
            moving_f5_average_rate_hz=target_rate_hz * 0.9,
            write_interval_p95_seconds=1.5 / target_rate_hz,
            late_interval_ratio=0.01,
            encoder_rate_hz=target_rate_hz * 0.8,
            encoder_sample_age_p95_seconds=2.0 / target_rate_hz,
            maximum_encoder_gap_seconds=3.0 / target_rate_hz,
        )
    )

    assert result.qualified
    assert result.timing_verdict == "qualified"
    assert result.feedback_verdict == "qualified"


def test_rate_qualification_rejects_a_rate_outside_the_frozen_ladder() -> None:
    with pytest.raises(ValueError, match="frozen qualification rates"):
        RateQualificationEvidence(300, 300, 0.003, 0.0, 300, 0.003, 0.003)


def test_rate_qualification_separates_timing_failures_from_missing_encoder_data() -> None:
    result = assess_rate_qualification(
        RateQualificationEvidence(
            target_rate_hz=200,
            moving_f5_average_rate_hz=179.9,
            write_interval_p95_seconds=0.0075,
            late_interval_ratio=0.0,
            encoder_rate_hz=None,
            encoder_sample_age_p95_seconds=None,
            maximum_encoder_gap_seconds=None,
        )
    )

    assert not result.qualified
    assert result.timing_verdict == "failed"
    assert result.timing_failed == ("moving_f5_average_rate_hz",)
    assert result.feedback_verdict == "insufficient_feedback"
    assert result.feedback_missing == (
        "encoder_rate_hz",
        "encoder_sample_age_p95_seconds",
        "maximum_encoder_gap_seconds",
    )


def test_rate_qualification_does_not_turn_missing_command_metrics_into_failure() -> None:
    result = assess_rate_qualification(
        RateQualificationEvidence(
            target_rate_hz=500,
            moving_f5_average_rate_hz=None,
            write_interval_p95_seconds=None,
            late_interval_ratio=None,
            encoder_rate_hz=400,
            encoder_sample_age_p95_seconds=0.004,
            maximum_encoder_gap_seconds=0.006,
        )
    )

    assert result.timing_verdict == "insufficient_data"
    assert result.timing_failed == ()
    assert result.feedback_verdict == "qualified"


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("moving_f5_average_rate_hz", 89.9),
        ("write_interval_p95_seconds", 0.01501),
        ("late_interval_ratio", 0.01001),
        ("encoder_rate_hz", 79.9),
        ("encoder_sample_age_p95_seconds", 0.02001),
        ("maximum_encoder_gap_seconds", 0.03001),
    ],
)
def test_rate_qualification_fails_each_measured_limit(field: str, value: float) -> None:
    values = {
        "target_rate_hz": 100,
        "moving_f5_average_rate_hz": 90.0,
        "write_interval_p95_seconds": 0.015,
        "late_interval_ratio": 0.01,
        "encoder_rate_hz": 80.0,
        "encoder_sample_age_p95_seconds": 0.02,
        "maximum_encoder_gap_seconds": 0.03,
    }
    values[field] = value

    result = assess_rate_qualification(RateQualificationEvidence(**values))

    assert field in result.timing_failed + result.feedback_failed
    if field.startswith("encoder_") or field == "maximum_encoder_gap_seconds":
        assert result.feedback_verdict == "insufficient_feedback"


def _rate_trial(target_rate_hz: int = 100, **overrides: float | None) -> RateQualificationEvidence:
    values: dict[str, int | float | None] = {
        "target_rate_hz": target_rate_hz,
        "moving_f5_average_rate_hz": 95.0,
        "write_interval_p95_seconds": 0.01,
        "late_interval_ratio": 0.0,
        "encoder_rate_hz": 90.0,
        "encoder_sample_age_p95_seconds": 0.01,
        "maximum_encoder_gap_seconds": 0.02,
    }
    values.update(overrides)
    return RateQualificationEvidence(**values)


def test_rate_level_requires_three_individually_passing_trials() -> None:
    first_two = assess_rate_qualification_trials(
        target_rate_hz=100,
        trials=(_rate_trial(), _rate_trial()),
    )
    all_three = assess_rate_qualification_trials(
        target_rate_hz=100,
        trials=(_rate_trial(), _rate_trial(), _rate_trial()),
    )

    assert RATE_TRIALS_PER_LEVEL == 3
    assert first_two.verdict == "insufficient_data"
    assert first_two.may_continue
    assert all_three.qualified
    assert not all_three.may_continue


def test_rate_level_does_not_average_a_timing_failure_away() -> None:
    result = assess_rate_qualification_trials(
        target_rate_hz=100,
        trials=(
            _rate_trial(moving_f5_average_rate_hz=80.0),
            _rate_trial(),
            _rate_trial(),
        ),
    )

    assert result.verdict == "failed"
    assert not result.qualified
    assert result.trial_results[0].timing_failed == ("moving_f5_average_rate_hz",)


def test_rate_level_stops_when_any_trial_has_encoder_feedback_shortfall() -> None:
    result = assess_rate_qualification_trials(
        target_rate_hz=100,
        trials=(_rate_trial(encoder_rate_hz=70.0),),
    )

    assert result.verdict == "insufficient_feedback"
    assert result.first_insufficient_feedback_trial == 1
    assert not result.may_continue
    assert result.trial_results[0].feedback_failed == ("encoder_rate_hz",)


def test_rate_level_rejects_trials_after_encoder_shortfall() -> None:
    with pytest.raises(ValueError, match="must stop after insufficient Encoder feedback"):
        assess_rate_qualification_trials(
            target_rate_hz=100,
            trials=(_rate_trial(encoder_rate_hz=70.0), _rate_trial()),
        )
