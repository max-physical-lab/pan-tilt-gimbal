from __future__ import annotations

import pytest

from gimbalctl.phase1_study_acceptance import (
    EndpointAxisEvidence,
    EndpointSample,
    MotionAcceptanceEvidence,
    MotionAcceptanceStatus,
    RateQualificationEvidence,
    assess_motion_acceptance,
    assess_rate_qualification,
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


def _settled_samples(*, error: float = 0.35, speed: float = 0.25) -> tuple[EndpointSample, ...]:
    return tuple(
        EndpointSample(
            read_cycle_id=cycle,
            monotonic_seconds=timestamp,
            error_degrees=error,
            driver_speed_dps=speed,
            sample_age_seconds=0.5,
            is_fresh=True,
        )
        for cycle, timestamp in ((1, 0.0), (2, 0.1), (3, 0.2))
    )


def _axis(
    *,
    offset: float = 10.0,
    tracking: float | None = 0.35,
    samples: tuple[EndpointSample, ...] | None = None,
) -> EndpointAxisEvidence:
    return EndpointAxisEvidence(
        maximum_absolute_target_offset_degrees=offset,
        peak_tracking_error_degrees=tracking,
        endpoint_samples=_settled_samples() if samples is None else samples,
    )


def test_motion_acceptance_accepts_endpoint_tracking_and_sample_boundaries() -> None:
    result = assess_motion_acceptance(
        MotionAcceptanceEvidence(
            runtime_settled=True,
            f5_write_error_count=0,
            axes=(_axis(), _axis(offset=0.0, tracking=None)),
        )
    )

    assert result.status is MotionAcceptanceStatus.PASSED


def test_tracking_threshold_uses_ten_percent_of_session_offset_above_its_floor() -> None:
    result = assess_motion_acceptance(
        MotionAcceptanceEvidence(True, 0, (_axis(offset=10.0, tracking=1.0),))
    )

    assert result.status is MotionAcceptanceStatus.PASSED


def test_zero_motion_axis_skips_tracking_but_still_needs_endpoint_evidence() -> None:
    missing_endpoint = _axis(offset=0.0, tracking=None, samples=())
    result = assess_motion_acceptance(
        MotionAcceptanceEvidence(True, 0, (missing_endpoint,))
    )

    assert result.status is MotionAcceptanceStatus.INSUFFICIENT_FEEDBACK
    assert result.feedback_gaps == ("axis[0].endpoint_samples",)


def test_endpoint_uses_last_three_fresh_cycles_and_does_not_reject_opaque_cycle_ids() -> None:
    samples = (
        EndpointSample(-7, -0.1, 9.0, 4.0, 0.9, False),
        EndpointSample(0, 0.0, 0.1, 0.1, 0.1, True),
        EndpointSample(1, 0.1, 0.2, 0.2, 0.2, True),
        EndpointSample(2, 0.2, 0.3, 0.25, 0.5, True),
    )
    result = assess_motion_acceptance(MotionAcceptanceEvidence(True, 0, (_axis(samples=samples),)))

    assert result.status is MotionAcceptanceStatus.PASSED


@pytest.mark.parametrize(
    ("samples", "gap"),
    [
        (_settled_samples()[:2], "endpoint_samples"),
        (
            (
                EndpointSample(1, 1.0, 0.0, 0.0, 0.1, True),
                EndpointSample(1, 1.1, 0.0, 0.0, 0.1, True),
                EndpointSample(2, 1.2, 0.0, 0.0, 0.1, True),
            ),
            "distinct_read_cycles",
        ),
        (
            (
                EndpointSample(1, 1.0, 0.0, 0.0, 0.1, True),
                EndpointSample(2, 1.1, 0.0, 0.0, 0.1, True),
                EndpointSample(3, 0.2, 0.0, 0.0, 0.6, True),
            ),
            "sample_age",
        ),
        (
            (
                EndpointSample(1, 1.0, 0.0, 0.0, 0.1, True),
                EndpointSample(2, 1.05, 0.0, 0.0, 0.1, True),
                EndpointSample(3, 1.1, 0.0, 0.0, 0.1, True),
            ),
            "endpoint_sample_span",
        ),
    ],
)
def test_incomplete_endpoint_feedback_is_not_a_motor_failure(
    samples: tuple[EndpointSample, ...], gap: str
) -> None:
    result = assess_motion_acceptance(
        MotionAcceptanceEvidence(True, 0, (_axis(samples=samples),))
    )

    assert result.status is MotionAcceptanceStatus.INSUFFICIENT_FEEDBACK
    assert result.motion_failures == ()
    assert result.feedback_gaps == (f"axis[0].{gap}",)


@pytest.mark.parametrize(
    ("evidence", "failure"),
    [
        (MotionAcceptanceEvidence(False, 0, (_axis(),)), "runtime_not_settled"),
        (MotionAcceptanceEvidence(True, 1, (_axis(),)), "f5_write_errors"),
        (
            MotionAcceptanceEvidence(True, 0, (_axis(offset=2.0, tracking=0.351),)),
            "axis[0].tracking_error",
        ),
        (
            MotionAcceptanceEvidence(True, 0, (_axis(samples=_settled_samples(error=0.351)),)),
            "axis[0].endpoint_error",
        ),
        (
            MotionAcceptanceEvidence(True, 0, (_axis(samples=_settled_samples(speed=0.251)),)),
            "axis[0].endpoint_speed",
        ),
    ],
)
def test_observed_motion_contract_violations_are_motion_failures(
    evidence: MotionAcceptanceEvidence, failure: str
) -> None:
    result = assess_motion_acceptance(evidence)

    assert result.status is MotionAcceptanceStatus.FAILED
    assert failure in result.motion_failures


def test_missing_feedback_never_turns_into_an_observed_motion_failure() -> None:
    result = assess_motion_acceptance(
        MotionAcceptanceEvidence(
            runtime_settled=None,
            f5_write_error_count=None,
            axes=(_axis(tracking=None, samples=()),),
        )
    )

    assert result.status is MotionAcceptanceStatus.INSUFFICIENT_FEEDBACK
    assert result.motion_failures == ()
    assert result.evidence_gaps == ("runtime_settled", "f5_write_error_count")
