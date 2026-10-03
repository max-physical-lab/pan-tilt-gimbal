from __future__ import annotations

import pytest

from gimbalctl.phase1_study_motion_acceptance import (
    EndpointAxisEvidence,
    EndpointSample,
    MotionAcceptanceEvidence,
    MotionAcceptanceStatus,
    MotionAxis,
    MotionFinding,
    MotionOperationalFailure,
    MotionQualityFailure,
    assess_motion_acceptance,
)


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
    axis: MotionAxis = MotionAxis.PAN,
    offset: float = 10.0,
    tracking: float | None = 0.35,
    samples: tuple[EndpointSample, ...] | None = None,
) -> EndpointAxisEvidence:
    return EndpointAxisEvidence(
        axis=axis,
        maximum_absolute_target_offset_degrees=offset,
        peak_tracking_error_degrees=tracking,
        endpoint_samples=_settled_samples() if samples is None else samples,
    )


def test_motion_acceptance_accepts_endpoint_tracking_and_sample_boundaries() -> None:
    result = assess_motion_acceptance(
        MotionAcceptanceEvidence(
            runtime_settled=True,
            f5_write_error_count=0,
            axes=(_axis(), _axis(axis=MotionAxis.TILT, offset=0.0, tracking=None)),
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
    assert result.feedback_gaps == ("pan.endpoint_samples",)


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
    assert result.feedback_gaps == (f"pan.{gap}",)


@pytest.mark.parametrize(
    ("evidence", "failure"),
    [
        (MotionAcceptanceEvidence(False, 0, (_axis(),)), MotionQualityFailure.RUNTIME_NOT_SETTLED),
        (
            MotionAcceptanceEvidence(True, 0, (_axis(offset=2.0, tracking=0.351),)),
            MotionQualityFailure.TRACKING_ERROR,
        ),
        (
            MotionAcceptanceEvidence(True, 0, (_axis(samples=_settled_samples(error=0.351)),)),
            MotionQualityFailure.ENDPOINT_ERROR,
        ),
        (
            MotionAcceptanceEvidence(True, 0, (_axis(samples=_settled_samples(speed=0.251)),)),
            MotionQualityFailure.ENDPOINT_SPEED,
        ),
    ],
)
def test_observed_motion_contract_violations_are_motion_failures(
    evidence: MotionAcceptanceEvidence, failure: MotionQualityFailure
) -> None:
    result = assess_motion_acceptance(evidence)

    assert result.status is MotionAcceptanceStatus.FAILED
    assert len(result.motion_failures) == 1
    assert result.motion_failures == (
        MotionFinding(
            failure,
            None if failure is MotionQualityFailure.RUNTIME_NOT_SETTLED else MotionAxis.PAN,
        ),
    )
    assert result.refinement_eligible


def test_f5_write_error_is_an_operational_failure_not_a_refinement_bracket() -> None:
    result = assess_motion_acceptance(MotionAcceptanceEvidence(True, 1, (_axis(),)))

    assert result.status is MotionAcceptanceStatus.FAILED
    assert result.motion_failures == ()
    assert result.operational_failures == (
        MotionFinding(MotionOperationalFailure.F5_WRITE_ERRORS, None),
    )
    assert not result.refinement_eligible


def test_quality_failure_with_incomplete_feedback_cannot_form_a_bracket() -> None:
    result = assess_motion_acceptance(
        MotionAcceptanceEvidence(
            True,
            0,
            (
                _axis(offset=2.0, tracking=0.351),
                _axis(axis=MotionAxis.TILT, offset=0.0, tracking=None, samples=()),
            ),
        )
    )

    assert result.status is MotionAcceptanceStatus.FAILED
    assert result.motion_failures == (
        MotionFinding(MotionQualityFailure.TRACKING_ERROR, MotionAxis.PAN),
    )
    assert result.feedback_gaps
    assert not result.refinement_eligible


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


def test_same_quality_failure_on_both_axes_keeps_stable_axis_identity() -> None:
    result = assess_motion_acceptance(
        MotionAcceptanceEvidence(
            True,
            0,
            (
                _axis(axis=MotionAxis.PAN, offset=2.0, tracking=0.351),
                _axis(axis=MotionAxis.TILT, offset=2.0, tracking=0.351),
            ),
        )
    )

    assert result.motion_failures == (
        MotionFinding(MotionQualityFailure.TRACKING_ERROR, MotionAxis.PAN),
        MotionFinding(MotionQualityFailure.TRACKING_ERROR, MotionAxis.TILT),
    )
    assert result.refinement_eligible


def test_axis_evidence_rejects_duplicate_axis_identity() -> None:
    with pytest.raises(ValueError, match="distinct MotionAxis identities"):
        MotionAcceptanceEvidence(True, 0, (_axis(axis=MotionAxis.PAN), _axis(axis=MotionAxis.PAN)))
