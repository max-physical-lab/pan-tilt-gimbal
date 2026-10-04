from __future__ import annotations

import math
from dataclasses import replace

import pytest

from gimbalctl.position_stream_filter import (
    FilterResetReason,
    PositionStreamInputFilter,
    PositionStreamJumpRejected,
)
from gimbalctl.position_stream_intent import PositionStreamIntent, PositionStreamQuality
from gimbalctl.position_stream_mailbox import LatestPositionStreamMailbox


def intent(
    *,
    pan: float = 0.0,
    tilt: float = 0.0,
    reference_id: str = "home-a",
    reference_epoch: int = 1,
    source: str = "manual",
    sequence: int = 1,
    sampled_at: float = 1.0,
    ttl: float = 0.5,
    quality_status: PositionStreamQuality = PositionStreamQuality.VALID,
) -> PositionStreamIntent:
    return PositionStreamIntent(
        pan_angle_deg=pan,
        tilt_angle_deg=tilt,
        reference_id=reference_id,
        reference_epoch=reference_epoch,
        source_id=source,
        sequence=sequence,
        sampled_at_monotonic_seconds=sampled_at,
        ttl_seconds=ttl,
        quality_status=quality_status,
    )


@pytest.mark.parametrize(
    ("changes", "message"),
    [
        ({"pan_angle_deg": float("nan")}, "pan_angle_deg"),
        ({"tilt_angle_deg": float("inf")}, "tilt_angle_deg"),
        ({"sampled_at_monotonic_seconds": float("nan")}, "sampled_at_monotonic_seconds"),
        ({"ttl_seconds": float("inf")}, "ttl_seconds"),
        ({"ttl_seconds": 0.0}, "ttl_seconds"),
        ({"reference_epoch": -1}, "reference_epoch"),
        ({"reference_epoch": True}, "reference_epoch"),
        ({"sequence": 0}, "sequence"),
        ({"sequence": True}, "sequence"),
        ({"source_id": ""}, "source_id"),
        ({"reference_id": ""}, "reference_id"),
        ({"quality_status": "invalid"}, "quality_status"),
    ],
)
def test_intent_rejects_invalid_contract_values(changes: dict[str, object], message: str) -> None:
    with pytest.raises(ValueError, match=message):
        replace(intent(), **changes)


def test_intent_uses_unwrapped_dual_axis_angles_and_explicit_reference_identity() -> None:
    sample = intent(pan=725.5, tilt=-540.25, reference_id="operator-zero-v2", reference_epoch=9)

    assert sample.pan_angle_deg == 725.5
    assert sample.tilt_angle_deg == -540.25
    assert sample.reference_id == "operator-zero-v2"
    assert sample.reference_epoch == 9


def test_freshness_accepts_ttl_boundary_and_rejects_future_or_expired_samples() -> None:
    sample = intent(sampled_at=10.0, ttl=0.25)

    assert sample.is_fresh(now_monotonic_seconds=10.25)
    assert not sample.is_fresh(now_monotonic_seconds=9.99)
    assert not sample.is_fresh(now_monotonic_seconds=10.250001)
    with pytest.raises(ValueError, match="future-dated"):
        sample.validate_fresh(now_monotonic_seconds=9.99)
    with pytest.raises(ValueError, match="expired"):
        sample.validate_fresh(now_monotonic_seconds=10.250001)


def test_mailbox_keeps_only_newest_fresh_sample_and_rejects_old_sequence_or_time() -> None:
    mailbox = LatestPositionStreamMailbox()
    first = intent(sequence=1, sampled_at=1.0)
    newest = intent(pan=12.0, tilt=-5.0, sequence=2, sampled_at=1.1)

    assert mailbox.submit(first, now_monotonic_seconds=1.0)
    assert not mailbox.submit(intent(sequence=1, sampled_at=1.05), now_monotonic_seconds=1.05)
    assert mailbox.submit(newest, now_monotonic_seconds=1.1)
    assert not mailbox.submit(intent(sequence=3, sampled_at=1.09), now_monotonic_seconds=1.1)
    assert mailbox.latest(now_monotonic_seconds=1.2) == newest
    assert mailbox.latest(now_monotonic_seconds=1.6001) is None


def test_mailbox_allows_new_source_but_requires_reference_epoch_to_advance() -> None:
    mailbox = LatestPositionStreamMailbox()
    assert mailbox.submit(intent(sequence=40), now_monotonic_seconds=1.0)
    handoff = intent(source="joystick", sequence=1, sampled_at=1.1)
    assert mailbox.submit(handoff, now_monotonic_seconds=1.1)
    assert mailbox.latest(now_monotonic_seconds=1.1) == handoff
    assert not mailbox.submit(
        intent(source="camera", sequence=90, sampled_at=1.2, reference_epoch=0),
        now_monotonic_seconds=1.2,
    )
    with pytest.raises(ValueError, match="without incrementing"):
        mailbox.submit(
            intent(source="joystick", sequence=2, sampled_at=1.2, reference_id="home-b"),
            now_monotonic_seconds=1.2,
        )
    next_reference = intent(
        source="joystick",
        sequence=2,
        sampled_at=1.2,
        reference_id="home-b",
        reference_epoch=2,
    )
    assert mailbox.submit(next_reference, now_monotonic_seconds=1.2)


def test_mailbox_expiry_does_not_allow_reference_epoch_to_move_backwards() -> None:
    mailbox = LatestPositionStreamMailbox()
    assert mailbox.submit(intent(ttl=0.1), now_monotonic_seconds=1.0)
    assert mailbox.latest(now_monotonic_seconds=1.2) is None
    assert not mailbox.submit(
        intent(sequence=2, sampled_at=1.3, ttl=0.2, reference_epoch=0),
        now_monotonic_seconds=1.3,
    )


def test_filter_applies_time_based_smoothing_and_preserves_raw_intent() -> None:
    smoother = PositionStreamInputFilter(time_constant_seconds=0.1)
    first = intent(pan=0.0, tilt=20.0, sequence=1, sampled_at=2.0)
    second = intent(pan=10.0, tilt=0.0, sequence=2, sampled_at=2.1)

    seeded = smoother.update(first, now_monotonic_seconds=2.0)
    filtered = smoother.update(second, now_monotonic_seconds=2.1)

    assert seeded.reset_reason is FilterResetReason.INITIAL
    assert seeded.alpha == 1.0
    assert filtered.intent is second
    assert filtered.alpha == pytest.approx(1.0 - math.exp(-1.0))
    assert filtered.pan_angle_deg == pytest.approx(6.3212055883)
    assert filtered.tilt_angle_deg == pytest.approx(7.3575888234)
    assert filtered.input_age_seconds == pytest.approx(0.0)
    assert filtered.elapsed_since_previous_sample_seconds == pytest.approx(0.1)
    assert filtered.response_fraction_of_current_error == pytest.approx(filtered.alpha)
    assert filtered.response_remaining_fraction == pytest.approx(1.0 - filtered.alpha)
    assert filtered.time_constant_seconds == pytest.approx(0.1)
    assert filtered.cutoff_frequency_hz == pytest.approx(1.0 / (2.0 * math.pi * 0.1))
    assert filtered.step_response_63_percent_seconds == pytest.approx(0.1)
    assert filtered.step_response_95_percent_seconds == pytest.approx(0.1 * math.log(20.0))


def test_filter_seeds_with_quality_metadata_and_reports_no_filter_delay_on_reset() -> None:
    smoother = PositionStreamInputFilter(time_constant_seconds=0.25)

    sample = smoother.update(
        intent(pan=12.0, quality_status=PositionStreamQuality.DEGRADED),
        now_monotonic_seconds=1.0,
    )

    assert sample.quality_status is PositionStreamQuality.DEGRADED
    assert sample.reset_reason is FilterResetReason.INITIAL
    assert sample.elapsed_since_previous_sample_seconds is None
    assert sample.response_fraction_of_current_error is None
    assert sample.response_remaining_fraction is None
    assert sample.input_age_seconds == pytest.approx(0.0)


def test_filter_trace_replay_is_deterministic_and_reports_per_interval_response() -> None:
    trace = [
        intent(pan=0.0, tilt=5.0, sequence=1, sampled_at=1.0),
        intent(pan=10.0, tilt=-5.0, sequence=2, sampled_at=1.1),
        intent(pan=20.0, tilt=15.0, sequence=3, sampled_at=1.3),
    ]

    def replay() -> list[tuple[float, float, float | None, FilterResetReason | None]]:
        smoother = PositionStreamInputFilter(time_constant_seconds=0.2)
        samples = [
            smoother.update(sample, now_monotonic_seconds=sample.sampled_at_monotonic_seconds)
            for sample in trace
        ]
        return [
            (
                sample.pan_angle_deg,
                sample.tilt_angle_deg,
                sample.response_fraction_of_current_error,
                sample.reset_reason,
            )
            for sample in samples
        ]

    first_run = replay()
    second_run = replay()
    assert first_run == second_run
    assert first_run[0] == (0.0, 5.0, None, FilterResetReason.INITIAL)
    assert first_run[1][0] == pytest.approx(10.0 * (1.0 - math.exp(-0.5)))
    assert first_run[1][2] == pytest.approx(1.0 - math.exp(-0.5))
    assert first_run[2][0] == pytest.approx(
        first_run[1][0] + (1.0 - math.exp(-1.0)) * (20.0 - first_run[1][0])
    )


def test_filter_rejects_large_same_source_step_without_mutating_history() -> None:
    smoother = PositionStreamInputFilter(
        time_constant_seconds=0.1,
        max_input_delta_degrees=5.0,
    )
    smoother.update(intent(pan=0.0, sequence=1, sampled_at=1.0), now_monotonic_seconds=1.0)

    with pytest.raises(PositionStreamJumpRejected, match="max_input_delta_degrees"):
        smoother.update(
            intent(pan=6.0, sequence=2, sampled_at=1.1),
            now_monotonic_seconds=1.1,
        )

    accepted_after_rejection = smoother.update(
        intent(pan=4.0, sequence=3, sampled_at=1.2),
        now_monotonic_seconds=1.2,
    )
    expected = PositionStreamInputFilter(time_constant_seconds=0.1)
    expected.update(intent(pan=0.0, sequence=1, sampled_at=1.0), now_monotonic_seconds=1.0)
    expected_sample = expected.update(
        intent(pan=4.0, sequence=3, sampled_at=1.2),
        now_monotonic_seconds=1.2,
    )

    assert accepted_after_rejection.pan_angle_deg == pytest.approx(expected_sample.pan_angle_deg)


def test_filter_accepts_configured_boundary_and_does_not_compare_across_source_handoff() -> None:
    smoother = PositionStreamInputFilter(
        time_constant_seconds=0.1,
        max_input_delta_degrees=5.0,
    )
    smoother.update(intent(pan=0.0, sequence=1, sampled_at=1.0), now_monotonic_seconds=1.0)

    at_boundary = smoother.update(
        intent(pan=5.0, sequence=2, sampled_at=1.1),
        now_monotonic_seconds=1.1,
    )
    handoff = smoother.update(
        intent(pan=100.0, source="joystick", sequence=1, sampled_at=1.2),
        now_monotonic_seconds=1.2,
    )

    assert at_boundary.reset_reason is None
    assert handoff.reset_reason is FilterResetReason.SOURCE_CHANGED
    assert handoff.pan_angle_deg == 100.0
    assert handoff.elapsed_since_previous_sample_seconds is None


def test_invalid_nan_intent_is_rejected_without_changing_replay_state() -> None:
    smoother = PositionStreamInputFilter(time_constant_seconds=0.1)
    first = intent(pan=2.0, sequence=1, sampled_at=1.0)
    smoother.update(first, now_monotonic_seconds=1.0)

    with pytest.raises(ValueError, match="pan_angle_deg"):
        replace(intent(sequence=2, sampled_at=1.1), pan_angle_deg=float("nan"))

    resumed = smoother.update(
        intent(pan=8.0, sequence=2, sampled_at=1.1),
        now_monotonic_seconds=1.1,
    )
    expected = PositionStreamInputFilter(time_constant_seconds=0.1)
    expected.update(first, now_monotonic_seconds=1.0)
    expected_sample = expected.update(
        intent(pan=8.0, sequence=2, sampled_at=1.1),
        now_monotonic_seconds=1.1,
    )
    assert resumed.pan_angle_deg == pytest.approx(expected_sample.pan_angle_deg)


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        ({"source": "camera", "sequence": 1}, FilterResetReason.SOURCE_CHANGED),
        (
            {"reference_id": "home-b", "reference_epoch": 2, "sequence": 2},
            FilterResetReason.REFERENCE_CHANGED,
        ),
    ],
)
def test_filter_resets_instead_of_blending_across_handoff_or_reference_change(
    change: dict[str, object],
    reason: FilterResetReason,
) -> None:
    smoother = PositionStreamInputFilter(
        time_constant_seconds=1.0,
        max_input_delta_degrees=1.0,
    )
    smoother.update(intent(pan=100.0, tilt=-100.0), now_monotonic_seconds=1.0)
    changed = smoother.update(
        intent(pan=-30.0, tilt=45.0, sampled_at=1.1, **change),
        now_monotonic_seconds=1.1,
    )

    assert changed.reset_reason is reason
    assert changed.pan_angle_deg == -30.0
    assert changed.tilt_angle_deg == 45.0


def test_filter_resets_after_previous_sample_ttl_expires() -> None:
    smoother = PositionStreamInputFilter(time_constant_seconds=1.0)
    smoother.update(intent(pan=100.0, ttl=0.05), now_monotonic_seconds=1.0)

    resumed = smoother.update(
        intent(pan=-5.0, sequence=2, sampled_at=1.2),
        now_monotonic_seconds=1.2,
    )

    assert resumed.reset_reason is FilterResetReason.STALE_INPUT_GAP
    assert resumed.pan_angle_deg == -5.0


def test_expired_input_is_rejected_and_next_sample_replays_from_last_valid_state() -> None:
    smoother = PositionStreamInputFilter(time_constant_seconds=0.2)
    first = intent(pan=10.0, sequence=1, sampled_at=1.0, ttl=0.1)
    smoother.update(first, now_monotonic_seconds=1.0)

    with pytest.raises(ValueError, match="expired"):
        smoother.update(
            intent(pan=100.0, sequence=2, sampled_at=1.05, ttl=0.1),
            now_monotonic_seconds=1.2,
        )

    resumed = smoother.update(
        intent(pan=-5.0, sequence=2, sampled_at=1.21, ttl=0.5),
        now_monotonic_seconds=1.21,
    )
    assert resumed.reset_reason is FilterResetReason.STALE_INPUT_GAP
    assert resumed.pan_angle_deg == -5.0


def test_filter_rejects_non_increasing_sequence_timestamp_and_expired_input() -> None:
    smoother = PositionStreamInputFilter(time_constant_seconds=0.1)
    smoother.update(intent(sequence=3, sampled_at=1.0), now_monotonic_seconds=1.0)

    with pytest.raises(ValueError, match="sequence must increase"):
        smoother.update(intent(sequence=3, sampled_at=1.1), now_monotonic_seconds=1.1)
    with pytest.raises(ValueError, match="timestamp must increase"):
        smoother.update(intent(sequence=4, sampled_at=1.0), now_monotonic_seconds=1.1)
    with pytest.raises(ValueError, match="expired"):
        smoother.update(intent(sequence=4, sampled_at=1.1, ttl=0.01), now_monotonic_seconds=1.2)


def test_filter_reset_discards_prior_source_history() -> None:
    smoother = PositionStreamInputFilter(time_constant_seconds=0.1)
    smoother.update(intent(pan=15.0), now_monotonic_seconds=1.0)
    smoother.reset()

    fresh = smoother.update(intent(pan=-4.0, sampled_at=1.1), now_monotonic_seconds=1.1)

    assert fresh.reset_reason is FilterResetReason.INITIAL
    assert fresh.pan_angle_deg == -4.0
