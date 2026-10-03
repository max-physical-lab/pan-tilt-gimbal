from __future__ import annotations

import math
from dataclasses import replace

import pytest

from gimbalctl.position_stream_filter import (
    FilterResetReason,
    PositionStreamInputFilter,
)
from gimbalctl.position_stream_intent import PositionStreamIntent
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
    smoother = PositionStreamInputFilter(time_constant_seconds=1.0)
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
