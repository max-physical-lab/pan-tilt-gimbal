from __future__ import annotations

from dataclasses import replace

import pytest

from gimbalctl.position_stream.coordinator import (
    PositionStreamCoordinator,
    PositionStreamDecisionKind,
    PositionStreamRejectReason,
    PositionStreamStopReason,
)
from gimbalctl.position_stream.filter import FilterResetReason
from gimbalctl.position_stream.intent import PositionStreamIntent


def make_intent(
    *,
    source: str = "manual",
    sequence: int = 1,
    sampled_at: float = 1.0,
    ttl: float = 0.5,
    reference_id: str = "home",
    reference_epoch: int = 1,
    pan: float = 0.0,
    tilt: float = 0.0,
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


def coordinator(*, max_input_delta_degrees: float | None = None) -> PositionStreamCoordinator:
    return PositionStreamCoordinator(
        source_priorities={"manual": 10, "camera": 20, "peer": 10, "low": 5},
        reference_id="home",
        reference_epoch=1,
        filter_time_constant_seconds=0.2,
        filter_max_input_delta_degrees=max_input_delta_degrees,
    )


def test_empty_coordinator_returns_explicit_stop_and_no_motor_command() -> None:
    control = coordinator()

    decision = control.evaluate(now_monotonic_seconds=1.0)

    assert decision.kind is PositionStreamDecisionKind.STOP
    assert decision.reason is PositionStreamStopReason.NO_VALID_LEASE
    assert decision.filtered_sample is None
    assert control.is_current(decision, now_monotonic_seconds=1.0)


def test_priority_handoff_is_strict_and_equal_priority_keeps_current_owner() -> None:
    control = coordinator()
    first = control.submit(make_intent(), now_monotonic_seconds=1.0)
    assert first.kind is PositionStreamDecisionKind.ACCEPTED
    assert control.lease_source_id == "manual"

    lower = control.submit(
        make_intent(source="low", sequence=1, sampled_at=1.1),
        now_monotonic_seconds=1.1,
    )
    tied = control.submit(
        make_intent(source="peer", sequence=1, sampled_at=1.2),
        now_monotonic_seconds=1.2,
    )
    assert lower.reason is PositionStreamRejectReason.LOWER_PRIORITY
    assert tied.reason is PositionStreamRejectReason.EQUAL_PRIORITY
    assert control.lease_source_id == "manual"

    next_manual = control.submit(
        make_intent(sequence=2, sampled_at=1.3, pan=8.0),
        now_monotonic_seconds=1.3,
    )
    assert next_manual.kind is PositionStreamDecisionKind.ACCEPTED
    assert control.lease_source_id == "manual"


def test_higher_priority_preemption_seeds_directly_without_claiming_safe_handoff() -> None:
    control = coordinator()
    control.submit(make_intent(pan=60.0), now_monotonic_seconds=1.0)
    old_active = control.evaluate(now_monotonic_seconds=1.0)
    assert old_active.filtered_sample is not None
    assert old_active.filtered_sample.pan_angle_deg == 60.0

    accepted = control.submit(
        make_intent(source="camera", sequence=1, sampled_at=1.1, pan=-20.0, tilt=12.0),
        now_monotonic_seconds=1.1,
    )
    assert accepted.kind is PositionStreamDecisionKind.ACCEPTED
    assert control.lease_source_id == "camera"
    assert not control.is_current(old_active, now_monotonic_seconds=1.11)

    active = control.evaluate(now_monotonic_seconds=1.11)
    assert active.kind is PositionStreamDecisionKind.ACTIVE
    assert active.filtered_sample is not None
    assert active.filtered_sample.reset_reason is FilterResetReason.INITIAL
    # This ACTIVE domain decision seeds the new input directly; it does not
    # establish that an actuator transition between these targets is smooth.
    assert active.filtered_sample.pan_angle_deg == -20.0
    assert active.filtered_sample.tilt_angle_deg == 12.0


def test_filter_jump_rejection_returns_current_stop_and_revokes_stale_intent() -> None:
    control = coordinator(max_input_delta_degrees=5.0)
    control.submit(make_intent(pan=0.0), now_monotonic_seconds=1.0)
    previous_active = control.evaluate(now_monotonic_seconds=1.0)
    accepted_jump = control.submit(
        make_intent(sequence=2, sampled_at=1.1, pan=6.0),
        now_monotonic_seconds=1.1,
    )

    rejected = control.evaluate(now_monotonic_seconds=1.1)

    assert accepted_jump.kind is PositionStreamDecisionKind.ACCEPTED
    assert rejected.kind is PositionStreamDecisionKind.STOP
    assert rejected.reason is PositionStreamStopReason.INPUT_JUMP_REJECTED
    assert rejected.filtered_sample is None
    assert control.lease_source_id is None
    assert control.is_current(rejected, now_monotonic_seconds=1.1)
    assert not control.is_current(accepted_jump, now_monotonic_seconds=1.1)
    assert not control.is_current(previous_active, now_monotonic_seconds=1.1)

    no_lease = control.evaluate(now_monotonic_seconds=1.2)
    assert no_lease.kind is PositionStreamDecisionKind.STOP
    assert no_lease.reason is PositionStreamStopReason.NO_VALID_LEASE
    assert no_lease.filtered_sample is None


def test_active_sample_is_cached_until_new_input_and_decisions_become_stale() -> None:
    control = coordinator()
    first = control.submit(make_intent(pan=5.0), now_monotonic_seconds=1.0)
    assert control.is_current(first, now_monotonic_seconds=1.0)
    active = control.evaluate(now_monotonic_seconds=1.0)
    later = control.evaluate(now_monotonic_seconds=1.1)

    assert active.filtered_sample is not None
    assert later.filtered_sample is not None
    assert later.filtered_sample.pan_angle_deg == active.filtered_sample.pan_angle_deg
    assert later.filtered_sample.input_age_seconds == pytest.approx(0.1)
    assert control.is_current(active, now_monotonic_seconds=1.1)

    second = control.submit(
        make_intent(sequence=2, sampled_at=1.2, pan=10.0),
        now_monotonic_seconds=1.2,
    )
    assert not control.is_current(first, now_monotonic_seconds=1.2)
    assert not control.is_current(active, now_monotonic_seconds=1.2)
    assert control.is_current(second, now_monotonic_seconds=1.2)


def test_expiry_returns_stop_releases_lease_and_restarts_filter_on_reacquire() -> None:
    control = coordinator()
    control.submit(make_intent(pan=70.0, ttl=0.1), now_monotonic_seconds=1.0)
    active = control.evaluate(now_monotonic_seconds=1.0)
    assert active.filtered_sample is not None
    assert not control.is_current(active, now_monotonic_seconds=1.100001)

    expired = control.evaluate(now_monotonic_seconds=1.100001)
    assert expired.kind is PositionStreamDecisionKind.STOP
    assert expired.reason is PositionStreamStopReason.LEASE_EXPIRED
    assert control.lease_source_id is None
    assert control.is_current(expired, now_monotonic_seconds=1.100001)

    control.submit(
        make_intent(sequence=2, sampled_at=1.2, ttl=0.2, pan=-4.0),
        now_monotonic_seconds=1.2,
    )
    resumed = control.evaluate(now_monotonic_seconds=1.2)
    assert resumed.filtered_sample is not None
    assert resumed.filtered_sample.reset_reason is FilterResetReason.INITIAL
    assert resumed.filtered_sample.pan_angle_deg == -4.0
    assert not control.is_current(expired, now_monotonic_seconds=1.2)


def test_submit_that_discovers_expired_lease_returns_stop_before_accepting_new_owner() -> None:
    control = coordinator()
    control.submit(make_intent(ttl=0.1), now_monotonic_seconds=1.0)

    stop = control.submit(
        make_intent(source="camera", sampled_at=1.2, ttl=0.2),
        now_monotonic_seconds=1.2,
    )
    assert stop.kind is PositionStreamDecisionKind.STOP
    assert stop.reason is PositionStreamStopReason.LEASE_EXPIRED
    assert control.lease_source_id is None

    accepted = control.submit(
        make_intent(source="camera", sampled_at=1.21, ttl=0.2),
        now_monotonic_seconds=1.21,
    )
    assert accepted.kind is PositionStreamDecisionKind.ACCEPTED
    assert control.lease_source_id == "camera"
    assert not control.is_current(stop, now_monotonic_seconds=1.2)


def test_reference_update_revokes_lease_resets_filter_and_rejects_old_epoch() -> None:
    control = coordinator()
    control.submit(make_intent(pan=22.0), now_monotonic_seconds=1.0)
    control.evaluate(now_monotonic_seconds=1.0)

    stop = control.update_reference(reference_id="home-v2", reference_epoch=2)
    assert stop.kind is PositionStreamDecisionKind.STOP
    assert stop.reason is PositionStreamStopReason.REFERENCE_CHANGED
    assert control.reference == ("home-v2", 2)
    assert control.lease_source_id is None

    rejected = control.submit(
        make_intent(sequence=2, sampled_at=1.1),
        now_monotonic_seconds=1.1,
    )
    assert rejected.reason is PositionStreamRejectReason.REFERENCE_MISMATCH

    accepted = control.submit(
        make_intent(
            sequence=1,
            sampled_at=1.2,
            reference_id="home-v2",
            reference_epoch=2,
            pan=-10.0,
        ),
        now_monotonic_seconds=1.2,
    )
    assert accepted.kind is PositionStreamDecisionKind.ACCEPTED
    active = control.evaluate(now_monotonic_seconds=1.2)
    assert active.filtered_sample is not None
    assert active.filtered_sample.reset_reason is FilterResetReason.INITIAL
    assert active.filtered_sample.pan_angle_deg == -10.0
    assert not control.is_current(stop, now_monotonic_seconds=1.2)


def test_stale_stop_decision_cannot_clear_a_newly_acquired_lease() -> None:
    """Model delayed stop handling after a fresh sample raced with stale tick."""

    control = coordinator()
    control.submit(make_intent(ttl=0.05), now_monotonic_seconds=1.0)
    stale_stop = control.evaluate(now_monotonic_seconds=1.051)
    assert stale_stop.reason is PositionStreamStopReason.LEASE_EXPIRED

    control.submit(
        make_intent(sequence=2, sampled_at=1.1, ttl=0.5, pan=3.0),
        now_monotonic_seconds=1.1,
    )
    assert not control.is_current(stale_stop, now_monotonic_seconds=1.1)
    current = control.evaluate(now_monotonic_seconds=1.1)
    assert current.kind is PositionStreamDecisionKind.ACTIVE
    assert control.is_current(current, now_monotonic_seconds=1.1)


@pytest.mark.parametrize(
    ("candidate", "reason"),
    [
        (make_intent(source="unconfigured"), PositionStreamRejectReason.UNKNOWN_SOURCE),
        (
            make_intent(reference_id="other"),
            PositionStreamRejectReason.REFERENCE_MISMATCH,
        ),
        (
            make_intent(sampled_at=2.0),
            PositionStreamRejectReason.FUTURE_DATED,
        ),
        (
            make_intent(sampled_at=0.0, ttl=0.5),
            PositionStreamRejectReason.EXPIRED,
        ),
    ],
)
def test_invalid_or_unconfigured_intents_are_rejected_without_acquiring(
    candidate: PositionStreamIntent,
    reason: PositionStreamRejectReason,
) -> None:
    control = coordinator()

    decision = control.submit(candidate, now_monotonic_seconds=1.0)

    assert decision.kind is PositionStreamDecisionKind.REJECTED
    assert decision.reason is reason
    assert control.lease_source_id is None
    assert control.evaluate(now_monotonic_seconds=1.0).kind is PositionStreamDecisionKind.STOP


def test_replayed_timestamp_or_source_sequence_is_rejected() -> None:
    control = coordinator()
    control.submit(make_intent(sequence=8), now_monotonic_seconds=1.0)

    duplicate_sequence = control.submit(
        make_intent(sequence=8, sampled_at=1.1),
        now_monotonic_seconds=1.1,
    )
    old_timestamp = control.submit(
        make_intent(sequence=9, sampled_at=1.0),
        now_monotonic_seconds=1.1,
    )
    assert duplicate_sequence.reason is PositionStreamRejectReason.NON_INCREASING_SEQUENCE
    assert old_timestamp.reason is PositionStreamRejectReason.OUT_OF_ORDER_TIMESTAMP
    assert control.lease_source_id == "manual"
    latest = control.evaluate(now_monotonic_seconds=1.1)
    assert latest.sequence == 8


def test_explicit_revoke_is_idempotent_and_requires_new_lease_before_streaming() -> None:
    control = coordinator()
    control.submit(make_intent(), now_monotonic_seconds=1.0)

    revoked = control.revoke()
    repeated = control.revoke()
    assert revoked.kind is PositionStreamDecisionKind.STOP
    assert revoked.reason is PositionStreamStopReason.EXPLICIT_REVOKE
    assert repeated.reason is PositionStreamStopReason.EXPLICIT_REVOKE
    assert control.lease_source_id is None
    assert control.evaluate(now_monotonic_seconds=1.1).reason is PositionStreamStopReason.NO_VALID_LEASE


@pytest.mark.parametrize(
    ("priorities", "reference_id", "reference_epoch"),
    [
        ({}, "home", 1),
        ({"manual": True}, "home", 1),
        ({"manual": 1}, "", 1),
        ({"manual": 1}, "home", True),
    ],
)
def test_configuration_rejects_invalid_priority_and_reference_values(
    priorities: dict[str, object],
    reference_id: str,
    reference_epoch: int,
) -> None:
    with pytest.raises(ValueError):
        PositionStreamCoordinator(
            source_priorities=priorities,  # type: ignore[arg-type]
            reference_id=reference_id,
            reference_epoch=reference_epoch,
            filter_time_constant_seconds=0.1,
        )


def test_reference_epoch_cannot_stay_the_same_or_move_backwards() -> None:
    control = coordinator()

    with pytest.raises(ValueError, match="must increase"):
        control.update_reference(reference_id="home", reference_epoch=1)
    with pytest.raises(ValueError, match="must increase"):
        control.update_reference(reference_id="older", reference_epoch=0)


def test_reference_update_allows_source_sequence_reset_but_not_time_reset() -> None:
    control = coordinator()
    control.submit(make_intent(sequence=40), now_monotonic_seconds=1.0)
    control.update_reference(reference_id="home-v2", reference_epoch=2)

    accepted = control.submit(
        make_intent(
            sequence=1,
            sampled_at=1.1,
            reference_id="home-v2",
            reference_epoch=2,
        ),
        now_monotonic_seconds=1.1,
    )
    old_time = control.submit(
        make_intent(
            sequence=2,
            sampled_at=1.0,
            reference_id="home-v2",
            reference_epoch=2,
        ),
        now_monotonic_seconds=1.1,
    )

    assert accepted.kind is PositionStreamDecisionKind.ACCEPTED
    assert old_time.reason is PositionStreamRejectReason.OUT_OF_ORDER_TIMESTAMP


def test_same_priority_owner_is_retained_even_if_contender_arrives_first_again() -> None:
    control = coordinator()
    control.submit(make_intent(source="manual"), now_monotonic_seconds=1.0)
    peer = control.submit(
        make_intent(source="peer", sampled_at=1.1),
        now_monotonic_seconds=1.1,
    )
    assert peer.reason is PositionStreamRejectReason.EQUAL_PRIORITY

    # The rejected contender did not advance global time or sequence state.
    accepted = control.submit(
        make_intent(sequence=2, sampled_at=1.2),
        now_monotonic_seconds=1.2,
    )
    assert accepted.kind is PositionStreamDecisionKind.ACCEPTED


def test_rejected_intent_does_not_change_active_filter_or_lease() -> None:
    control = coordinator()
    control.submit(make_intent(pan=10.0), now_monotonic_seconds=1.0)
    first = control.evaluate(now_monotonic_seconds=1.0)
    control.submit(
        make_intent(source="peer", sampled_at=1.1, pan=100.0),
        now_monotonic_seconds=1.1,
    )
    current = control.evaluate(now_monotonic_seconds=1.2)

    assert current.source_id == "manual"
    assert current.sequence == 1
    assert current.filtered_sample == replace(
        first.filtered_sample,
        input_age_seconds=pytest.approx(0.2),
    )
