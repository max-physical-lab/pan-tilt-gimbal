"""Lease arbitration and filter lifecycle for dual-axis position streams.

This module is source-neutral domain logic. It accepts caller-provided source
priorities and reference identity, uses caller-supplied monotonic timestamps,
and returns decisions only; it never sends motor commands or reads a clock.

Arbitration is intentionally deterministic: the active source may continue at
its configured priority; a different source can take over only with a strictly
higher priority. Lower-priority and equal-priority contenders are rejected,
so equal-priority sources cannot oscillate ownership based on arrival order.
"""

from __future__ import annotations

import math
import threading
from collections.abc import Mapping
from dataclasses import dataclass, replace
from enum import StrEnum

from gimbalctl.position_stream.filter import (
    FilteredPositionStreamSample,
    PositionStreamInputFilter,
    PositionStreamJumpRejected,
)
from gimbalctl.position_stream.intent import PositionStreamIntent
from gimbalctl.position_stream.mailbox import LatestPositionStreamMailbox


class PositionStreamDecisionKind(StrEnum):
    """What the caller should do with a coordinator result."""

    ACCEPTED = "accepted"
    ACTIVE = "active"
    REJECTED = "rejected"
    STOP = "stop"


class PositionStreamStopReason(StrEnum):
    """Reasons to revoke the domain lease and return a stop decision.

    These are coordinator decisions only; this module does not perform any
    actuator or CAN action.
    """

    NO_VALID_LEASE = "no_valid_lease"
    LEASE_EXPIRED = "lease_expired"
    REFERENCE_CHANGED = "reference_changed"
    EXPLICIT_REVOKE = "explicit_revoke"
    INPUT_JUMP_REJECTED = "input_jump_rejected"


class PositionStreamRejectReason(StrEnum):
    """Reasons an incoming source intent did not become the active setpoint."""

    UNKNOWN_SOURCE = "unknown_source"
    REFERENCE_MISMATCH = "reference_mismatch"
    FUTURE_DATED = "future_dated"
    EXPIRED = "expired"
    LOWER_PRIORITY = "lower_priority"
    EQUAL_PRIORITY = "equal_priority"
    OUT_OF_ORDER_TIMESTAMP = "out_of_order_timestamp"
    NON_INCREASING_SEQUENCE = "non_increasing_sequence"


@dataclass(frozen=True)
class PositionStreamDecision:
    """A command-free result for a source submit, stream tick, or revoke."""

    kind: PositionStreamDecisionKind
    generation: int
    reason: PositionStreamStopReason | PositionStreamRejectReason | None = None
    source_id: str | None = None
    sequence: int | None = None
    sampled_at_monotonic_seconds: float | None = None
    priority: int | None = None
    filtered_sample: FilteredPositionStreamSample | None = None


class PositionStreamCoordinator:
    """Choose one source lease and manage its latest sample and filter history.

    ``source_priorities`` is copied at construction, and all source IDs must be
    explicitly configured. Priorities are integers; larger values have higher
    priority. A newly configured reference is authoritative: a source intent
    with any other ``(reference_id, reference_epoch)`` is rejected.
    ``filter_max_input_delta_degrees`` optionally configures a same-source
    input discontinuity rejection. If filtering rejects an input, ``evaluate``
    revokes the lease and returns a STOP decision without retaining that
    sample. This remains a domain decision; an outer owner decides any device
    action.

    Calls are serialized internally. The monotonically increasing decision
    generation lets an application discard a stop result that was delayed
    while a newer lease was accepted. The application must check
    :meth:`is_current` immediately before acting on a decision; this class does
    not perform that external action.
    """

    def __init__(
        self,
        *,
        source_priorities: Mapping[str, int],
        reference_id: str,
        reference_epoch: int,
        filter_time_constant_seconds: float,
        filter_max_input_delta_degrees: float | None = None,
    ) -> None:
        self._source_priorities = _validate_priorities(source_priorities)
        self._validate_reference(reference_id, reference_epoch)
        self._reference_id = reference_id
        self._reference_epoch = reference_epoch
        self._filter = PositionStreamInputFilter(
            time_constant_seconds=filter_time_constant_seconds,
            max_input_delta_degrees=filter_max_input_delta_degrees,
        )
        self._mailbox = LatestPositionStreamMailbox()
        self._lock = threading.RLock()
        self._lease_source_id: str | None = None
        self._lease_priority: int | None = None
        self._generation = 0
        self._last_sampled_at: float | None = None
        self._last_sequence_by_source: dict[str, int] = {}
        self._latest_intent: PositionStreamIntent | None = None
        self._filtered_intent: PositionStreamIntent | None = None
        self._filtered_sample: FilteredPositionStreamSample | None = None

    @property
    def reference(self) -> tuple[str, int]:
        """Return the currently configured coordinate reference identity."""

        with self._lock:
            return self._reference_id, self._reference_epoch

    @property
    def lease_source_id(self) -> str | None:
        """Return the current source owner, if a lease is active."""

        with self._lock:
            return self._lease_source_id

    def submit(
        self,
        intent: PositionStreamIntent,
        *,
        now_monotonic_seconds: float,
    ) -> PositionStreamDecision:
        """Arbitrate one intent and retain it only if the source owns a lease.

        A call that discovers an expired current lease returns ``STOP`` and
        ignores its incoming intent. This creates an explicit stop boundary;
        the source may submit again on the next cycle to acquire an empty lease.
        """

        now = _validate_now(now_monotonic_seconds)
        with self._lock:
            if self._lease_source_id is not None and not self._lease_is_fresh(now):
                return self._revoke_locked(PositionStreamStopReason.LEASE_EXPIRED)

            priority = self._source_priorities.get(intent.source_id)
            if priority is None:
                return self._rejected(intent, PositionStreamRejectReason.UNKNOWN_SOURCE)
            if (intent.reference_id, intent.reference_epoch) != (
                self._reference_id,
                self._reference_epoch,
            ):
                return self._rejected(intent, PositionStreamRejectReason.REFERENCE_MISMATCH)
            if intent.sampled_at_monotonic_seconds > now:
                return self._rejected(intent, PositionStreamRejectReason.FUTURE_DATED)
            if now - intent.sampled_at_monotonic_seconds > intent.ttl_seconds:
                return self._rejected(intent, PositionStreamRejectReason.EXPIRED)
            if (
                self._last_sampled_at is not None
                and intent.sampled_at_monotonic_seconds <= self._last_sampled_at
            ):
                return self._rejected(intent, PositionStreamRejectReason.OUT_OF_ORDER_TIMESTAMP)
            previous_sequence = self._last_sequence_by_source.get(intent.source_id)
            if previous_sequence is not None and intent.sequence <= previous_sequence:
                return self._rejected(intent, PositionStreamRejectReason.NON_INCREASING_SEQUENCE)

            if self._lease_source_id is not None and intent.source_id != self._lease_source_id:
                assert self._lease_priority is not None
                if priority < self._lease_priority:
                    return self._rejected(intent, PositionStreamRejectReason.LOWER_PRIORITY)
                if priority == self._lease_priority:
                    return self._rejected(intent, PositionStreamRejectReason.EQUAL_PRIORITY)

            accepted = self._mailbox.submit(intent, now_monotonic_seconds=now)
            if not accepted:
                # The coordinator checks these ordering conditions itself;
                # this guard protects against future mailbox contract changes.
                return self._rejected(intent, PositionStreamRejectReason.OUT_OF_ORDER_TIMESTAMP)

            lease_changed = intent.source_id != self._lease_source_id
            if lease_changed:
                self._lease_source_id = intent.source_id
                self._lease_priority = priority
                self._generation += 1
                self._reset_filter_locked()

            self._last_sampled_at = intent.sampled_at_monotonic_seconds
            self._last_sequence_by_source[intent.source_id] = intent.sequence
            self._latest_intent = intent
            return PositionStreamDecision(
                kind=PositionStreamDecisionKind.ACCEPTED,
                generation=self._generation,
                source_id=intent.source_id,
                sequence=intent.sequence,
                sampled_at_monotonic_seconds=intent.sampled_at_monotonic_seconds,
                priority=priority,
            )

    def evaluate(self, *, now_monotonic_seconds: float) -> PositionStreamDecision:
        """Return a filtered target or revoke the lease with a stop decision.

        When the configured filter rejects an input discontinuity, the latest
        accepted intent, mailbox entry, and filter history are cleared. The
        returned STOP is a domain result only and does not perform a device
        stop.
        """

        now = _validate_now(now_monotonic_seconds)
        with self._lock:
            if self._lease_source_id is None:
                return self._stop(PositionStreamStopReason.NO_VALID_LEASE)

            intent = self._mailbox.latest(now_monotonic_seconds=now)
            if intent is None:
                return self._revoke_locked(PositionStreamStopReason.LEASE_EXPIRED)
            if (intent.reference_id, intent.reference_epoch) != (
                self._reference_id,
                self._reference_epoch,
            ):
                return self._revoke_locked(PositionStreamStopReason.REFERENCE_CHANGED)

            if self._filtered_intent is not intent:
                try:
                    self._filtered_sample = self._filter.update(
                        intent,
                        now_monotonic_seconds=now,
                    )
                except PositionStreamJumpRejected:
                    return self._revoke_locked(PositionStreamStopReason.INPUT_JUMP_REJECTED)
                self._filtered_intent = intent
            assert self._filtered_sample is not None
            sample = replace(
                self._filtered_sample,
                input_age_seconds=now - intent.sampled_at_monotonic_seconds,
            )
            return PositionStreamDecision(
                kind=PositionStreamDecisionKind.ACTIVE,
                generation=self._generation,
                source_id=intent.source_id,
                sequence=intent.sequence,
                sampled_at_monotonic_seconds=intent.sampled_at_monotonic_seconds,
                priority=self._lease_priority,
                filtered_sample=sample,
            )

    def update_reference(
        self,
        *,
        reference_id: str,
        reference_epoch: int,
    ) -> PositionStreamDecision:
        """Install a newer coordinate reference and revoke the old stream.

        Epochs must strictly increase. Sequence tracking is cleared because a
        source may restart its counter in the new coordinate epoch; monotonic
        sample timestamps remain globally ordered for this coordinator.
        """

        self._validate_reference(reference_id, reference_epoch)
        with self._lock:
            if reference_epoch <= self._reference_epoch:
                raise ValueError("reference_epoch must increase when updating the reference")
            self._reference_id = reference_id
            self._reference_epoch = reference_epoch
            self._last_sequence_by_source.clear()
            return self._revoke_locked(PositionStreamStopReason.REFERENCE_CHANGED)

    def revoke(self) -> PositionStreamDecision:
        """Revoke the current lease and return a stop request for the caller."""

        with self._lock:
            return self._revoke_locked(PositionStreamStopReason.EXPLICIT_REVOKE)

    def is_current(
        self,
        decision: PositionStreamDecision,
        *,
        now_monotonic_seconds: float,
    ) -> bool:
        """Check whether a decision still describes the coordinator state.

        Stop decisions are valid only while the same generation remains
        lease-free. Active/accepted decisions are valid only while their exact
        source sample is still the latest one and has not expired. Rejections
        are informational and are never actionable/current.
        """

        now = _validate_now(now_monotonic_seconds)
        with self._lock:
            if decision.generation != self._generation:
                return False
            if decision.kind is PositionStreamDecisionKind.STOP:
                return self._lease_source_id is None
            if decision.kind not in (
                PositionStreamDecisionKind.ACTIVE,
                PositionStreamDecisionKind.ACCEPTED,
            ):
                return False
            if decision.source_id != self._lease_source_id:
                return False
            if self._latest_intent is None or not self._latest_intent.is_fresh(
                now_monotonic_seconds=now
            ):
                return False
            return (
                self._latest_intent.source_id == decision.source_id
                and self._latest_intent.sequence == decision.sequence
                and self._latest_intent.sampled_at_monotonic_seconds
                == decision.sampled_at_monotonic_seconds
            )

    def _lease_is_fresh(self, now: float) -> bool:
        latest = self._mailbox.latest(now_monotonic_seconds=now)
        return latest is not None

    def _revoke_locked(
        self,
        reason: PositionStreamStopReason,
    ) -> PositionStreamDecision:
        if self._lease_source_id is not None:
            self._generation += 1
        self._lease_source_id = None
        self._lease_priority = None
        self._mailbox = LatestPositionStreamMailbox()
        self._latest_intent = None
        self._reset_filter_locked()
        return self._stop(reason)

    def _reset_filter_locked(self) -> None:
        self._filter.reset()
        self._filtered_intent = None
        self._filtered_sample = None

    def _stop(self, reason: PositionStreamStopReason) -> PositionStreamDecision:
        return PositionStreamDecision(
            kind=PositionStreamDecisionKind.STOP,
            generation=self._generation,
            reason=reason,
        )

    def _rejected(
        self,
        intent: PositionStreamIntent,
        reason: PositionStreamRejectReason,
    ) -> PositionStreamDecision:
        return PositionStreamDecision(
            kind=PositionStreamDecisionKind.REJECTED,
            generation=self._generation,
            reason=reason,
            source_id=intent.source_id,
            sequence=intent.sequence,
            sampled_at_monotonic_seconds=intent.sampled_at_monotonic_seconds,
            priority=self._source_priorities.get(intent.source_id),
        )

    @staticmethod
    def _validate_reference(reference_id: str, reference_epoch: int) -> None:
        if not isinstance(reference_id, str) or not 1 <= len(reference_id) <= 64:
            raise ValueError("reference_id must contain 1..64 characters")
        if (
            isinstance(reference_epoch, bool)
            or not isinstance(reference_epoch, int)
            or reference_epoch < 0
        ):
            raise ValueError("reference_epoch must be a non-negative integer")


def _validate_priorities(source_priorities: Mapping[str, int]) -> dict[str, int]:
    if not isinstance(source_priorities, Mapping) or not source_priorities:
        raise ValueError("source_priorities must be a non-empty mapping")
    priorities: dict[str, int] = {}
    for source_id, priority in source_priorities.items():
        if not isinstance(source_id, str) or not 1 <= len(source_id) <= 64:
            raise ValueError("source priority keys must contain 1..64 characters")
        if isinstance(priority, bool) or not isinstance(priority, int):
            raise ValueError("source priorities must be integers")
        priorities[source_id] = priority
    return priorities


def _validate_now(value: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("now_monotonic_seconds must be finite monotonic time")
    try:
        finite = math.isfinite(float(value))
    except (OverflowError, ValueError):
        finite = False
    if not finite:
        raise ValueError("now_monotonic_seconds must be finite monotonic time")
    return float(value)
