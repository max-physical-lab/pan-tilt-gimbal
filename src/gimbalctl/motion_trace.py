"""Bounded position-send trace storage and pure metrics.

The motion runtime owns synchronization and supplies monotonic timestamps.
This module only stores caller-provided position-write evidence and derives
metrics from those samples; it performs no clock, CAN, or control operations.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field
import math
from typing import Any, Literal


POSITION_TIMING_CAPACITY = 256
POSITION_TRACE_CAPACITY = 8192
FEEDBACK_TRACE_CAPACITY = 8192


@dataclass(frozen=True, slots=True)
class PositionWriteAttempt:
    """Outcome and timing evidence for one started F5 write attempt.

    ``attempt_*`` brackets the call made by the position writer. Wire-level
    ``write_*`` timestamps and ``can_write_duration_ms`` are populated only
    from a CAN TX receipt. Without one, those fields remain null and
    ``attempt_duration_ms`` carries the bounded call-envelope duration.
    """

    attempt_started_monotonic_seconds: float
    attempt_completed_monotonic_seconds: float
    status: Literal["success", "write_error"]
    attempt_duration_ms: float
    write_started_monotonic_seconds: float | None = None
    write_completed_monotonic_seconds: float | None = None
    can_write_duration_ms: float | None = None
    timing_source: Literal["can_tx_receipt", "attempt_envelope"] = "attempt_envelope"
    error_type: str | None = None
    error_message: str | None = None

    def __post_init__(self) -> None:
        values = (
            self.attempt_started_monotonic_seconds,
            self.attempt_completed_monotonic_seconds,
            self.attempt_duration_ms,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("position write attempt timing must be finite")
        if self.attempt_completed_monotonic_seconds < self.attempt_started_monotonic_seconds:
            raise ValueError("position write attempt completion precedes its start")
        if self.attempt_duration_ms < 0:
            raise ValueError("position write attempt duration must be non-negative")
        if self.timing_source not in {"can_tx_receipt", "attempt_envelope"}:
            raise ValueError("unknown position write timing source")
        if self.status == "success":
            if self.error_type is not None or self.error_message is not None:
                raise ValueError("successful position write cannot carry an error")
        elif self.status == "write_error":
            if not self.error_type:
                raise ValueError("failed position write requires an error type")
        else:
            raise ValueError("unknown position write attempt status")
        if self.can_write_duration_ms is not None and (
            not math.isfinite(self.can_write_duration_ms)
            or self.can_write_duration_ms < 0
        ):
            raise ValueError("CAN write duration must be finite and non-negative")
        wire_timestamps = (
            self.write_started_monotonic_seconds,
            self.write_completed_monotonic_seconds,
        )
        if any(value is not None and not math.isfinite(value) for value in wire_timestamps):
            raise ValueError("wire-write timestamps must be finite")
        if self.timing_source == "can_tx_receipt":
            if self.status != "success":
                raise ValueError("a CAN TX receipt cannot describe a failed write")
            if any(value is None for value in (*wire_timestamps, self.can_write_duration_ms)):
                raise ValueError("CAN TX receipt timing requires both wire timestamps and duration")
            assert self.write_started_monotonic_seconds is not None
            assert self.write_completed_monotonic_seconds is not None
            assert self.can_write_duration_ms is not None
            if self.write_completed_monotonic_seconds < self.write_started_monotonic_seconds:
                raise ValueError("wire-write completion precedes its start")
            measured_duration_ms = (
                self.write_completed_monotonic_seconds
                - self.write_started_monotonic_seconds
            ) * 1000.0
            # The receipt duration is derived from integer nanoseconds, while
            # these exported timestamps are float seconds. At long uptime, the
            # timestamp ULP can exceed a short write's duration. Bound the
            # accepted discrepancy by the rounding error of both endpoints
            # and the duration value itself, rather than a fixed tolerance.
            timestamp_rounding_ms = (
                math.ulp(self.write_started_monotonic_seconds)
                + math.ulp(self.write_completed_monotonic_seconds)
            ) * 500.0
            duration_rounding_ms = math.ulp(self.can_write_duration_ms) / 2.0
            measured_rounding_ms = math.ulp(measured_duration_ms)
            duration_tolerance_ms = (
                timestamp_rounding_ms + duration_rounding_ms + measured_rounding_ms
            )
            if abs(self.can_write_duration_ms - measured_duration_ms) > duration_tolerance_ms:
                raise ValueError("CAN TX receipt duration does not match its timestamps")
            if (
                self.write_started_monotonic_seconds
                < self.attempt_started_monotonic_seconds
                or self.write_completed_monotonic_seconds
                > self.attempt_completed_monotonic_seconds
            ):
                raise ValueError("wire-write interval falls outside the attempt envelope")
        elif any(value is not None for value in (*wire_timestamps, self.can_write_duration_ms)):
            raise ValueError("attempt-envelope timing cannot carry wire-write fields")


def samples_after(
    samples: Iterable[dict[str, Any]], *, after_sequence: int, limit: int
) -> list[dict[str, Any]]:
    """Copy a bounded cursor window while preserving sample order."""

    return [
        dict(sample)
        for sample in samples
        if sample["sequence"] > after_sequence
    ][:limit]


def distribution(values: Sequence[float]) -> dict[str, float | int] | None:
    """Return the existing nearest-rank trace distribution schema."""

    if not values:
        return None
    ordered = sorted(values)

    def percentile(fraction: float) -> float:
        index = min(len(ordered) - 1, math.ceil(fraction * len(ordered)) - 1)
        return ordered[max(0, index)]

    return {
        "count": len(ordered),
        "min": round(ordered[0], 3),
        "mean": round(sum(ordered) / len(ordered), 3),
        "p50": round(percentile(0.50), 3),
        "p95": round(percentile(0.95), 3),
        "p99": round(percentile(0.99), 3),
        "max": round(ordered[-1], 3),
    }


@dataclass(frozen=True)
class PositionCommandMetricsSnapshot:
    """Accounting values captured for one runtime-supplied monotonic time.

    ``last_send_age_seconds`` is the successful writer-call age used for
    keepalive control. ``last_can_write_age_seconds`` is receipt-backed wire
    timing and is unavailable until the TX owner supplies a receipt.
    """

    last_sent_coordinate_counts: int | None
    last_send_age_seconds: float | None
    last_can_write_age_seconds: float | None
    command_count: int
    successful_f5_write_count: int
    due_tick_count: int
    scheduled_tick_count: int
    deadline_miss_ratio: float | None
    command_loss_ratio: float | None
    busy_tick_count: int
    missed_deadline_count: int
    f5_write_error_count: int
    stale_generation_write_count: int


@dataclass
class PositionCommandMetrics:
    """Per-axis position command counters and last-send accounting.

    The motion runtime owns synchronization, decides when a sample is active,
    and supplies generation decisions and monotonic timestamps. This
    collaborator owns the counter lifecycle, recording rules, and derived
    accounting snapshot.
    """

    last_sent_coordinate_counts: int | None = None
    last_sent_at: float = 0.0
    last_can_write_completed_at: float | None = None
    command_count: int = 0
    due_tick_count: int = 0
    scheduled_tick_count: int = 0
    busy_ticks: int = 0
    missed_deadlines: int = 0
    successful_f5_write_count: int = 0
    f5_write_error_count: int = 0
    stale_generation_write_count: int = 0

    def reset_for_reference(self, *, coordinate_counts: int, captured_at: float) -> None:
        """Seed the captured coordinate and reset counters for a new reference."""

        self.last_sent_coordinate_counts = coordinate_counts
        self.last_sent_at = captured_at
        self.last_can_write_completed_at = None
        self.command_count = 0
        self.due_tick_count = 0
        self.scheduled_tick_count = 0
        self.busy_ticks = 0
        self.missed_deadlines = 0
        self.successful_f5_write_count = 0
        self.f5_write_error_count = 0
        self.stale_generation_write_count = 0

    def clear_last_sent_coordinate(self) -> None:
        """Clear the displayed position on release without resetting history."""

        self.last_sent_coordinate_counts = None

    def record_send(
        self,
        *,
        target_coordinate_counts: int,
        sent_at: float,
        stale_generation: bool,
        is_hold: bool,
        can_write_completed_at: float | None = None,
    ) -> None:
        """Record the call completion separately from an optional TX receipt."""

        if stale_generation:
            self.stale_generation_write_count += 1
        else:
            self.last_sent_coordinate_counts = target_coordinate_counts
            self.last_sent_at = sent_at
        self.command_count += 1
        if can_write_completed_at is not None:
            self.last_can_write_completed_at = can_write_completed_at
        if not is_hold:
            self.successful_f5_write_count += 1

    def record_busy_tick(self) -> None:
        """A busy tick is missed, but is not added to due/scheduled slots."""

        self.busy_ticks += 1
        self.missed_deadlines += 1

    def record_scheduled_tick(self) -> None:
        self.due_tick_count += 1
        self.scheduled_tick_count += 1

    def record_missed_deadlines(self, count: int) -> None:
        self.due_tick_count += count
        self.missed_deadlines += count

    def record_write_error(self) -> None:
        self.f5_write_error_count += 1

    def snapshot(self, *, now: float) -> PositionCommandMetricsSnapshot:
        """Return accounting values without consulting an independent clock."""

        return PositionCommandMetricsSnapshot(
            last_sent_coordinate_counts=self.last_sent_coordinate_counts,
            last_send_age_seconds=(
                None
                if not self.last_sent_at
                else round(max(0.0, now - self.last_sent_at), 3)
            ),
            last_can_write_age_seconds=(
                None
                if self.last_can_write_completed_at is None
                else round(max(0.0, now - self.last_can_write_completed_at), 3)
            ),
            command_count=self.command_count,
            successful_f5_write_count=self.successful_f5_write_count,
            due_tick_count=self.due_tick_count,
            scheduled_tick_count=self.scheduled_tick_count,
            deadline_miss_ratio=(
                None
                if self.due_tick_count == 0
                else self.missed_deadlines / self.due_tick_count
            ),
            command_loss_ratio=(
                None
                if self.due_tick_count == 0
                else max(0.0, self.due_tick_count - self.successful_f5_write_count)
                / self.due_tick_count
            ),
            busy_tick_count=self.busy_ticks,
            missed_deadline_count=self.missed_deadlines,
            f5_write_error_count=self.f5_write_error_count,
            stale_generation_write_count=self.stale_generation_write_count,
        )


@dataclass
class PositionSendTrace:
    """Per-axis position-write ring buffers, cursor, and timing metrics."""

    can_write_completed_times: deque[float] = field(
        default_factory=lambda: deque(maxlen=POSITION_TIMING_CAPACITY)
    )
    write_durations_ms: deque[float] = field(
        default_factory=lambda: deque(maxlen=POSITION_TIMING_CAPACITY)
    )
    samples: deque[dict[str, Any]] = field(
        default_factory=lambda: deque(maxlen=POSITION_TRACE_CAPACITY)
    )
    sequence: int = 0
    dropped: int = 0

    def reset(self) -> None:
        """Clear position-send evidence at reference-capture boundaries."""

        self.can_write_completed_times.clear()
        self.write_durations_ms.clear()
        self.samples.clear()
        self.sequence = 0
        self.dropped = 0

    def append(
        self,
        *,
        sent_at: float,
        write_duration_ms: float | None,
        fields: Mapping[str, Any],
        attempt: PositionWriteAttempt | None = None,
        is_hold: bool = False,
    ) -> dict[str, Any]:
        if attempt is None:
            attempt = PositionWriteAttempt(
                attempt_started_monotonic_seconds=sent_at,
                attempt_completed_monotonic_seconds=sent_at,
                status="success",
                attempt_duration_ms=0.0 if write_duration_ms is None else write_duration_ms,
            )
        write_duration_ms = attempt.can_write_duration_ms
        if (
            attempt.status == "success"
            and attempt.timing_source == "can_tx_receipt"
            and not is_hold
        ):
            assert attempt.write_completed_monotonic_seconds is not None
            self.can_write_completed_times.append(
                attempt.write_completed_monotonic_seconds
            )
        if (
            attempt.status == "success"
            and attempt.timing_source == "can_tx_receipt"
            and not is_hold
            and write_duration_ms is not None
        ):
            self.write_durations_ms.append(write_duration_ms)
        self.sequence += 1
        sample = {
            "sequence": self.sequence,
            "monotonic": round(sent_at, 6),
            "can_write_duration_ms": (
                None if write_duration_ms is None else round(write_duration_ms, 3)
            ),
            **fields,
            "attempt_started_monotonic_seconds": round(
                attempt.attempt_started_monotonic_seconds, 9
            ),
            "attempt_completed_monotonic_seconds": round(
                attempt.attempt_completed_monotonic_seconds, 9
            ),
            "attempt_duration_ms": round(attempt.attempt_duration_ms, 3),
            "write_started_monotonic_seconds": (
                None
                if attempt.write_started_monotonic_seconds is None
                else round(attempt.write_started_monotonic_seconds, 9)
            ),
            "write_completed_monotonic_seconds": (
                None
                if attempt.write_completed_monotonic_seconds is None
                else round(attempt.write_completed_monotonic_seconds, 9)
            ),
            "write_status": attempt.status,
            "write_timing_source": attempt.timing_source,
            "write_error_type": attempt.error_type,
            "write_error_message": attempt.error_message,
        }
        if len(self.samples) == self.samples.maxlen:
            self.dropped += 1
        self.samples.append(sample)
        return sample

    def update_metrics(
        self, now: float
    ) -> tuple[
        float | None,
        list[float],
        int,
        Literal[
            "available",
            "insufficient_recent_moving_receipts",
            "nonincreasing_receipt_completion_times",
        ],
    ]:
        """Calculate moving CAN cadence from recent receipt completion times."""

        recent = [
            completed_at
            for completed_at in self.can_write_completed_times
            if 0.0 <= now - completed_at <= 1.0
        ]
        status: Literal[
            "available",
            "insufficient_recent_moving_receipts",
            "nonincreasing_receipt_completion_times",
        ] = "insufficient_recent_moving_receipts"
        intervals_seconds = [
            second - first for first, second in zip(recent, recent[1:])
        ]
        if len(recent) >= 2 and any(interval <= 0.0 for interval in intervals_seconds):
            status = "nonincreasing_receipt_completion_times"
            intervals_ms: list[float] = []
            rate = None
        elif len(recent) >= 2:
            rate = (len(recent) - 1) / (recent[-1] - recent[0])
            status = "available"
            intervals_ms = [interval * 1000.0 for interval in intervals_seconds]
        else:
            rate = None
            intervals_ms = []
        return rate, intervals_ms, len(recent), status


@dataclass
class _SequencedTraceRows:
    """Shared bounded row storage for readback traces."""

    samples: deque[dict[str, Any]] = field(
        default_factory=lambda: deque(maxlen=FEEDBACK_TRACE_CAPACITY)
    )
    sequence: int = 0
    dropped: int = 0

    def append(self, fields: Mapping[str, Any]) -> dict[str, Any]:
        self.sequence += 1
        sample = {"sequence": self.sequence, **fields}
        if len(self.samples) == self.samples.maxlen:
            self.dropped += 1
        self.samples.append(sample)
        return sample

    def reset(self) -> None:
        self.samples.clear()
        self.sequence = 0
        self.dropped = 0

    def clear_samples(self) -> None:
        self.samples.clear()

    @property
    def first_available_sequence(self) -> int | None:
        return None if not self.samples else self.samples[0]["sequence"]

    def snapshot_samples(self, *, after_sequence: int, limit: int) -> list[dict[str, Any]]:
        return samples_after(
            self.samples,
            after_sequence=after_sequence,
            limit=limit,
        )


@dataclass
class EncoderFeedbackTrace:
    """Bounded, typed 0x31 settlement and 0x35 motion telemetry rows."""

    _rows: _SequencedTraceRows = field(default_factory=_SequencedTraceRows)

    @property
    def samples(self) -> deque[dict[str, Any]]:
        return self._rows.samples

    @property
    def sequence(self) -> int:
        return self._rows.sequence

    @property
    def dropped(self) -> int:
        return self._rows.dropped

    @property
    def first_available_sequence(self) -> int | None:
        return self._rows.first_available_sequence

    def append(self, fields: Mapping[str, Any]) -> dict[str, Any]:
        # Return the same row retained in the ring: feedback correction annotates
        # that row after the planner's decision, preserving the public trace.
        return self._rows.append(fields)

    def reset(self) -> None:
        self._rows.reset()

    def snapshot_samples(self, *, after_sequence: int, limit: int) -> list[dict[str, Any]]:
        return self._rows.snapshot_samples(
            after_sequence=after_sequence,
            limit=limit,
        )


@dataclass
class SpeedReadbackTrace:
    """Bounded 0x32 rows, peak speed, and lifecycle-preserving operations."""

    _rows: _SequencedTraceRows = field(default_factory=_SequencedTraceRows)
    observed_peak_velocity_dps: float = 0.0

    @property
    def samples(self) -> deque[dict[str, Any]]:
        return self._rows.samples

    @property
    def sequence(self) -> int:
        return self._rows.sequence

    @property
    def dropped(self) -> int:
        return self._rows.dropped

    @property
    def first_available_sequence(self) -> int | None:
        return self._rows.first_available_sequence

    def append(
        self,
        fields: Mapping[str, Any],
        *,
        observed_velocity_dps: float | None = None,
    ) -> dict[str, Any]:
        sample = self._rows.append(fields)
        if observed_velocity_dps is not None:
            self.observed_peak_velocity_dps = max(
                self.observed_peak_velocity_dps,
                abs(observed_velocity_dps),
            )
        return sample

    def reset(self) -> None:
        self._rows.reset()
        self.observed_peak_velocity_dps = 0.0

    def clear_samples(self) -> None:
        """Match deactivate_all: clear rows while retaining cursors and drops."""

        self._rows.clear_samples()

    def reset_observed_peak(self) -> None:
        self.observed_peak_velocity_dps = 0.0

    def snapshot_samples(self, *, after_sequence: int, limit: int) -> list[dict[str, Any]]:
        return self._rows.snapshot_samples(
            after_sequence=after_sequence,
            limit=limit,
        )
