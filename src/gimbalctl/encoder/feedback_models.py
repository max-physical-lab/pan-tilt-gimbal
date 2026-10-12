"""Encoder sample, metrics, and configuration data types."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Mapping

from gimbalctl.can.errors import GimbalCanError
from gimbalctl.can.frames import CanFrame
from gimbalctl.can.rx_dispatcher import CanRxMetrics


ENCODER_PARAMETER_CODE = 0x35
DEFAULT_AUTO_RETURN_ACK_TIMEOUT_SECONDS = 0.5
AUTO_RETURN_DISABLE_DRAIN_SECONDS = 0.5
# Slot polls (the pacer writes the query with a slot's F5 frames): a servo that has not answered this long after the query
# was due is counted as having lost it (measured round trip: p50 ~1.4 ms, p99 ~6 ms, host included).
SLOT_POLL_REPLY_WINDOW_SECONDS = 0.025
# At most this many slot polls per axis wait for their reply or their wire time; the stream plans ~50 ms ahead.
SLOT_POLL_PIPELINE_MAX = 64
# Timer polls stand aside this long after the latest slot poll was due.
SLOT_POLL_HANDOFF_SECONDS = 0.03


class AutoReturnCleanupError(GimbalCanError):
    """Auto-return disable lacked an ACK; the live RX owner must be retained."""


@dataclass(frozen=True)
class EncoderSample:
    axis: int
    node_id: int
    sequence: int
    raw_counts: int
    received_at_utc: float
    received_at_monotonic: float
    source: str
    request_sequence: int | None
    period_seconds: float | None
    raw_frame: CanFrame
    poll_requested_at_monotonic_ns: int | None = None
    # Slot polls only: when the node's next F5 frame was due after this poll's slot, and how many slot polls of the axis
    # had been on the wire without a reply when this one arrived (1 is unambiguous: the reply is that poll's).
    poll_next_f5_deadline_ns: int | None = None
    poll_outstanding: int = 0

    @property
    def motor_degrees(self) -> float:
        return self.raw_counts * 360.0 / 0x4000

    def poll_trace_fields(self) -> dict[str, float | int]:
        """What a polled sample adds to its trace row (nothing for any other source).

        ``poll_rtt_ms`` is the time from the query's wire time to the reply's receive time and
        ``reply_to_next_f5_margin_ms`` how long before the node's next F5 frame the reply was seen (negative: seen only after
        that frame was due). Both use the host's receive time, which trails the wire by the USB and thread latency, so the
        real round trip is at most, and the real margin at least, what they say.
        """

        if self.source != "poll" or self.poll_requested_at_monotonic_ns is None:
            return {}
        received_ns = round(self.received_at_monotonic * 1_000_000_000)
        fields: dict[str, float | int] = {
            "poll_rtt_ms": round((received_ns - self.poll_requested_at_monotonic_ns) / 1_000_000, 3)
        }
        if self.poll_next_f5_deadline_ns is not None:
            fields["reply_to_next_f5_margin_ms"] = round((self.poll_next_f5_deadline_ns - received_ns) / 1_000_000, 3)
        if self.poll_outstanding > 1:
            fields["poll_outstanding"] = self.poll_outstanding
        return fields


@dataclass(frozen=True)
class PollTicket:
    """One reserved 0x35 query. ``requested_at_*`` is when it was (to be) written: for a slot poll first the pacer's deadline,
    then (``confirm_poll_sent``, if the reply has not already claimed the ticket) the child's real write time."""

    node_id: int
    request_sequence: int
    requested_at_monotonic: float
    requested_at_monotonic_ns: int
    next_f5_deadline_ns: int | None = None
    slot: bool = False


@dataclass
class SlotPollState:
    """One axis's slot polls: the pacer writes them with the F5 frames, so several wait at once, in wire order."""

    polls: deque[PollTicket] = field(default_factory=deque)
    hold_until: float = 0.0  # timer polls stand aside until then (monotonic seconds)
    skipped: int = 0
    cancelled: int = 0
    ambiguous: int = 0
    unanswered_since: float | None = None  # wire time of the first confirmed slot poll since the axis last sent anything

    def metric_fields(self, now: float) -> dict[str, int | str]:
        return {
            "poll_mode": "slot" if self.polls or now < self.hold_until else "timer",
            "poll_slots_skipped": self.skipped,
            "poll_slots_cancelled": self.cancelled,
            "poll_ambiguous_replies": self.ambiguous,
        }


@dataclass(frozen=True)
class PollAttempt:
    """Attributable result of one local request to poll an Encoder."""

    attempted_at_monotonic_ns: int
    ticket: PollTicket | None = None
    reason: str | None = None
    detail: str | None = None
    error: Exception | None = None

    def __post_init__(self) -> None:
        if (self.ticket is None) == (self.reason is None):
            raise ValueError("a poll attempt must contain either a ticket or a skip reason")


@dataclass(frozen=True)
class AxisFeedbackMetrics:
    axis: int
    node_id: int
    sample_count: int
    latest_sequence: int
    latest_age_seconds: float | None
    mean_period_seconds: float | None
    minimum_period_seconds: float | None
    maximum_period_seconds: float | None
    measured_rate_hz: float | None
    poll_requests: int
    poll_responses: int
    poll_timeouts: int
    late_poll_responses: int
    request_errors: int
    protocol_errors: int
    backpressure_events: int
    ring_overwrites: int
    auto_return_state: str
    auto_return_period_ms: int | None
    auto_return_uncertain: bool
    auto_return_sample_count: int
    auto_return_latest_age_seconds: float | None
    auto_return_mean_period_seconds: float | None
    auto_return_measured_rate_hz: float | None
    last_error: str | None
    # "slot" while the pacer polls this axis on its F5 grid (encoder_poll_hz), else "timer" (the 20 ms poll timer).
    poll_mode: str = "timer"
    poll_slots_skipped: int = 0  # slot polls refused at reservation (the F5 frame of that slot went out regardless)
    poll_slots_cancelled: int = 0  # reserved slot polls the pacer never wrote (fenced, or its write failed)
    poll_ambiguous_replies: int = 0  # replies that arrived with an earlier slot poll of the axis still unanswered


@dataclass(frozen=True)
class FeedbackMetrics:
    receive: CanRxMetrics
    axes: Mapping[int, AxisFeedbackMetrics]


@dataclass(frozen=True)
class EncoderAxisSampleWindow:
    """Loss-explicit snapshot of one axis after a software receive cursor."""

    axis: int
    node_id: int
    after_sequence: int
    oldest_sequence: int | None
    latest_sequence: int
    ring_overwrites: int
    missing_sequences: int
    samples: tuple[EncoderSample, ...]
