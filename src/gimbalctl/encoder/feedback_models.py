"""Encoder sample, metrics, and configuration data types."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping

from gimbalctl.can.errors import GimbalCanError
from gimbalctl.can.frames import CanFrame
from gimbalctl.can.rx_dispatcher import CanRxMetrics


ENCODER_PARAMETER_CODE = 0x35
DEFAULT_AUTO_RETURN_ACK_TIMEOUT_SECONDS = 0.5
AUTO_RETURN_DISABLE_DRAIN_SECONDS = 0.5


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

    @property
    def motor_degrees(self) -> float:
        return self.raw_counts * 360.0 / 0x4000


@dataclass(frozen=True)
class PollTicket:
    node_id: int
    request_sequence: int
    requested_at_monotonic: float
    requested_at_monotonic_ns: int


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
