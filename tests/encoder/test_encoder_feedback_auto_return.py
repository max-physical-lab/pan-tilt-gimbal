"""Tests for auto-return protocol handling, acknowledgment, and state isolation."""

from __future__ import annotations

import time

import pytest
from encoder.encoder_feedback_support import FakeCanBus, _encoder_reply
from gimbalctl.can.codec import auto_return_command
from gimbalctl.can.errors import CanTimeout, GimbalCanError
from gimbalctl.encoder.feedback import EncoderFeedback
from waiting import wait_until


def test_auto_return_is_acknowledged_and_disabled_during_close() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.005)
    feedback.start()
    feedback.configure_auto_return(1, period_ms=20)
    assert bus.sent[-1] == auto_return_command(1, 0x35, 20)
    bus.frames.put(_encoder_reply(1, 0x1234))
    wait_until(lambda: feedback.latest(1) is not None)
    sample = feedback.latest(1)
    assert sample is not None
    assert sample.source == "auto_return"
    assert sample.raw_counts == 0x1234
    assert sample.request_sequence is None
    assert sample.poll_requested_at_monotonic_ns is None
    assert feedback.metrics().axes[1].auto_return_period_ms == 20

    feedback.close()
    assert bus.sent[-1] == auto_return_command(1, 0x35, 0)


def test_auto_return_state_and_samples_are_isolated_per_axis() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(
        bus,
        axis_to_node={1: 1, 2: 2},
        receive_timeout=0.003,
    )
    feedback.start()
    try:
        feedback.configure_auto_return(1, period_ms=20)
        assert feedback.metrics().axes[1].auto_return_state == "enabled"
        assert feedback.metrics().axes[2].auto_return_state == "unknown"

        bus.frames.put(_encoder_reply(1, 100))
        bus.frames.put(_encoder_reply(2, 200))
        wait_until(lambda: feedback.latest(1) is not None and feedback.latest(2) is not None)

        pan = feedback.latest(1)
        tilt = feedback.latest(2)
        assert pan is not None and pan.source == "auto_return"
        assert pan.node_id == 1 and pan.axis == 1 and pan.sequence == 1
        assert pan.received_at_monotonic > 0 and pan.received_at_utc > 0
        assert pan.request_sequence is None
        assert pan.poll_requested_at_monotonic_ns is None
        assert tilt is not None and tilt.source == "unknown"
        assert tilt.node_id == 2 and tilt.axis == 2 and tilt.sequence == 1
        assert tilt.received_at_monotonic > 0 and tilt.received_at_utc > 0

        feedback.configure_auto_return(2, period_ms=30)
        bus.frames.put(_encoder_reply(1, 110))
        bus.frames.put(_encoder_reply(2, 210))
        wait_until(
            lambda: feedback.latest(1).sequence == 2 and feedback.latest(2).sequence == 2
        )
        pan = feedback.latest(1)
        tilt = feedback.latest(2)
        assert pan is not None and pan.source == "auto_return"
        assert tilt is not None and tilt.source == "auto_return"
        assert pan.received_at_monotonic <= tilt.received_at_monotonic
        assert feedback.metrics().axes[1].auto_return_sample_count == 2
        assert feedback.metrics().axes[2].auto_return_sample_count == 1

        feedback.configure_auto_return(1, period_ms=0)
        assert feedback.metrics().axes[1].auto_return_state == "disabled"
        assert feedback.metrics().axes[2].auto_return_state == "enabled"

        bus.auto_return_status = 0
        with pytest.raises(GimbalCanError, match="rejected"):
            feedback.configure_auto_return(1, period_ms=40)
        assert feedback.metrics().axes[1].auto_return_state == "disabled"
        assert feedback.metrics().axes[2].auto_return_state == "enabled"
        bus.auto_return_status = 1
    finally:
        feedback.close()


def test_auto_return_rate_uses_received_frames_not_configured_period() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.003)
    feedback.start()
    try:
        feedback.configure_auto_return(1, period_ms=20)
        metrics = feedback.metrics().axes[1]
        assert metrics.auto_return_sample_count == 0
        assert metrics.auto_return_measured_rate_hz is None

        bus.frames.put(_encoder_reply(1, 100))
        wait_until(lambda: feedback.metrics().axes[1].auto_return_sample_count == 1)
        time.sleep(0.015)
        bus.frames.put(_encoder_reply(1, 200))
        wait_until(lambda: feedback.metrics().axes[1].auto_return_sample_count == 2)

        metrics = feedback.metrics().axes[1]
        assert metrics.auto_return_mean_period_seconds is not None
        assert metrics.auto_return_measured_rate_hz is not None
        assert metrics.auto_return_measured_rate_hz > 0
        assert metrics.auto_return_period_ms == 20
    finally:
        feedback.close()
    assert bus.owner is None


def test_auto_return_rejection_restores_state_and_timeout_still_disables_on_cleanup() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(
        bus,
        axis_to_node={1: 1},
        receive_timeout=0.003,
    )
    feedback.start()
    bus.auto_return_status = 0
    with pytest.raises(GimbalCanError, match="rejected"):
        feedback.configure_auto_return(1, period_ms=25, timeout=0.1)
    bus.auto_return_status = 1
    bus.drop_auto_return_ack = True
    with pytest.raises(CanTimeout, match="no CAN response"):
        feedback.configure_auto_return(1, period_ms=25, timeout=0.02)
    assert feedback.metrics().axes[1].auto_return_period_ms == 25
    bus.drop_auto_return_ack = False
    with pytest.raises(CanTimeout, match="quarantined"):
        feedback.configure_auto_return(1, period_ms=25)
    wait_until(lambda: feedback.metrics().receive.active_quarantines == 0, timeout=0.4)
    feedback.configure_auto_return(1, period_ms=25)
    feedback.close()
    assert bus.sent[-1] == auto_return_command(1, 0x35, 0)


def test_auto_return_states_matches_the_metrics_view_without_building_it() -> None:
    feedback = EncoderFeedback(FakeCanBus(), ring_capacity=2, receive_timeout=0.005)
    assert feedback.auto_return_states() == {
        axis: metrics.auto_return_state for axis, metrics in feedback.metrics().axes.items()
    }
    assert set(feedback.auto_return_states().values()) == {"unknown"}
    feedback.close()
