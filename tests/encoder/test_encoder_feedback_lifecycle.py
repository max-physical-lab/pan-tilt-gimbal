"""Tests for encoder feedback initialization, shutdown, and state management."""

from __future__ import annotations

import pytest
from encoder.encoder_feedback_support import (
    FakeCanBus,
    _encoder_reply,
    _mark_disable_acknowledged_for_poll_test,
    _reply,
)
from gimbalctl.can.codec import auto_return_command, decode_auto_return_ack
from gimbalctl.can.errors import CanProtocolError, CanTimeout
from gimbalctl.can.frames import AutoReturnAckStatus, CanFrame
from gimbalctl.encoder.feedback import EncoderFeedback
from waiting import wait_until


def test_auto_return_command_and_ack_protocol() -> None:
    command = auto_return_command(1, 0x35, 20)
    assert command == CanFrame(1, bytes.fromhex("01 35 00 14 4B"))
    assert auto_return_command(2, 0x35, 0).data == bytes.fromhex("01 35 00 00 38")
    assert (
        decode_auto_return_ack(_reply(1, 0x01, bytes.fromhex("35 01")), expected_code=0x35)
        is AutoReturnAckStatus.ACCEPTED
    )
    assert (
        decode_auto_return_ack(_reply(1, 0x01, bytes.fromhex("35 00")), expected_code=0x35)
        is AutoReturnAckStatus.REJECTED
    )
    # A successful ACK means the configuration was accepted; the requested
    # period determines whether that accepted configuration enables or disables
    # periodic transmission.
    assert (
        decode_auto_return_ack(_reply(2, 0x01, bytes.fromhex("35 01")), expected_code=0x35)
        is AutoReturnAckStatus.ACCEPTED
    )
    with pytest.raises(CanProtocolError, match="invalid auto-return status"):
        decode_auto_return_ack(_reply(1, 0x01, bytes.fromhex("35 02")), expected_code=0x35)
    with pytest.raises(ValueError, match="period_ms"):
        auto_return_command(1, 0x35, 65_536)


def test_startup_unknown_blocks_polling_and_does_not_claim_encoder_source() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.003)
    feedback.start()
    try:
        metrics = feedback.metrics().axes[1]
        assert metrics.auto_return_state == "unknown"
        assert feedback.request_poll(1) is None
        assert feedback.request_poll_attempt(1).reason == "auto_return_backpressure"
        assert bus.sent == []

        bus.frames.put(_encoder_reply(1, 123))
        wait_until(lambda: feedback.latest(1) is not None)
        sample = feedback.latest(1)
        assert sample is not None
        assert sample.source == "unknown"
        assert sample.request_sequence is None
        metrics = feedback.metrics().axes[1]
        assert metrics.poll_responses == 0
        assert metrics.auto_return_sample_count == 0
    finally:
        feedback.close()


def test_power_cycle_invalidates_state_and_discards_any_poll_ticket() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.003)
    feedback.start()
    _mark_disable_acknowledged_for_poll_test(feedback)
    try:
        ticket = feedback.request_poll(1)
        assert ticket is not None
        feedback.mark_auto_return_unknown()
        bus.frames.put(_encoder_reply(1, 456))
        wait_until(lambda: feedback.latest(1) is not None)
        sample = feedback.latest(1)
        assert sample is not None and sample.source == "unknown"
        metrics = feedback.metrics().axes[1]
        assert metrics.auto_return_state == "unknown"
        assert metrics.poll_responses == 0
        assert metrics.auto_return_sample_count == 0
    finally:
        feedback.close()


def test_gpio17_off_shutdown_keeps_unknown_and_closes_receive_owner() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.003)
    feedback.start()
    feedback.close(auto_return_disable_required=False)
    assert feedback.metrics().axes[1].auto_return_state == "unknown"
    assert not any(frame.data[0] == 0x01 for frame in bus.sent)
    assert bus.owner is None


@pytest.mark.parametrize("failure_mode", ["malformed_ack", "short_ack", "write_error"])
def test_uncertain_auto_return_enable_is_retained_and_disabled_during_close(failure_mode: str) -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.003)
    feedback.start()
    if failure_mode == "malformed_ack":
        bus.malformed_auto_return_ack = True
        expected_error = CanProtocolError
    elif failure_mode == "short_ack":
        bus.short_auto_return_ack = True
        expected_error = CanProtocolError
    else:
        bus.raise_after_auto_return_send = True
        expected_error = OSError

    with pytest.raises(expected_error):
        feedback.configure_auto_return(1, period_ms=25, timeout=0.05)
    assert feedback.metrics().axes[1].auto_return_period_ms == 25
    assert feedback.metrics().axes[1].auto_return_uncertain

    bus.malformed_auto_return_ack = False
    bus.short_auto_return_ack = False
    bus.raise_after_auto_return_send = False
    feedback.close()
    assert bus.sent[-1] == auto_return_command(1, 0x35, 0)
    assert bus.owner is None


def test_unconfirmed_disable_from_unknown_state_is_retried_during_close() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.003)
    feedback.start()
    bus.drop_disable_ack = True
    with pytest.raises(CanTimeout, match="no CAN response"):
        feedback.configure_auto_return(1, period_ms=0, timeout=0.02)
    metrics = feedback.metrics().axes[1]
    assert metrics.auto_return_period_ms is None
    assert metrics.auto_return_uncertain

    bus.drop_disable_ack = False
    feedback.close()
    assert bus.sent[-2:] == [
        auto_return_command(1, 0x35, 0),
        auto_return_command(1, 0x35, 0),
    ]
    assert bus.owner is None
