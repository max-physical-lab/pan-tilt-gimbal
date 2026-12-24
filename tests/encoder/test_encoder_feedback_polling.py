"""Tests for polling mechanics, timing, quarantine, and frame dispatch validation."""

from __future__ import annotations

import threading
import time

import pytest
from encoder.encoder_feedback_support import (
    FakeCanBus,
    _encoder_reply,
    _mark_disable_acknowledged_for_poll_test,
)
from gimbalctl.can.codec import decode_raw_encoder
from gimbalctl.can.errors import CanProtocolError
from gimbalctl.can.frames import CanFrame
from gimbalctl.encoder.feedback import EncoderFeedback
from waiting import wait_until


def test_polling_tracks_latest_samples_rate_and_backpressure() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, ring_capacity=2, receive_timeout=0.005)
    feedback.start()
    _mark_disable_acknowledged_for_poll_test(feedback)
    try:
        first = feedback.request_poll(1)
        assert first is not None
        assert feedback.request_poll(1) is None
        assert feedback.request_poll_attempt(1).reason == "response_pending"
        wait_until(lambda: feedback.latest(1) is not None)
        first_sample = feedback.latest(1)
        assert first_sample is not None
        assert first_sample.source == "poll"
        assert first_sample.request_sequence == first.request_sequence
        assert first_sample.poll_requested_at_monotonic_ns == first.requested_at_monotonic_ns
        assert first_sample.received_at_monotonic >= first.requested_at_monotonic

        second = feedback.request_poll(1)
        assert second is not None
        wait_until(lambda: feedback.latest(1).sequence == 2)
        third = feedback.request_poll(1)
        assert third is not None
        wait_until(lambda: feedback.latest(1).sequence == 3)

        retained = feedback.samples(1)
        assert [sample.sequence for sample in retained] == [2, 3]
        # Cursor reads return the retained samples after the cursor, oldest first.
        assert feedback.samples(1, after_sequence=1) == retained
        assert feedback.samples(1, after_sequence=2) == retained[1:]
        assert feedback.samples(1, after_sequence=3) == ()
        assert feedback.samples(1, after_sequence=99) == ()
        assert feedback.samples(1, limit=1) == retained[:1]
        assert retained[-1].period_seconds is not None
        metrics = feedback.metrics().axes[1]
        assert metrics.sample_count == 3
        assert metrics.latest_sequence == 3
        assert metrics.latest_age_seconds is not None
        assert metrics.mean_period_seconds is not None
        assert metrics.measured_rate_hz is not None
        assert metrics.poll_requests == 3
        assert metrics.poll_responses == 3
        assert metrics.backpressure_events == 2
        assert metrics.ring_overwrites == 1
    finally:
        feedback.close()


def test_poll_attempt_reports_quarantine_and_auto_return_drain_reasons() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, receive_timeout=0.003)
    feedback.start()
    _mark_disable_acknowledged_for_poll_test(feedback)
    try:
        now = time.monotonic()
        with feedback._condition:
            feedback._axis_state[1].poll_quarantine_until = now + 1
        assert feedback.request_poll_attempt(1).reason == "response_quarantine"

        with feedback._condition:
            state = feedback._axis_state[1]
            state.poll_quarantine_until = 0
            state.auto_return_drain_until = time.monotonic() + 1
        assert feedback.request_poll_attempt(1).reason == "auto_return_drain"
    finally:
        feedback.close()


def test_poll_attempt_reports_write_failure_and_legacy_api_still_raises(monkeypatch) -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, receive_timeout=0.003)
    feedback.start()
    _mark_disable_acknowledged_for_poll_test(feedback)
    try:
        def fail_write(*_args, **_kwargs):
            raise OSError("serial write failed")

        monkeypatch.setattr(bus, "send", fail_write)
        attempt = feedback.request_poll_attempt(1)
        assert attempt.ticket is None
        assert attempt.reason == "write_failure"
        assert attempt.detail == "OSError: serial write failed"
        with pytest.raises(OSError, match="serial write failed"):
            feedback.request_poll(1)
    finally:
        feedback.close(auto_return_disable_required=False)


def test_atomic_cursor_windows_report_ring_sequence_loss_without_claiming_device_sequences() -> None:
    feedback = EncoderFeedback(FakeCanBus(), ring_capacity=2)
    for sequence in range(1, 5):
        feedback._on_encoder_frame(_encoder_reply(1, sequence * 10), float(sequence))

    windows = feedback.samples_since_sequences({1: 0, 2: 0})
    pan, tilt = windows
    assert (pan.axis, pan.node_id) == (1, 1)
    assert pan.after_sequence == 0
    assert pan.oldest_sequence == 3
    assert pan.latest_sequence == 4
    assert pan.ring_overwrites == 2
    assert pan.missing_sequences == 2
    assert [sample.sequence for sample in pan.samples] == [3, 4]
    assert tilt.latest_sequence == 0
    assert tilt.missing_sequences == 0
    assert tilt.samples == ()

    caught_up = feedback.samples_since_sequences({1: 2, 2: 0})[0]
    assert caught_up.missing_sequences == 0
    assert [sample.sequence for sample in caught_up.samples] == [3, 4]
    with pytest.raises(ValueError, match="ahead"):
        feedback.samples_since_sequences({1: 5, 2: 0})


def test_reserved_poll_expiring_before_send_is_removed_without_timeout_quarantine() -> None:
    bus = FakeCanBus()
    clock_values = iter((10.0, 10.05, 10.2, 10.2))
    feedback = EncoderFeedback(bus, receive_timeout=0.003, monotonic=lambda: next(clock_values))
    feedback.start()
    _mark_disable_acknowledged_for_poll_test(feedback)
    try:
        with pytest.raises(TimeoutError, match="expired before the CAN write"):
            feedback.request_poll(
                1,
                write_timeout=0.1,
                deadline_monotonic=10.1,
            )

        with feedback._condition:
            state = feedback._axis_state[1]
            assert state.pending_poll is None
            assert state.poll_requests == 0
            assert state.poll_timeouts == 0
            assert state.poll_quarantine_until == 0
        assert bus.sent == []

        feedback._monotonic = time.monotonic
        ticket = feedback.request_poll(1, write_timeout=0.1)
        assert ticket is not None
    finally:
        feedback.close()


def test_unsent_poll_cancellation_survives_feedback_condition_contention() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, receive_timeout=0.003)
    feedback.start()
    _mark_disable_acknowledged_for_poll_test(feedback)
    holder_acquired = threading.Event()
    release_holder = threading.Event()
    original_send = bus.send
    holder_threads: list[threading.Thread] = []

    def fail_before_write_with_condition_held(
        frame: CanFrame,
        *,
        timeout: float = 1.0,
        deadline_monotonic: float | None = None,
    ) -> None:
        del frame, timeout, deadline_monotonic

        def hold_condition() -> None:
            with feedback._condition:
                holder_acquired.set()
                release_holder.wait(timeout=0.2)

        holder = threading.Thread(target=hold_condition)
        holder_threads.append(holder)
        holder.start()
        assert holder_acquired.wait(timeout=0.1)
        raise TimeoutError("write deadline expired before any CAN bytes were sent")

    bus.send = fail_before_write_with_condition_held  # type: ignore[method-assign]
    try:
        with pytest.raises(TimeoutError, match="before any CAN bytes"):
            feedback.request_poll(1, write_timeout=0.1)
        release_holder.set()
        for holder in holder_threads:
            holder.join(timeout=0.5)
            assert not holder.is_alive()
        with feedback._condition:
            state = feedback._axis_state[1]
            assert state.pending_poll is not None
            assert state.pending_poll.cancelled

        bus.send = original_send
        ticket = feedback.request_poll(1, write_timeout=0.1)
        assert ticket is not None
        metrics = feedback.metrics().axes[1]
        assert metrics.poll_timeouts == 0
        with feedback._condition:
            assert feedback._axis_state[1].poll_quarantine_until == 0
    finally:
        release_holder.set()
        for holder in holder_threads:
            holder.join(timeout=0.5)
        bus.send = original_send
        feedback.close()


def test_timed_out_poll_is_quarantined_against_late_response() -> None:
    bus = FakeCanBus()
    bus.respond_to_poll = False
    feedback = EncoderFeedback(
        bus,
        axis_to_node={1: 1},
        receive_timeout=0.003,
        poll_response_timeout=0.02,
    )
    feedback.start()
    _mark_disable_acknowledged_for_poll_test(feedback)
    try:
        timed_out_ticket = feedback.request_poll(1)
        assert timed_out_ticket is not None
        wait_until(lambda: feedback.metrics().axes[1].poll_timeouts == 1)
        assert feedback.request_poll(1) is None

        bus.frames.put(_encoder_reply(1, 123))
        wait_until(lambda: feedback.latest(1) is not None)
        late_sample = feedback.latest(1)
        assert late_sample.source == "late_poll_response"
        assert late_sample.request_sequence is None
        assert late_sample.poll_requested_at_monotonic_ns is None
        assert feedback.metrics().axes[1].late_poll_responses == 1
    finally:
        feedback.close()


def test_dispatcher_rejects_corrupt_encoder_frames_and_counts_them() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.003)
    feedback.start()
    try:
        valid = _encoder_reply(1, 123)
        invalid = CanFrame(1, valid.data[:-1] + bytes((valid.data[-1] ^ 0x01,)))
        bus.frames.put(invalid)
        wait_until(lambda: feedback.metrics().receive.invalid_frames == 1)
        assert feedback.latest(1) is None
        with pytest.raises(CanProtocolError, match="checksum mismatch"):
            decode_raw_encoder(invalid)
    finally:
        feedback.close()
