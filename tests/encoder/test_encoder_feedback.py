from __future__ import annotations

import queue
import threading
import time

import pytest

from gimbalctl.encoder.feedback import EncoderFeedback
from gimbalctl.can.rx_dispatcher import CanRxDispatcher
from gimbalctl.can.codec import (
    auto_return_command,
    decode_auto_return_ack,
    decode_raw_encoder,
    encode_slcan,
    mks_command,
)
from gimbalctl.can.errors import CanProtocolError, CanReceiveOwnershipError, CanTimeout, GimbalCanError
from gimbalctl.can.frames import AutoReturnAckStatus, CanFrame
from gimbalctl.can import bus_io


def _reply(node_id: int, code: int, body: bytes = b"") -> CanFrame:
    payload = bytes((code,)) + body
    return CanFrame(node_id, payload + bytes(((node_id + sum(payload)) & 0xFF,)))


def _encoder_reply(node_id: int, counts: int) -> CanFrame:
    return _reply(node_id, 0x35, counts.to_bytes(6, byteorder="big", signed=True))


class FakeMonotonicClock:
    def __init__(self, initial_seconds: float = 10.0) -> None:
        self.now = initial_seconds

    def monotonic(self) -> float:
        return self.now

    def monotonic_ns(self) -> int:
        return int(self.now * 1_000_000_000)

    def advance(self, seconds: float) -> None:
        self.now += seconds


class FakeCanBus:
    """In-memory transport with one receive owner and deterministic responses."""

    def __init__(self) -> None:
        self.frames: queue.Queue[CanFrame] = queue.Queue()
        self.sent: list[CanFrame] = []
        self.owner: object | None = None
        self.respond_to_poll = True
        self.auto_return_status = 1
        self.drop_auto_return_ack = False
        self.drop_disable_ack = False
        self.malformed_auto_return_ack = False
        self.short_auto_return_ack = False
        self.raise_after_auto_return_send = False
        self.lock = threading.Lock()

    def claim_receive_owner(self, owner: object) -> None:
        with self.lock:
            if self.owner is not None:
                raise CanReceiveOwnershipError("already claimed")
            self.owner = owner

    def release_receive_owner(self, owner: object) -> None:
        with self.lock:
            if self.owner is not owner:
                raise CanReceiveOwnershipError("wrong owner")
            self.owner = None

    def send(
        self,
        frame: CanFrame,
        *,
        timeout: float = 1.0,
        deadline_monotonic: float | None = None,
    ) -> None:
        del timeout, deadline_monotonic
        self.sent.append(frame)
        code = frame.data[0]
        if code == 0x35 and self.respond_to_poll:
            self.frames.put(_encoder_reply(frame.arbitration_id, len(self.sent) * 10))
        elif code == 0x01:
            period_ms = int.from_bytes(frame.data[2:4], "big")
            if self.raise_after_auto_return_send and period_ms > 0:
                raise OSError("simulated partial CAN write")
            if self.malformed_auto_return_ack and period_ms > 0:
                reply = _reply(frame.arbitration_id, 0x01, bytes((frame.data[1], self.auto_return_status)))
                self.frames.put(CanFrame(reply.arbitration_id, reply.data[:-1] + bytes((reply.data[-1] ^ 1,))))
                return
            if self.short_auto_return_ack and period_ms > 0:
                self.frames.put(_reply(frame.arbitration_id, 0x01, bytes((frame.data[1],))))
                return
            if self.drop_auto_return_ack and period_ms > 0:
                return
            if self.drop_disable_ack and period_ms == 0:
                return
            response = bytes((0x01, frame.data[1], self.auto_return_status))
            self.frames.put(_reply(frame.arbitration_id, 0x01, response[1:]))
        elif code == 0x32:
            self.frames.put(_reply(frame.arbitration_id, 0x32, bytes.fromhex("00 00")))
        elif code == 0x31:
            self.frames.put(_reply(frame.arbitration_id, 0x31, bytes(6)))
        else:
            self.frames.put(_reply(frame.arbitration_id, code, b"\x01"))

    def receive(self, timeout: float, *, owner: object | None = None) -> CanFrame | None:
        if owner is not self.owner:
            raise CanReceiveOwnershipError("only receive owner can read")
        try:
            return self.frames.get(timeout=timeout)
        except queue.Empty:
            return None


def _wait_for(predicate, timeout: float = 0.5) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.002)
    assert predicate(), "condition did not become true before deadline"


def _mark_disable_acknowledged_for_poll_test(feedback: EncoderFeedback) -> None:
    """Prime polling tests after a separately tested 0x01 disable ACK."""

    with feedback._condition:
        for state in feedback._axis_state.values():
            state.auto_return_state = "disabled"
            state.auto_return_period_ms = None
            state.auto_return_uncertain = False
            state.auto_return_drain_until = 0.0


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
        _wait_for(lambda: feedback.latest(1) is not None)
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
        _wait_for(lambda: feedback.latest(1) is not None)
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
        _wait_for(lambda: feedback.latest(1) is not None)
        first_sample = feedback.latest(1)
        assert first_sample is not None
        assert first_sample.source == "poll"
        assert first_sample.request_sequence == first.request_sequence
        assert first_sample.poll_requested_at_monotonic_ns == first.requested_at_monotonic_ns
        assert first_sample.received_at_monotonic >= first.requested_at_monotonic

        second = feedback.request_poll(1)
        assert second is not None
        _wait_for(lambda: feedback.latest(1).sequence == 2)
        third = feedback.request_poll(1)
        assert third is not None
        _wait_for(lambda: feedback.latest(1).sequence == 3)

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
        _wait_for(lambda: feedback.metrics().axes[1].poll_timeouts == 1)
        assert feedback.request_poll(1) is None

        bus.frames.put(_encoder_reply(1, 123))
        _wait_for(lambda: feedback.latest(1) is not None)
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
        _wait_for(lambda: feedback.metrics().receive.invalid_frames == 1)
        assert feedback.latest(1) is None
        with pytest.raises(CanProtocolError, match="checksum mismatch"):
            decode_raw_encoder(invalid)
    finally:
        feedback.close()


def test_auto_return_is_acknowledged_and_disabled_during_close() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.005)
    feedback.start()
    feedback.configure_auto_return(1, period_ms=20)
    assert bus.sent[-1] == auto_return_command(1, 0x35, 20)
    bus.frames.put(_encoder_reply(1, 0x1234))
    _wait_for(lambda: feedback.latest(1) is not None)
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
        _wait_for(lambda: feedback.latest(1) is not None and feedback.latest(2) is not None)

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
        _wait_for(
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
        _wait_for(lambda: feedback.metrics().axes[1].auto_return_sample_count == 1)
        time.sleep(0.015)
        bus.frames.put(_encoder_reply(1, 200))
        _wait_for(lambda: feedback.metrics().axes[1].auto_return_sample_count == 2)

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
    _wait_for(lambda: feedback.metrics().receive.active_quarantines == 0, timeout=0.4)
    feedback.configure_auto_return(1, period_ms=25)
    feedback.close()
    assert bus.sent[-1] == auto_return_command(1, 0x35, 0)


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


def test_delayed_transaction_ack_is_dropped_and_retry_waits_for_quarantine() -> None:
    class DelayedAckBus(FakeCanBus):
        def send(
            self,
            frame: CanFrame,
            *,
            timeout: float = 1.0,
            deadline_monotonic: float | None = None,
        ) -> None:
            del timeout, deadline_monotonic
            self.sent.append(frame)
            if frame.data[0] == 0x3A:
                if len(self.sent) == 1:
                    timer = threading.Timer(
                        0.025,
                        lambda: self.frames.put(_reply(frame.arbitration_id, 0x3A, b"\x01")),
                    )
                    timer.daemon = True
                    timer.start()
                else:
                    self.frames.put(_reply(frame.arbitration_id, 0x3A, b"\x01"))
            else:
                # Delegate only the generated response; the request was
                # already recorded exactly once above.
                code = frame.data[0]
                self.frames.put(_reply(frame.arbitration_id, code, b"\x01"))

    bus = DelayedAckBus()
    dispatcher = CanRxDispatcher(
        bus,
        receive_timeout=0.002,
        response_quarantine_seconds=0.05,
    )
    dispatcher.start()
    request = CanFrame(1, mks_command(1, 0x3A))
    try:
        with pytest.raises(CanTimeout, match="no CAN response"):
            dispatcher.request_many(request, expected_code=0x3A, timeout=0.01)

        with pytest.raises(CanTimeout, match="quarantined"):
            dispatcher.request_many(request, expected_code=0x3A, timeout=0.05)
        assert len(bus.sent) == 1

        _wait_for(lambda: dispatcher.metrics().quarantined_frames == 1)
        _wait_for(lambda: dispatcher.metrics().active_quarantines == 0, timeout=0.2)
        reply = dispatcher.request_many(request, expected_code=0x3A, timeout=0.1)
        assert reply[0].data[0] == 0x3A
        assert len(bus.sent) == 2
    finally:
        dispatcher.close()


def test_request_many_no_response_times_out_with_injected_logical_waiter() -> None:
    class SilentBus(FakeCanBus):
        def send(
            self,
            frame: CanFrame,
            *,
            timeout: float = 1.0,
            deadline_monotonic: float | None = None,
        ) -> None:
            del timeout, deadline_monotonic
            self.sent.append(frame)

    clock = FakeMonotonicClock()
    waits: list[float] = []

    def advance_logical_time(seconds: float) -> None:
        waits.append(seconds)
        clock.advance(seconds)

    bus = SilentBus()
    dispatcher = CanRxDispatcher(
        bus,
        receive_timeout=0.002,
        clock=clock,
        wait_timeout=advance_logical_time,
    )
    dispatcher.start()
    try:
        with pytest.raises(CanTimeout, match="no CAN response"):
            dispatcher.request_many(
                CanFrame(1, mks_command(1, 0x3A)),
                expected_code=0x3A,
                timeout=0.04,
            )

        assert clock.monotonic() == pytest.approx(10.04)
        assert waits == [pytest.approx(0.04)]
        assert len(bus.sent) == 1
        assert dispatcher.metrics().active_quarantines == 1
    finally:
        dispatcher.close()


def test_quarantine_wait_expires_using_injected_logical_time() -> None:
    clock = FakeMonotonicClock()
    waits: list[float] = []

    def advance_logical_time(seconds: float) -> None:
        waits.append(seconds)
        clock.advance(seconds)

    dispatcher = CanRxDispatcher(
        FakeCanBus(),
        clock=clock,
        wait_timeout=advance_logical_time,
    )
    dispatcher.quarantine_response_key(1, 0x3A)
    with dispatcher._condition:
        dispatcher._wait_or_reject_quarantine_locked(
            (1, 0x3A),
            timeout=1.0,
            wait=True,
        )

    assert waits == [pytest.approx(0.25)]
    assert clock.monotonic() == pytest.approx(10.25)
    assert dispatcher.metrics().active_quarantines == 0


def test_delayed_oneway_readback_is_not_assigned_to_retry() -> None:
    class DelayedReadbackBus(FakeCanBus):
        def send(
            self,
            frame: CanFrame,
            *,
            timeout: float = 1.0,
            deadline_monotonic: float | None = None,
        ) -> None:
            if frame.data[0] == 0x32:
                self.sent.append(frame)
                if len(self.sent) == 1:
                    timer = threading.Timer(
                        0.035,
                        lambda: self.frames.put(_reply(frame.arbitration_id, 0x32, b"\x00\x00")),
                    )
                    timer.daemon = True
                    timer.start()
                else:
                    self.frames.put(_reply(frame.arbitration_id, 0x32, b"\x00\x00"))
                return
            super().send(frame, timeout=timeout, deadline_monotonic=deadline_monotonic)

    bus = DelayedReadbackBus()
    dispatcher = CanRxDispatcher(
        bus,
        receive_timeout=0.002,
        response_quarantine_seconds=0.05,
        oneway_readback_timeout_seconds=0.02,
    )
    dispatcher.start()
    try:
        dispatcher.start_readback(1, expected_code=0x32, write_timeout=0.02)
        time.sleep(0.022)
        assert dispatcher.poll_speed_readback(1) is None
        with pytest.raises(CanTimeout, match="quarantined"):
            dispatcher.start_readback(1, expected_code=0x32, write_timeout=0.02)
        _wait_for(lambda: dispatcher.metrics().quarantined_frames == 1)
        assert dispatcher.poll_speed_readback(1) is None

        _wait_for(lambda: dispatcher.metrics().active_quarantines == 0, timeout=0.2)
        dispatcher.start_readback(1, expected_code=0x32, write_timeout=0.02)
        reading = None
        deadline = time.monotonic() + 0.1
        while reading is None and time.monotonic() < deadline:
            reading = dispatcher.poll_speed_readback(1)
            time.sleep(0.001)
        assert reading is not None and reading.rpm == 0
        assert len(bus.sent) == 2
    finally:
        dispatcher.close()


def test_semantically_malformed_oneway_reply_enters_quarantine() -> None:
    class MalformedThenValidReadbackBus(FakeCanBus):
        def send(
            self,
            frame: CanFrame,
            *,
            timeout: float = 1.0,
            deadline_monotonic: float | None = None,
        ) -> None:
            del timeout, deadline_monotonic
            self.sent.append(frame)
            body = b"" if len(self.sent) == 1 else b"\x00\x00"
            self.frames.put(_reply(frame.arbitration_id, 0x32, body))

    bus = MalformedThenValidReadbackBus()
    dispatcher = CanRxDispatcher(
        bus,
        receive_timeout=0.002,
        response_quarantine_seconds=0.04,
        oneway_readback_timeout_seconds=0.02,
    )
    dispatcher.start()
    try:
        dispatcher.start_readback(1, expected_code=0x32, write_timeout=0.02)
        _wait_for(lambda: dispatcher._frame_inboxes[(1, 0x32)])
        with pytest.raises(CanProtocolError, match="speed response must be 4 bytes"):
            dispatcher.poll_speed_readback(1)
        with pytest.raises(CanTimeout, match="quarantined"):
            dispatcher.start_readback(1, expected_code=0x32, write_timeout=0.02)

        _wait_for(lambda: dispatcher.metrics().active_quarantines == 0, timeout=0.2)
        dispatcher.start_readback(1, expected_code=0x32, write_timeout=0.02)
        _wait_for(lambda: dispatcher._frame_inboxes[(1, 0x32)])
        reading = dispatcher.poll_speed_readback(1)
        assert reading is not None and reading.rpm == 0
        assert len(bus.sent) == 2
    finally:
        dispatcher.close()


def test_unconfirmed_disable_keeps_rx_owned_and_can_be_retried() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.003)
    feedback.start()
    feedback.configure_auto_return(1, period_ms=20)
    bus.drop_disable_ack = True
    with pytest.raises(GimbalCanError, match="RX ownership remains active"):
        feedback.close()
    assert feedback.running
    assert bus.owner is feedback.dispatcher
    bus.drop_disable_ack = False
    feedback.close()
    assert not feedback.running
    assert bus.owner is None


def test_sync_request_api_routes_through_dispatcher_and_preserves_readback_api() -> None:
    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.005)
    feedback.start()
    try:
        requested_at = feedback.dispatcher.start_readback(
            1, expected_code=0x32, write_timeout=0.02
        )
        assert requested_at > 0
        _wait_for(lambda: feedback.dispatcher.poll_speed_readback(1) is not None)

        reply = feedback.dispatcher.request_many(
            CanFrame(1, mks_command(1, 0x3A)), expected_code=0x3A, timeout=0.1
        )
        assert reply[0].data[0] == 0x3A
    finally:
        feedback.close()


def test_only_one_receive_owner_can_read_and_sync_bus_api_routes_to_it(monkeypatch) -> None:
    from gimbalctl.can.bus import SlcanBus

    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 7
    sent: list[CanFrame] = []
    received: queue.Queue[CanFrame] = queue.Queue()

    def send(
        frame: CanFrame,
        *,
        timeout: float = 1.0,
        deadline_monotonic: float | None = None,
    ) -> None:
        del timeout, deadline_monotonic
        sent.append(frame)
        if frame.data[0] == 0x01:
            received.put(_reply(frame.arbitration_id, 0x01, bytes((frame.data[1], 1))))
        elif frame.data[0] == 0x32:
            received.put(_reply(frame.arbitration_id, 0x32, bytes.fromhex("00 00")))
        elif frame.data[0] == 0x31:
            received.put(_reply(frame.arbitration_id, 0x31, bytes(6)))

    def receive(timeout: float, *, owner: object | None = None) -> CanFrame | None:
        bus._require_receive_owner(owner)
        try:
            return received.get(timeout=timeout)
        except queue.Empty:
            return None

    monkeypatch.setattr(bus, "send", send)
    monkeypatch.setattr(bus, "receive", receive)
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.005)
    feedback.start()
    try:
        with pytest.raises(CanReceiveOwnershipError, match="owned by the asynchronous"):
            bus.receive(0)

        bus.start_speed_readback(1, write_timeout=0.02)
        speed_readback = None
        deadline = time.monotonic() + 0.1
        while speed_readback is None and time.monotonic() < deadline:
            speed_readback = bus.poll_speed_readback(1)
            time.sleep(0.001)
        assert speed_readback is not None and speed_readback.rpm == 0

        bus.start_encoder_readback(1, write_timeout=0.02)
        encoder_readback = None
        deadline = time.monotonic() + 0.1
        while encoder_readback is None and time.monotonic() < deadline:
            encoder_readback = bus.poll_encoder_readback(1)
            time.sleep(0.001)
        assert encoder_readback is not None and encoder_readback.axis == 0

        speed = bus.read_speed(1, timeout=0.1, collect_window=0)
        assert speed.rpm == 0
        assert sent[-1].data[0] == 0x32
        with pytest.raises(GimbalCanError, match="reserved for an unsequenced telemetry stream"):
            bus.read_raw_encoder(1, timeout=0.1)
        encoder = bus.read_encoder(1, timeout=0.1)
        assert encoder.axis == 0
        assert sent[-1].data[0] == 0x31
    finally:
        feedback.close()
        bus._rx_owner = None
        bus._fd = None


@pytest.mark.parametrize("mutation", ["claim", "release"])
def test_slcan_owner_mutation_waits_for_inflight_receive(monkeypatch, mutation: str) -> None:
    from gimbalctl.can import bus as gimbal_can
    from gimbalctl.can.bus import SlcanBus

    bus = SlcanBus(channel="/dev/fake")
    bus._fd = 7
    owner = object()
    if mutation == "release":
        bus.claim_receive_owner(owner)

    select_entered = threading.Event()
    allow_read = threading.Event()
    mutation_started = threading.Event()
    mutation_finished = threading.Event()
    result: list[CanFrame | None] = []
    frame = _reply(1, 0x31, bytes(6))

    def blocking_select(read_fds, write_fds, error_fds, timeout):
        del write_fds, error_fds, timeout
        assert read_fds == [7]
        select_entered.set()
        if not allow_read.wait(1):
            raise AssertionError("test did not release the simulated SLCAN read")
        return [7], [], []

    monkeypatch.setattr(bus_io.select, "select", blocking_select)
    monkeypatch.setattr(gimbal_can.os, "read", lambda _fd, _size: encode_slcan(frame))

    receiver = threading.Thread(
        target=lambda: result.append(bus.receive(0.5, owner=owner if mutation == "release" else None))
    )
    receiver.start()
    assert select_entered.wait(0.5)

    def mutate_owner() -> None:
        mutation_started.set()
        if mutation == "claim":
            bus.claim_receive_owner(owner)
        else:
            bus.release_receive_owner(owner)
        mutation_finished.set()

    mutator = threading.Thread(target=mutate_owner)
    mutator.start()
    assert mutation_started.wait(0.5)
    time.sleep(0.01)
    assert not mutation_finished.is_set()

    allow_read.set()
    receiver.join(timeout=0.5)
    mutator.join(timeout=0.5)
    assert not receiver.is_alive()
    assert not mutator.is_alive()
    assert result == [frame]
    assert mutation_finished.is_set()
    if mutation == "claim":
        assert bus._current_receive_owner() is owner
    else:
        assert bus._current_receive_owner() is None


def test_failed_disable_cleanup_leaves_the_service_usable_for_a_later_retry() -> None:
    """A drive that cannot answer yet must not wedge the owner as permanently 'closing'."""

    from gimbalctl.encoder.feedback_models import AutoReturnCleanupError

    bus = FakeCanBus()
    feedback = EncoderFeedback(bus, axis_to_node={1: 1}, receive_timeout=0.003)
    feedback.start()
    bus.drop_disable_ack = True
    with pytest.raises(AutoReturnCleanupError):
        feedback.close()
    assert bus.owner is not None, "RX ownership must remain for the retry"

    # The drive wakes up: a normal reconcile must work again instead of raising "is closing".
    bus.drop_disable_ack = False
    time.sleep(0.2)  # the failed 0x01 key is quarantined for its timeout
    feedback.configure_auto_return(1, period_ms=0, timeout=0.5)
    assert feedback.metrics().axes[1].auto_return_state == "disabled"

    feedback.close()
    assert bus.owner is None


def test_auto_return_states_matches_the_metrics_view_without_building_it() -> None:
    feedback = EncoderFeedback(FakeCanBus(), ring_capacity=2, receive_timeout=0.005)
    assert feedback.auto_return_states() == {
        axis: metrics.auto_return_state for axis, metrics in feedback.metrics().axes.items()
    }
    assert set(feedback.auto_return_states().values()) == {"unknown"}
    feedback.close()
