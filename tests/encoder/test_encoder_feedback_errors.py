"""Tests for error handling, retries, quarantine logic, and timeouts."""

from __future__ import annotations

import threading
import time

import pytest
from encoder.encoder_feedback_support import FakeCanBus, FakeMonotonicClock, _reply, _wait_for
from gimbalctl.can.codec import mks_command
from gimbalctl.can.errors import CanProtocolError, CanTimeout
from gimbalctl.can.frames import CanFrame
from gimbalctl.can.rx_dispatcher import CanRxDispatcher
from gimbalctl.encoder.feedback import EncoderFeedback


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
