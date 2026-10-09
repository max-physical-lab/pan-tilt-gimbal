from __future__ import annotations

from types import SimpleNamespace

import pytest

from gimbalctl.can.tx_scheduler import PositionWriteReceipt
from control_runtime.position_command_writer import PositionCommandWriter


def _setpoint(node_id: int, generation: int = 1) -> SimpleNamespace:
    return SimpleNamespace(node_id=node_id, generation=generation)


def _writer(*, current_generation: int = 1, send, attempts, ticks=(1_000_000, 2_000_000)):
    clock = iter(ticks)
    return PositionCommandWriter(
        is_current=lambda setpoint: setpoint.generation == current_generation,
        send_position=send,
        record_attempt=lambda setpoint, attempt: attempts.append((setpoint, attempt)),
        monotonic_ns=lambda: next(clock),
    )


def test_stale_generation_is_skipped_without_transport_or_attempt() -> None:
    attempts = []

    def unexpected_send(*_args):
        raise AssertionError("stale setpoint must not be sent")

    writer = _writer(current_generation=2, send=unexpected_send, attempts=attempts)
    traced: set[int] = set()

    assert writer.write_batch(
        object(), [_setpoint(1)], write_timeout=0.01, attempted_nodes=traced
    ) == set()
    assert traced == set()
    assert attempts == []


def test_receipt_is_the_only_source_of_wire_timing_and_batch_axis_sets() -> None:
    first, second = _setpoint(1), _setpoint(2)
    attempts = []
    sent = {9}
    traced = {8}

    def send(_bus, setpoint, timeout):
        assert timeout == 0.02
        if setpoint.node_id == 1:
            return PositionWriteReceipt(
                sequence=1,
                node_id=1,
                target_counts=100,
                requested_at_monotonic_ns=900_000,
                write_started_at_monotonic_ns=1_100_000,
                write_completed_at_monotonic_ns=1_300_000,
            )
        return None

    writer = _writer(send=send, attempts=attempts, ticks=(1_000_000, 1_500_000, 2_000_000, 2_500_000))
    assert writer.write_batch(
        object(),
        [first, second],
        write_timeout=0.02,
        successfully_sent_nodes=sent,
        attempted_nodes=traced,
    ) is sent

    assert sent == {1, 2, 9}
    assert traced == {1, 2, 8}
    assert [setpoint for setpoint, _attempt in attempts] == [first, second]
    receipt_attempt = attempts[0][1]
    assert receipt_attempt.timing_source == "can_tx_receipt"
    assert receipt_attempt.write_started_monotonic_seconds == pytest.approx(0.0011)
    assert receipt_attempt.write_completed_monotonic_seconds == pytest.approx(0.0013)
    envelope_attempt = attempts[1][1]
    assert envelope_attempt.timing_source == "attempt_envelope"
    assert envelope_attempt.write_started_monotonic_seconds is None
    assert envelope_attempt.write_completed_monotonic_seconds is None
    assert envelope_attempt.can_write_duration_ms is None


def test_failed_send_records_attempt_axis_then_propagates_original_error() -> None:
    setpoint = _setpoint(2)
    attempts = []
    traced: set[int] = set()
    sent: set[int] = set()

    def failed_send(*_args):
        raise TimeoutError("TX deadline")

    writer = _writer(send=failed_send, attempts=attempts)
    with pytest.raises(TimeoutError, match="TX deadline"):
        writer.write_batch(
            object(),
            [setpoint],
            write_timeout=0.01,
            successfully_sent_nodes=sent,
            attempted_nodes=traced,
        )

    assert traced == {2}
    assert sent == set()
    assert len(attempts) == 1
    failed = attempts[0][1]
    assert failed.status == "write_error"
    assert failed.error_type == "TimeoutError"
    assert failed.error_message == "TX deadline"
    assert failed.timing_source == "attempt_envelope"
    assert failed.write_started_monotonic_seconds is None
