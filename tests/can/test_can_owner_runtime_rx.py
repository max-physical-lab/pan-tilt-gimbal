"""Tests for receiving CAN frames, encoder updates, and velocity tracking."""

from __future__ import annotations

import threading
import time

import pytest
from can.can_owner_runtime_support import (
    FakeCanBus,
    _encoder_reply,
    _mark_disable_acknowledged_for_poll_test,
)
from gimbal_control_api import ApiState
from gimbalctl.can.owner_runtime import CanOwnerRuntime
from gimbalctl.can.tx_scheduler import PositionSetpoint
from gimbalctl.encoder.velocity import EncoderVelocityEstimator, EncoderVelocityTracker
from gimbalctl.motion.runtime import PlannedMotionRuntime
from waiting import wait_until


def test_rx_receives_0x35_while_f5_write_is_blocked_and_records_timestamps() -> None:
    bus = FakeCanBus()
    bus.block_position_write = True
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    try:
        ticket = owner.request_encoder_poll_if_due(1, interval_seconds=0.02, write_timeout=0.02)
        assert ticket is not None
        assert owner.request_encoder_poll_if_due(
            1,
            now_monotonic=ticket.requested_at_monotonic + 0.005,
            interval_seconds=0.02,
            write_timeout=0.02,
        ) is None

        write_result: list[object] = []
        writer = threading.Thread(
            target=lambda: write_result.append(
                owner.tx.send_latest_position(
                    PositionSetpoint(
                        node_id=1,
                        target_counts=1234,
                        speed_rpm=100,
                        acceleration=64,
                        write_timeout_seconds=0.02,
                    )
                )
            )
        )
        writer.start()
        assert bus.position_write_started.wait(timeout=1.0)

        # Simulate the drive replying while the serial TX call is still in progress.
        bus.frames.put(_encoder_reply(1, 987_654))
        wait_until(lambda: owner.encoder_feedback.latest(1) is not None)
        sample = owner.encoder_feedback.latest(1)
        assert sample is not None
        assert sample.raw_counts == 987_654
        assert sample.source == "poll"
        assert sample.sequence == 1
        assert sample.received_at_monotonic > 0
        assert sample.received_at_utc > 0
        assert writer.is_alive(), "F5 test write should still be blocked while RX records the reply"

        bus.allow_position_write.set()
        writer.join(timeout=1.0)
        assert not writer.is_alive()
        assert len(write_result) == 1
        receipt = write_result[0]
        snapshot = owner.feedback_snapshot()
        assert snapshot["state"] == "running"
        assert snapshot["receive"]["received_frames"] == 3  # two 0x01 ACKs + this 0x35 sample
        assert snapshot["axes"]["1"]["latest"]["raw_counts_0x35"] == 987_654
        assert snapshot["axes"]["1"]["latest"]["received_at_unix_ms"] > 0
        assert snapshot["axes"]["1"]["latest"]["age_seconds"] >= 0
        assert snapshot["axes"]["1"]["sample_count"] == 1
        assert snapshot["axes"]["1"]["measured_rate_hz"] is None
        assert snapshot["axes"]["1"]["poll_requests"] == 1
        assert snapshot["axes"]["1"]["poll_responses"] == 1
        assert snapshot["tx"]["position"]["count"] == 1
        assert snapshot["tx"]["encoder_poll"]["count"] == 1
        assert "last_write_duration_ms" in snapshot["tx"]["position"]
        assert "skipped_deadline" in snapshot["tx"]["encoder_poll"]
        assert receipt.write_completed_at_monotonic_ns >= receipt.write_started_at_monotonic_ns
    finally:
        bus.allow_position_write.set()
        owner.close()
    assert bus.receive_owner is None


def test_detailed_poll_attempt_classifies_rate_limit_tx_busy_and_deadline() -> None:
    owner = CanOwnerRuntime(FakeCanBus(), receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    try:
        accepted = owner.request_encoder_poll_attempt(
            1, interval_seconds=0.05, write_timeout=0.02
        )
        assert accepted.ticket is not None

        pending = owner.request_encoder_poll_attempt(
            1,
            now_monotonic=accepted.ticket.requested_at_monotonic + 0.06,
            interval_seconds=0.05,
            write_timeout=0.02,
        )
        assert pending.reason == "response_pending"

        rate_limited = owner.request_encoder_poll_attempt(
            1, interval_seconds=0.05, write_timeout=0.02
        )
        assert rate_limited.reason == "rate_limit_not_due"

        owner.tx._write_lock.acquire()
        try:
            busy = owner.request_encoder_poll_attempt(
                2, interval_seconds=0.05, write_timeout=0.02
            )
        finally:
            owner.tx._write_lock.release()
        assert busy.reason == "tx_busy"

        deadline = owner.request_encoder_poll_attempt(
            2,
            interval_seconds=0.05,
            write_timeout=0.02,
            deadline_monotonic=time.monotonic() - 1,
        )
        assert deadline.reason == "owner_poll_deadline"

        tx_deadline = owner.tx.request_encoder_poll_attempt(
            2,
            write_timeout=0.02,
            deadline_monotonic=time.monotonic() - 1,
        )
        assert tx_deadline.reason == "tx_deadline"
    finally:
        owner.close(auto_return_disable_required=False)


def test_motion_tick_records_previous_encoder_snapshot_before_planner_feedback() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    try:
        bus.frames.put(_encoder_reply(1, 765_432))
        wait_until(lambda: owner.encoder_feedback.latest(1) is not None)
        sample = owner.encoder_feedback.latest(1)
        assert sample is not None

        tick_time = sample.received_at_monotonic - 0.01
        first = owner.record_motion_tick_snapshot({1}, observed_at_monotonic=tick_time)
        second = owner.record_motion_tick_snapshot({1}, observed_at_monotonic=sample.received_at_monotonic + 0.02)

        assert first["1"]["encoder_sample_sequence"] == sample.sequence
        assert first["1"]["encoder_sample_new_since_previous_tick"] is True
        assert first["1"]["tick_monotonic_seconds"] == tick_time
        assert first["1"]["encoder_snapshot_observed_at_monotonic_seconds"] >= sample.received_at_monotonic
        assert first["1"]["encoder_sample_age_seconds"] >= 0
        assert second["1"]["encoder_sample_sequence"] == sample.sequence
        assert second["1"]["encoder_sample_new_since_previous_tick"] is False
        assert second["1"]["planner_feedback"] is False
        assert owner.motion_tick_snapshot(1) == second["1"]
        assert owner.motion_tick_history(1) == [first["1"], second["1"]]
    finally:
        owner.close()


@pytest.mark.parametrize("source", ["poll", "auto_return"])
def test_monolithic_motion_ingest_records_owner_sample_once_with_rx_time(source: str) -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus, receive_timeout=0.002)
    owner.start()
    _mark_disable_acknowledged_for_poll_test(owner)
    api = object.__new__(ApiState)
    api.motion_runtime = PlannedMotionRuntime()
    api._position_setpoint_gate = threading.Lock()
    api.motion_runtime.capture_reference(
        1,
        coordinate_counts=10_000,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=0.0,
    )
    api.motion_runtime.set_target(1, 10.0, now=0.0)
    api.motion_runtime.step(0.01, now=0.01)
    cursors = {1: 0, 2: 0}
    try:
        if source == "auto_return":
            owner.encoder_feedback.configure_auto_return(1, period_ms=20)
        else:
            assert owner.request_encoder_poll_if_due(
                1,
                interval_seconds=0.02,
                write_timeout=0.02,
            ) is not None
        bus.frames.put(_encoder_reply(1, 987_654))
        wait_until(
            lambda: owner.encoder_feedback.latest(1) is not None
            and owner.encoder_feedback.latest(1).source == source
        )
        sample = owner.encoder_feedback.latest(1)
        assert sample is not None

        api._ingest_position_encoder_telemetry(
            owner,
            {1},
            cursors,
            stream_generation=3,
        )
        api._ingest_position_encoder_telemetry(
            owner,
            {1},
            cursors,
            stream_generation=3,
        )

        rows = [
            row
            for row in api.motion_runtime.encoder_trace_snapshot(1)["samples"]
            if row["sample_kind"] == "raw_encoder_0x35_telemetry"
        ]
        assert len(rows) == 1
        assert rows[0]["source"] == source
        assert rows[0]["source_sequence"] == sample.sequence
        assert rows[0]["received_at_monotonic_seconds"] == sample.received_at_monotonic
        assert rows[0]["observed_at_monotonic_seconds"] >= sample.received_at_monotonic
        assert rows[0]["sample_age_seconds"] >= 0
        assert rows[0]["raw_encoder_counts_0x35"] == sample.raw_counts
        assert cursors[1] == sample.sequence
    finally:
        owner.close()


def test_encoder_poll_drops_when_tx_port_is_busy_and_does_not_queue_ahead_of_f5() -> None:
    bus = FakeCanBus()
    owner = CanOwnerRuntime(bus)
    assert owner.tx._write_lock.acquire(timeout=0.1)
    started_at = time.monotonic()
    try:
        ticket = owner.tx.request_encoder_poll(1, write_timeout=0.02)
        assert ticket is None
        assert time.monotonic() - started_at < 0.01
        assert owner.tx.snapshot().encoder_poll.skipped_busy == 1
        assert bus.write_log == []
    finally:
        owner.tx._write_lock.release()

    owner.send_latest_position(
        node_id=1,
        target_counts=123,
        speed_rpm=60,
        acceleration=32,
        write_timeout=0.02,
    )
    assert bus.write_log == ["F5"]


def test_velocity_tracker_does_not_turn_repeated_sample_into_a_new_measurement() -> None:
    tracker = EncoderVelocityTracker({1: EncoderVelocityEstimator()})
    first = tracker.update_sample(1, sequence=1, observed_at=5.0, raw_counts=100)
    duplicate = tracker.update_sample(1, sequence=1, observed_at=5.0, raw_counts=9_000)
    second = tracker.update_sample(1, sequence=2, observed_at=5.5, raw_counts=16_484)

    assert first["state"] == "warming"
    assert duplicate == first
    assert tracker.latest_result(1) == second
    assert second["state"] == "valid"
    assert second["delta_counts"] == 16_384


def test_slcan_synchronous_request_waits_out_quarantine_instead_of_failing() -> None:
    from gimbalctl.can.bus import SlcanBus
    from gimbalctl.can.frames import CanFrame

    seen: dict[str, object] = {}

    class Owner:
        def request_many(self, frame, **kwargs):
            seen.update(kwargs)
            return []

    bus = SlcanBus.__new__(SlcanBus)
    bus._current_receive_owner = lambda: Owner()  # type: ignore[method-assign]
    bus.request_many(CanFrame(2, b"\x02\x32\x00"), expected_code=0x32, timeout=0.1)
    assert seen["wait_for_quarantine"] is True
