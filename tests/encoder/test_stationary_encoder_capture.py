from __future__ import annotations

from collections import deque
import json
import threading
import time
from typing import Mapping

import pytest

from gimbalctl.encoder.feedback_models import EncoderAxisSampleWindow, EncoderSample, PollAttempt, PollTicket
from gimbalctl.can.codec import checksum
from gimbalctl.can.frames import CanFrame
from gimbalctl.encoder.stationary_capture import (
    StationaryEncoderCaptureService,
    StationaryEncoderCaptureSession,
)


class _Feedback:
    axis_to_node = {1: 1, 2: 2}

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._samples = {axis: deque(maxlen=3) for axis in self.axis_to_node}
        self._sequence = {axis: 0 for axis in self.axis_to_node}
        self._overwrites = {axis: 0 for axis in self.axis_to_node}

    def publish(self, axis: int) -> None:
        with self._lock:
            self._sequence[axis] += 1
            sequence = self._sequence[axis]
            ring = self._samples[axis]
            if len(ring) == ring.maxlen:
                self._overwrites[axis] += 1
            node = self.axis_to_node[axis]
            payload = bytes((0x35,)) + (1000 + sequence).to_bytes(6, "big", signed=True)
            frame = CanFrame(node, payload + bytes((checksum(node, payload),)))
            ring.append(EncoderSample(
                axis=axis,
                node_id=node,
                sequence=sequence,
                raw_counts=1000 + sequence,
                received_at_utc=time.time(),
                received_at_monotonic=time.monotonic(),
                source="poll",
                request_sequence=sequence,
                period_seconds=0.05,
                raw_frame=frame,
            ))

    def samples_since_sequences(
        self, after_sequence_by_axis: Mapping[int, int]
    ) -> tuple[EncoderAxisSampleWindow, ...]:
        with self._lock:
            windows = []
            for axis, node in self.axis_to_node.items():
                cursor = after_sequence_by_axis[axis]
                ring = self._samples[axis]
                retained = tuple(sample for sample in ring if sample.sequence > cursor)
                latest = self._sequence[axis]
                missing = max(0, (retained[0].sequence - cursor - 1) if retained else latest - cursor)
                windows.append(EncoderAxisSampleWindow(
                    axis=axis,
                    node_id=node,
                    after_sequence=cursor,
                    oldest_sequence=ring[0].sequence if ring else None,
                    latest_sequence=latest,
                    ring_overwrites=self._overwrites[axis],
                    missing_sequences=missing,
                    samples=retained,
                ))
            return tuple(windows)


class _Owner:
    running = True

    def __init__(self) -> None:
        self.encoder_feedback = _Feedback()
        self.polls = {1: 0, 2: 0}
        self.publish_nodes = {1, 2}
        self.motor_commands = []

    def request_encoder_poll_if_due(self, node_id: int, *, interval_seconds: float, write_timeout: float):
        assert 0.02 <= interval_seconds <= 1.0
        assert write_timeout <= interval_seconds / 2
        self.polls[node_id] += 1
        if node_id in self.publish_nodes:
            self.encoder_feedback.publish(node_id)
        return object()

    def send_position(self, *_args, **_kwargs):
        self.motor_commands.append("F5")

    def send_speed(self, *_args, **_kwargs):
        self.motor_commands.append("F6")

    def set_enabled(self, *_args, **_kwargs):
        self.motor_commands.append("enable/disable")


class _FailingOwner(_Owner):
    def __init__(self) -> None:
        super().__init__()
        self.request_count = 0

    def request_encoder_poll_if_due(self, node_id: int, *, interval_seconds: float, write_timeout: float):
        self.request_count += 1
        if self.request_count > 2:
            raise RuntimeError("poll scheduler disconnected")
        return super().request_encoder_poll_if_due(
            node_id,
            interval_seconds=interval_seconds,
            write_timeout=write_timeout,
        )


def _service(tmp_path, owner_ref, *, ready=True):
    return StationaryEncoderCaptureService(
        archive_root=tmp_path,
        preflight=lambda: {
            "ready": ready,
            "axes_to_node": {1: 1, 2: 2},
            "axes": {
                "1": {"can_enabled": False, "speed_rpm": 0},
                "2": {"can_enabled": False, "speed_rpm": 0},
            },
            "auto_return": {"1": "disabled", "2": "disabled"},
            "motor_commands_sent": False,
        },
        current_owner=lambda: owner_ref[0],
    )


def _wait_until(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.002)
    assert predicate()


def test_stationary_capture_polls_existing_owner_and_seals_raw_frames(tmp_path) -> None:
    owner = _Owner()
    service = _service(tmp_path, [owner])
    started = service.start(poll_interval_ms=20)
    assert started.state == "capturing"
    _wait_until(lambda: all(count >= 2 for count in owner.polls.values()))
    captured = service.finalize()

    assert captured.state == "completed"
    assert captured.owner_identity_stable is True
    assert captured.finalization is not None
    assert captured.finalization["sealed"] is True
    assert captured.finalization["complete"] is True
    assert captured.finalization["manifest_state"] == "complete"
    samples_path = tmp_path / started.session_id / "encoder-evidence" / started.session_id / "samples.jsonl"
    rows = [json.loads(line) for line in samples_path.read_text(encoding="utf-8").splitlines()]
    samples = [row["data"] for row in rows]
    assert {row["node_id"] for row in samples} == {1, 2}
    assert all(bytes.fromhex(row["raw_frame_data_hex"])[0] == 0x35 for row in samples)
    manifest = json.loads((samples_path.parent / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["state"] == "complete"
    events = [
        json.loads(line)
        for line in (samples_path.parent / "events.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    close_event = next(row for row in events if row["name"] == "encoder_capture_closed")
    assert close_event["data"]["session_outcome"] == "stationary_encoder_capture_completed"
    assert owner.motor_commands == []
    assert captured.poll_requests_accepted == {1: 2, 2: 2}


def test_stationary_capture_archives_each_ticket_and_categorized_skip(tmp_path) -> None:
    class CategorizedOwner(_Owner):
        def __init__(self) -> None:
            super().__init__()
            self.attempt_sequences = {1: 0, 2: 0}

        def request_encoder_poll_attempt(self, node_id, *, interval_seconds, write_timeout):
            assert interval_seconds == 0.02
            assert write_timeout == 0.01
            self.polls[node_id] += 1
            self.attempt_sequences[node_id] += 1
            now_ns = time.monotonic_ns()
            if self.attempt_sequences[node_id] == 1:
                return PollAttempt(now_ns, reason="rate_limit_not_due", detail="interval not elapsed")
            self.encoder_feedback.publish(node_id)
            ticket = PollTicket(node_id, self.attempt_sequences[node_id], now_ns / 1e9, now_ns)
            return PollAttempt(now_ns, ticket=ticket)

    owner = CategorizedOwner()
    service = _service(tmp_path, [owner])
    started = service.start(poll_interval_ms=20)
    _wait_until(lambda: all(count >= 2 for count in owner.polls.values()))
    result = service.finalize()

    assert result.poll_attempt_outcomes == {
        1: {"rate_limit_not_due": 1, "ticket_returned": 1},
        2: {"rate_limit_not_due": 1, "ticket_returned": 1},
    }
    archive = tmp_path / started.session_id / "encoder-evidence" / started.session_id
    events = [json.loads(line) for line in (archive / "events.jsonl").read_text().splitlines()]
    attempts = [row["data"] for row in events if row["name"] == "stationary_encoder_poll_attempt"]
    assert len(attempts) == 4
    skips = [row for row in attempts if row["outcome"] == "skipped"]
    tickets = [row for row in attempts if row["outcome"] == "ticket_returned"]
    assert all(row["reason"] == "rate_limit_not_due" for row in skips)
    assert all(row["request_sequence"] is not None for row in tickets)
    assert all(row["ticket_requested_at_monotonic_ns"] is not None for row in tickets)


def test_stationary_capture_keeps_exact_microsecond_interval_in_session_evidence(tmp_path) -> None:
    class MicrosecondOwner(_Owner):
        def request_encoder_poll_attempt(self, node_id, *, interval_seconds, write_timeout):
            assert interval_seconds == 0.0125
            assert write_timeout == 0.00625
            self.polls[node_id] += 1
            self.encoder_feedback.publish(node_id)
            now_ns = time.monotonic_ns()
            ticket = PollTicket(node_id, self.polls[node_id], now_ns / 1_000_000_000, now_ns)
            return PollAttempt(now_ns, ticket=ticket)

    owner = MicrosecondOwner()
    service = _service(tmp_path, [owner])
    started = service.start(poll_interval_us=12_500)

    assert started.poll_interval_us == 12_500
    assert started.poll_interval_ms is None
    _wait_until(lambda: all(count >= 1 for count in owner.polls.values()))
    result = service.finalize()

    assert result.poll_interval_us == 12_500
    assert result.poll_interval_ms is None
    assert result.poll_deadline_misses == {1: 0, 2: 0}
    archive = tmp_path / started.session_id / "encoder-evidence" / started.session_id
    events = [json.loads(line) for line in (archive / "events.jsonl").read_text().splitlines()]
    start_event = next(row for row in events if row["name"] == "stationary_polling_started")
    assert start_event["data"]["poll_interval_us"] == 12_500
    assert start_event["data"]["poll_interval_ms"] is None


def test_stationary_capture_exports_deadline_misses_without_catch_up_polling(tmp_path) -> None:
    class OffsetClock:
        offset_ns = 0

        def monotonic_ns(self) -> int:
            return time.monotonic_ns() + self.offset_ns

    clock = OffsetClock()

    class DelayedOwner(_Owner):
        def request_encoder_poll_attempt(self, node_id, *, interval_seconds, write_timeout):
            self.polls[node_id] += 1
            now_ns = clock.monotonic_ns()
            self.encoder_feedback.publish(node_id)
            ticket = PollTicket(node_id, self.polls[node_id], now_ns / 1_000_000_000, now_ns)
            if sum(self.polls.values()) == 1:
                clock.offset_ns += 3 * 12_500 * 1000
            return PollAttempt(now_ns, ticket=ticket)

    owner = DelayedOwner()
    session = StationaryEncoderCaptureSession(
        archive_root=tmp_path,
        preflight=lambda: {
            "ready": True,
            "axes_to_node": {1: 1, 2: 2},
        },
        current_owner=lambda: owner,
        poll_interval_us=12_500,
        monotonic_ns=clock.monotonic_ns,
    )
    started = session.start()

    _wait_until(lambda: sum(session.status().poll_deadline_misses.values()) > 0)
    result = session.finalize()

    assert sum(owner.polls.values()) == 1
    assert sum(result.poll_deadline_misses.values()) > 0
    archive = tmp_path / started.session_id / "encoder-evidence" / started.session_id
    events = [json.loads(line) for line in (archive / "events.jsonl").read_text().splitlines()]
    missed = [row["data"] for row in events if row["name"] == "stationary_encoder_poll_deadline_missed"]
    assert missed
    assert all(row["missed_slots"] > 0 for row in missed)
    assert all(row["next_deadline_monotonic_us"] > row["observed_at_monotonic_us"] for row in missed)


def test_stationary_capture_refuses_unrelaxed_preflight_before_archive_creation(tmp_path) -> None:
    owner = _Owner()
    service = _service(tmp_path, [owner], ready=False)
    with pytest.raises(RuntimeError, match="preflight"):
        service.start()
    assert list(tmp_path.iterdir()) == []
    assert owner.polls == {1: 0, 2: 0}


def test_preflight_failure_without_evidence_can_be_retried(tmp_path) -> None:
    owner = _Owner()
    ready = [False]
    service = StationaryEncoderCaptureService(
        archive_root=tmp_path,
        preflight=lambda: {
            "ready": ready[0],
            "axes_to_node": {1: 1, 2: 2},
            "axes": {
                "1": {"can_enabled": False, "speed_rpm": 0},
                "2": {"can_enabled": False, "speed_rpm": 0},
            },
            "auto_return": {"1": "disabled", "2": "disabled"},
            "motor_commands_sent": False,
        },
        current_owner=lambda: owner,
    )
    with pytest.raises(RuntimeError, match="preflight"):
        service.start()

    failed = service.status()
    assert failed.state == "failed"
    assert failed.evidence is None
    assert failed.finalization is None
    assert list(tmp_path.iterdir()) == []

    ready[0] = True
    started = service.start(poll_interval_ms=20)
    assert started.state == "capturing"
    result = service.finalize()
    assert result.finalization is not None
    assert result.finalization["sealed"] is True


def test_failed_capture_with_unsealed_evidence_still_blocks_new_session(tmp_path) -> None:
    owner = _FailingOwner()
    service = _service(tmp_path, [owner])
    started = service.start(poll_interval_ms=20)
    _wait_until(lambda: service.status().state == "failed")
    failed = service.status()

    assert failed.evidence is not None
    assert failed.finalization is None
    assert (tmp_path / started.session_id / "encoder-evidence" / started.session_id).exists()
    with pytest.raises(RuntimeError, match="already active"):
        service.start()

    result = service.finalize()
    assert result.state == "failed"
    assert result.finalization is not None
    assert result.finalization["sealed"] is True


def test_owner_replacement_stops_polling_and_seals_partial_archive(tmp_path) -> None:
    first, replacement = _Owner(), _Owner()
    owners = [first]
    service = _service(tmp_path, owners)
    started = service.start(poll_interval_ms=20)
    _wait_until(lambda: first.polls[1] > 0)
    owners[0] = replacement
    _wait_until(lambda: service.status().state == "failed")
    failed = service.finalize()

    assert failed.owner_identity_stable is False
    assert failed.state == "failed"
    assert failed.error is not None and "replaced" in failed.error
    assert failed.finalization is not None and failed.finalization["sealed"] is True
    assert failed.finalization["complete"] is False
    assert replacement.polls == {1: 0, 2: 0}
    assert (tmp_path / started.session_id / "encoder-evidence" / started.session_id / "manifest.json").exists()


def test_poll_scheduler_failure_cannot_be_finalized_as_complete(tmp_path) -> None:
    owner = _FailingOwner()
    service = _service(tmp_path, [owner])
    started = service.start(poll_interval_ms=20)
    _wait_until(lambda: service.status().state == "failed")

    result = service.finalize()

    assert result.state == "failed"
    assert result.error == "RuntimeError: poll scheduler disconnected"
    assert result.finalization is not None
    assert result.finalization["complete"] is False
    assert result.finalization["manifest_state"] == "partial"
    archive = tmp_path / started.session_id / "encoder-evidence" / started.session_id
    manifest = json.loads((archive / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["state"] == "partial"
    events = [json.loads(line) for line in (archive / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    failure = next(row for row in events if row["name"] == "stationary_polling_failed")
    close = next(row for row in events if row["name"] == "encoder_capture_closed")
    assert failure["data"]["reason"] == "RuntimeError: poll scheduler disconnected"
    assert close["data"]["session_outcome"] == "failed"


@pytest.mark.parametrize(
    ("publish_nodes", "missing_axis"),
    ((set(), 1), ({1}, 2)),
)
def test_stationary_capture_without_each_axes_actual_0x35_response_is_partial(
    tmp_path,
    publish_nodes,
    missing_axis,
) -> None:
    owner = _Owner()
    owner.publish_nodes = publish_nodes
    service = _service(tmp_path, [owner])
    started = service.start(poll_interval_ms=20)

    result = service.finalize()

    assert result.finalization is not None
    assert result.finalization["sealed"] is True
    assert result.finalization["complete"] is False
    assert result.finalization["manifest_state"] == "partial"
    assert result.evidence is not None
    assert f"no archived 0x35 response sample for configured axis {missing_axis}" in str(
        result.finalization["reasons"]
    )
    archive = tmp_path / started.session_id / "encoder-evidence" / started.session_id
    manifest = json.loads((archive / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["state"] == "partial"


def test_emergency_invalidation_event_failure_still_cancels_capture(tmp_path, monkeypatch) -> None:
    owner = _Owner()
    service = _service(tmp_path, [owner])
    service.start(poll_interval_ms=20)
    session = service._session
    assert session is not None
    append_event = session._append_event

    def fail_invalidation(name, data):
        if name == "stationary_capture_invalidated_by_emergency_stop":
            raise OSError("archive queue unavailable")
        append_event(name, data)

    monkeypatch.setattr(session, "_append_event", fail_invalidation)
    result = service.invalidate_for_control_stop()

    assert result.state == "failed"
    assert result.finalization is not None
    assert result.finalization["complete"] is False
    assert "archive queue unavailable" in (result.error or "")


def test_emergency_cancel_wins_when_requested_before_atomic_seal_decision(tmp_path, monkeypatch) -> None:
    owner_ref = [_Owner()]
    service = _service(tmp_path, owner_ref)
    service.start(poll_interval_ms=20)
    session = service._session
    assert session is not None
    decision_entered = threading.Event()
    allow_decision = threading.Event()
    decide = session._decide_finish_outcome

    def pause_before_decision(outcome):
        decision_entered.set()
        assert allow_decision.wait(timeout=2)
        return decide(outcome)

    monkeypatch.setattr(session, "_decide_finish_outcome", pause_before_decision)
    result = []
    finalizer = threading.Thread(target=lambda: result.append(service.finalize()))
    finalizer.start()
    assert decision_entered.wait(timeout=2)

    request = service.request_cancel_for_control_stop()
    assert request.state == "finalizing"
    allow_decision.set()
    finalizer.join(timeout=3)

    assert not finalizer.is_alive()
    assert result[0].finalization is not None
    assert result[0].finalization["complete"] is False
    assert result[0].state == "cancelled"


def test_service_shutdown_cancellation_records_shutdown_reason(tmp_path) -> None:
    owner = _Owner()
    service = _service(tmp_path, [owner])
    started = service.start(poll_interval_ms=20)
    _wait_until(lambda: all(count >= 1 for count in owner.polls.values()))

    service.request_cancel_for_shutdown()
    result = service.cancel()

    assert result.state == "cancelled"
    assert result.finalization is not None
    assert result.finalization["complete"] is False
    archive = tmp_path / started.session_id / "encoder-evidence" / started.session_id
    events = [
        json.loads(line)
        for line in (archive / "events.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    shutdown_event = next(
        row for row in events if row["name"] == "stationary_capture_cancelled_by_service_shutdown"
    )
    assert shutdown_event["data"]["source"] == "service_shutdown"
    assert "API shutdown" in shutdown_event["data"]["reason"]


def test_ring_overwrite_is_archived_as_explicit_gap_and_partial(tmp_path) -> None:
    owner = _Owner()
    service = _service(tmp_path, [owner])
    started = service.start(poll_interval_ms=20)
    for _ in range(20):
        owner.encoder_feedback.publish(1)
    time.sleep(0.01)
    result = service.finalize()
    rows = [
        json.loads(line)
        for line in (
            tmp_path / started.session_id / "encoder-evidence" / started.session_id / "events.jsonl"
        ).read_text(encoding="utf-8").splitlines()
    ]
    gaps = [row for row in rows if row["name"] == "encoder_ring_gap"]
    assert gaps
    assert result.finalization is not None and result.finalization["complete"] is False
    manifest = json.loads(
        (tmp_path / started.session_id / "encoder-evidence" / started.session_id / "manifest.json")
        .read_text(encoding="utf-8")
    )
    assert manifest["state"] == "partial"
