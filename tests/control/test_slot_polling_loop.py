"""A path started with encoder_poll_hz: the real control loop, stream and EncoderFeedback, a stand-in pacer and servo."""

from __future__ import annotations

import threading
import time
from contextlib import nullcontext
from types import SimpleNamespace

import pytest
from control.motion_api_support import LoopPacer, _paced_api, _run_loop_until, a_job
from encoder.encoder_feedback_support import FakeCanBus, _encoder_reply, _mark_disable_acknowledged_for_poll_test
from gimbalctl.can.f5_pacer_constants import KIND_F5, KIND_POLL
from gimbalctl.encoder.feedback import EncoderFeedback


class Servo:
    """Answers each 0x35 query the stand-in pacer 'writes' with the next encoder value, shortly after its wire time."""

    def __init__(self, feedback: EncoderFeedback, *, silent_nodes: frozenset[int] = frozenset()) -> None:
        self.feedback = feedback
        self.silent_nodes = silent_nodes
        self.writes: list[tuple[int, int]] = []  # (kind, node) in wire order

    def __call__(self, frame) -> None:
        self.writes.append((frame.kind, frame.node_id))
        if frame.kind == KIND_POLL and frame.node_id not in self.silent_nodes:
            self.feedback._on_encoder_frame(_encoder_reply(frame.node_id, 1000 + len(self.writes)), time.monotonic())


def polled_api(*, silent_nodes: frozenset[int] = frozenset()):
    pacer = LoopPacer()
    api = _paced_api(pacer)
    bus = FakeCanBus()
    bus.respond_to_poll = False
    feedback = EncoderFeedback(bus, receive_timeout=0.003)
    feedback.start()
    _mark_disable_acknowledged_for_poll_test(feedback)
    servo = Servo(feedback, silent_nodes=silent_nodes)
    pacer.on_emit = servo
    owner = SimpleNamespace(
        encoder_feedback=feedback,
        bus=bus,
        running=True,
        record_motion_tick_snapshot=lambda *_a, **_k: None,
        request_encoder_poll_if_due=lambda node_id, **_k: feedback.request_poll(node_id),
    )
    bus.send_speed = lambda node_id, **_kwargs: None  # the loop's stop of a faulted axis
    api.current_can_owner = lambda: owner
    api.bus_session = lambda: nullcontext(bus)
    api.runtime_identity = {"process_instance_id": "test"}
    api._transport_lock = threading.Lock()
    api._can_failure_streak = 0
    api.events = []
    api._record_event = lambda event, **kwargs: api.events.append((event, kwargs))
    api._mark_can_failure = lambda _error: None
    return api, pacer, feedback, bus, servo


def start_path(api, *, encoder_poll_hz: int | None, t_ref_seconds: float = 4.0):
    return api.set_planned_t_ref_path(
        [{1: 20.0, 2: 10.0}], t_ref_seconds=t_ref_seconds, update_rate_hz=200, encoder_poll_hz=encoder_poll_hz, job=a_job()
    )


def test_a_polled_path_asks_for_the_encoder_on_the_grid_and_the_replies_reach_the_trace() -> None:
    api, pacer, feedback, bus, servo = polled_api()
    try:
        result = start_path(api, encoder_poll_hz=50)  # every 4th slot of the 200 Hz grid
        assert result["status"] == "accepted" and result["encoder_poll_hz"] == 50
        _run_loop_until(api, lambda: min(len(feedback.samples(node)) for node in (1, 2)) >= 6, timeout=10.0)
        # Wire order inside one slot: every F5 frame first, then the queries.
        slots = [frames for _t, frames in pacer.schedules]
        polled = [
            [(f.kind, f.node_id) for f in frames if f.deadline_ns == deadline]
            for frames in slots
            for deadline in sorted({f.deadline_ns for f in frames if f.kind == KIND_POLL})
        ]
        assert polled and all(slot == [(KIND_F5, 1), (KIND_F5, 2), (KIND_POLL, 1), (KIND_POLL, 2)] for slot in polled)
        # Only the queries of the grid: the loop sent no timer poll over the bus for an axis the pacer polls.
        assert not [frame for frame in bus.sent if frame.data[0] == 0x35]
        samples = feedback.samples(1)
        assert all(sample.source == "poll" for sample in samples)
        spacing = [b.received_at_monotonic - a.received_at_monotonic for a, b in zip(samples, samples[1:])]
        assert sum(spacing) / len(spacing) == pytest.approx(0.02, abs=0.01)  # one sample per 4 slots of 5 ms
        rows = [
            row
            for row in api.motion_runtime.encoder_trace_snapshot(1)["samples"]
            if row.get("sample_kind") == "raw_encoder_0x35_telemetry" and row.get("source") == "poll"
        ]
        assert rows and all({"poll_rtt_ms", "reply_to_next_f5_margin_ms"} <= set(row) for row in rows)
        assert all("poll_outstanding" not in row for row in rows)  # light rows: the field only appears when ambiguous
        assert api._f5_stream.poll_counts["planned"] > 0 and api._f5_stream.poll_counts["errors"] == 0
        assert api.events == []  # no watchdog event, no fault
        assert api.motion_runtime.state_for_axis(1) in {"moving", "settling", "settled", "stopping"}
    finally:
        feedback.close(auto_return_disable_required=False)


def test_a_path_without_the_field_keeps_the_timer_polls_and_sends_no_query_through_the_pacer() -> None:
    api, pacer, feedback, bus, _servo = polled_api()
    try:
        assert start_path(api, encoder_poll_hz=None)["encoder_poll_hz"] is None
        _run_loop_until(api, lambda: len(bus.sent) >= 2 and pacer.schedules, timeout=10.0)
        assert {frame.kind for _t, frames in pacer.schedules for frame in frames} == {KIND_F5}
        # The timer polls, as before: one query per axis over the bus (the fake servo answers none, so no second one follows).
        assert sorted(frame.arbitration_id for frame in bus.sent if frame.data[0] == 0x35) == [1, 2]
    finally:
        feedback.close(auto_return_disable_required=False)


def test_a_grid_polled_axis_that_never_answers_faults_the_path_like_a_dead_auto_return_stream(monkeypatch) -> None:
    monkeypatch.setattr("control_runtime.state_can_transport.CAN_RX_SILENCE_SECONDS", 0.1)
    api, _pacer, feedback, _bus, servo = polled_api(silent_nodes=frozenset({2}))
    try:
        start_path(api, encoder_poll_hz=100)
        _run_loop_until(api, lambda: any(name == "can_rx_silent" for name, _ in api.events), timeout=10.0)
        silent = next(kwargs for name, kwargs in api.events if name == "can_rx_silent")["details"]["silent_seconds"]
        assert set(silent) == {2}  # the axis that answers is not blamed
        assert any(kind == KIND_POLL and node == 1 for kind, node in servo.writes)
    finally:
        feedback.close(auto_return_disable_required=False)
