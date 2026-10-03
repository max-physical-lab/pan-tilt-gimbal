from __future__ import annotations

import pytest

from gimbalctl.motion_trace import PositionSendTrace, distribution


def test_position_send_trace_keeps_bounded_ordered_evidence_and_cursors() -> None:
    trace = PositionSendTrace()

    for index in range(8193):
        trace.append(
            sent_at=float(index),
            write_duration_ms=0.5,
            fields={"generation": index + 1, "mode": "angle"},
        )

    assert trace.sequence == 8193
    assert trace.dropped == 1
    assert len(trace.samples) == 8192
    assert trace.samples[0]["sequence"] == 2
    assert tuple(trace.samples[-1]) == (
        "sequence",
        "monotonic",
        "can_write_duration_ms",
        "generation",
        "mode",
    )
    assert trace.send_times.maxlen == 256
    assert trace.write_durations_ms.maxlen == 256


def test_position_send_trace_metrics_use_caller_time_and_keep_distribution_schema() -> None:
    trace = PositionSendTrace()
    for sent_at in (1.0, 1.01, 1.02):
        trace.append(sent_at=sent_at, write_duration_ms=1.25, fields={})

    rate, intervals_ms = trace.update_metrics(1.02)

    assert rate == pytest.approx(100.0)
    assert intervals_ms == pytest.approx([10.0, 10.0])
    assert distribution(intervals_ms) == {
        "count": 2,
        "min": 10.0,
        "mean": 10.0,
        "p50": 10.0,
        "p95": 10.0,
        "p99": 10.0,
        "max": 10.0,
    }


def test_position_send_trace_reset_clears_samples_and_counters() -> None:
    trace = PositionSendTrace()
    trace.append(sent_at=2.0, write_duration_ms=None, fields={"mode": "hold"})

    trace.reset()

    assert not trace.samples
    assert not trace.send_times
    assert not trace.write_durations_ms
    assert trace.sequence == 0
    assert trace.dropped == 0
