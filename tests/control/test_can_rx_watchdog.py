"""A bus that dies mid-trajectory must stop the gimbal within a quarter second, not when the path ends (2026-10-12)."""

from __future__ import annotations

import threading
import time
from contextlib import nullcontext
from types import SimpleNamespace

import pytest
from control.motion_api_support import LoopPacer, _paced_api, _run_loop_until
from control_runtime import state_constants
from gimbalctl.can.errors import GimbalCanError


def _owner(*, ages: dict[int, float], state: str = "enabled", bus=None, slot_silence: dict[int, float] | None = None):
    now = time.monotonic()
    samples = {node: SimpleNamespace(received_at_monotonic=now - age, sequence=1) for node, age in ages.items()}
    feedback = SimpleNamespace(
        auto_return_states=lambda: {1: state, 2: state},
        latest=lambda node_id: samples.get(node_id),
        node_to_axis={1: 1, 2: 2},
        samples=lambda *_args, **_kwargs: (),
        slot_poll_silence=lambda node_id, _now: (slot_silence or {}).get(node_id),
    )
    return SimpleNamespace(
        encoder_feedback=feedback, bus=bus, running=True,
        record_motion_tick_snapshot=lambda *_args, **_kwargs: None, request_encoder_poll_if_due=lambda *_args, **_kwargs: None,
    )


def _streaming_api(*, streaming: bool = True):
    api = _paced_api(LoopPacer())
    api._transport_lock = threading.Lock()
    api._can_failure_streak = 0
    api.events = []
    api._record_event = lambda event, **kwargs: api.events.append((event, kwargs))
    if streaming:
        api.motion_runtime.set_waypoints([{1: 20.0, 2: 10.0}])  # both axes now stream a trajectory
    return api


def test_a_silent_enabled_stream_faults_the_trajectory_and_arms_the_recycle() -> None:
    api = _streaming_api()
    api._check_can_rx_alive(_owner(ages={1: 0.004, 2: 0.004}))  # healthy: nothing happens
    api._can_rx_checked_at = 0.0
    with pytest.raises(GimbalCanError, match="node 1"):
        api._check_can_rx_alive(_owner(ages={1: 1.0, 2: 0.004}))
    name, kwargs = api.events[-1]
    assert name == "can_rx_silent" and set(kwargs["details"]["silent_seconds"]) == {1}
    assert api._can_failure_streak >= state_constants.CAN_RECOVERY_FAILURES  # the next status sweep may replace the bus


def test_a_grid_polled_axis_whose_queries_get_no_reply_faults_the_trajectory() -> None:
    """With auto-return off (the point of grid polling) the stream is silent by design: only unanswered queries count."""

    api = _streaming_api()
    quiet = {"ages": {1: 5.0, 2: 5.0}, "state": "disabled"}  # old samples are normal between slot polls of a slow poll rate
    api._check_can_rx_alive(_owner(**quiet, slot_silence={1: 0.012, 2: 0.012}))
    assert api.events == []
    api._can_rx_checked_at = 0.0
    with pytest.raises(GimbalCanError, match="node 2"):
        api._check_can_rx_alive(_owner(**quiet, slot_silence={1: 0.012, 2: 0.6}))
    name, kwargs = api.events[-1]
    assert name == "can_rx_silent" and set(kwargs["details"]["silent_seconds"]) == {2}
    assert api._can_failure_streak >= state_constants.CAN_RECOVERY_FAILURES


@pytest.mark.parametrize("state", ["disabled", "unknown", "uncertain"])
def test_a_stream_that_is_not_enabled_is_not_expected_to_deliver(state) -> None:
    api = _streaming_api()
    api._check_can_rx_alive(_owner(ages={1: 5.0, 2: 5.0}, state=state))
    assert api.events == []


def test_only_axes_in_their_trajectory_are_judged() -> None:
    """After the planned end the runtime traces rows only while it settles, and those rows pause for seconds (seen 1.3-1.9 s)."""

    api = _streaming_api(streaming=False)
    assert api.motion_runtime.axes_in_trajectory() == []
    api._check_can_rx_alive(_owner(ages={1: 5.0, 2: 5.0}))
    assert api.events == []


def test_the_check_is_rate_limited() -> None:
    api = _streaming_api()
    api._check_can_rx_alive(_owner(ages={1: 0.004, 2: 0.004}))
    api._check_can_rx_alive(_owner(ages={1: 5.0, 2: 5.0}))  # inside the interval: not looked at again
    assert api.events == []


def test_the_control_loop_stops_both_axes_when_the_receive_path_dies() -> None:
    api = _streaming_api()
    stops: list[int] = []
    failures: list[str] = []
    bus = SimpleNamespace(send_speed=lambda node_id, **_kwargs: stops.append(node_id))
    api.bus_session = lambda: nullcontext(bus)
    api.current_can_owner = lambda: _owner(ages={1: 1.0, 2: 1.0}, bus=bus)
    api._mark_can_failure = failures.append
    _run_loop_until(api, lambda: sorted(stops) == [1, 2])
    assert {api.motion_runtime.state_for_axis(node_id) for node_id in (1, 2)} == {"fault"}
    assert failures and "CAN receive path silent" in failures[0]
    assert [name for name, _ in api.events if name in {"can_rx_silent", "planned_position_fault"}] == ["can_rx_silent", "planned_position_fault"]


def test_an_adapter_bell_is_recorded_once_a_second_not_per_frame() -> None:
    api = _streaming_api()
    adapter = SimpleNamespace(bell=0, snapshot=lambda: {"bell": adapter.bell})
    owner = _owner(ages={1: 0.004, 2: 0.004}, bus=SimpleNamespace(adapter=adapter))
    api._check_can_rx_alive(owner)
    assert api.events == []
    adapter.bell = 3
    api._can_rx_checked_at = 0.0
    api._check_can_rx_alive(owner)
    adapter.bell = 9
    api._can_rx_checked_at = 0.0
    api._check_can_rx_alive(owner)  # within the second: folded into the next event
    assert [(name, kw["details"]["bell_total"], kw["details"]["new"]) for name, kw in api.events] == [("can_adapter_bell", 3, 3)]
    api._can_adapter_event_at -= 2.0
    api._can_rx_checked_at = 0.0
    api._check_can_rx_alive(owner)
    assert [(kw["details"]["bell_total"], kw["details"]["new"]) for _, kw in api.events] == [(3, 3), (9, 6)]
