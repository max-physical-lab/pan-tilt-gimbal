"""A command that can start motion does nothing once its sender has stopped waiting for the answer."""

from __future__ import annotations

import json
import threading
import time
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest
from control.control_safety_support import claimed, speed_state_with_fake_bus
from control.motion_api_support import (
    TEST_CONTROL_OWNER_ID,
    LoopPacer,
    _capture_both_position_references,
    _mutation_headers,
    _paced_api,
    _run_loop_until,
    _serve_api,
    a_job,
    bare_api,
)
from gimbalctl.motion import position_controller
from gimbalctl.service.mutation_idempotency import request_deadline
from waiting import LONGER_THAN_A_STOP, POLL_SECONDS, join

EXPIRED = "request_expired_before_start"
PATH, SPEED = "/api/motion/position/path", "/api/motor/speed"
POSE = [{"pan_degrees": 10, "tilt_degrees": 20}]
START = {"action": "start", "waypoints": POSE, "t_ref_seconds": 1.0, "update_rate_hz": 200}
RETARGET = {"action": "retarget_latest", "waypoints": POSE, "replaces": "a"}


def _post(api, path: str, body: dict[str, object], headers: dict[str, str] | None = None) -> tuple[int, dict]:
    server, thread, base_url = _serve_api(api)
    try:
        with urlopen(Request(base_url + path, json.dumps(body).encode(), headers or _mutation_headers()), timeout=LONGER_THAN_A_STOP) as reply:
            return reply.status, json.load(reply)
    except HTTPError as error:
        return error.code, json.load(error)
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def _slow(monkeypatch: pytest.MonkeyPatch, planner: str, seconds: float) -> None:
    plan = getattr(position_controller, planner)
    monkeypatch.setattr(position_controller, planner, lambda *args, **kwargs: (time.sleep(seconds), plan(*args, **kwargs))[1])


def test_a_path_planned_past_its_senders_wait_writes_no_setpoint(monkeypatch: pytest.MonkeyPatch) -> None:
    pacer = LoopPacer()
    api = _paced_api(pacer)
    rate = api.motion_runtime.snapshot()["requested_update_rate_hz"]
    _slow(monkeypatch, "plan_coordinated_waypoints", 0.3)

    status, body = _post(api, PATH, {**START, "wait_seconds": 0.2})
    passes = iter(range(round(0.2 / POLL_SECONDS)))
    _run_loop_until(api, lambda: next(passes, None) is None)

    assert (status, body.get("reason")) == (409, EXPIRED)
    assert pacer.schedules == []
    assert not api.motion_runtime.has_active_motion()
    assert api.motion_runtime.snapshot()["requested_update_rate_hz"] == rate
    assert _post(api, PATH, {**START, "wait_seconds": 30})[0] == 200, "the same start goes through while its sender waits"


def test_a_late_replacement_leaves_the_running_path_alone(monkeypatch: pytest.MonkeyPatch) -> None:
    api = bare_api()
    _capture_both_position_references(api)
    running = api.set_planned_waypoints([{1: 15.0, 2: 20.0}], job=a_job())["path"]["path_id"]
    _slow(monkeypatch, "plan_latest_wins_retarget", 0.3)

    status, body = _post(api, PATH, {**RETARGET, "replaces": running, "wait_seconds": 0.2})

    assert (status, body.get("reason")) == (409, EXPIRED)
    assert api.motion_runtime.snapshot()["coordinated_path"]["path_id"] == running


def test_a_replacement_of_a_path_that_was_already_replaced_changes_nothing() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    first = api.set_planned_waypoints([{1: 15.0, 2: 20.0}], job=a_job())["path"]["path_id"]
    second = api.set_latest_planned_pose([{1: -15.0, 2: 5.0}], replaces=first, job=a_job())["path"]["path_id"]
    running = api.motion_runtime.snapshot()["coordinated_path"]

    status, body = _post(api, PATH, {**RETARGET, "replaces": first, "wait_seconds": 30})

    assert (status, body.get("running_job")) == (409, second)
    assert api.motion_runtime.snapshot()["coordinated_path"] == running


def test_a_replacement_of_a_path_that_ended_does_not_cancel_the_start_being_saved(monkeypatch: pytest.MonkeyPatch) -> None:
    api = bare_api()
    _capture_both_position_references(api)
    save = api.job_journal.intent
    late: list[tuple[int, dict]] = []

    def save_after_a_late_replacement(*row: object) -> None:
        monkeypatch.setattr(api.job_journal, "intent", save)
        late.append(_post(api, PATH, {**RETARGET, "wait_seconds": 30}))
        save(*row)

    monkeypatch.setattr(api.job_journal, "intent", save_after_a_late_replacement)
    status, body = _post(api, PATH, {**START, "wait_seconds": 30})

    assert [late[0][0], status] == [409, 200], (late, body)
    assert api.motion_runtime.snapshot()["coordinated_path"]["path_id"] == body["job"]


def test_a_path_that_waited_too_long_for_the_command_gate_does_not_move() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    api._motor_command_gate.acquire()
    result: list[tuple[int, dict]] = []
    sender = threading.Thread(
        target=lambda: result.append(_post(api, PATH, {**START, "wait_seconds": 0.2}))
    )
    sender.start()
    time.sleep(0.5)
    api._motor_command_gate.release()
    join(sender)

    assert [(status, body.get("reason")) for status, body in result] == [(409, EXPIRED)]
    assert not api.motion_runtime.has_active_motion()


def _speed_state(writes: list[int]):
    state = speed_state_with_fake_bus(SimpleNamespace(
        send_speed=lambda _node, *, speed_rpm, **_rest: writes.append(speed_rpm),
        read_speed=lambda _node, *, timeout: SimpleNamespace(rpm=writes[-1]),
    ))
    state._record_event = lambda *_args, **_kwargs: None
    state.invalidate_status_response = lambda: None
    return state


def test_a_speed_that_waited_too_long_for_the_bus_is_not_written_but_a_stop_is() -> None:
    writes: list[int] = []
    state = _speed_state(writes)

    def send_behind_a_busy_bus(body: dict[str, object]) -> tuple[int, dict]:
        result: list[tuple[int, dict]] = []
        state.io_lock.acquire()
        sender = threading.Thread(target=lambda: result.append(_post(state, SPEED, body)))
        sender.start()
        time.sleep(0.5)
        state.io_lock.release()
        join(sender)
        return result[0]

    status, body = send_behind_a_busy_bus({"node_id": 1, "speed_rpm": 12, "wait_seconds": 0.2, "operator_claim": claimed(state)})
    assert (status, body.get("reason"), writes) == (409, EXPIRED, [])
    assert send_behind_a_busy_bus({"node_id": 1, "speed_rpm": 0})[0] == 200
    assert writes == [0]


def test_time_on_the_way_counts_against_the_senders_wait(monkeypatch: pytest.MonkeyPatch) -> None:
    """The stamp in the key says when the request was made, so one the network held is late on arrival."""

    api = bare_api()
    _capture_both_position_references(api)
    held = _mutation_headers()
    now = time.time
    monkeypatch.setattr("gimbalctl.service.mutation_idempotency.time.time", lambda: now() + 9.0)

    status, body = _post(api, PATH, {**START, "wait_seconds": 8}, held)

    assert (status, body.get("reason")) == (409, EXPIRED)
    assert not api.motion_runtime.has_active_motion()


@pytest.mark.parametrize("wait", [None, 0, -1, True, "8", 8000])
def test_a_command_that_can_start_motion_must_say_how_long_its_sender_waits(wait: object) -> None:
    api = bare_api()
    _capture_both_position_references(api)
    stated = {} if wait is None else {"wait_seconds": wait}
    for path, body in ((PATH, START), (PATH, RETARGET), (SPEED, {"node_id": 1, "speed_rpm": 12})):
        status, reply = _post(api, path, {**body, **stated})
        assert status == 400 and "wait_seconds" in reply["message"], path
    assert not api.motion_runtime.has_active_motion()


def test_a_stamp_from_the_future_does_not_lengthen_the_wait() -> None:
    ahead = f"{TEST_CONTROL_OWNER_ID}.zzzzzzzz.{'0' * 32}"  # year 2059
    assert request_deadline(ahead, {"wait_seconds": 1}) <= time.monotonic() + 1
