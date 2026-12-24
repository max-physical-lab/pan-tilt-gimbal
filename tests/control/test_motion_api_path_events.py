"""What the event file says about planned paths and position references, on simulated drives."""

from __future__ import annotations

import json
import threading
from contextlib import nullcontext
from http import HTTPStatus
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
from control.motion_api_support import (
    LoopPacer,
    _capture_both_position_references,
    _paced_api,
    _run_loop_until,
    bare_api,
)
from control_runtime import state_motion_loop, state_shutdown, state_status_health
from control_runtime.control_event_journal import ControlEventJournal
from gimbal_control_api import ApiState
from gimbalctl.can.errors import CanTimeout
from gimbalctl.hardware.gpio import GpioState
from gimbalctl.motion.feedback_cycle import MotionReadbackCycleStatus
from gimbalctl.service.release_identity import PROCESS_INSTANCE_ID
from waiting import join

ENDED = "planned_path_ended"
STARTED = "planned_waypoint_path_accepted"


def _with_event_file(api: ApiState, path: Path) -> ApiState:
    """Give a test API the real event recorder on ``path`` and a motor supply that can be cut."""

    gpio = {"on": True}

    def read() -> GpioState:
        return GpioState(pin=17, physical_level=int(gpio["on"]), logical_on=gpio["on"], raw="fake")

    api.motor_power = SimpleNamespace(read=read, set=lambda enabled: gpio.__setitem__("on", enabled) or read())
    del api._record_event  # the no-op that bare_api() put in front of the real recorder
    api._event_lock = threading.Lock()
    api._event_journal = ControlEventJournal(path, history_limit=256, max_bytes=4 * 1024 * 1024)
    api._last_power_transition = None
    api._publish_motor_power_observation = lambda _gpio: None
    api._clear_motion_sample_window = lambda: None
    api._best_effort_power_cut_can_cleanup = lambda: ([], None)
    api.position_control_service = api._build_position_control_service()
    api._motor_power_service = api._build_motor_power_service()
    return api


def _looped_api(path: Path, monkeypatch: pytest.MonkeyPatch, *, drives_answer: bool = True) -> ApiState:
    """The real control loop on simulated drives that go exactly where the last F5 frame sent them."""

    def capture(runtime: Any, _bus: object, node_id: int, **_kwargs: object) -> tuple[Any, Any, Any]:
        if not drives_answer:
            raise CanTimeout("drive did not answer")
        counts = runtime.hold_setpoint(node_id).target_coordinate_counts
        cycle = SimpleNamespace(status=MotionReadbackCycleStatus.PARTIAL)
        return SimpleNamespace(axis=counts, request_attempts=1), SimpleNamespace(rpm=0), cycle

    monkeypatch.setattr(state_motion_loop, "capture_motion_feedback_cycle", capture)
    monkeypatch.setattr(state_motion_loop, "POSITION_SETTLE_FEEDBACK_GRACE_SECONDS", 0.05)
    api = _with_event_file(_paced_api(LoopPacer()), path)
    api.runtime_identity = {"process_instance_id": PROCESS_INSTANCE_ID}
    api.bus_session = lambda: nullcontext(SimpleNamespace(send_speed=lambda *_args, **_kwargs: None))
    api._write_position_setpoint = lambda *_args: None
    api._mark_can_failure = lambda _error: None
    return api


def _make_closable(api: ApiState) -> None:
    """Everything close() stops besides the control loop, as no-ops."""

    api._shutdown_started_at = None
    api.experiment_runtime = SimpleNamespace(close=lambda **_kwargs: None)
    api._request_orderly_can_owner_close = lambda: None
    api._speed_trace = SimpleNamespace(request_stop=lambda: None, join=lambda *_args: None)
    for name in ("_safety", "_motor_power", "_status", "_health"):
        setattr(api, f"{name}_stop", threading.Event())
        setattr(api, f"{name}_thread", SimpleNamespace(join=lambda **_kwargs: None))
    api._status_wakeup = threading.Event()


def _rows(path: Path, *events: str) -> list[dict[str, Any]]:
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()] if path.exists() else []
    return [row for row in rows if not events or row["event"] in events]


def _fly(api: ApiState, pan: float = 3.0, tilt: float = 2.0) -> str:
    return api.set_planned_waypoints([{1: pan, 2: tilt}])["path"]["path_id"]


def _release(api: ApiState, node_id: int) -> tuple[HTTPStatus, dict[str, Any]]:
    return api.dispatch_motion_command(
        "/api/motion/position/release", node_id, lambda: api.release_position_reference(node_id)
    )


def test_a_refused_release_is_recorded_as_refused_and_a_real_one_as_released(tmp_path: Path) -> None:
    events = tmp_path / "events.jsonl"
    api = _with_event_file(bare_api(), events)
    _capture_both_position_references(api)
    path_id = _fly(api)

    status, _ = _release(api, 1)
    assert status == HTTPStatus.CONFLICT and api.motion_runtime.has_reference(1)
    (refused,) = _rows(events, "planned_position_release_refused", "planned_position_reference_released")
    assert (refused["event"], refused["reason"]) == ("planned_position_release_refused", "axis_not_settled")
    details = refused["details"]
    assert (details["node_id"], details["released"], details["state"]) == (1, False, "moving")
    assert details["path_id"] == path_id

    api.motion_runtime.deactivate_all()
    _capture_both_position_references(api)
    status, _ = _release(api, 1)
    assert status == HTTPStatus.OK and not api.motion_runtime.has_reference(1)
    released = _rows(events)[-1]
    assert (released["event"], released["reason"]) == ("planned_position_reference_released", "returned_axis_to_speed_control_mode")
    assert released["details"]["released"] is True
    assert released["details"]["path_id"] is None  # no path was flown from this reference


def test_a_path_flown_to_its_endpoint_leaves_one_end_row_that_a_power_off_does_not_touch(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    events = tmp_path / "events.jsonl"
    api = _looped_api(events, monkeypatch)
    path_id = _fly(api)
    _run_loop_until(api, lambda: _rows(events, ENDED))

    assert [row["event"] for row in _rows(events)] == [STARTED, ENDED]
    start, end = _rows(events)
    assert (end["source"], end["reason"]) == ("position_controller", "endpoint_confirmed_by_encoder")
    details = dict(end["details"])
    elapsed = details.pop("elapsed_seconds")
    assert 0.0 < elapsed <= end["monotonic"] - start["monotonic"] + 0.1
    position = details.pop("final_encoder_position_deg")
    assert position == {"1": pytest.approx(3.0, abs=0.05), "2": pytest.approx(2.0, abs=0.05)}
    assert details == {"path_id": path_id, "axes": [1, 2], "outcome": "reached", "ended_by": None, "error": None}

    api.release_position_reference(1)
    assert _rows(events)[-1]["details"]["path_id"] == path_id
    api.set_motor_power(False, manual_confirmation=True)
    assert _rows(events, ENDED) == [end]


def test_a_stopped_path_ends_as_stopped_and_names_who_asked(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    events = tmp_path / "events.jsonl"
    api = _looped_api(events, monkeypatch)
    path_id = _fly(api, pan=20.0)

    def stopped() -> bool:
        if api.motion_runtime.has_trajectory_in_progress() and not _rows(events, "planned_position_stop_requested"):
            api.stop_planned_position(1, source="phase1_study")
        return bool(_rows(events, ENDED))

    _run_loop_until(api, stopped)
    (stop,) = _rows(events, "planned_position_stop_requested")
    assert (stop["source"], stop["details"]["path_id"]) == ("phase1_study", path_id)
    (end,) = _rows(events, ENDED)
    assert (end["reason"], end["details"]["outcome"], end["details"]["ended_by"]) == (
        "stop_requested", "stopped", "phase1_study",
    )
    assert end["details"]["path_id"] == path_id
    assert set(end["details"]["final_encoder_position_deg"]) == {"1", "2"}
    assert end["details"]["final_encoder_position_deg"]["1"] < 19.0


def test_a_path_whose_drives_fall_silent_ends_as_faulted_without_inventing_a_position(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    events = tmp_path / "events.jsonl"
    api = _looped_api(events, monkeypatch, drives_answer=False)
    path_id = _fly(api)
    _run_loop_until(api, lambda: _rows(events, ENDED))

    (fault,) = _rows(events, "planned_position_fault")
    assert (fault["reason"], fault["details"]["path_id"]) == ("can_position_update_failed", path_id)
    (end,) = _rows(events, ENDED)
    assert end["reason"] == "can_position_update_failed"
    assert (end["details"]["path_id"], end["details"]["outcome"]) == (path_id, "faulted")
    assert "drive did not answer" in end["details"]["error"]
    assert end["details"]["final_encoder_position_deg"] == {}


@pytest.mark.parametrize(
    ("reading", "outcome", "reason"),
    [
        (False, "power_off", "motor_power_unavailable_during_motion"),
        (None, "faulted", "motor_power_observation_unavailable_during_motion"),
    ],
)
def test_a_path_the_loop_finds_without_motor_power_ends_as_power_off_only_if_the_gate_read_off(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, reading: bool | None, outcome: str, reason: str
) -> None:
    events = tmp_path / "events.jsonl"
    api = _looped_api(events, monkeypatch)
    api._motion_motor_power_state = lambda **_kwargs: (reading, None)
    path_id = _fly(api)
    _run_loop_until(api, lambda: _rows(events, ENDED))

    (fault,) = _rows(events, "planned_position_fault")
    (end,) = _rows(events, ENDED)
    assert fault["reason"] == end["reason"] == reason
    assert fault["details"]["path_id"] == end["details"]["path_id"] == path_id
    assert end["details"]["outcome"] == outcome


def test_a_power_off_writes_the_end_of_the_running_path_before_it_cuts_the_supply(tmp_path: Path) -> None:
    events = tmp_path / "events.jsonl"
    api = _with_event_file(bare_api(), events)
    _capture_both_position_references(api)
    path_id = _fly(api)

    api.set_motor_power(False, manual_confirmation=True)

    assert [row["event"] for row in _rows(events)] == [STARTED, ENDED, "motor_power_off"]
    end = _rows(events, ENDED)[0]
    assert end["gpio17"]["enabled"] is True
    assert (end["reason"], end["details"]["outcome"], end["details"]["ended_by"]) == ("motor_power_off", "power_off", "api")
    assert end["details"]["path_id"] == path_id
    assert end["details"]["final_encoder_position_deg"] == {}


def test_a_replaced_path_ends_before_the_path_that_replaced_it_starts(tmp_path: Path) -> None:
    events = tmp_path / "events.jsonl"
    api = _with_event_file(bare_api(), events)
    _capture_both_position_references(api)
    first = _fly(api)
    api.motion_runtime.step(0.01)
    second = api.set_latest_planned_pose([{1: -3.0, 2: 1.0}])["path"]["path_id"]

    assert [(row["event"], row["details"]["path_id"]) for row in _rows(events)] == [
        (STARTED, first), (ENDED, first), (STARTED, second),
    ]
    end = _rows(events, ENDED)[0]
    assert (end["reason"], end["details"]["outcome"], end["details"]["ended_by"]) == (
        "superseded_by_new_path", "stopped", "operator_panel",
    )


def test_a_power_off_right_behind_a_start_cannot_write_the_end_row_first(tmp_path: Path) -> None:
    events = tmp_path / "events.jsonl"
    api = _with_event_file(bare_api(), events)
    _capture_both_position_references(api)
    record = api._record_event
    power_off = threading.Thread(target=lambda: api.set_motor_power(False, manual_confirmation=True))

    def record_with_a_power_off_waiting(event: str, **fields: Any) -> None:
        if event == STARTED:
            power_off.start()
            power_off.join(timeout=0.3)
        record(event, **fields)

    api._record_event = record_with_a_power_off_waiting
    api.position_control_service = api._build_position_control_service()
    path_id = _fly(api)
    join(power_off)
    assert not power_off.is_alive()
    assert [row["event"] for row in _rows(events)] == [STARTED, ENDED, "motor_power_off"]
    assert _rows(events, ENDED)[0]["details"]["path_id"] == path_id


def test_after_a_restart_a_path_without_an_end_row_is_told_as_unknown(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A reader needs only the rows: an unended path of an earlier process has no known end."""

    events = tmp_path / "events.jsonl"

    def start_process(identity: str) -> ApiState:
        monkeypatch.setattr(state_status_health, "PROCESS_INSTANCE_ID", identity)
        api = _with_event_file(bare_api(), events)
        api._record_event("service_started", source="service", reason="api_process_started")
        _capture_both_position_references(api)
        return api

    def told() -> dict[str, str]:
        paths: dict[str, str] = {}
        for row in _rows(events, "service_started", STARTED, ENDED):
            if row["event"] == ENDED:
                paths[row["details"]["path_id"]] = row["details"]["outcome"]
            elif row["event"] == STARTED:
                paths[row["details"]["path_id"]] = row["process_instance_id"]
        running = _rows(events, "service_started")[-1]["process_instance_id"]
        return {
            path_id: "running" if state == running else "unknown" if state.startswith("boot") else state
            for path_id, state in paths.items()
        }

    before = start_process("boot-a")
    finished = _fly(before)
    before.set_motor_power(False, manual_confirmation=True)
    before.motor_power.set(True)
    _capture_both_position_references(before)
    lost = _fly(before)  # the process dies here
    assert told() == {finished: "power_off", lost: "running"}

    after = start_process("boot-b")
    current = _fly(after)
    assert told() == {finished: "power_off", lost: "unknown", current: "running"}


def test_every_row_names_the_process_that_wrote_it(tmp_path: Path) -> None:
    events = tmp_path / "events.jsonl"
    api = _with_event_file(bare_api(), events)
    api._record_event("service_started", source="service", reason="api_process_started")
    _capture_both_position_references(api)
    _fly(api)
    api.stop_planned_position(1)
    _release(api, 1)
    api.set_motor_power(False, manual_confirmation=True)
    rows = _rows(events)
    assert len({row["event"] for row in rows}) == 6
    assert {row["process_instance_id"] for row in rows} == {PROCESS_INSTANCE_ID}


@pytest.mark.parametrize("drives_answer", [True, False])
def test_a_shutdown_writes_the_end_of_the_path_it_stopped_or_leaves_it_unended(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, drives_answer: bool
) -> None:
    events = tmp_path / "events.jsonl"
    api = _looped_api(events, monkeypatch, drives_answer=drives_answer)
    monkeypatch.setattr(state_motion_loop, "POSITION_SETTLE_FEEDBACK_GRACE_SECONDS", 60.0)
    monkeypatch.setattr(state_shutdown, "API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS", 5.0 if drives_answer else 1.5)
    _make_closable(api)
    path_id = _fly(api, pan=20.0)
    api._motion_control_thread = threading.Thread(target=api._motion_control_loop, daemon=True)
    api._motion_control_thread.start()

    api.close()

    assert not api._motion_control_thread.is_alive()
    ends = _rows(events, ENDED)
    if drives_answer:
        (end,) = ends
        assert (end["details"]["path_id"], end["details"]["outcome"], end["details"]["ended_by"]) == (
            path_id, "stopped", "service_shutdown",
        )
    else:  # nobody saw it stop: no end is claimed, so a reader tells it as unknown after the restart
        assert ends == []
        (unconfirmed,) = _rows(events, "planned_position_shutdown_stop_unconfirmed")
        assert unconfirmed["details"]["path_id"] == path_id


def test_a_shutdown_writes_an_end_the_loop_no_longer_got_to(tmp_path: Path) -> None:
    events = tmp_path / "events.jsonl"
    api = _with_event_file(bare_api(), events)
    _make_closable(api)
    api._motion_control_stop = threading.Event()
    api._motion_control_thread = SimpleNamespace(join=lambda **_kwargs: None)
    _capture_both_position_references(api)
    path_id = _fly(api)
    api.motion_runtime.fail(1, "drive did not answer")

    api.close()

    (end,) = _rows(events, ENDED)
    assert (end["details"]["path_id"], end["details"]["outcome"]) == (path_id, "faulted")


def test_the_loop_flies_on_while_a_command_holds_the_gate_and_writes_the_rows_after_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    events = tmp_path / "events.jsonl"
    api = _looped_api(events, monkeypatch)
    first = api.motion_runtime.set_waypoints([{1: 3.0, 2: 2.0}])["path"]["path_id"]
    second = api.motion_runtime.retarget_latest_pose({1: 2.0, 2: 1.0})["path"]["path_id"]
    with api._motor_command_gate:
        _run_loop_until(api, lambda: not api.motion_runtime.has_active_motion())
        assert _rows(events, ENDED) == []
    api._motion_control_stop.clear()
    _run_loop_until(api, lambda: len(_rows(events, ENDED)) == 2)
    assert [(row["details"]["path_id"], row["details"]["outcome"]) for row in _rows(events, ENDED)] == [
        (first, "stopped"), (second, "reached"),
    ]
