"""A planned path's record while the disk is in trouble, and what else comes in while its intent is being saved.

No control loop runs here, so a path that started stays under way. How paths end on the drives: tests/e2e.
"""

from __future__ import annotations

import errno
import os
import threading
import time
from collections.abc import Callable
from contextlib import nullcontext
from http import HTTPStatus
from types import SimpleNamespace
from typing import Any

import pytest
from control.motion_api_support import _capture_both_position_references, bare_api
from control_runtime import control_event_journal, state_shutdown
from control_runtime.control_event_journal import JobJournal
from gimbal_control_api import ApiState
from gimbalctl.motion.value_types import CommandRefused, MotionJob
from motion.motion_runtime_support import _confirm_settled
from waiting import LONGER_THAN_A_STOP, join, wait_until

PATH = "/api/motion/position/path"


@pytest.fixture
def api() -> ApiState:
    api = bare_api()
    api._control_priority = threading.Event()
    _capture_both_position_references(api)
    return api


def _start(api: ApiState, pan: float = 3.0, once_saved: Callable[[], None] = lambda: None) -> str:
    """Start a path, or replace the running one."""

    points, asked, send = [{1: pan, 2: 2.0}], {"t_ref_seconds": 30.0, "update_rate_hz": 500}, api.set_planned_t_ref_path
    if api.motion_runtime.has_active_motion():
        asked, send = {"replaces": api.motion_runtime.snapshot()["coordinated_path"]["path_id"]}, api.set_latest_planned_pose

    def command(job: MotionJob) -> tuple[HTTPStatus, dict[str, Any]]:
        once_saved()
        return api.dispatch_motion_command(PATH, 1, lambda: send(points, **asked, job=job))

    status, reply = api.position_control_service.run_job(points, command, by={"role": "test"}, **asked)
    assert status == HTTPStatus.OK, reply
    return reply["job"]


def _after_a_restart(api: ApiState) -> JobJournal:
    api.job_journal.close()
    return JobJournal(api.job_journal.path, "next-process")


def _half_a_row(patch: pytest.MonkeyPatch, _api: ApiState, _disk: threading.Event) -> None:
    write = os.write
    patch.setattr(control_event_journal.os, "write", lambda fd, line: write(fd, line[: len(line) // 2]))


def _full_once_it_answers(patch: pytest.MonkeyPatch, _api: ApiState, disk_answers: threading.Event) -> None:
    def sync(_fd: int) -> None:
        disk_answers.wait()
        raise OSError(errno.ENOSPC, os.strerror(errno.ENOSPC))

    patch.setattr(control_event_journal.os, "fsync", sync)


def _full(patch: pytest.MonkeyPatch, api: ApiState, disk_answers: threading.Event) -> None:
    disk_answers.set()
    _full_once_it_answers(patch, api, disk_answers)


def _too_slow(patch: pytest.MonkeyPatch, api: ApiState, disk_answers: threading.Event) -> None:
    patch.setattr(control_event_journal, "INTENT_WAIT_SECONDS", 0.05)
    _full_once_it_answers(patch, api, disk_answers)


@pytest.mark.parametrize("trouble", [_half_a_row, _full, _too_slow])
def test_a_path_whose_intent_is_not_on_disk_does_not_start(api: ApiState, monkeypatch: pytest.MonkeyPatch, trouble: Any) -> None:
    disk_answers = threading.Event()
    with monkeypatch.context() as patch:
        trouble(patch, api, disk_answers)
        with pytest.raises(CommandRefused, match="nothing was moved. Send it again once") as refused:
            _start(api)
        assert refused.value.reason == "job_journal_unsaved" and not api.motion_runtime.has_active_motion()
        assert api.job_journal.record(refused.value.job)["status"] == "not_sent"
    disk_answers.set()

    job = _start(api)  # the disk takes rows again: the refused job's go first
    journal = _after_a_restart(api)
    first, second = journal.record(refused.value.job), journal.record(job)
    assert (first["status"], second["status"]) == ("not_sent", "unknown")
    assert first["evidence"][0]["digest"] == second["evidence"][0]["digest"], "the same request, asked twice"
    missing = journal.record("never-given")
    assert (missing["status"], missing["journal"]["jobs"], missing["journal"]["since"][-1]) == ("not_found", 2, "Z")


def test_an_end_is_told_while_the_disk_hangs_or_is_full_and_written_once_it_can_be(
    api: ApiState, monkeypatch: pytest.MonkeyPatch
) -> None:
    job = _start(api)
    disk_answers = threading.Event()
    with monkeypatch.context() as patch:
        _full_once_it_answers(patch, api, disk_answers)
        api.motion_runtime.deactivate_all()
        told = api.job_journal.record(job)
        assert (told["outcome"], told["evidence"][-1]["unsaved"]) == ("stale", "not written yet")
        disk_answers.set()
        wait_until(lambda: "No space" in api.job_journal.record(job)["evidence"][-1]["unsaved"])
    told = _after_a_restart(api).record(job)
    assert (told["outcome"], "unsaved" in told["evidence"][-1]) == ("stale", False)


def _stop(api: ApiState) -> None:
    api.stop_planned_position(1)
    _confirm_settled(api.motion_runtime, {1: 0}, now=time.monotonic())  # so that only the Stop stands in the way of the start


def _capture(api: ApiState) -> None:
    bus = SimpleNamespace(
        read_enable=lambda *_args, **_options: True,
        read_encoder=lambda *_args, **_options: SimpleNamespace(axis=0),
        read_speed=lambda *_args, **_options: SimpleNamespace(rpm=0),
        read_subdivision=lambda *_args, **_options: 16,
    )
    api.bus_session = lambda: nullcontext(bus)
    assert api.capture_position_reference(1)["status"] == "ok"


def _shut_down(api: ApiState) -> None:
    api._shutdown_workers_stopped = False
    api._drop_bus = lambda: None
    api._speed_trace = SimpleNamespace(request_stop=lambda: None, join=lambda *_args: None)
    for name in ("_safety", "_motor_power", "_motion_control", "_status", "_health"):
        setattr(api, f"{name}_stop", threading.Event())
        setattr(api, f"{name}_thread", SimpleNamespace(join=lambda **_options: None))
    api._status_wakeup = threading.Event()
    api.close()


def _start_another(api: ApiState) -> threading.Thread:
    def the_older_is_answered() -> None:  # while this one stands still, so that only being overtaken can refuse the older
        wait_until(lambda: api.job_journal.recent(2)["jobs"][1]["status"] == "not_sent")

    sender = threading.Thread(target=lambda: _start(api, pan=-3.0, once_saved=the_older_is_answered), daemon=True)
    jobs = api.job_journal.recent(1)["journal"]["jobs"]
    sender.start()
    wait_until(lambda: api.job_journal.recent(1)["journal"]["jobs"] == jobs + 1)
    return sender


@pytest.mark.parametrize(
    ("moving", "newer", "send"),
    [
        (False, "a Stop", _stop),
        (False, "a newer command", _start_another),
        (True, "a newer command", _start_another),  # both replace the path that runs
        (False, "a new position reference", _capture),
        (False, "the shutdown", _shut_down),
    ],
)
def test_what_comes_in_while_an_intent_is_being_saved_wins(
    api: ApiState, monkeypatch: pytest.MonkeyPatch, moving: bool, newer: str, send: Any
) -> None:
    if moving:
        _start(api)
    monkeypatch.setattr(control_event_journal, "INTENT_WAIT_SECONDS", LONGER_THAN_A_STOP)
    saving, disk_answers = threading.Event(), threading.Event()
    fsync = os.fsync
    monkeypatch.setattr(control_event_journal.os, "fsync", lambda fd: (saving.set(), disk_answers.wait(), fsync(fd)))
    refusals: list[CommandRefused] = []

    def start() -> None:
        with pytest.raises(CommandRefused) as refused:
            _start(api, pan=20.0)
        refusals.append(refused.value)

    sender = threading.Thread(target=start, daemon=True)
    sender.start()
    try:
        assert saving.wait(LONGER_THAN_A_STOP)
        newest = send(api)
    finally:
        disk_answers.set()
        join(sender)

    (refused,) = refusals
    assert refused.reason == "overtaken_before_start" and str(refused).startswith(newer)
    assert api.job_journal.record(refused.job)["status"] == "not_sent"
    if newest is None:
        assert not api.motion_runtime.has_active_motion()
    else:
        join(newest)
        assert api.job_journal.recent(1)["jobs"][0]["status"] == "running"


def test_a_shutdown_that_could_not_confirm_the_stop_claims_no_end(api: ApiState, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(state_shutdown, "API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS", 0.05)
    events: list[tuple[str, Any]] = []
    api._record_event = lambda event, **row: events.append((event, row["details"]["path_id"]))
    job = _start(api)
    _shut_down(api)
    assert events == [("planned_position_shutdown_stop_unconfirmed", job)]
    assert _after_a_restart(api).record(job)["status"] == "unknown"
