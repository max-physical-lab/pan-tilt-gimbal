"""Tests for position feedback cycles, encoder capture, and emergency stop handling."""

from __future__ import annotations

import json
import threading
import time
from http import HTTPStatus
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest
from control.motion_api_support import _mutation_headers, _serve_api, bare_api
from control_runtime import state_motion_loop
from gimbalctl.can.frames import CanFrame
from waiting import LONGER_THAN_A_STOP, join, wait_until


def test_position_feedback_cycle_uses_single_api_owner_and_source_timestamps() -> None:
    api = bare_api()
    api.runtime_identity = {"process_instance_id": "owner-unique-id"}
    now = time.monotonic()

    class TimedBus:
        calls = []

        def read_encoder(self, node_id, **kwargs):
            self.calls.append(("0x31", node_id, kwargs))
            return SimpleNamespace(
                axis=321,
                request_attempts=1,
                raw_frame=CanFrame(
                    node_id,
                    b"\x31",
                    received_at_monotonic=now + 0.002,
                    request_started_at_monotonic=now,
                ),
            )

        def read_speed(self, node_id, **kwargs):
            self.calls.append(("0x32", node_id, kwargs))
            return SimpleNamespace(
                rpm=0,
                raw_frame=CanFrame(
                    node_id,
                    b"\x32",
                    received_at_monotonic=now + 0.004,
                    request_started_at_monotonic=now + 0.002,
                ),
            )

    bus = TimedBus()
    coordinate, speed, cycle = state_motion_loop.capture_motion_feedback_cycle(
        api.motion_runtime,
        bus,
        1,
        owner_instance_id="owner-unique-id",
        timeout_seconds=0.5,
    )

    assert [item[0] for item in bus.calls] == ["0x31", "0x32"]
    assert coordinate.axis == 321 and speed.rpm == 0
    assert cycle.status.value == "complete"
    assert cycle.read_cycle_id == 1
    assert cycle.owner_instance_id == "owner-unique-id"
    assert cycle.encoder_received_monotonic_ns == round((now + 0.002) * 1e9)
    assert cycle.speed_received_monotonic_ns == round((now + 0.004) * 1e9)


def test_position_feedback_cycle_keeps_partial_encoder_when_speed_fails() -> None:
    api = bare_api()
    api.runtime_identity = {"process_instance_id": "owner-unique-id"}
    now = time.monotonic()

    class SpeedFailureBus:
        def read_encoder(self, node_id, **kwargs):
            return SimpleNamespace(
                axis=987,
                raw_frame=CanFrame(
                    node_id,
                    b"\x31",
                    received_at_monotonic=now + 0.001,
                    request_started_at_monotonic=now,
                ),
            )

        def read_speed(self, node_id, **kwargs):
            raise state_motion_loop.CanTimeout("speed response missing")

    with pytest.raises(state_motion_loop.CanTimeout, match="speed response missing"):
        state_motion_loop.capture_motion_feedback_cycle(
            api.motion_runtime,
            SpeedFailureBus(),
            2,
            owner_instance_id="owner-unique-id",
            timeout_seconds=0.5,
        )

    cycles = api.motion_runtime.feedback_cycle_snapshot(2)["cycles"]
    assert len(cycles) == 1
    assert cycles[0]["status"] == "partial"
    assert cycles[0]["coordinate_counts"] == 987
    assert cycles[0]["speed_rpm"] is None
    assert cycles[0]["is_fresh"] is False


def test_emergency_stop_passes_while_capture_archive_finalization_is_blocked() -> None:
    api = bare_api()
    api._stationary_encoder_capture_reserved = True
    archive_started = threading.Event()
    archive_release = threading.Event()
    calls = []

    class CaptureService:
        def request_cancel_for_control_stop(self):
            calls.append("cancel_requested")
            return SimpleNamespace(state="finalizing")

        def cancel(self):
            archive_started.set()
            wait_until(archive_release.is_set)
            return SimpleNamespace(as_dict=lambda: {
                "state": "cancelled",
                "evidence": {"workers_running": False, "poll_worker_running": False},
                "finalization": {"sealed": True, "complete": False},
            })

        def status(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "finalizing",
                "evidence": {"workers_running": True, "poll_worker_running": True},
            })

    api.stationary_encoder_capture = CaptureService()
    api._invalidate_stationary_capture_for_emergency_stop()
    wait_until(archive_started.is_set)

    status, stopped = api.dispatch_motor_command(
        "/api/motor/stop", 1,
        lambda: calls.append("motor_stop") or {"status": "stopped"},
    )

    assert status == HTTPStatus.OK
    assert stopped["status"] == "stopped"
    assert calls == ["cancel_requested", "cancel_requested", "motor_stop"]
    assert not archive_release.is_set()
    archive_release.set()
    finalizer = api._stationary_capture_finalize_thread
    assert finalizer is not None
    join(finalizer)
    assert not finalizer.is_alive()
    assert api._stationary_encoder_capture_reserved is False


def test_emergency_stop_continues_when_capture_invalidation_raises() -> None:
    api = bare_api()
    api._stationary_encoder_capture_reserved = True
    calls = []

    def fail_invalidation(**kwargs):
        calls.append(("invalidate", kwargs))
        raise OSError("archive queue unavailable")

    class CaptureService:
        def request_cancel_for_control_stop(self):
            return fail_invalidation()

        def cancel(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "cancelled",
                "evidence": {"workers_running": False, "poll_worker_running": False},
                "finalization": {"sealed": True},
            })

        def status(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "finalizing",
                "evidence": {"workers_running": True, "poll_worker_running": True},
            })

    api.stationary_encoder_capture = CaptureService()
    api._record_event = lambda name, **kwargs: calls.append((name, kwargs))

    status, result = api.dispatch_motor_command(
        "/api/motor/stop", 1, lambda: calls.append(("stop", {})) or {"status": "stopped"}
    )

    assert status == HTTPStatus.OK
    assert result == {"status": "stopped"}
    assert calls[0] == ("invalidate", {})
    assert calls[1] == ("stop", {})
    assert api._stationary_capture_finalize_thread is not None
    join(api._stationary_capture_finalize_thread)
    assert calls[2][0] == "stationary_capture_cancel_request_failed"


def test_planned_position_emergency_stop_continues_when_capture_invalidation_raises() -> None:
    api = bare_api()
    api._stationary_encoder_capture_reserved = True
    calls = []
    class CaptureService:
        def request_cancel_for_control_stop(self):
            raise OSError("archive queue unavailable")

        def cancel(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "cancelled",
                "evidence": {"workers_running": False, "poll_worker_running": False},
                "finalization": {"sealed": True},
            })

        def status(self):
            return SimpleNamespace(as_dict=lambda: {
                "state": "finalizing",
                "evidence": {"workers_running": True, "poll_worker_running": True},
            })

    api.stationary_encoder_capture = CaptureService()
    api._record_event = lambda name, **kwargs: calls.append((name, kwargs))

    status, result = api.dispatch_motion_command(
        "/api/motion/position/stop", 1,
        lambda: calls.append(("stop", {})) or {"status": "stopped"},
    )

    assert status == HTTPStatus.OK
    assert result == {"status": "stopped"}
    assert calls[0] == ("stop", {})
    assert api._stationary_capture_finalize_thread is not None
    join(api._stationary_capture_finalize_thread)
    assert calls[1][0] == "stationary_capture_cancel_request_failed"


def test_stationary_capture_reservation_blocks_all_motion_experiment_starts() -> None:
    calls = []

    class Runtime:
        def start(self, *args, **kwargs):
            calls.append((args, kwargs))
            return {"state": "preflight"}

    guard_calls = []
    state = SimpleNamespace(
        _motor_command_gate=threading.RLock(),
        stationary_capture_experiment_conflict=lambda: guard_calls.append(True) or {
            "status": "error",
            "message": "stationary Encoder capture owns CAN polling",
        },
        experiment_runtime=Runtime(),
    )
    server, thread, base_url = _serve_api(state)
    starts = (
        ("/api/experiment/sine-matrix", {"action": "start", "seed": 1}),
    )
    try:
        for path, payload in starts:
            request = Request(
                f"{base_url}{path}",
                data=json.dumps(payload).encode(),
                headers=_mutation_headers(),
                method="POST",
            )
            with pytest.raises(HTTPError) as error:
                urlopen(request, timeout=LONGER_THAN_A_STOP)
            assert error.value.code == HTTPStatus.CONFLICT
            assert json.loads(error.value.read())["message"] == "stationary Encoder capture owns CAN polling"
        assert len(guard_calls) == len(starts)
        assert calls == []
    finally:
        server.shutdown()
        join(thread)
        server.server_close()
