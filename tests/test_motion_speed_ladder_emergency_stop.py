from __future__ import annotations

import sys
import threading
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from gimbal_control_api import ApiState  # noqa: E402


def test_set_speed_forwards_emergency_acceleration_to_core() -> None:
    state = object.__new__(ApiState)
    forwarded: list[tuple[int, int, int]] = []

    def set_speed_core(
        node_id: int,
        speed_rpm: int,
        *,
        requested_angular_velocity_rad_s: float,
        request_id: str | None = None,
        client: str | None = None,
        acceleration: int,
    ) -> dict[str, object]:
        forwarded.append((node_id, speed_rpm, acceleration))
        return {"status": "ok"}

    state._control_command = nullcontext
    state._set_speed = set_speed_core
    state._record_speed_command_trace = lambda *_args, **_kwargs: None

    result = state.set_speed(2, 0, acceleration=0)

    assert result["status"] == "ok"
    assert result["requested_angular_velocity_rad_s"] == 0.0
    assert result["f6_speed_field_rpm"] == 0
    assert forwarded == [(2, 0, 0)]


@pytest.mark.parametrize(
    ("tilt_readback_rpm", "expected_stopped"),
    [(0, True), (30, False), (None, False), (False, False)],
)
def test_speed_ladder_emergency_stop_requires_zero_speed_readback(
    tilt_readback_rpm: int | None | bool,
    expected_stopped: bool,
) -> None:
    state = object.__new__(ApiState)
    state._motor_command_gate = threading.RLock()
    state._position_setpoint_gate = threading.RLock()
    state.motion_runtime = SimpleNamespace(deactivate_all=lambda: None)
    state._assert_experiment_owner = lambda _session_id: None
    speed_readbacks = {1: 0, 2: tilt_readback_rpm}
    stop_requests: list[tuple[int, int, int]] = []

    def set_speed(node_id: int, speed_rpm: int, *, acceleration: int) -> dict[str, object]:
        stop_requests.append((node_id, speed_rpm, acceleration))
        return {
            "status": "ok",
            "requested_speed_rpm": speed_rpm,
            # This means that CAN returned a parseable readback. It does not
            # prove the motor reached the requested speed.
            "verification": "verified",
            "speed_readback_rpm": speed_readbacks[node_id],
        }

    state.set_speed = set_speed

    result = state._motion_speed_ladder_emergency_stop("session-1")

    assert result["all_axes_stopped"] is expected_stopped
    assert result["axes"]["2"]["speed_readback_rpm"] == tilt_readback_rpm
    assert stop_requests == [(1, 0, 0), (2, 0, 0)]
