from __future__ import annotations

import sys
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from gimbal_control_api import ApiState  # noqa: E402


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
    state.motion_runtime = SimpleNamespace(deactivate_all=lambda: None)
    state._assert_experiment_owner = lambda _session_id: None
    speed_readbacks = {1: 0, 2: tilt_readback_rpm}
    state.set_speed = lambda node_id, speed_rpm: {
        "status": "ok",
        "requested_speed_rpm": speed_rpm,
        # This means that CAN returned a parseable readback. It does not prove
        # the motor reached the requested speed.
        "verification": "verified",
        "speed_readback_rpm": speed_readbacks[node_id],
    }

    result = state._motion_speed_ladder_emergency_stop("session-1")

    assert result["all_axes_stopped"] is expected_stopped
    assert result["axes"]["2"]["speed_readback_rpm"] == tilt_readback_rpm
