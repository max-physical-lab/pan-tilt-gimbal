from __future__ import annotations

import threading
from http import HTTPStatus
from pathlib import Path
from types import SimpleNamespace

import pytest

from control_runtime.state_constants import (  # noqa: E402
    AUTOMATIC_MOTOR_POWER_CUT,
    AXES,
    MAX_SPEED_RPM,
    MOTOR_POWER_GPIO,
)
from control_runtime.state_helpers import (  # noqa: E402
    _fan_payload,
    _loading_axis,
    _power_off_axis,
    _readiness_payload,
)
from gimbalctl.motion.axis_calibration import (  # noqa: E402
    PAN_GEAR_REDUCTION_RATIO,
    TILT_GEAR_REDUCTION_RATIO,
)

from control.control_safety_support import bare_state  # noqa: E402
from waiting import join, wait_until


def test_web_speed_ceiling_matches_servo42d_command_ceiling() -> None:
    assert MAX_SPEED_RPM == 1500
    assert PAN_GEAR_REDUCTION_RATIO == 6.0


def test_motor_api_does_not_claim_live_fan_state_or_control_ownership() -> None:
    assert MOTOR_POWER_GPIO == 17
    fan = _fan_payload()
    assert fan["enabled"] is None
    assert fan["pin"] == 26
    assert fan["mode"] == "external_controller"
    assert fan["control_owner"] == "pan-tilt-gimbal-fan-api"


def test_legacy_motor_api_fan_command_is_blocked_without_claiming_success() -> None:
    result = bare_state().set_fan(False)

    assert result["status"] == "blocked"
    assert result["enabled"] is None
    assert result["reason"] == "fan_control_is_owned_by_gimbal_fan_api"


def test_pan_experiment_arbitration_is_atomic_and_still_allows_tilt_stop() -> None:
    state = bare_state()
    cancellations: list[bool] = []
    state.experiment_runtime = SimpleNamespace(
        cancel=lambda: cancellations.append(True) or {"state": "stopping"}
    )
    entered = threading.Event()
    release = threading.Event()
    action_result: list[tuple[object, object]] = []

    def manual_pan_command() -> dict[str, str]:
        entered.set()
        wait_until(release.is_set)
        return {"status": "sent"}

    command_thread = threading.Thread(
        target=lambda: action_result.append(
            state.dispatch_motor_command("/api/motor/speed", 1, manual_pan_command, speed_rpm=12)
        )
    )
    command_thread.start()
    wait_until(entered.is_set)

    claim_done = threading.Event()

    def claim_experiment() -> None:
        state._experiment_set_active("session-1")
        claim_done.set()

    claim_thread = threading.Thread(target=claim_experiment)
    claim_thread.start()
    assert not claim_done.wait(0.05)
    release.set()
    join(command_thread)
    join(claim_thread)
    assert not command_thread.is_alive() and not claim_thread.is_alive()
    assert action_result == [(HTTPStatus.OK, {"status": "sent"})]

    calls: list[int] = []
    denied_status, _denied = state.dispatch_motor_command(
        "/api/motor/speed", 1, lambda: calls.append(1) or {"status": "sent"}, speed_rpm=12
    )
    assert denied_status == HTTPStatus.CONFLICT
    assert calls == []

    tilt_stop_status, tilt_stop = state.dispatch_motor_command(
        "/api/motor/stop", 2, lambda: {"status": "tilt_stopped"}
    )
    assert tilt_stop_status == HTTPStatus.OK
    assert tilt_stop == {"status": "tilt_stopped"}
    assert cancellations == []

    tilt_zero_speed_status, tilt_zero_speed = state.dispatch_motor_command(
        "/api/motor/speed", 2, lambda: {"status": "tilt_zero_speed_sent"}, speed_rpm=0
    )
    assert tilt_zero_speed_status == HTTPStatus.OK
    assert tilt_zero_speed == {"status": "tilt_zero_speed_sent"}
    assert cancellations == []

    tilt_motion_calls: list[int] = []
    tilt_motion_status, _tilt_motion = state.dispatch_motor_command(
        "/api/motor/speed", 2, lambda: tilt_motion_calls.append(1) or {"status": "sent"}, speed_rpm=1
    )
    assert tilt_motion_status == HTTPStatus.CONFLICT
    assert tilt_motion_calls == []

    tilt_reverse_motion_status, _tilt_reverse_motion = state.dispatch_motor_command(
        "/api/motor/speed", 2, lambda: tilt_motion_calls.append(-1) or {"status": "sent"}, speed_rpm=-1
    )
    assert tilt_reverse_motion_status == HTTPStatus.CONFLICT
    assert tilt_motion_calls == []

    pan_stop_status, pan_stop = state.dispatch_motor_command(
        "/api/motor/stop", 1, lambda: pytest.fail("Pan stop must cancel the sweep, not race a CAN stop")
    )
    assert pan_stop_status == HTTPStatus.ACCEPTED
    assert pan_stop["status"] == "cancelling_experiment"
    assert cancellations == [True]


def test_gpio_high_without_can_reply_is_not_reported_as_confirmed_supply() -> None:
    readiness = _readiness_payload(
        {"enabled": True, "physical_level": 1},
        [{"node_id": 1, "online": False}, {"node_id": 2, "online": False}],
    )

    assert readiness["state"] == "starting"
    assert readiness["power_evidence"]["state"] == "gpio_high_can_silent"
    assert readiness["power_evidence"]["can_response_seen"] is False


def test_tilt_calibration_metadata_survives_power_off_and_loading_states() -> None:
    power_off = _power_off_axis(2, AXES[2])
    loading = _loading_axis(2, AXES[2])
    for axis in (power_off, loading):
        assert axis["platform_scale_configured"] is True
        assert axis["gear_reduction_ratio_motor_rev_per_platform_rev"] == TILT_GEAR_REDUCTION_RATIO
    assert power_off["platform_angular_velocity_degrees_per_second"] == 0.0
    assert loading["platform_angular_velocity_degrees_per_second"] is None



def test_automatic_power_cut_policy_is_disabled() -> None:
    state = bare_state()

    assert AUTOMATIC_MOTOR_POWER_CUT is False
    safety = state._speed_safety_payload()
    assert safety["physical_power_cut_policy"] == "manual_only"
    assert safety["automatic_motor_power_cut"] is False
    assert safety["manual_power_cut_confirmation_required"] is True


def test_automatic_recovery_source_has_no_physical_power_cut_path() -> None:
    source = Path(__file__).parents[2].joinpath("tools", "gimbal_control_api.py").read_text()

    assert "def _best_effort_motor_cut" not in source
    assert "self._best_effort_motor_cut" not in source
    assert "self.motor_power.set(False)" not in source
