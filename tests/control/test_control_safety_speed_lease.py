"""Speed lease registry lifecycle and heartbeat renewal tests."""

from __future__ import annotations

import time
from types import SimpleNamespace

from control.control_safety_support import bare_state
from control_runtime import state_constants
from control_runtime.state_constants import (
    SPEED_LEASE_SECONDS,
    SPEED_VERIFY_FAILURE_LIMIT,
    SPEED_VERIFY_STALE_SECONDS,
    STATUS_FAILSAFE_STREAK,
)
from gimbalctl.motion.speed_units import motor_rpm_to_platform_rad_s

RATE = motor_rpm_to_platform_rad_s(1, 12)


def test_speed_lease_expires_without_heartbeat() -> None:
    state = bare_state()
    state._set_speed_lease(1, 12)

    assert state._active_speed_nodes()
    assert state._speed_safety_payload()["axes"]["1"]["active"] is True

    state.speed_lease_registry.set_command(
        1,
        12,
        now=time.monotonic() - state_constants.SPEED_LEASE_SECONDS - 0.001,
        angular_velocity_rad_s=RATE,
    )
    assert state._active_speed_nodes() == []
    assert state._speed_safety_payload()["axes"]["1"]["remaining_seconds"] == 0.0
    assert SPEED_LEASE_SECONDS == 1.5


def test_live_speed_heartbeat_renews_lease_without_a_new_can_command() -> None:
    state = bare_state()
    generation = state._claim_speed(1)
    state._set_speed_lease(1, 12)
    previous_deadline = time.monotonic() + 0.05
    state.speed_lease_registry.set_command(
        1,
        12,
        now=previous_deadline - state_constants.SPEED_LEASE_SECONDS,
        angular_velocity_rad_s=RATE,
    )
    last_command_at = state.speed_lease_registry.snapshot(1).last_command_at

    result = state.renew_platform_speed_lease_rad_s(1, RATE, generation)

    assert result["status"] == "renewed"
    assert result["can_command_sent"] is False
    assert result["lease_generation"] == generation
    renewed = state.speed_lease_registry.snapshot(1)
    assert renewed.generation == generation
    assert renewed.expires_at > previous_deadline
    assert renewed.last_command_at == last_command_at


def test_speed_heartbeat_cannot_revive_expired_lease() -> None:
    state = bare_state()
    generation = state._claim_speed(1)
    state._set_speed_lease(1, 12)
    state.speed_lease_registry.set_command(
        1,
        12,
        now=time.monotonic() - state_constants.SPEED_LEASE_SECONDS - 0.001,
        angular_velocity_rad_s=RATE,
    )

    result = state.renew_platform_speed_lease_rad_s(1, RATE, generation)

    assert result["status"] == "expired"
    assert state.speed_lease_registry.snapshot(1).expires_at < time.monotonic()


def test_speed_heartbeat_rejects_stale_generation_and_wrong_target() -> None:
    state = bare_state()
    generation = state._claim_speed(1)
    state._set_speed_lease(1, 12)
    state._claim_speed(1)

    stale = state.renew_platform_speed_lease_rad_s(1, RATE, generation)
    wrong_target = state.renew_platform_speed_lease_rad_s(
        1, motor_rpm_to_platform_rad_s(1, 13), state.speed_lease_registry.snapshot(1).generation
    )

    assert stale["status"] == "stale"
    assert stale["reason"] == "a_newer_speed_command_exists"
    assert wrong_target["status"] == "stale"
    assert wrong_target["reason"] == "speed_target_changed"


def test_speed_heartbeat_is_blocked_when_motor_power_is_off() -> None:
    state = bare_state()
    generation = state._claim_speed(1)
    state._set_speed_lease(1, 12)
    state.motor_power = SimpleNamespace(
        read=lambda: SimpleNamespace(logical_on=False)
    )

    result = state.renew_platform_speed_lease_rad_s(1, RATE, generation)

    assert result["status"] == "blocked"
    assert result["reason"] == "motor_power_gpio17_is_off"
    assert state.speed_lease_registry.snapshot(1).expires_at == 0.0


def test_status_loss_during_leased_motion_attempts_can_stop_without_physical_cut() -> None:
    state = bare_state()
    state._set_speed_lease(1, 12)
    state._motion_health[1].verification_failure_streak = SPEED_VERIFY_FAILURE_LIMIT
    state._motion_health[1].last_verified_at = time.monotonic() - SPEED_VERIFY_STALE_SECONDS - 1
    stops: list[tuple[tuple[object, ...], dict[str, object]]] = []
    state._stop_and_hold_power = lambda *args, **kwargs: stops.append((args, kwargs)) or (False, {})

    payload = {
        "motor_power": {"enabled": True},
        "axes": [{"node_id": 1, "online": False}, {"node_id": 2, "online": True}],
    }
    for _ in range(STATUS_FAILSAFE_STREAK):
        state._observe_status_health(payload)

    assert len(stops) == 1
    assert stops[0][1]["reason"] == "status_watchdog_all_axes_offline_and_motion_stale"
    assert state._status_failure_streak == 0
