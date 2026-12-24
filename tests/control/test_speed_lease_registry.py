from __future__ import annotations

import pytest

from tools.control_runtime.speed_lease_registry import SpeedLeaseRegistry


def make_registry() -> SpeedLeaseRegistry:
    return SpeedLeaseRegistry((1, 2), lease_seconds=1.5)


def test_generation_increments_and_zero_target_clears_expiry() -> None:
    registry = make_registry()
    generation = registry.claim(1)
    registry.set_command(1, 24, now=10.0, angular_velocity_rad_s=0.4)

    assert registry.snapshot(1).expires_at == 11.5
    assert registry.claim(1) == generation + 1
    registry.set_command(1, 0, now=12.0, angular_velocity_rad_s=0.0)
    state = registry.snapshot(1)
    assert state.generation == generation + 1
    assert state.speed_rpm == 0
    assert state.expires_at == 0.0
    assert state.last_command_at == 12.0


def test_expiry_and_heartbeat_require_live_matching_generation_and_target() -> None:
    registry = make_registry()
    generation = registry.claim(2)
    registry.set_command(2, -18, now=20.0, angular_velocity_rad_s=-0.75)

    assert registry.renew(2, -0.75, -18, generation + 1, now=20.2)[0] == "stale_generation"
    assert registry.renew(2, -0.75, 18, generation, now=20.2)[0] == "stale_target"
    assert registry.renew(2, -0.751, -18, generation, now=20.2)[0] == "stale_target"
    assert registry.renew(2, -0.75, -18, generation, now=20.2) == ("renewed", 1.5)
    renewed = registry.snapshot(2)
    assert renewed.angular_velocity_rad_s == -0.75
    assert renewed.speed_rpm == -18
    assert renewed.expires_at == 21.7
    assert renewed.heartbeat_at == 20.2
    assert renewed.last_command_at == 20.0
    assert registry.renew(2, -0.75, -18, generation, now=22.0)[0] == "expired"


def test_expired_axes_and_safety_payload_use_one_snapshot_time() -> None:
    registry = make_registry()
    registry.claim(1)
    registry.set_command(1, 5, now=30.0, angular_velocity_rad_s=0.1)

    assert registry.active_axes(now=30.5) == [1]
    assert registry.expired_axes(now=31.5) == [1]
    assert registry.safety_payload(now=30.5) == {
        "1": {
            "active": True,
            "remaining_seconds": 1.0,
            "last_command_age_seconds": 0.5,
            "operator_claim": None,
        },
        "2": {
            "active": False,
            "remaining_seconds": 0.0,
            "last_command_age_seconds": None,
            "operator_claim": None,
        },
    }


def test_compare_and_clear_is_atomic_and_does_not_clear_a_newer_command() -> None:
    registry = make_registry()
    registry.claim(1)
    registry.set_command(1, 5, now=40.0, angular_velocity_rad_s=0.1)
    first = registry.snapshot(1)
    registry.set_command(1, 7, now=40.1, angular_velocity_rad_s=0.2)
    second = registry.snapshot(1)

    assert not registry.clear_many_if_unchanged({1: first, 2: registry.snapshot(2)})
    assert registry.snapshot(1) == second
    assert registry.clear_many_if_unchanged({1: second, 2: registry.snapshot(2)})
    assert registry.snapshot(1).speed_rpm == 0
    assert registry.snapshot(1).generation == second.generation


def test_registry_rejects_unknown_axes_and_invalid_configuration() -> None:
    with pytest.raises(ValueError, match="positive"):
        SpeedLeaseRegistry((1,), lease_seconds=0)
    with pytest.raises(ValueError, match="unique"):
        SpeedLeaseRegistry((1, 1), lease_seconds=1.0)
    with pytest.raises(ValueError, match="unknown"):
        make_registry().snapshot(3)
