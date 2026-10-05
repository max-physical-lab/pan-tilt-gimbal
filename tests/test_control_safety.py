from __future__ import annotations

import threading
import time
from http import HTTPStatus
from collections import deque
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest
import gimbal_control_api as control_api_module

from gimbal_control_api import (  # noqa: E402
    AXES,
    AUTOMATIC_MOTOR_POWER_CUT,
    MAX_SPEED_RPM,
    MOTOR_POWER_GPIO,
    MOTION_TRACE_MAX_SAMPLES,
    MOTION_TRACE_READ_ERROR_BACKOFF_SECONDS,
    OFFLINE_AXIS_PROBE_TIMEOUT,
    OFFLINE_AXIS_RETRY_INTERVAL,
    STATUS_FAILSAFE_STREAK,
    SPEED_VERIFY_FAILURE_LIMIT,
    SPEED_VERIFY_ATTEMPTS,
    SPEED_VERIFY_STALE_SECONDS,
    SPEED_LEASE_SECONDS,
    ApiState,
    EncoderVelocityEstimator,
    StatusBusy,
    _fan_payload,
    _loading_axis,
    _power_off_axis,
    _readiness_payload,
)
from control_event_journal import ControlEventJournal  # noqa: E402
from gimbalctl.axis_calibration import (  # noqa: E402
    PAN_GEAR_REDUCTION_RATIO,
    TILT_GEAR_REDUCTION_RATIO,
)
from gimbalctl.motion_runtime import PlannedMotionRuntime  # noqa: E402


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
        assert release.wait(1.0)
        return {"status": "sent"}

    command_thread = threading.Thread(
        target=lambda: action_result.append(
            state.dispatch_motor_command("/api/motor/speed", 1, manual_pan_command, speed_rpm=12)
        )
    )
    command_thread.start()
    assert entered.wait(1.0)

    claim_done = threading.Event()

    def claim_experiment() -> None:
        state._experiment_set_active("session-1")
        claim_done.set()

    claim_thread = threading.Thread(target=claim_experiment)
    claim_thread.start()
    assert not claim_done.wait(0.05)
    release.set()
    command_thread.join(timeout=1.0)
    claim_thread.join(timeout=1.0)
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


def bare_state() -> ApiState:
    state = object.__new__(ApiState)
    # Match the owner lookup contract without duplicating session state.
    state._can_session = SimpleNamespace(
        current_owner=lambda: None,
        current_bus=lambda: None,
    )
    state.motion_runtime = PlannedMotionRuntime()
    state.io_lock = threading.Lock()
    state.speed_lease_registry = control_api_module.SpeedLeaseRegistry(
        AXES,
        lease_seconds=control_api_module.SPEED_LEASE_SECONDS,
    )
    state._motion_sample_until = {node_id: 0.0 for node_id in AXES}
    state._motion_sample_lock = threading.Lock()
    state._can_enabled_cache = {node_id: None for node_id in AXES}
    state._can_enabled_lock = threading.Lock()
    state.motor_power = SimpleNamespace(
        read=lambda: SimpleNamespace(
            pin=MOTOR_POWER_GPIO,
            physical_level=1,
            logical_on=True,
            raw="17: op -- pd | hi",
        )
    )
    state._control_priority = threading.Event()
    state.motion_runtime = PlannedMotionRuntime()
    state._motor_command_gate = threading.RLock()
    state._position_setpoint_gate = threading.RLock()
    state._experiment_lock = threading.RLock()
    state._experiment_session_id = None
    state._experiment_motion_mode = None
    idle_capture = SimpleNamespace(
        status=lambda: SimpleNamespace(as_dict=lambda: {
            "state": "idle", "evidence": None, "finalization": None,
            "disable_acknowledged": {},
        })
    )
    state.stationary_encoder_capture = idle_capture
    state.auto_return_encoder_capture = idle_capture
    state.encoder_capture_coordinator = control_api_module.EncoderCaptureCoordinator(
        control_api_module.EncoderCaptureCoordinatorPorts(
            motor_command_gate=state._motor_command_gate,
            polling_capture=lambda: state.stationary_encoder_capture,
            auto_return_capture=lambda: state.auto_return_encoder_capture,
            record_event=lambda *args, **kwargs: None,
        )
    )
    state._axis_status_lock = threading.Lock()
    state._axis_status_cache = {}
    state._axis_retry_after = {node_id: 0.0 for node_id in AXES}
    state._encoder_velocity_estimators = {
        node_id: EncoderVelocityEstimator() for node_id in AXES
    }
    state._motion_health_lock = threading.Lock()
    from gimbal_control_api import MotionHealth

    state._motion_health = {node_id: MotionHealth() for node_id in AXES}
    state._motion_trace_lock = threading.Lock()
    state._motion_trace_wakeup = threading.Event()
    state._motion_trace = deque(maxlen=MOTION_TRACE_MAX_SAMPLES)
    state._motion_trace_dropped = 0
    state._motion_trace_previous = {}
    state._motion_trace_retry_after = {node_id: 0.0 for node_id in AXES}
    state._motion_trace_session_id = "test-session"
    state._motion_trace_started_at = time.monotonic()
    state._motion_trace_sequence = 0
    state._motion_trace_metrics = {"encoder_samples": 0, "busy_skips": 0, "read_errors": 0}
    state._transport_lock = threading.Lock()
    state._can_transport_state = "not_required"
    state._can_last_success_at = 0.0
    state._can_last_error = None
    state._can_failure_streak = 0
    state._can_reopen_count = 0
    state._status_failure_streak = 0
    state._event_lock = threading.Lock()
    state._event_journal = ControlEventJournal(None, history_limit=256, max_bytes=4 * 1024 * 1024)
    state._last_power_transition = None
    state.position_control_service = state._build_position_control_service()
    return state


def test_position_reference_capture_reads_encoder_without_zero_or_motion_command() -> None:
    class ReferenceBus:
        calls: list[str]

        def __init__(self) -> None:
            self.calls = []

        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            self.calls.append("read_enable")
            return True

        def read_encoder(self, node_id: int, *, timeout: float) -> object:
            self.calls.append("read_encoder")
            return SimpleNamespace(axis=150_000)

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            self.calls.append("read_speed")
            return SimpleNamespace(rpm=0)

        def read_subdivision(self, node_id: int, *, timeout: float) -> int:
            self.calls.append("read_subdivision")
            return 16

        def set_current_position_zero(self, node_id: int) -> None:
            raise AssertionError("position reference must not send 0x92")

        def send_absolute_position(self, node_id: int, **kwargs: object) -> None:
            raise AssertionError("capturing a reference must not move the motor")

    state = bare_state()
    bus = ReferenceBus()
    state._can_enabled_cache[2] = True

    @contextmanager
    def fake_session():
        yield bus

    state.bus_session = fake_session
    result = state.capture_position_reference(
        2,
        minimum_angle_deg=-180,
        maximum_angle_deg=180,
    )

    assert result["status"] == "ok"
    assert result["motion"]["reference_coordinate_counts"] == 150_000
    assert bus.calls == ["read_enable", "read_encoder", "read_speed", "read_subdivision"]
    assert state.speed_lease_registry.snapshot(2).expires_at == 0.0


def test_speed_zero_is_arbitrated_to_planned_stop_and_nonzero_speed_is_blocked() -> None:
    state = bare_state()
    state.motion_runtime.capture_reference(
        1,
        coordinate_counts=0,
        speed_rpm=0,
        minimum_angle_deg=-30,
        maximum_angle_deg=30,
        now=1.0,
    )
    state.motion_runtime.set_target(1, 10, now=1.0)
    sent: list[bool] = []

    stop_status, stop = state.dispatch_motor_command(
        "/api/motor/speed",
        1,
        lambda: sent.append(True) or {"status": "sent"},
        speed_rpm=0,
    )
    speed_status, blocked = state.dispatch_motor_command(
        "/api/motor/speed",
        1,
        lambda: sent.append(True) or {"status": "sent"},
        speed_rpm=12,
    )

    assert stop_status == HTTPStatus.ACCEPTED
    assert stop["status"] == "stopping"
    assert speed_status == HTTPStatus.CONFLICT
    assert "planned-position mode" in blocked["message"]
    assert sent == []


def test_experiment_zero_rpm_clears_motion_lease() -> None:
    state = bare_state()
    state._experiment_session_id = "session-1"

    state._experiment_renew_lease("session-1", 5)
    assert state.speed_lease_registry.snapshot(1).expires_at > time.monotonic()

    state._experiment_renew_lease("session-1", 0)
    assert state.speed_lease_registry.snapshot(1).speed_rpm == 0
    assert state.speed_lease_registry.snapshot(1).expires_at == 0.0

    state._experiment_renew_lease("session-1", None)
    assert state.speed_lease_registry.snapshot(1).expires_at == 0.0


def test_encoder_velocity_estimator_resolves_sub_integer_rpm_motion() -> None:
    estimator = EncoderVelocityEstimator()

    first = estimator.update(10.0, 0)
    estimate = estimator.update(10.8, 16)

    assert first["state"] == "warming"
    assert estimate["state"] == "valid"
    assert estimate["rpm"] == pytest.approx(0.07324, abs=0.00001)
    assert estimate["degrees_per_second"] == pytest.approx(0.4395, abs=0.0001)
    assert estimate["delta_counts"] == 16


def test_encoder_velocity_estimator_uses_actual_sample_times() -> None:
    estimator = EncoderVelocityEstimator()
    samples = [(1.0, 100), (1.5, 16484), (2.0, 32868)]
    result = None
    for observed_at, counts in samples:
        result = estimator.update(observed_at, counts)

    assert result is not None
    assert result["state"] == "valid"
    assert result["rpm"] == pytest.approx(120.0, abs=0.001)
    assert result["degrees_per_second"] == pytest.approx(720.0, abs=0.01)


def test_encoder_velocity_estimator_restarts_after_stale_or_reversed_time() -> None:
    estimator = EncoderVelocityEstimator(max_gap_seconds=1.0)
    estimator.update(2.0, 100)
    valid = estimator.update(2.5, 110)
    assert valid["state"] == "valid"

    after_gap = estimator.update(4.0, 120)
    assert after_gap["state"] == "warming"
    assert after_gap["sample_count"] == 1

    after_clock_reversal = estimator.update(3.9, 130)
    assert after_clock_reversal["state"] == "warming"
    assert after_clock_reversal["sample_count"] == 1


def test_motor_status_exposes_encoder_velocity_separately_from_drive_speed() -> None:
    class StatusBus:
        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            return False

        def read_multi_turn_encoder(self, node_id: int, *, timeout: float) -> object:
            degrees = 0.0 if node_id == 1 else 360.0
            return SimpleNamespace(
                value=0,
                carry=0,
                cumulative_counts=0,
                cumulative_degrees=degrees,
            )

        def read_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(
                axis=0 if node_id == 1 else 16384,
                motor_degrees=0.0 if node_id == 1 else 360.0,
            )

        def read_raw_encoder(self, node_id: int, *, timeout: float) -> object:
            counts = 16 if node_id == 1 else 32
            return SimpleNamespace(
                axis=counts,
                motor_degrees=counts * 360.0 / 16384,
            )

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(rpm=0 if node_id == 1 else 5)

        def read_angle_error(self, node_id: int, *, timeout: float) -> float:
            return 0.0

    state = bare_state()
    state.channel = "fake"
    state._can_enabled_cache = {node_id: None for node_id in AXES}
    baseline_at = time.monotonic() - 0.8
    state._encoder_velocity_estimators[1].update(baseline_at, 0)
    state._encoder_velocity_estimators[2].update(baseline_at, 0)

    @contextmanager
    def fake_session():
        yield StatusBus()

    state.bus_session = fake_session
    status = state.motor_status()
    pan = status["axes"][0]
    tilt = status["axes"][1]

    assert pan["speed_rpm"] == 0
    assert pan["platform_scale_configured"] is True
    assert pan["gear_reduction_ratio_motor_rev_per_platform_rev"] == 6.0
    assert pan["encoder_velocity_state"] == "valid"
    assert pan["encoder_velocity_delta_counts"] == 16
    assert pan["encoder_velocity_rpm"] == pytest.approx(0.07324, abs=0.0001)
    assert pan["encoder_angular_velocity_degrees_per_second"] == pytest.approx(
        0.4395, abs=0.001
    )
    assert pan["encoder_platform_angular_velocity_degrees_per_second"] == pytest.approx(
        0.07325, abs=0.001
    )
    assert pan["platform_angular_velocity_degrees_per_second"] == 0.0
    assert pan["platform_angle_degrees"] == 0.0

    assert tilt["speed_rpm"] == 5
    assert tilt["angular_velocity_degrees_per_second"] == 30.0
    assert tilt["encoder_cumulative_degrees"] == 360.0
    assert tilt["raw_encoder_counts"] == 32
    assert tilt["platform_scale_configured"] is True
    assert tilt["gear_reduction_ratio_motor_rev_per_platform_rev"] == TILT_GEAR_REDUCTION_RATIO
    assert tilt["platform_angular_velocity_degrees_per_second"] == pytest.approx(7.5)
    assert tilt["platform_angle_degrees"] == pytest.approx(90.0)
    assert tilt["encoder_platform_angular_velocity_degrees_per_second"] == pytest.approx(0.2197, abs=0.001)
    assert tilt["platform_zero_relative_degrees"] == pytest.approx(90.0)


def test_tilt_calibration_metadata_survives_power_off_and_loading_states() -> None:
    power_off = _power_off_axis(2, AXES[2])
    loading = _loading_axis(2, AXES[2])
    for axis in (power_off, loading):
        assert axis["platform_scale_configured"] is True
        assert axis["gear_reduction_ratio_motor_rev_per_platform_rev"] == TILT_GEAR_REDUCTION_RATIO
    assert power_off["platform_angular_velocity_degrees_per_second"] == 0.0
    assert loading["platform_angular_velocity_degrees_per_second"] is None


def test_speed_lease_expires_without_heartbeat() -> None:
    state = bare_state()
    state._set_speed_lease(1, 12)

    assert state._active_speed_nodes()
    assert state._speed_safety_payload()["axes"]["1"]["active"] is True

    state.speed_lease_registry.set_command(
        1,
        12,
        now=time.monotonic() - control_api_module.SPEED_LEASE_SECONDS - 0.001,
        angular_velocity_rad_s=control_api_module.motor_rpm_to_platform_rad_s(1, 12),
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
        now=previous_deadline - control_api_module.SPEED_LEASE_SECONDS,
        angular_velocity_rad_s=control_api_module.motor_rpm_to_platform_rad_s(1, 12),
    )
    last_command_at = state.speed_lease_registry.snapshot(1).last_command_at

    result = state.renew_speed_lease(1, 12, generation)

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
        now=time.monotonic() - control_api_module.SPEED_LEASE_SECONDS - 0.001,
        angular_velocity_rad_s=control_api_module.motor_rpm_to_platform_rad_s(1, 12),
    )

    result = state.renew_speed_lease(1, 12, generation)

    assert result["status"] == "expired"
    assert state.speed_lease_registry.snapshot(1).expires_at < time.monotonic()


def test_speed_heartbeat_rejects_stale_generation_and_wrong_target() -> None:
    state = bare_state()
    generation = state._claim_speed(1)
    state._set_speed_lease(1, 12)
    state._claim_speed(1)

    stale = state.renew_speed_lease(1, 12, generation)
    wrong_target = state.renew_speed_lease(
        1, 13, state.speed_lease_registry.snapshot(1).generation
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

    result = state.renew_speed_lease(1, 12, generation)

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


def speed_state_with_fake_bus(bus: object) -> ApiState:
    state = bare_state()
    state.io_lock = threading.Lock()
    state._can_enabled_cache = {node_id: True for node_id in AXES}
    state.motor_power = type(
        "FakePower",
        (),
        {
            "read": lambda self: SimpleNamespace(
                pin=17,
                physical_level=1,
                logical_on=True,
                raw="17: op -- pd | hi",
            )
        },
    )()

    @contextmanager
    def fake_session():
        yield bus

    state.bus_session = fake_session
    state._motor_power_service = state._build_motor_power_service()
    return state


def test_experiment_position_writer_uses_f5_and_bounds_coordinates() -> None:
    class PositionBus:
        def __init__(self) -> None:
            self.sent: list[tuple[int, dict[str, object]]] = []

        def send_absolute_position(self, node_id: int, **kwargs: object) -> None:
            self.sent.append((node_id, kwargs))

    bus = PositionBus()
    state = speed_state_with_fake_bus(bus)
    state._experiment_session_id = "session-position"
    state._experiment_motion_mode = None
    state._mark_can_success = lambda: None

    result = state._experiment_send_position(
        "session-position", coordinate_counts=-4000, speed_rpm=120, acceleration=255
    )

    assert result["write_duration_ms"] >= 0
    assert state._experiment_motion_mode == "position"
    assert bus.sent == [
        (
            1,
            {
                "speed_rpm": 120,
                "acceleration": 255,
                "counts": -4000,
                "write_timeout": 0.020,
            },
        )
    ]
    with pytest.raises(ValueError, match="24-bit"):
        state._experiment_send_position(
            "session-position", coordinate_counts=1 << 23, speed_rpm=120, acceleration=255
        )
    assert len(bus.sent) == 1


def test_can_relax_is_blocked_until_speed_readback_is_near_zero() -> None:
    class MovingBus:
        def __init__(self) -> None:
            self.disable_calls: list[int] = []

        def send_speed(self, _node_id: int, **_kwargs: object) -> None:
            return None

        def read_speed(self, _node_id: int, *, timeout: float) -> object:
            assert timeout > 0
            return SimpleNamespace(rpm=3)

        def enable(self, node_id: int, *, enabled: bool, timeout: float) -> list[bool]:
            if not enabled:
                self.disable_calls.append(node_id)
            return [True]

    bus = MovingBus()
    state = speed_state_with_fake_bus(bus)
    state._record_event = lambda *_args, **_kwargs: None
    state._mark_can_failure = lambda _message: None

    result = state.set_can_enable(1, False)

    assert result["status"] == "blocked"
    assert result["reason"] == "motor_is_still_moving"
    assert result["stop_readback_rpm"] == 3
    assert bus.disable_calls == []
    assert state.motor_power.read().logical_on is True


def test_experiment_terminal_relaxation_disables_can_but_never_gpio17() -> None:
    class FakePower:
        def __init__(self) -> None:
            self.enabled = True
            self.set_calls: list[bool] = []

        def read(self) -> SimpleNamespace:
            return SimpleNamespace(
                pin=17,
                physical_level=int(self.enabled),
                logical_on=self.enabled,
                raw=f"17: op -- pd | {'hi' if self.enabled else 'lo'}",
            )

        def set(self, enabled: bool) -> SimpleNamespace:
            self.set_calls.append(enabled)
            self.enabled = enabled
            return self.read()

    state = speed_state_with_fake_bus(object())
    power = FakePower()
    state.motor_power = power
    state._experiment_session_id = "session-relax"
    events: list[tuple[str, dict[str, object]]] = []
    state._record_event = lambda event, **kwargs: events.append((event, kwargs))
    calls: list[tuple[int, bool]] = []
    state.set_can_enable = lambda node_id, enabled: calls.append((node_id, enabled)) or {
        "status": "ok",
        "node_id": node_id,
        "enabled": False,
        "stop_readback_rpm": 0,
    }

    result = state._experiment_relax_after_use(
        "session-relax",
        {"confirmed": True, "speed_readback_rpm": 0, "stable_delta_counts": 0},
    )

    assert result["state"] == "relaxed"
    assert result["can_enabled"] is False
    assert result["gpio17_enabled"] is True
    assert result["gpio17_changed"] is False
    assert result["physical_power_cut"] is False
    assert calls == [(1, False)]
    assert power.set_calls == []
    assert power.enabled is True
    assert events[-1][0] == "pan_relaxed_after_experiment"


def test_experiment_watchdog_stops_position_mode_with_f5_without_cutting_gpio() -> None:
    class PositionStopBus:
        def __init__(self) -> None:
            self.position_stops: list[tuple[int, dict[str, object]]] = []
            self.speed_stops: list[int] = []

        def send_absolute_position(self, node_id: int, **kwargs: object) -> None:
            self.position_stops.append((node_id, kwargs))

        def send_speed(self, node_id: int, **_kwargs: object) -> None:
            self.speed_stops.append(node_id)

        def read_speed(self, _node_id: int, *, timeout: float) -> object:
            assert timeout > 0
            return SimpleNamespace(rpm=0)

    bus = PositionStopBus()
    state = speed_state_with_fake_bus(bus)
    state._experiment_session_id = "session-position"
    state._experiment_motion_mode = "position"
    state._mark_can_success = lambda: None

    stopped, details = state._stop_nodes_and_verify([1])

    assert stopped is True
    assert details["readbacks_rpm"] == {"1": 0}
    assert bus.position_stops == [
        (
            1,
            {
                "speed_rpm": 0,
                "acceleration": 255,
                "counts": 0,
                "write_timeout": 0.020,
            },
        )
    ]
    assert bus.speed_stops == []
    assert state.motor_power.read().logical_on is True


def test_one_lost_speed_readback_does_not_cut_motor_power() -> None:
    class ReadbackFailsOnce:
        def __init__(self) -> None:
            self.sent: list[int] = []
            self.reads = 0

        def send_speed(self, node_id: int, **kwargs: object) -> None:
            self.sent.append(node_id)

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            self.reads += 1
            if self.reads <= SPEED_VERIFY_ATTEMPTS:
                from gimbalctl.gimbal_can import CanTimeout

                raise CanTimeout("injected one-shot readback loss")
            return SimpleNamespace(rpm=120)

    bus = ReadbackFailsOnce()
    state = speed_state_with_fake_bus(bus)
    result = state._set_speed(1, 120)

    assert result["status"] == "degraded"
    assert result["verification"] == "unverified"
    assert state._motion_health[1].verification_failure_streak == 1
    assert state._active_speed_nodes()
    recovered = state._set_speed(1, 120)
    assert recovered["status"] == "ok"
    assert state._motion_health[1].verification_failure_streak == 0


def test_speed_command_reports_web_to_pi_can_path_timings() -> None:
    class TimingBus:
        def send_speed(self, node_id: int, **kwargs: object) -> None:
            time.sleep(0.002)

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            time.sleep(0.002)
            return SimpleNamespace(rpm=120)

    state = speed_state_with_fake_bus(TimingBus())
    result = state._set_speed(1, 120)
    timing = result["command_timing"]
    health = state._motion_health_payload()["1"]["command_timing"]

    assert result["status"] == "ok"
    assert timing["verified"] is True
    assert timing["bus_lock_wait_ms"] is not None
    assert timing["can_write_ms"] >= 1.0
    assert timing["speed_readback_ms"] >= 1.0
    assert health["recent_sample_count"] == 1
    assert health["recent_max_total_ms"] >= timing["can_write_ms"]


def test_speed_command_trace_correlates_requested_and_driver_speed() -> None:
    class TraceBus:
        def send_speed(self, node_id: int, **kwargs: object) -> None:
            return None

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(rpm=42)

    state = speed_state_with_fake_bus(TraceBus())
    result = state.set_speed(1, 40, request_id="req-test-motion", client="127.0.0.1")
    trace = state.motion_trace_snapshot(node_id=1)
    command = trace["samples"][-1]

    assert result["status"] == "ok"
    assert command["kind"] == "command"
    assert command["target_rpm"] == 40
    assert command["driver_rpm"] == 42
    assert command["request_id"] == "req-test-motion"
    assert command["client"] == "127.0.0.1"
    assert command["command_timing"]["can_write_ms"] is not None
    assert trace["storage"].startswith("RAM only")
    assert command["target_platform_degrees_per_second"] == 40
    assert command["driver_platform_degrees_per_second"] == 42
    assert command["command_transmitted"] is True
    assert command["command_sent_monotonic"] == result["command_sent_monotonic"]
    assert command["request_monotonic"] <= command["command_sent_monotonic"]
    assert command["command_sent_monotonic"] <= command["response_monotonic"]
    assert command["session_id"] == trace["session_id"] == "test-session"
    assert command["trace_sequence"] == trace["latest_sequence"] == 1


def test_tilt_speed_command_reports_platform_conversion() -> None:
    class TraceBus:
        def send_speed(self, node_id: int, **kwargs: object) -> None:
            return None

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(rpm=42)

    state = speed_state_with_fake_bus(TraceBus())
    result = state.set_speed(2, 40, request_id="req-tilt", client="127.0.0.1")
    trace = state.motion_trace_snapshot(node_id=2)
    command = trace["samples"][-1]

    assert result["status"] == "ok"
    assert result["requested_speed_rpm"] == 40
    assert result["requested_angular_velocity_degrees_per_second"] == 240.0
    assert result["requested_platform_angular_velocity_degrees_per_second"] == pytest.approx(60.0)
    assert trace["platform_scale_configured"] is True
    assert trace["gear_reduction_ratio_motor_rev_per_platform_rev"] == TILT_GEAR_REDUCTION_RATIO
    assert command["target_rpm"] == 40
    assert command["driver_rpm"] == 42
    assert command["target_platform_degrees_per_second"] == pytest.approx(60.0)
    assert command["driver_platform_degrees_per_second"] == pytest.approx(63.0)


def test_motion_trace_encoder_speed_uses_real_sample_interval() -> None:
    class EncoderBus:
        value = 1000

        def read_raw_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(axis=self.value)

    bus = EncoderBus()
    state = speed_state_with_fake_bus(bus)

    state._sample_motion_encoder(1, 6, True, 1.0)
    time.sleep(0.05)
    bus.value += 100
    state._sample_motion_encoder(1, 6, True, 0.8)
    samples = state.motion_trace_snapshot(node_id=1)["samples"]
    measured = samples[-1]

    assert samples[-2]["encoder_rpm"] is None
    assert measured["kind"] == "encoder"
    assert measured["status"] == "ok"
    assert measured["target_rpm"] == 6
    assert measured["encoder_delta_counts"] == 100
    assert measured["encoder_rpm"] == pytest.approx(
        100 * 60 / 16384 / (measured["sample_gap_ms"] / 1000),
        rel=0.001,
    )


def test_tilt_motion_trace_converts_encoder_rpm_to_platform_rate() -> None:
    class EncoderBus:
        value = 1000

        def read_raw_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(axis=self.value)

    bus = EncoderBus()
    state = speed_state_with_fake_bus(bus)

    state._sample_motion_encoder(2, 6, True, 1.0)
    time.sleep(0.05)
    bus.value += 100
    state._sample_motion_encoder(2, 6, True, 0.8)
    trace = state.motion_trace_snapshot(node_id=2)
    measured = trace["samples"][-1]

    assert trace["platform_scale_configured"] is True
    assert trace["gear_reduction_ratio_motor_rev_per_platform_rev"] == TILT_GEAR_REDUCTION_RATIO
    assert measured["encoder_rpm"] is not None
    assert measured["platform_degrees_per_second"] == pytest.approx(
        measured["encoder_rpm"] * 6 / TILT_GEAR_REDUCTION_RATIO
    )
    assert measured["target_platform_degrees_per_second"] == pytest.approx(9.0)


def test_motion_trace_backs_off_after_encoder_read_error() -> None:
    class OfflineEncoderBus:
        def read_raw_encoder(self, node_id: int, *, timeout: float) -> object:
            from gimbalctl.gimbal_can import CanTimeout

            raise CanTimeout("axis temporarily offline")

    state = speed_state_with_fake_bus(OfflineEncoderBus())
    state._set_speed_lease(1, 12)
    state._sample_motion_encoder(1, 12, True, 1.0)

    snapshot = state.motion_trace_snapshot(node_id=1)
    failed_sample = snapshot["samples"][-1]
    assert failed_sample["status"] == "read_error"
    assert snapshot["metrics"]["read_errors"] == 1
    assert state._motion_trace_retry_after[1] >= (
        time.monotonic() + MOTION_TRACE_READ_ERROR_BACKOFF_SECONDS - 0.05
    )
    assert state._motion_trace_targets(time.monotonic()) == []

    state._motion_trace_retry_after[1] = time.monotonic() - 0.01
    assert [target[0] for target in state._motion_trace_targets(time.monotonic())] == [1]


def test_offline_idle_axis_uses_backoff_but_active_axis_stays_fully_observed() -> None:
    class StatusBus:
        def __init__(self) -> None:
            self.enable_reads: list[tuple[int, float]] = []

        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            self.enable_reads.append((node_id, timeout))
            if node_id == 2:
                from gimbalctl.gimbal_can import CanTimeout

                raise CanTimeout("axis not connected")
            return True

        def read_multi_turn_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(value=4, carry=0, cumulative_counts=4, cumulative_degrees=0.088)

        def read_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(axis=4, motor_degrees=0.088)

        def read_raw_encoder(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(axis=4, motor_degrees=0.088)

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(rpm=0)

        def read_angle_error(self, node_id: int, *, timeout: float) -> float:
            return 0.0

    bus = StatusBus()
    state = bare_state()
    state.channel = "fake"
    state._can_enabled_cache = {node_id: None for node_id in AXES}
    state.motor_power = type(
        "FakePower",
        (),
        {
            "read": lambda self: SimpleNamespace(
                pin=17,
                physical_level=1,
                logical_on=True,
                raw="17: op -- pd | hi",
            )
        },
    )()

    @contextmanager
    def fake_session():
        yield bus

    state.bus_session = fake_session

    first = state.motor_status()
    assert first["axes"][1]["online"] is False
    assert state._axis_retry_after[2] >= time.monotonic() + OFFLINE_AXIS_RETRY_INTERVAL - 0.05
    first_axis2_reads = sum(node_id == 2 for node_id, _ in bus.enable_reads)

    second = state.motor_status()
    assert second["axes"][1]["online"] is False
    assert sum(node_id == 2 for node_id, _ in bus.enable_reads) == first_axis2_reads

    state._axis_retry_after[2] = time.monotonic() - 0.01
    state.motor_status()
    assert bus.enable_reads[-1] == (2, OFFLINE_AXIS_PROBE_TIMEOUT)

    state._set_speed_lease(2, 1)
    state.motor_status()
    assert bus.enable_reads[-1] == (2, 0.25)


def test_status_sweep_yields_between_can_reads_when_control_arrives() -> None:
    class InterruptingStatusBus:
        def __init__(self) -> None:
            self.reads: list[str] = []

        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            self.reads.append("read_enable")
            state._control_priority.set()
            return True

        def read_multi_turn_encoder(self, node_id: int, *, timeout: float) -> object:
            self.reads.append("read_multi_turn_encoder")
            raise AssertionError("status sweep should yield before its next CAN request")

    state = bare_state()
    state.channel = "fake"
    state._can_enabled_cache = {node_id: None for node_id in AXES}
    state.motor_power = type(
        "FakePower",
        (),
        {
            "read": lambda self: SimpleNamespace(
                pin=17,
                physical_level=1,
                logical_on=True,
                raw="17: op -- pd | hi",
            )
        },
    )()
    bus = InterruptingStatusBus()

    @contextmanager
    def fake_session():
        yield bus

    state.bus_session = fake_session

    with pytest.raises(StatusBusy, match="yielded"):
        state.motor_status()

    assert bus.reads == ["read_enable"]
    assert not state.io_lock.locked()


def test_speed_ladder_preflight_reads_status_without_blocking_position_ticks(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    class ReadyStatusBus:
        def __init__(self) -> None:
            self.reads: list[tuple[str, int]] = []

        def read_enable(self, node_id: int, *, timeout: float) -> bool:
            self.reads.append(("read_enable", node_id))
            return True

        def read_multi_turn_encoder(self, node_id: int, *, timeout: float) -> object:
            self.reads.append(("read_multi_turn_encoder", node_id))
            return SimpleNamespace(value=0, carry=0, cumulative_counts=0, cumulative_degrees=0.0)

        def read_encoder(self, node_id: int, *, timeout: float) -> object:
            self.reads.append(("read_encoder", node_id))
            return SimpleNamespace(axis=0, motor_degrees=0.0)

        def read_raw_encoder(self, node_id: int, *, timeout: float) -> object:
            self.reads.append(("read_raw_encoder", node_id))
            return SimpleNamespace(axis=0, motor_degrees=0.0)

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            self.reads.append(("read_speed", node_id))
            return SimpleNamespace(rpm=0)

        def read_angle_error(self, node_id: int, *, timeout: float) -> float:
            self.reads.append(("read_angle_error", node_id))
            return 0.0

    state = bare_state()
    state.channel = "fake"
    state._can_enabled_cache = {node_id: None for node_id in AXES}
    state._experiment_session_id = "speed-ladder-session"
    state._experiment_motion_mode = "motion_speed_ladder"
    state.experiment_runtime = SimpleNamespace(snapshot=lambda: {"state": "idle"})
    state.system_health_snapshot = lambda: {
        "age_seconds": 0.1,
        "undervoltage_now": False,
        "throttled_now": False,
        "temperature_c": 58.0,
    }
    from importlib import import_module

    monkeypatch.setattr(
        import_module("gimbal_control_api"),
        "_read_imu_observer_status",
        lambda: {"fresh": True, "gyro_data_fresh": True, "accel_data_fresh": True},
    )
    bus = ReadyStatusBus()

    @contextmanager
    def fake_session():
        yield bus

    state.bus_session = fake_session

    assert state.io_lock.acquire(blocking=False)
    release_lock = threading.Timer(0.05, state.io_lock.release)
    release_lock.start()
    try:
        result = state._motion_speed_ladder_preflight()
    finally:
        release_lock.join(timeout=1.0)

    assert result["ready"] is True
    assert all(axis["online"] and axis["can_enabled"] for axis in result["axes"].values())
    assert all(axis["speed_rpm"] == 0 for axis in result["axes"].values())
    assert {node_id for _, node_id in bus.reads} == set(AXES)
    assert not state._control_priority.is_set()
    assert not state.io_lock.locked()


def test_repeated_speed_readback_loss_attempts_stop_but_keeps_power_on() -> None:
    class AlwaysFails:
        def send_speed(self, node_id: int, **kwargs: object) -> None:
            return None

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            from gimbalctl.gimbal_can import CanTimeout

            raise CanTimeout("injected persistent readback loss")

    state = speed_state_with_fake_bus(AlwaysFails())
    stops: list[dict[str, object]] = []
    state._stop_and_hold_power = lambda *args, **kwargs: stops.append(kwargs) or (False, {})

    results = [state._set_speed(1, 120) for _ in range(SPEED_VERIFY_FAILURE_LIMIT)]

    assert [result["status"] for result in results[:-1]] == ["degraded"] * (SPEED_VERIFY_FAILURE_LIMIT - 1)
    assert results[-1]["status"] == "speed_verification_stop_unconfirmed"
    assert len(stops) == 1
    assert stops[0]["reason"] == "speed_verification_lost"
    assert state.motor_power.read().logical_on is True


def test_threshold_prefers_verified_stop_and_keeps_power_on() -> None:
    class LossThenZero:
        def __init__(self) -> None:
            self.reads = 0

        def send_speed(self, node_id: int, **kwargs: object) -> None:
            return None

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            from gimbalctl.gimbal_can import CanTimeout

            self.reads += 1
            if self.reads <= SPEED_VERIFY_ATTEMPTS * SPEED_VERIFY_FAILURE_LIMIT:
                raise CanTimeout("injected readback outage before stop recovery")
            return SimpleNamespace(rpm=0)

    state = speed_state_with_fake_bus(LossThenZero())
    result = [state._set_speed(1, 120) for _ in range(SPEED_VERIFY_FAILURE_LIMIT)][-1]

    assert result["status"] == "speed_verification_stopped"
    assert result["recovery"] == "verified_zero_motor_power_kept_on"
    assert state.motor_power.read().logical_on is True


def test_automatic_power_cut_policy_is_disabled() -> None:
    state = bare_state()

    assert AUTOMATIC_MOTOR_POWER_CUT is False
    safety = state._speed_safety_payload()
    assert safety["physical_power_cut_policy"] == "manual_only"
    assert safety["automatic_motor_power_cut"] is False
    assert safety["manual_power_cut_confirmation_required"] is True


def test_automatic_recovery_source_has_no_physical_power_cut_path() -> None:
    source = Path(__file__).parents[1].joinpath("tools", "gimbal_control_api.py").read_text()

    assert "def _best_effort_motor_cut" not in source
    assert "self._best_effort_motor_cut" not in source
    assert "self.motor_power.set(False)" not in source


def test_manual_power_cut_requires_confirmation_and_only_then_changes_gpio() -> None:
    class ManualBus:
        def send_speed(self, node_id: int, **kwargs: object) -> None:
            return None

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(rpm=0)

        def enable(self, node_id: int, *, enabled: bool, timeout: float) -> list[bool]:
            return [True]

    class FakePower:
        def __init__(self) -> None:
            self.enabled = True
            self.set_calls: list[bool] = []

        def read(self) -> SimpleNamespace:
            return SimpleNamespace(
                pin=17,
                physical_level=int(self.enabled),
                logical_on=self.enabled,
                raw=f"17: op -- pd | {'hi' if self.enabled else 'lo'}",
            )

        def set(self, enabled: bool) -> SimpleNamespace:
            self.set_calls.append(enabled)
            self.enabled = enabled
            return self.read()

    state = speed_state_with_fake_bus(ManualBus())
    power = FakePower()
    state.motor_power = power
    state._motor_power_service = state._build_motor_power_service()

    rejected = state.set_motor_power(False)
    assert rejected["status"] == "manual_confirmation_required"
    assert power.set_calls == []
    assert power.enabled is True

    changed = state.set_motor_power(False, manual_confirmation=True)
    assert changed["status"] == "ok"
    assert power.set_calls == [False]
    assert power.enabled is False


def test_event_history_survives_api_restart(tmp_path: Path) -> None:
    state = bare_state()
    journal_path = tmp_path / "events.jsonl"
    state._event_journal = ControlEventJournal(
        journal_path, history_limit=256, max_bytes=4 * 1024 * 1024
    )
    state.motor_power = type(
        "FakePower",
        (),
        {"read": lambda self: type("FakeGpio", (), {
            "pin": 17,
            "physical_level": 0,
            "logical_on": False,
            "raw": "17: op -- pd | lo",
        })()},
    )()
    event = state._record_event(
        "motor_power_off",
        source="api",
        reason="explicit_manual_power_cut",
        details={"command_sequence": 7},
        power_transition=True,
    )

    restored = object.__new__(ApiState)
    restored._event_journal = ControlEventJournal(
        journal_path, history_limit=256, max_bytes=4 * 1024 * 1024
    )
    restored._restore_last_power_transition()

    sequence, events = restored._event_journal.snapshot(256)
    assert sequence == event["sequence"]
    assert restored._last_power_transition["reason"] == event["reason"]
    assert events[-1]["details"]["command_sequence"] == 7


def test_observability_records_causal_event_and_power_state() -> None:
    state = bare_state()
    state.motor_power = type(
        "FakePower",
        (),
        {"read": lambda self: type("FakeGpio", (), {
            "pin": 17,
            "physical_level": 0,
            "logical_on": False,
            "raw": "17: op -- pd | lo",
        })()},
    )()

    event = state._record_event(
        "motor_power_off",
        source="api",
        reason="explicit_manual_power_cut",
        details={"node_id": 1},
        power_transition=True,
    )

    assert event["event"] == "motor_power_off"
    assert event["source"] == "api"
    assert event["reason"] == "explicit_manual_power_cut"
    assert event["gpio17"]["physical_level"] == 0
    assert state.observability_snapshot()["last_power_transition"]["sequence"] == event["sequence"]


def test_can_transport_health_recovers_after_a_valid_axis_reply() -> None:
    state = bare_state()
    offline = {
        "motor_power": {"enabled": True},
        "axes": [{"node_id": 1, "online": False, "collision": False}],
    }
    state._update_can_transport_health(offline)
    assert state._can_transport_payload()["state"] == "degraded"

    online = {
        "motor_power": {"enabled": True},
        "axes": [{"node_id": 1, "online": True, "collision": False}],
    }
    state._update_can_transport_health(online)
    payload = state._can_transport_payload()
    assert payload["state"] == "ready"
    assert payload["failure_streak"] == 0
