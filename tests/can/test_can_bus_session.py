from __future__ import annotations

import pytest

import control_runtime.can_bus_session as can_bus_session
from gimbalctl.encoder.feedback_models import AutoReturnCleanupError
from gimbalctl.hardware.gpio import GpioError


class FakeBus:
    def __init__(self, calls: list[tuple[str, object]]) -> None:
        self.calls = calls
        self.exclusive_claimed = True

    def __enter__(self) -> FakeBus:
        self.calls.append(("bus_enter", self))
        return self

    def close(self) -> None:
        self.calls.append(("bus_close", self))


class FakeOwner:
    def __init__(self, bus: FakeBus, calls: list[tuple[str, object]]) -> None:
        self.bus = bus
        self.calls = calls
        self.running = False
        self.encoder_feedback = self

    def start(self) -> None:
        self.calls.append(("owner_start", self))
        self.running = True

    def reconcile_auto_return_disabled(self) -> None:
        self.calls.append(("reconcile", self))

    def mark_auto_return_unknown(self) -> None:
        self.calls.append(("auto_return_unknown", self))

    def close(self, *, auto_return_disable_required: bool) -> None:
        self.calls.append(("owner_close", auto_return_disable_required))
        self.running = False


class Harness:
    def __init__(self, *, motor_power_on: bool = False) -> None:
        self.calls: list[tuple[str, object]] = []
        self.bus = FakeBus(self.calls)
        self.owner = FakeOwner(self.bus, self.calls)
        self.motor_power_on = motor_power_on
        self.power_error: Exception | None = None
        self.events: list[tuple[str, str, str, dict[str, object]]] = []
        self.drop_count = 0

    def service(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> can_bus_session.CanBusSessionService:
        def read_motor_power() -> bool:
            if self.power_error is not None:
                raise self.power_error
            return self.motor_power_on

        monkeypatch.setattr(
            can_bus_session,
            "CanOwnerRuntime",
            lambda bus: self.owner,
        )
        return can_bus_session.CanBusSessionService(
            can_bus_session.CanBusSessionPorts(
                open_bus=lambda: self.bus,
                motor_power_is_on=read_motor_power,
                record_event=lambda event, *, source, reason, details: self.events.append(
                    (event, source, reason, details)
                ),
                mark_transport_recovering=lambda: setattr(self, "drop_count", self.drop_count + 1),
            )
        )


def test_session_opens_and_starts_one_owner_until_explicit_drop(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness()
    service = harness.service(monkeypatch)

    with service.session() as first_bus:
        with service.session() as second_bus:
            assert first_bus is second_bus is harness.bus
            assert service.current_owner() is harness.owner

    assert harness.calls.count(("bus_enter", harness.bus)) == 1
    assert harness.calls.count(("owner_start", harness.owner)) == 1
    service.drop()
    assert harness.calls.index(("owner_close", False)) < harness.calls.index(("bus_close", harness.bus))
    assert service.current_owner() is None
    assert service.current_bus() is None
    assert harness.drop_count == 1


def test_owner_start_failure_closes_bus_without_publishing_partial_session(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness()

    class FailingOwner(FakeOwner):
        def start(self) -> None:
            raise RuntimeError("owner start failed")

    failed_owner = FailingOwner(harness.bus, harness.calls)
    monkeypatch.setattr(can_bus_session, "CanOwnerRuntime", lambda _bus: failed_owner)
    service = can_bus_session.CanBusSessionService(
        can_bus_session.CanBusSessionPorts(
            open_bus=lambda: harness.bus,
            motor_power_is_on=lambda: False,
            record_event=lambda *_args, **_kwargs: None,
            mark_transport_recovering=lambda: None,
        )
    )

    with pytest.raises(RuntimeError, match="owner start failed"):
        with service.session():
            pytest.fail("failed owner must not yield a session")

    assert harness.calls[-1] == ("bus_close", harness.bus)
    assert service.current_owner() is None
    assert service.current_bus() is None


def test_owner_construction_failure_closes_bus_without_publishing_partial_session(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness()

    def fail_owner_construction(_bus):
        raise RuntimeError("owner construction failed")

    monkeypatch.setattr(can_bus_session, "CanOwnerRuntime", fail_owner_construction)
    service = can_bus_session.CanBusSessionService(
        can_bus_session.CanBusSessionPorts(
            open_bus=lambda: harness.bus,
            motor_power_is_on=lambda: False,
            record_event=lambda *_args, **_kwargs: None,
            mark_transport_recovering=lambda: None,
        )
    )

    with pytest.raises(RuntimeError, match="owner construction failed"):
        with service.session():
            pytest.fail("failed owner construction must not yield a session")

    assert harness.calls[-1] == ("bus_close", harness.bus)
    assert service.current_owner() is None
    assert service.current_bus() is None


def test_powered_reconciliation_happens_before_session_is_yielded(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness(motor_power_on=True)
    service = harness.service(monkeypatch)

    with service.session() as active_bus:
        assert active_bus is harness.bus
        assert harness.calls[-1] == ("reconcile", harness.owner)

    assert harness.calls.count(("reconcile", harness.owner)) == 1


def test_reconciliation_failure_retains_running_rx_owner_for_retry(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness(motor_power_on=True)
    service = harness.service(monkeypatch)

    def fail_reconciliation() -> None:
        harness.calls.append(("reconcile_failed", harness.owner))
        raise OSError("disable ACK missing")

    harness.owner.reconcile_auto_return_disabled = fail_reconciliation

    with pytest.raises(OSError, match="disable ACK missing"):
        with service.session():
            pytest.fail("polling session must not open before reconciliation ACK")

    assert service.current_owner() is harness.owner
    assert service.current_bus() is harness.bus
    assert harness.owner.running is True
    assert harness.drop_count == 0


def test_only_oserror_from_session_body_drops_owner_and_bus(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness(motor_power_on=True)
    service = harness.service(monkeypatch)

    with pytest.raises(OSError, match="transport lost"):
        with service.session():
            raise OSError("transport lost")

    # a failed bus cannot carry the 0x01 disable, so the owner closes without waiting for its acknowledgement
    assert harness.calls.index(("auto_return_unknown", harness.owner)) < harness.calls.index(("owner_close", False))
    assert harness.calls.index(("owner_close", False)) < harness.calls.index(("bus_close", harness.bus))
    assert [event[0] for event in harness.events] == ["can_bus_recycle_forced"]
    assert service.current_owner() is None
    assert service.current_bus() is None
    assert harness.drop_count == 1


def test_non_oserror_from_session_body_keeps_session_open(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness()
    service = harness.service(monkeypatch)

    with pytest.raises(ValueError, match="caller error"):
        with service.session():
            raise ValueError("caller error")

    assert service.current_owner() is harness.owner
    assert service.current_bus() is harness.bus
    assert not any(call[0] == "owner_close" for call in harness.calls)


def test_power_off_drop_marks_auto_return_unknown_before_closing_owner(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness(motor_power_on=False)
    service = harness.service(monkeypatch)
    with service.session():
        pass

    service.drop()

    assert harness.calls.index(("auto_return_unknown", harness.owner)) < harness.calls.index(
        ("owner_close", False)
    )
    assert harness.calls.index(("owner_close", False)) < harness.calls.index(
        ("bus_close", harness.bus)
    )
    assert harness.events == [
        (
            "encoder_auto_return_state_unknown",
            "can_owner_shutdown",
            "motor_power_gpio17_is_off_at_owner_close",
            {"auto_return_state": "unknown", "gpio17_enabled": False},
        )
    ]


def test_gpio_read_error_treats_power_as_on_for_owner_cleanup(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness()
    service = harness.service(monkeypatch)
    with service.session():
        harness.power_error = GpioError("GPIO17 read failed")

    service.drop()

    assert ("owner_close", True) in harness.calls
    assert ("auto_return_unknown", harness.owner) not in harness.calls


def test_failed_powered_owner_close_retains_bus_and_owner_for_safe_retry(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness(motor_power_on=True)
    service = harness.service(monkeypatch)

    def fail_close(*, auto_return_disable_required: bool) -> None:
        assert auto_return_disable_required is True
        raise RuntimeError("auto-return disable was not acknowledged")

    harness.owner.close = fail_close
    with service.session():
        pass

    with pytest.raises(RuntimeError, match="not acknowledged"):
        service.drop()

    assert service.current_owner() is harness.owner
    assert service.current_bus() is harness.bus
    assert harness.drop_count == 0
    assert not any(call[0] == "bus_close" for call in harness.calls)


def test_a_dead_bus_is_reopened_even_though_no_drive_can_acknowledge_the_disable(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """2026-10-12: the polite close needed an ACK over the dead bus, so the tty was never reopened."""

    harness = Harness(motor_power_on=True)
    service = harness.service(monkeypatch)
    now = [100.0]
    service._clock = lambda: now[0]

    def close(*, auto_return_disable_required: bool) -> None:
        harness.calls.append(("owner_close", auto_return_disable_required))
        if auto_return_disable_required:
            raise AutoReturnCleanupError("no CAN response 0x01 from ID 0x001")
        harness.owner.running = False

    harness.owner.close = close

    def unanswered() -> None:
        raise OSError("disable ACK missing")

    harness.owner.reconcile_auto_return_disabled = unanswered
    with pytest.raises(OSError):
        with service.session():
            pass
    assert service._reconcile_retry_after > now[0]  # the dead bus put reconciling into back-off

    with pytest.raises(AutoReturnCleanupError):
        service.drop()
    assert service.current_bus() is harness.bus  # the polite drop keeps the dead tty open

    service.drop(force=True)
    assert service.current_bus() is None and service.current_owner() is None
    assert harness.calls.index(("owner_close", False)) < harness.calls.index(("bus_close", harness.bus))
    assert service._reconcile_retry_after == 0.0  # the next owner may reconcile at once
    assert [event[0] for event in harness.events] == ["can_bus_recycle_forced"]
    assert harness.events[0][3]["auto_return_state"] == "unknown"

    harness.owner.reconcile_auto_return_disabled = lambda: harness.calls.append(("reconcile_ok", harness.owner))
    with service.session():
        pass
    assert harness.calls.count(("bus_enter", harness.bus)) == 2 and ("reconcile_ok", harness.owner) in harness.calls


def test_forcing_with_the_motor_supply_off_is_the_ordinary_power_off_drop(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness(motor_power_on=False)
    service = harness.service(monkeypatch)
    with service.session():
        pass

    service.drop(force=True)

    assert [event[0] for event in harness.events] == ["encoder_auto_return_state_unknown"]
    assert ("owner_close", False) in harness.calls


def test_unanswered_reconcile_backs_off_so_sweeps_fail_fast_then_retry(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness(motor_power_on=True)
    now = [100.0]
    service = harness.service(monkeypatch)
    service._clock = lambda: now[0]
    attempts = []

    def unanswered() -> None:
        attempts.append(now[0])
        raise OSError("disable ACK missing")

    harness.owner.reconcile_auto_return_disabled = unanswered
    with pytest.raises(OSError):
        with service.session():
            pass
    now[0] += 1.0
    with pytest.raises(can_bus_session.GimbalCanError, match="backing off"):
        with service.session():
            pass
    assert attempts == [100.0], "no second reconcile inside the backoff window"

    now[0] += can_bus_session.RECONCILE_RETRY_BACKOFF_SECONDS
    harness.owner.reconcile_auto_return_disabled = lambda: harness.calls.append(("reconcile_ok", harness.owner))
    with service.session():
        pass
    assert ("reconcile_ok", harness.owner) in harness.calls

    harness.motor_power_on = False
    now[0] += 1.0
    with service.session():
        pass
    assert service._reconcile_retry_after == 0.0


class FakePacer:
    def __init__(self, calls: list[tuple[str, object]]) -> None:
        self.calls = calls

    def relay(self, *_args: object) -> None:
        raise AssertionError("not used by the session")

    def close(self) -> None:
        self.calls.append(("pacer_close", self))


def _pacer_service(monkeypatch: pytest.MonkeyPatch, harness: Harness, start):
    service = harness.service(monkeypatch)
    harness.bus.set_tx_route = lambda route: harness.calls.append(("tx_route", route))
    ports = service._ports
    service._ports = can_bus_session.CanBusSessionPorts(
        open_bus=ports.open_bus,
        motor_power_is_on=ports.motor_power_is_on,
        record_event=ports.record_event,
        mark_transport_recovering=ports.mark_transport_recovering,
        start_tx_pacer=start,
    )
    return service


def test_opening_the_bus_never_waits_for_a_pacer(monkeypatch: pytest.MonkeyPatch) -> None:
    harness = Harness()

    def start(_bus):
        raise AssertionError("only the motion loop may start a pacer")

    service = _pacer_service(monkeypatch, harness, start)
    # Stop, cleanup and power-cut sessions on a fresh bus write at once.
    with service.session():
        assert service.current_pacer() is None
    assert [name for name, _ in harness.calls] == ["bus_enter", "owner_start"]


def test_pacer_becomes_the_bus_writer_once_and_leaves_before_the_owner(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness()
    pacer = FakePacer(harness.calls)

    def start(bus):
        harness.calls.append(("pacer_start", bus))
        return pacer

    service = _pacer_service(monkeypatch, harness, start)
    assert service.ensure_pacer() is None  # no bus yet
    with service.session():
        assert service.ensure_pacer() is pacer
        assert service.ensure_pacer() is pacer
        assert service.current_pacer() is pacer
    assert harness.calls == [
        ("bus_enter", harness.bus),
        ("owner_start", harness.owner),
        ("pacer_start", harness.bus),
        ("tx_route", pacer.relay),
    ]
    service.drop()
    # Owner shutdown frames (0x01) go direct, and the bus can only be
    # reopened once the child released its copy of the tty descriptor.
    assert [call for call in harness.calls[4:] if call[0] != "auto_return_unknown"] == [
        ("tx_route", None),
        ("pacer_close", pacer),
        ("owner_close", False),
        ("bus_close", harness.bus),
    ]
    assert service.current_pacer() is None


def test_pacer_spawn_failure_keeps_writes_inline_and_is_not_retried_per_pass(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    harness = Harness()
    attempts: list[object] = []

    def start(bus):
        attempts.append(bus)
        raise OSError(12, "Cannot allocate memory")

    service = _pacer_service(monkeypatch, harness, start)
    with service.session() as bus:
        assert service.ensure_pacer() is None
        assert service.ensure_pacer() is None
        assert bus is harness.bus
    assert attempts == [harness.bus]
    assert not [call for call in harness.calls if call[0] == "tx_route"]
    assert harness.events == [
        (
            "f5_pacer_unavailable",
            "can_bus_session",
            "OSError",
            {"error": "[Errno 12] Cannot allocate memory", "f5_writes": "inline"},
        )
    ]


def test_disabled_pacer_leaves_the_bus_untouched(monkeypatch: pytest.MonkeyPatch) -> None:
    harness = Harness()
    service = _pacer_service(monkeypatch, harness, lambda _bus: None)
    with service.session():
        assert service.ensure_pacer() is None
    service.drop()
    assert service.current_pacer() is None
    assert [name for name, _ in harness.calls if name != "auto_return_unknown"] == [
        "bus_enter",
        "owner_start",
        "owner_close",
        "bus_close",
    ]


def test_transport_failure_replaces_the_pacer_with_the_bus(monkeypatch: pytest.MonkeyPatch) -> None:
    harness = Harness()
    pacers: list[FakePacer] = []

    def start(_bus):
        pacers.append(FakePacer(harness.calls))
        return pacers[-1]

    service = _pacer_service(monkeypatch, harness, start)
    with pytest.raises(OSError):
        with service.session():
            service.ensure_pacer()
            raise OSError(5, "pacer write failed")
    assert ("pacer_close", pacers[0]) in harness.calls
    with service.session():
        assert service.current_pacer() is None
        assert service.ensure_pacer() is pacers[1]


def test_bus_kept_after_failed_owner_cleanup_gets_a_new_pacer(monkeypatch: pytest.MonkeyPatch) -> None:
    harness = Harness()
    pacers: list[FakePacer] = []

    def start(_bus):
        pacers.append(FakePacer(harness.calls))
        return pacers[-1]

    service = _pacer_service(monkeypatch, harness, start)

    def failing_close(*, auto_return_disable_required: bool) -> None:
        harness.calls.append(("owner_close_failed", auto_return_disable_required))
        raise AutoReturnCleanupError("disable ACK missing")

    with service.session():
        service.ensure_pacer()
    harness.owner.close = failing_close
    with pytest.raises(AutoReturnCleanupError):
        service.drop()
    # The bus and owner stay (RX must remain), the old child is gone.
    assert service.current_bus() is harness.bus and service.current_pacer() is None
    assert ("pacer_close", pacers[0]) in harness.calls
    with service.session():
        assert service.ensure_pacer() is pacers[1]
    assert harness.calls[-1] == ("tx_route", pacers[1].relay)
