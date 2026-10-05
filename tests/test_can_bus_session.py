from __future__ import annotations

import pytest

import can_bus_session
from gimbalctl.gpio import GpioError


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

    assert harness.calls.index(("owner_close", True)) < harness.calls.index(("bus_close", harness.bus))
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
