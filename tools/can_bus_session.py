"""Own the process's persistent SLCAN bus and its single CAN owner."""

from __future__ import annotations

import time
from contextlib import contextmanager
from dataclasses import dataclass
from typing import Callable, Iterator, Protocol

from gimbalctl.can_owner_runtime import CanOwnerRuntime
from gimbalctl.gimbal_can import GimbalCanError, SlcanBus
from gimbalctl.gpio import GpioError


class EventRecorder(Protocol):
    def __call__(
        self,
        event: str,
        *,
        source: str,
        reason: str,
        details: dict[str, object],
    ) -> object: ...


# A powered drive that does not acknowledge the 0x01 disable costs the whole reconcile budget on
# every session entry. Retrying that on each telemetry sweep starves every readback, so an
# unanswered reconcile is not repeated for this long; sessions fail fast in the meantime.
RECONCILE_RETRY_BACKOFF_SECONDS = 4.0


@dataclass(frozen=True)
class CanBusSessionPorts:
    """Narrow host callbacks needed to own one bus/owner lifecycle."""

    open_bus: Callable[[], SlcanBus]
    motor_power_is_on: Callable[[], bool]
    record_event: EventRecorder
    mark_transport_recovering: Callable[[], None]


class CanBusSessionService:
    """Manage one persistent bus and the sole RX/TX owner attached to it.

    Callers serialize session entry and drop with the API's outer ``io_lock``.
    This service deliberately does not acquire that lock or coordinate
    shutdown workers. A failed powered auto-return reconciliation retains the
    active owner so a later session can retry without opening a second RX
    dispatcher.
    """

    def __init__(self, ports: CanBusSessionPorts, clock: Callable[[], float] = time.monotonic) -> None:
        self._ports = ports
        self._clock = clock
        self._reconcile_retry_after = 0.0
        self._bus: SlcanBus | None = None
        self._owner: CanOwnerRuntime | None = None

    def current_owner(self) -> CanOwnerRuntime | None:
        """Return the owner for already-serialized hardware collaborators."""

        return self._owner

    def current_bus(self) -> SlcanBus | None:
        """Return the currently open bus for status reporting."""

        return self._bus

    @contextmanager
    def session(self) -> Iterator[SlcanBus]:
        """Yield the persistent bus, recovering it only on body ``OSError``."""

        if self._bus is None:
            bus = self._ports.open_bus()
            try:
                bus.__enter__()
                owner = CanOwnerRuntime(bus)
                owner.start()
            except Exception:
                bus.close()
                raise
            self._bus = bus
            self._owner = owner

        owner = self._owner
        bus = self._bus
        if owner is None or bus is None:
            raise RuntimeError("CAN bus session has inconsistent owner state")
        if self._ports.motor_power_is_on():
            # A process restart cannot infer the drive's retained 0x01 state.
            # Reconcile before yielding so no poll can precede its ACK.
            if self._clock() < self._reconcile_retry_after:
                raise GimbalCanError("drive 0x01 reconcile is backing off after an unanswered attempt")
            try:
                owner.reconcile_auto_return_disabled()
            except Exception:
                self._reconcile_retry_after = self._clock() + RECONCILE_RETRY_BACKOFF_SECONDS
                raise
            self._reconcile_retry_after = 0.0
        else:
            self._reconcile_retry_after = 0.0
        try:
            yield bus
        except OSError:
            self.drop()
            raise

    def drop(self) -> None:
        """Close the owner before its bus, preserving RX if cleanup fails."""

        bus = self._bus
        if bus is None:
            return

        owner = self._owner
        if owner is not None:
            try:
                power_is_on = self._ports.motor_power_is_on()
            except GpioError:
                # Unknown physical power state must take the conservative path.
                power_is_on = True
            if not power_is_on:
                owner.encoder_feedback.mark_auto_return_unknown()
                self._ports.record_event(
                    "encoder_auto_return_state_unknown",
                    source="can_owner_shutdown",
                    reason="motor_power_gpio17_is_off_at_owner_close",
                    details={"auto_return_state": "unknown", "gpio17_enabled": False},
                )
            owner.close(auto_return_disable_required=power_is_on)

        # Do not clear either reference until owner close succeeds. In
        # particular, AutoReturnCleanupError means RX must remain available.
        self._owner = None
        self._bus = None
        bus.close()
        self._ports.mark_transport_recovering()
