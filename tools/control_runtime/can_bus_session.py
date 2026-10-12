"""Own the process's persistent SLCAN bus and its single CAN owner."""

from __future__ import annotations

import time
from contextlib import contextmanager
from dataclasses import dataclass
from typing import Callable, Iterator, Protocol

from gimbalctl.can.owner_runtime import CanOwnerRuntime
from gimbalctl.can.f5_pacer import F5Pacer
from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.hardware.gpio import GpioError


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
    # Spawns the F5 pacer child for a freshly opened bus; ``None`` (or a
    # ``None`` result) keeps every write inline in this process.
    start_tx_pacer: Callable[[SlcanBus], F5Pacer | None] | None = None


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
        self._pacer: F5Pacer | None = None
        # The bus a pacer start was last attempted for: at most one spawn per
        # opened bus, so a failing spawn cannot cost every control pass.
        self._pacer_attempted_for: SlcanBus | None = None

    def current_owner(self) -> CanOwnerRuntime | None:
        """Return the owner for already-serialized hardware collaborators."""

        return self._owner

    def current_bus(self) -> SlcanBus | None:
        """Return the currently open bus for status reporting."""

        return self._bus

    def current_pacer(self) -> F5Pacer | None:
        """Return the F5 pacer that is the sole writer of the current bus."""

        return self._pacer

    def ensure_pacer(self) -> F5Pacer | None:
        """Make a pacer child the open bus's sole writer, once per bus.

        Callers hold the API's ``io_lock`` (as for ``session()``). Only the
        motion loop calls this, when a trajectory needs paced frames: opening
        or reopening the bus never waits for a child to start, so stop, cleanup
        and power-cut writes on a fresh bus go out at once. A pacer that fails
        later fails the bus (its relay raises ``OSError``); the reopened bus
        gets a new one on the next paced stream.
        """

        bus = self._bus
        if bus is None or self._pacer is not None or self._pacer_attempted_for is bus:
            return self._pacer
        self._pacer_attempted_for = bus
        start = self._ports.start_tx_pacer
        if start is None:
            return None
        try:
            pacer = start(bus)
        except Exception as exc:
            self._ports.record_event(
                "f5_pacer_unavailable",
                source="can_bus_session",
                reason=type(exc).__name__,
                details={"error": str(exc), "f5_writes": "inline"},
            )
            return None
        if pacer is None:
            return None
        bus.set_tx_route(pacer.relay)
        self._pacer = pacer
        return pacer

    def _detach_pacer(self, bus: SlcanBus) -> None:
        pacer = self._pacer
        if pacer is None:
            return
        self._pacer = None
        # Later writes (owner shutdown, auto-return cleanup) go direct; the
        # child drops any frames it still queued and releases its fd copy.
        bus.set_tx_route(None)
        pacer.close()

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
            self.drop(force=True)
            raise

    def drop(self, *, force: bool = False) -> None:
        """Close the owner before its bus, preserving RX if cleanup fails.

        ``force`` is for a bus that failed. Such a bus cannot carry the 0x01 disable the polite close waits for (that
        wait costs seconds and, when no drive answers, keeps the dead tty open for good), so it closes without the
        acknowledgement and marks the drives' stream state unknown: the next owner reconciles it before any poll.
        It also clears the reconcile back-off, because that owner must be allowed to try at once.
        """

        bus = self._bus
        if bus is None:
            return

        # Owner shutdown writes go direct: they must not depend on a child
        # that may be the reason for this drop. If the owner cleanup fails,
        # the bus stays open and may be given a new pacer.
        self._detach_pacer(bus)
        self._pacer_attempted_for = None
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
            elif force:
                owner.encoder_feedback.mark_auto_return_unknown()
                self._ports.record_event(
                    "can_bus_recycle_forced",
                    source="can_bus_session",
                    reason="bus_failed_closed_without_auto_return_ack",
                    details={"auto_return_state": "unknown", "gpio17_enabled": True},
                )
            owner.close(auto_return_disable_required=power_is_on and not force)

        # Do not clear either reference until owner close succeeds. In
        # particular, AutoReturnCleanupError means RX must remain available.
        self._owner = None
        self._bus = None
        if force:
            self._reconcile_retry_after = 0.0
        bus.close()
        self._ports.mark_transport_recovering()
