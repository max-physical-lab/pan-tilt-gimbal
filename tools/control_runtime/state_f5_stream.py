"""F5 pacer integration and motion stream pacing."""

from __future__ import annotations

import errno
import os
from typing import Any

from control_runtime.encoder_poll_grid import FeedbackSlotPolls
from control_runtime.state_constants import F5_PACER_ENV
from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.f5_pacer import F5Pacer
from gimbalctl.can.f5_pacer_protocol import F5PacerError


class ApiStateF5StreamMixin:
    """F5 pacer lifecycle and paced stream management."""

    _slot_polls: FeedbackSlotPolls | None = None  # created with the first path that polls on the grid

    def _start_f5_pacer(self, bus: SlcanBus) -> F5Pacer | None:
        """Spawn the F5 pacer child that becomes the bus's sole writer."""

        if os.environ.get(F5_PACER_ENV, "1") == "0":
            return None
        pacer = F5Pacer(bus.fileno())
        pacer.start()
        try:
            status = pacer.status()
            self._record_event(
                "f5_pacer_started",
                source="can_bus_session",
                reason="bus_opened",
                details={
                    key: status[key]
                    for key in ("pid", "sched_policy", "sched_priority", "sched_note", "plan_ahead_ms")
                },
            )
        except BaseException:
            # A live child holds the tty's open file description (flock and
            # TIOCEXCL); never leave one behind that no session owns.
            pacer.close()
            raise
        return pacer

    def current_f5_pacer(self) -> F5Pacer | None:
        return self._can_session.current_pacer()

    def _bind_f5_stream(self) -> None:
        """Follow the session's current pacer; report frames lost with the old one."""

        orphaned = self._f5_stream.bind(self.current_f5_pacer())
        if orphaned:
            # Like inline ticks missed during a reopen: the path continues
            # on the new bus, minus the frames the closed child still held.
            self._record_event(
                "f5_pacer_frames_orphaned",
                source="position_controller",
                reason="bus_dropped_with_frames_queued",
                details={"nodes": sorted(orphaned)},
            )

    def _set_slot_polling(self, every: int | None) -> None:
        """Poll the encoders on every ``every``-th grid slot of the path just accepted (None: on the 20 ms timer instead).

        The caller holds the position setpoint gate and has just had the runtime accept the path, so the stream cannot have
        disarmed itself for an idle runtime in between (``PacedF5Stream.reset_grid`` takes the same gate).
        """

        if every is None:
            self._f5_stream.disarm_slot_polls()
            return
        if self._slot_polls is None:
            self._slot_polls = FeedbackSlotPolls(self.current_can_owner)
        self._f5_stream.arm_slot_polls(self._slot_polls, every=every)

    def _fence_f5_stream(self) -> frozenset[int]:
        """Drop every queued paced F5 frame; return the nodes that had any."""

        stream = self._f5_stream
        try:
            nodes = stream.fence_all()
        except OSError:
            # The pacer is gone; its frames died with it. The bus fails on
            # its next write and the session replaces both.
            return stream.bind(None)
        stream.collect_receipts()
        return nodes

    def _advance_paced_f5_stream(self, period_seconds: float) -> list[Any]:
        """Account emitted frames, fence stopped axes, and plan the horizon."""

        stream = self._f5_stream
        failures = stream.collect_receipts()
        if failures:
            first = failures[0]
            raise F5PacerError(
                first.error or errno.EIO,
                f"F5 pacer could not emit {len(failures)} frame(s): {first.status_name}",
            )
        stream.fence_inactive_axes()
        return stream.plan(period_seconds=period_seconds)
