"""Plan streamed F5 setpoints ahead on an exact grid for the F5 pacer.

The API control loop owns this object. Each loop pass it

1. turns the pacer's receipts into the runtime's write attempts (in emission
   order, with the child's wire timestamps),
2. fences axes whose queued frames no longer belong to a streaming state
   (fault, released, deactivated), and
3. plans every grid deadline up to ``F5_PACER_PLAN_AHEAD_SECONDS`` ahead,
   stepping the runtime at exactly that deadline, and submits the frames.

Planning ``step(period, now=deadline)`` on an exact grid keeps the runtime's
feedforward model and coordinated-path clock identical to what the drive
receives, whatever the loop's own wake-up jitter. Queued frames are the
trajectory's past and are always emitted, so a stop or retarget takes effect
with the next planned tick and the commanded motion stays continuous; only
fences (faults, power loss, relayed motion frames) drop queued frames.

Axes with frames still queued are "draining": the loop must not start
end-point readback, keepalive holds or idle handling for them until their
last receipt arrived, because the drive is still receiving the path's last
frames.

Slot polling (``arm_slot_polls``): on every ``every``-th grid slot the stream also schedules one encoder query per axis
that has an F5 frame in the slot, with the slot's deadline and submitted after all of the slot's F5 frames, so the pacer
writes ``[F5 n1][F5 n2][poll n1][poll n2]`` in one write and the servos answer only when asked. The query is a ticket
reserved through ``SlotPollPort`` at planning time; the pacer's receipt then confirms it (wire time) or cancels it (fenced,
or the write failed). A refused reservation skips that poll only: polling never holds back, delays or fails an F5 frame,
and polls are not in the drain barrier (they leave in the write of the F5 frames they follow).
"""

from __future__ import annotations

import errno
import itertools
import math
import time
from collections.abc import Callable
from contextlib import AbstractContextManager
from typing import Protocol

from gimbalctl.can.f5_pacer_constants import (
    F5_PACER_FIRST_FRAME_MARGIN_SECONDS,
    F5_PACER_PLAN_AHEAD_SECONDS,
    F5_PACER_POLL_OFFSET_NS,
    F5_PACER_REPLY_GRACE_SECONDS,
    KIND_POLL,
    STATUS_FENCED,
    STATUS_SENT,
)
from gimbalctl.can.f5_pacer_protocol import F5PacerError, FrameReceipt, StreamFrame
from gimbalctl.can.codec import absolute_motion_command, encode_slcan
from gimbalctl.motion.runtime import PlannedMotionRuntime
from gimbalctl.motion.runtime_model import PositionSetpoint
from gimbalctl.motion.send_trace import PositionWriteAttempt

# Runtime states whose already-planned frames are still the commanded motion.
STREAMING_STATES = frozenset({"moving", "stopping", "settling", "settled"})
# The runtime caps one planning step; a longer outage resumes on the grid.
MAX_STEP_SECONDS = 0.05
# The loop refills the horizon at least this often, whatever the update rate,
# so one late pass cannot empty the queue.
F5_PACER_REFILL_SECONDS = F5_PACER_PLAN_AHEAD_SECONDS / 4
# A planned frame due this soon is sent at once instead of after the rest of
# the horizon has been planned (stream start, re-anchor after a stall).
URGENT_FLUSH_SECONDS = 0.004


class PacerPort(Protocol):
    @property
    def running(self) -> bool: ...

    def schedule(self, frames: list[StreamFrame]) -> None: ...

    def fence(self, node_id: int | None) -> None: ...

    def drain_receipts(self) -> list[FrameReceipt]: ...


class SlotPollPort(Protocol):
    """Where the stream gets the encoder queries it schedules with a slot's F5 frames, and tells what became of them."""

    def reserve(self, node_id: int, *, wire_deadline_ns: int, next_f5_deadline_ns: int) -> tuple[object, bytes] | None:
        """An opaque handle and the SLCAN bytes of the query, or None when this slot's poll is to be skipped."""

    def confirm(self, handle: object, write_started_ns: int) -> None: ...

    def cancel(self, handle: object, *, error: bool) -> None: ...


def encode_setpoint(setpoint: PositionSetpoint) -> bytes:
    return encode_slcan(
        absolute_motion_command(
            setpoint.node_id,
            speed_rpm=setpoint.speed_limit_rpm,
            acceleration=setpoint.acceleration,
            counts=setpoint.target_coordinate_counts,
        )
    )


class PacedF5Stream:
    """Grid planner and receipt bookkeeping between the runtime and a pacer."""

    def __init__(
        self,
        runtime: PlannedMotionRuntime,
        setpoint_gate: AbstractContextManager[object],
        *,
        clock_ns: Callable[[], int] = time.monotonic_ns,
        plan_ahead_seconds: float = F5_PACER_PLAN_AHEAD_SECONDS,
        first_frame_margin_seconds: float = F5_PACER_FIRST_FRAME_MARGIN_SECONDS,
    ) -> None:
        self._runtime = runtime
        self._gate = setpoint_gate
        self._clock_ns = clock_ns
        self._plan_ahead_ns = round(plan_ahead_seconds * 1e9)
        self._margin_ns = round(first_frame_margin_seconds * 1e9)
        self._overdue_ns = round(F5_PACER_REPLY_GRACE_SECONDS * 1e9)
        self._urgent_ns = round(URGENT_FLUSH_SECONDS * 1e9)
        self._pacer: PacerPort | None = None
        self._frame_ids = itertools.count(1)
        self._inflight: dict[int, tuple[PositionSetpoint, int]] = {}
        self._next_deadline_ns: int | None = None
        # The last deadline handed to the pacer: a new stream starts after it
        # so its frames can never overtake the previous stream's tail.
        self._last_deadline_ns: int | None = None
        self.missed_slots = 0
        # Slot polling: one query per axis on every ``_poll_every``-th slot (0: off), see the module docstring.
        self._poll_port: SlotPollPort | None = None
        self._poll_every = 0
        self._slot_index = 0
        self._inflight_polls: dict[int, tuple[object, int]] = {}  # frame id -> (port handle, deadline ns), oldest first
        self.poll_counts = {"planned": 0, "skipped": 0, "errors": 0}

    @property
    def bound(self) -> bool:
        return self._pacer is not None

    @property
    def slot_polling(self) -> bool:
        return self._poll_every > 0

    def arm_slot_polls(self, port: SlotPollPort, *, every: int) -> None:
        """Poll on every ``every``-th slot of the streams planned from now on (the caller holds the setpoint gate)."""

        if isinstance(every, bool) or not isinstance(every, int) or every < 1:
            raise ValueError("slot polling needs a whole number of slots per poll")
        self._poll_port, self._poll_every, self._slot_index = port, every, 0

    def disarm_slot_polls(self) -> None:
        """Stop scheduling polls; those already scheduled still leave and their receipts are still settled."""

        self._poll_every = 0

    @property
    def inflight_nodes(self) -> frozenset[int]:
        return frozenset(setpoint.node_id for setpoint, _deadline in self._inflight.values())

    def has_inflight(self) -> bool:
        return bool(self._inflight)

    def bind(self, pacer: PacerPort | None) -> frozenset[int]:
        """Use ``pacer`` from now on; return nodes whose frames were orphaned.

        Frames queued in a previous pacer can no longer be confirmed. The bus
        that carried them was dropped after a transport failure, which already
        failed the affected axes; the grid restarts with the next stream.
        """

        if pacer is self._pacer:
            return frozenset()
        orphaned = self.inflight_nodes
        self._pacer = pacer
        self._inflight.clear()
        self._cancel_polls(error=False)  # the old pacer's queries are gone with it: no reply is owed
        self._next_deadline_ns = None
        self._last_deadline_ns = None
        return orphaned

    def collect_receipts(self) -> list[FrameReceipt]:
        """Record emitted frames as write attempts; return failed receipts.

        Raises F5PacerError when queued frames can no longer be confirmed (the
        child died, or a receipt is overdue): the axes they belong to would
        otherwise wait forever behind the drain barrier.
        """

        if self._pacer is None:
            return []
        failures: list[FrameReceipt] = []
        for receipt in self._pacer.drain_receipts():
            if receipt.kind == KIND_POLL:
                self._settle_poll(receipt)
                continue
            entry = self._inflight.pop(receipt.frame_id, None)
            if entry is None:
                continue
            setpoint, deadline_ns = entry
            if receipt.status == STATUS_FENCED:
                # Dropped before transmission: like a stale inline setpoint,
                # it produces no attempt.
                continue
            if receipt.status == STATUS_SENT:
                attempt = PositionWriteAttempt(
                    # The attempt is the scheduled emission: it starts at the
                    # deadline and ends when the child's write returned.
                    attempt_started_monotonic_seconds=min(deadline_ns, receipt.write_started_ns) / 1e9,
                    attempt_completed_monotonic_seconds=receipt.write_completed_ns / 1e9,
                    status="success",
                    attempt_duration_ms=max(0, receipt.write_completed_ns - min(deadline_ns, receipt.write_started_ns))
                    / 1e6,
                    write_started_monotonic_seconds=receipt.write_started_ns / 1e9,
                    write_completed_monotonic_seconds=receipt.write_completed_ns / 1e9,
                    can_write_duration_ms=(receipt.write_completed_ns - receipt.write_started_ns) / 1e6,
                    timing_source="can_tx_receipt",
                )
            else:
                failures.append(receipt)
                completed_ns = max(deadline_ns, receipt.write_completed_ns, receipt.write_started_ns)
                attempt = PositionWriteAttempt(
                    attempt_started_monotonic_seconds=deadline_ns / 1e9,
                    attempt_completed_monotonic_seconds=completed_ns / 1e9,
                    status="write_error",
                    attempt_duration_ms=(completed_ns - deadline_ns) / 1e6,
                    error_type="F5PacerError",
                    error_message=f"F5 pacer reported {receipt.status_name} (errno {receipt.error})",
                )
            with self._gate:
                self._runtime.record_write_attempt(setpoint, attempt=attempt)
        if self._inflight and not self._pacer.running:
            raise F5PacerError(errno.EPIPE, "F5 pacer stopped with stream frames still queued")
        oldest_ns = min((deadline for _setpoint, deadline in self._inflight.values()), default=None)
        if oldest_ns is not None and self._clock_ns() - oldest_ns > self._overdue_ns:
            raise F5PacerError(errno.ETIMEDOUT, "F5 pacer receipt is overdue")
        self._cancel_polls(error=True, older_than_ns=self._clock_ns() - self._overdue_ns)
        return failures

    def _settle_poll(self, receipt: FrameReceipt) -> None:
        """What the pacer did with a poll becomes its ticket's fate; never an error of the F5 stream."""

        held = self._inflight_polls.pop(receipt.frame_id, None)
        if held is None or self._poll_port is None:
            return
        try:
            if receipt.status == STATUS_SENT:
                self._poll_port.confirm(held[0], receipt.write_started_ns)
            else:
                self._poll_port.cancel(held[0], error=receipt.status != STATUS_FENCED)
        except Exception:  # polling is best effort and must not fault the F5 stream
            self.poll_counts["errors"] += 1

    def _cancel_polls(self, *, error: bool, older_than_ns: int | None = None) -> None:
        """Cancel tickets of polls that will get no receipt (all of them, or those scheduled before ``older_than_ns``)."""

        polls = self._inflight_polls
        while polls:
            frame_id, (_handle, deadline_ns) = next(iter(polls.items()))
            if older_than_ns is not None and deadline_ns >= older_than_ns:
                return
            self._release_poll(frame_id, error=error)

    def _release_poll(self, frame_id: int, *, error: bool) -> None:
        held = self._inflight_polls.pop(frame_id, None)
        if held is None or self._poll_port is None:
            return
        try:
            self._poll_port.cancel(held[0], error=error)
        except Exception:  # see _settle_poll
            self.poll_counts["errors"] += 1

    def fence_inactive_axes(self) -> frozenset[int]:
        """Fence queued frames of axes that left every streaming state."""

        if self._pacer is None:
            return frozenset()
        fenced = frozenset(
            node_id
            for node_id in self.inflight_nodes
            if self._runtime.state_for_axis(node_id) not in STREAMING_STATES
        )
        for node_id in sorted(fenced):
            self._pacer.fence(node_id)
        return fenced

    def fence_all(self) -> frozenset[int]:
        """Drop every queued frame (power loss); return the affected nodes."""

        self.reset_grid()
        nodes = self.inflight_nodes
        if self._pacer is not None and nodes:
            self._pacer.fence(None)
        return nodes

    def reset_grid(self) -> None:
        """End the current stream: the next one anchors afresh.

        Without this, a stream cut short (power loss, fault) would leave its
        anchor behind and the next path would start by "catching up" on every
        slot since then.
        """

        self._next_deadline_ns = None
        self._disarm_polls_if_idle()

    def _disarm_polls_if_idle(self) -> None:
        """A path's polling ends with its streaming. The gate orders this against ``arm_slot_polls``, which runs under it
        right after the runtime accepted a path: either the path is already in progress here, or the arming follows."""

        if self._poll_every:
            with self._gate:
                if not self._runtime.has_trajectory_in_progress():
                    self._poll_every = 0

    def plan(self, *, period_seconds: float) -> list[PositionSetpoint]:
        """Plan and submit every grid deadline inside the horizon."""

        if self._pacer is None:
            raise RuntimeError("bind a pacer before planning F5 frames")
        if not self._runtime.has_trajectory_in_progress():
            # A new stream (path start, endpoint correction) re-anchors.
            self._next_deadline_ns = None
            self._disarm_polls_if_idle()
            return []
        period_ns = round(period_seconds * 1e9)
        now_ns = self._clock_ns()
        earliest_ns = now_ns + self._margin_ns
        step_ns = period_ns
        if self._next_deadline_ns is None:
            self._next_deadline_ns = earliest_ns
            self._slot_index = 0
            if self._last_deadline_ns is not None:
                self._next_deadline_ns = max(earliest_ns, self._last_deadline_ns + period_ns)
        elif self._next_deadline_ns < earliest_ns:
            # The loop stalled past the horizon: these grid slots are gone.
            missed = math.ceil((earliest_ns - self._next_deadline_ns) / period_ns)
            self._next_deadline_ns += missed * period_ns
            self._slot_index += missed  # the poll cadence follows the grid, not the slots that were planned
            step_ns = (missed + 1) * period_ns
            self.missed_slots += missed
            self._runtime.note_missed_deadline(missed)
        horizon_ns = now_ns + self._plan_ahead_ns
        pending: list[StreamFrame] = []
        planned: list[PositionSetpoint] = []
        try:
            while self._next_deadline_ns <= horizon_ns and self._runtime.has_trajectory_in_progress():
                deadline_ns = self._next_deadline_ns
                # Count the slot first, as the inline loop does: the last step
                # of a path leaves "moving" but still produced this slot's frame.
                self._runtime.note_scheduled_tick()
                with self._gate:
                    setpoints = self._runtime.step(min(MAX_STEP_SECONDS, step_ns / 1e9), now=deadline_ns / 1e9)
                for setpoint in setpoints:
                    frame_id = next(self._frame_ids)
                    self._inflight[frame_id] = (setpoint, deadline_ns)
                    pending.append(StreamFrame(frame_id, setpoint.node_id, deadline_ns, encode_setpoint(setpoint)))
                if self._poll_every and self._slot_index % self._poll_every == 0:
                    pending.extend(self._plan_slot_polls(setpoints, deadline_ns, period_ns))
                self._slot_index += 1
                planned.extend(setpoints)
                self._next_deadline_ns = deadline_ns + period_ns
                step_ns = period_ns
                if pending and pending[0].deadline_ns - self._clock_ns() <= self._urgent_ns:
                    self._submit(pending)
                    pending = []
            if pending:
                self._submit(pending)
                pending = []
        except BaseException:
            # These never reached the pacer: no receipt will ever release
            # them from the drain barrier.
            for frame in pending:
                self._inflight.pop(frame.frame_id, None)
                self._release_poll(frame.frame_id, error=False)
            raise
        return planned

    def _plan_slot_polls(self, setpoints: list[PositionSetpoint], deadline_ns: int, period_ns: int) -> list[StreamFrame]:
        """The slot's polls: one per axis with an F5 frame in it, after all F5 frames. Never raises, never delays an F5."""

        port = self._poll_port
        wire_ns = deadline_ns + F5_PACER_POLL_OFFSET_NS
        polls: list[StreamFrame] = []
        for setpoint in setpoints:
            try:
                reserved = (
                    None
                    if port is None
                    else port.reserve(setpoint.node_id, wire_deadline_ns=wire_ns, next_f5_deadline_ns=deadline_ns + period_ns)
                )
            except Exception:  # a poll that cannot be reserved is skipped; the slot's F5 frames go out regardless
                self.poll_counts["errors"] += 1
                continue
            if reserved is None:
                self.poll_counts["skipped"] += 1
                continue
            handle, payload = reserved
            frame_id = next(self._frame_ids)
            self._inflight_polls[frame_id] = (handle, deadline_ns)
            self.poll_counts["planned"] += 1
            polls.append(StreamFrame(frame_id, setpoint.node_id, wire_ns, payload, KIND_POLL))
        return polls

    def _submit(self, frames: list[StreamFrame]) -> None:
        assert self._pacer is not None
        self._pacer.schedule(frames)
        self._last_deadline_ns = frames[-1].deadline_ns
