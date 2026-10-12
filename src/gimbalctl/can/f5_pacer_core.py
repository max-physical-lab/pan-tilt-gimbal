"""Pacer core scheduler: frame queueing and deadline-based transmission logic."""

from __future__ import annotations

import errno
import heapq
import itertools
import time
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass

from gimbalctl.can.f5_pacer_constants import (
    FENCE_ALL,
    FENCE_NONE,
    STATUS_ERROR,
    STATUS_EXPIRED,
    STATUS_FENCED,
    STATUS_SENT,
)
from gimbalctl.can.f5_pacer_protocol import FrameReceipt, StreamFrame, WriteReply


@dataclass(slots=True)
class _Queued:
    deadline_ns: int
    sequence: int
    frame: StreamFrame

    def __lt__(self, other: _Queued) -> bool:
        return (self.deadline_ns, self.sequence) < (other.deadline_ns, other.sequence)


class PacerCore:
    """Deadline queue and write policy of the child, free of process concerns.

    ``write`` performs one complete write; ``clock_ns`` is CLOCK_MONOTONIC.
    After a write error the core is failed: queued frames are reported with
    STATUS_ERROR and every later request is refused, because the tty may hold a
    partial line and only a fresh bus can be trusted again.
    """

    def __init__(self, write: Callable[[bytes], None], clock_ns: Callable[[], int] = time.monotonic_ns) -> None:
        self._write = write
        self._clock_ns = clock_ns
        self._queue: list[_Queued] = []
        self._sequence = itertools.count()
        self.failed_errno: int | None = None

    @property
    def queued(self) -> int:
        return len(self._queue)

    def next_deadline_ns(self) -> int | None:
        return self._queue[0].deadline_ns if self._queue else None

    def _receipt(self, frame: StreamFrame, status: int, started: int = 0, completed: int = 0) -> FrameReceipt:
        error = (self.failed_errno or errno.EIO) if status == STATUS_ERROR else 0
        return FrameReceipt(frame.frame_id, frame.node_id, status, started, completed, error, frame.kind)

    def schedule(self, frames: Iterable[StreamFrame]) -> list[FrameReceipt]:
        if self.failed_errno is not None:
            return [self._receipt(frame, STATUS_ERROR) for frame in frames]
        for frame in frames:
            heapq.heappush(self._queue, _Queued(frame.deadline_ns, next(self._sequence), frame))
        return []

    def fence(self, fence: int) -> list[FrameReceipt]:
        if fence == FENCE_NONE or not self._queue:
            return []
        kept: list[_Queued] = []
        dropped: list[_Queued] = []
        for entry in self._queue:
            if fence == FENCE_ALL or entry.frame.node_id == fence:
                dropped.append(entry)
            else:
                kept.append(entry)
        if not dropped:
            return []
        heapq.heapify(kept)
        self._queue = kept
        dropped.sort()
        return [self._receipt(entry.frame, STATUS_FENCED) for entry in dropped]

    def _fail(self, exc: BaseException, in_flight: Sequence[StreamFrame] = ()) -> list[FrameReceipt]:
        """Enter the failed state; report the frames in flight, then the queue."""

        self.failed_errno = getattr(exc, "errno", None) or errno.EIO
        remaining = [entry.frame for entry in sorted(self._queue)]
        self._queue = []
        return [self._receipt(frame, STATUS_ERROR) for frame in (*in_flight, *remaining)]

    def emit_due(self) -> list[FrameReceipt]:
        """Write every frame whose deadline has passed, in one write."""

        now = self._clock_ns()
        due: list[StreamFrame] = []
        while self._queue and self._queue[0].deadline_ns <= now:
            due.append(heapq.heappop(self._queue).frame)
        if not due:
            return []
        started = self._clock_ns()
        try:
            self._write(b"".join(frame.payload for frame in due))
        except OSError as exc:
            return self._fail(exc, due)
        completed = self._clock_ns()
        return [self._receipt(frame, STATUS_SENT, started, completed) for frame in due]

    def write_now(
        self,
        request_id: int,
        payload: bytes,
        *,
        fence: int,
        not_after_ns: int,
    ) -> tuple[WriteReply, list[FrameReceipt]]:
        """Fence, then write one relayed frame unless its deadline passed."""

        if self.failed_errno is not None:
            return WriteReply(request_id, STATUS_ERROR, 0, 0, self.failed_errno), []
        fenced = self.fence(fence)
        if not_after_ns and self._clock_ns() > not_after_ns:
            return WriteReply(request_id, STATUS_EXPIRED, 0, 0), fenced
        started = self._clock_ns()
        try:
            self._write(payload)
        except OSError as exc:
            failed = self._fail(exc)
            reply = WriteReply(request_id, STATUS_ERROR, started, self._clock_ns(), self.failed_errno or errno.EIO)
            return reply, [*fenced, *failed]
        return WriteReply(request_id, STATUS_SENT, started, self._clock_ns()), fenced
