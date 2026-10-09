"""Deadline-exact CAN transmission from a dedicated child process.

The monolithic API streams SERVO42D 0xF5 targets from a Python thread that
shares one GIL with the HTTP, status and CAN RX threads. On Lyra
(2026-10-07/08) its 500 Hz frames left at 2, 4 or 6 ms intervals (p90 3.9 ms,
max 9 ms): the loop skipped whole ticks. The drive holds each speed field until
the next frame, so an irregular interval leaves it at a stale speed while the
path accelerates, and replaying those intervals on the bench tripled the
10-40 Hz ripple compared with regular frames.

This module moves the timing off the GIL. The API plans each stream frame a
short horizon ahead on an exact grid and submits it with its deadline; a child
process (own interpreter, ``SCHED_FIFO`` when the unit grants ``LimitRTPRIO``)
sleeps until just before each deadline, spins to it, and writes every frame due
then in one ``os.write``. On Lyra a FIFO child met 2 ms deadlines within 19 us
worst case over 5000 periods, against 1.4 ms in an ordinary process.

The child inherits the API's already-open SLCAN tty (TIOCEXCL and the inode
flock forbid a second open) and is the only writer while attached:
``SlcanBus.send`` relays every other frame through it, so the wire order is one
total order and no two processes can interleave partial SLCAN lines. A relayed
frame that is not a read (anything but 0x00, 0x01, 0x30-0x3F) first drops the
queued stream frames of its node ("fence"), so a stop, disable or zeroing frame
is never followed by an older streamed target. Queued frames are otherwise never
discarded: a planner stop or retarget takes effect with the next planned tick,
after the frames already queued, keeping the commanded motion continuous.

Only the standard library is imported here; the child starts with
``python3 -m gimbalctl.can.f5_pacer`` and must not pay for the motion stack.
"""

from __future__ import annotations

import argparse
import errno
import gc
import heapq
import itertools
import math
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path

# Below the kernel's threaded IRQ handlers (SCHED_FIFO 50), so USB completion
# and timer interrupts still preempt the pacer. The control-runtime release
# drop-in grants exactly this value as LimitRTPRIO.
F5_PACER_SCHED_PRIORITY = 30
# How far ahead the API plans stream frames: the longest API stall the stream
# absorbs without a missed slot, and the extra latency of a planner stop or
# retarget (an emergency F6 stop is not delayed: it fences the queue). Control
# passes stretch to 15-38 ms on Lyra when HTTP/status threads hold the GIL
# (12 and 20 ms horizons both left holes), so 50 ms. Frames planned this far
# ahead are still the trajectory's past; the feedforward lead is independent.
F5_PACER_PLAN_AHEAD_SECONDS = 0.050
# The first frame of a stream is due this long after it is planned.
F5_PACER_FIRST_FRAME_MARGIN_SECONDS = 0.001
# The child stops sleeping this long before a deadline and spins to it.
F5_PACER_SPIN_SECONDS = 0.0002
F5_PACER_START_TIMEOUT_SECONDS = 5.0
F5_PACER_STOP_TIMEOUT_SECONDS = 0.5
# A request the child has not answered this long after its deadline means the
# child is wedged; the parent kills it and fails the transport. The child itself
# refuses a relayed write past its deadline, so a late answer is still correct;
# the grace only has to outlast parent-side stalls (GC pauses and GIL waits of
# 50-60 ms were observed on Lyra) by a wide margin.
F5_PACER_REPLY_GRACE_SECONDS = 1.0
# Upper bound for one complete write in the child (same budget as the API's
# synchronous CAN writes).
F5_PACER_WRITE_TIMEOUT_SECONDS = 0.02
F5_PACER_LATENESS_WINDOW = 2048
F5_PACER_MODULE = "gimbalctl.can.f5_pacer"
_CLOSED_REASON = "pacer closed"

READ_ONLY_OPCODES = frozenset({0x00, 0x01, *range(0x30, 0x40)})

FENCE_NONE = 0
FENCE_ALL = 255

STATUS_SENT = 0
STATUS_FENCED = 1
STATUS_ERROR = 2
STATUS_EXPIRED = 3
STATUS_NAMES = {
    STATUS_SENT: "sent",
    STATUS_FENCED: "fenced",
    STATUS_ERROR: "error",
    STATUS_EXPIRED: "expired",
}

MSG_SCHEDULE = 1
MSG_WRITE = 2
MSG_FENCE = 3
MSG_SHUTDOWN = 4
MSG_HELLO = 101
MSG_RECEIPTS = 102
MSG_REPLY = 103

_LENGTH = struct.Struct("<I")
_TYPE = struct.Struct("<B")
_SCHEDULE_HEADER = struct.Struct("<BH")
_SCHEDULE_ENTRY = struct.Struct("<QBqB")
_WRITE = struct.Struct("<BQBqB")
_FENCE = struct.Struct("<BQB")
_SHUTDOWN = struct.Struct("<BQ")
_HELLO = struct.Struct("<Biiii")
_RECEIPTS_HEADER = struct.Struct("<BH")
_RECEIPT = struct.Struct("<QBBqqi")
_REPLY = struct.Struct("<BQBqqi")
_MAX_MESSAGE_BYTES = 1 << 16


class F5PacerError(OSError):
    """The pacer cannot transmit; callers treat it like any CAN write failure."""


@dataclass(frozen=True, slots=True)
class StreamFrame:
    frame_id: int
    node_id: int
    deadline_ns: int
    payload: bytes


@dataclass(frozen=True, slots=True)
class FrameReceipt:
    frame_id: int
    node_id: int
    status: int
    write_started_ns: int
    write_completed_ns: int
    error: int = 0

    @property
    def status_name(self) -> str:
        return STATUS_NAMES.get(self.status, "unknown")


@dataclass(frozen=True, slots=True)
class WriteReply:
    request_id: int
    status: int
    write_started_ns: int
    write_completed_ns: int
    error: int = 0


def fence_code_for(can_id: int, opcode: int | None) -> int:
    """Return which node's stream a relayed frame must fence, if any."""

    if opcode is not None and opcode in READ_ONLY_OPCODES:
        return FENCE_NONE
    if can_id == 0:
        return FENCE_ALL
    if not 1 <= can_id < FENCE_ALL:
        return FENCE_ALL
    return can_id


def _pack(body: bytes) -> bytes:
    if len(body) > _MAX_MESSAGE_BYTES:
        raise ValueError("pacer message is too large")
    return _LENGTH.pack(len(body)) + body


def encode_schedule(frames: Sequence[StreamFrame]) -> bytes:
    if not 1 <= len(frames) <= 0xFFFF:
        raise ValueError("a schedule message carries 1 to 65535 frames")
    parts = [_SCHEDULE_HEADER.pack(MSG_SCHEDULE, len(frames))]
    for frame in frames:
        if not 1 <= frame.node_id < FENCE_ALL or len(frame.payload) > 0xFF:
            raise ValueError("invalid stream frame")
        parts.append(
            _SCHEDULE_ENTRY.pack(frame.frame_id, frame.node_id, frame.deadline_ns, len(frame.payload))
        )
        parts.append(frame.payload)
    return _pack(b"".join(parts))


def encode_write(request_id: int, payload: bytes, *, fence: int, not_after_ns: int) -> bytes:
    if len(payload) > 0xFF:
        raise ValueError("relayed payload is too large")
    return _pack(_WRITE.pack(MSG_WRITE, request_id, fence, not_after_ns, len(payload)) + payload)


def encode_fence(request_id: int, fence: int) -> bytes:
    return _pack(_FENCE.pack(MSG_FENCE, request_id, fence))


def encode_shutdown(request_id: int) -> bytes:
    return _pack(_SHUTDOWN.pack(MSG_SHUTDOWN, request_id))


def encode_hello(*, pid: int, policy: int, priority: int, sched_errno: int, note: str) -> bytes:
    return _pack(_HELLO.pack(MSG_HELLO, pid, policy, priority, sched_errno) + note.encode("utf-8"))


def encode_receipts(receipts: Sequence[FrameReceipt]) -> bytes:
    parts = [_RECEIPTS_HEADER.pack(MSG_RECEIPTS, len(receipts))]
    for receipt in receipts:
        parts.append(
            _RECEIPT.pack(
                receipt.frame_id,
                receipt.node_id,
                receipt.status,
                receipt.write_started_ns,
                receipt.write_completed_ns,
                receipt.error,
            )
        )
    return _pack(b"".join(parts))


def encode_reply(reply: WriteReply) -> bytes:
    return _pack(
        _REPLY.pack(
            MSG_REPLY,
            reply.request_id,
            reply.status,
            reply.write_started_ns,
            reply.write_completed_ns,
            reply.error,
        )
    )


class MessageReader:
    """Split a byte stream into length-prefixed messages."""

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, data: bytes) -> list[bytes]:
        self._buffer.extend(data)
        messages: list[bytes] = []
        while len(self._buffer) >= _LENGTH.size:
            (length,) = _LENGTH.unpack_from(self._buffer)
            if length == 0 or length > _MAX_MESSAGE_BYTES:
                raise ValueError("corrupt pacer message length")
            end = _LENGTH.size + length
            if len(self._buffer) < end:
                break
            messages.append(bytes(self._buffer[_LENGTH.size:end]))
            del self._buffer[:end]
        return messages


def decode_schedule(body: bytes) -> list[StreamFrame]:
    _type, count = _SCHEDULE_HEADER.unpack_from(body)
    offset = _SCHEDULE_HEADER.size
    frames: list[StreamFrame] = []
    for _ in range(count):
        frame_id, node_id, deadline_ns, length = _SCHEDULE_ENTRY.unpack_from(body, offset)
        offset += _SCHEDULE_ENTRY.size
        payload = body[offset:offset + length]
        if len(payload) != length:
            raise ValueError("truncated stream frame")
        offset += length
        frames.append(StreamFrame(frame_id, node_id, deadline_ns, payload))
    if offset != len(body):
        raise ValueError("trailing bytes in schedule message")
    return frames


def decode_receipts(body: bytes) -> list[FrameReceipt]:
    _type, count = _RECEIPTS_HEADER.unpack_from(body)
    if len(body) != _RECEIPTS_HEADER.size + count * _RECEIPT.size:
        raise ValueError("malformed receipts message")
    return [
        FrameReceipt(*_RECEIPT.unpack_from(body, _RECEIPTS_HEADER.size + index * _RECEIPT.size))
        for index in range(count)
    ]


def write_all(fd: int, data: bytes, *, timeout_seconds: float = F5_PACER_WRITE_TIMEOUT_SECONDS) -> None:
    """Write every byte or raise; never return with a partial SLCAN line.

    No select() precedes the first attempt: on cdc-acm a pending URB makes the
    tty report "not writable" for about one USB frame even though the write
    would be accepted, which would cap the frame rate near 1 kHz.
    """

    deadline = time.monotonic() + timeout_seconds
    view = memoryview(data)
    while view:
        try:
            written = os.write(fd, view)
        except BlockingIOError:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("SLCAN write timed out in the F5 pacer") from None
            select.select([], [fd], [], remaining)
            continue
        if written <= 0:
            raise OSError("SLCAN write returned no progress")
        view = view[written:]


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
        return FrameReceipt(frame.frame_id, frame.node_id, status, started, completed, error)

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


def _set_realtime(priority: int) -> tuple[int, int, int, str]:
    """Return (policy, priority, errno, note) after trying SCHED_FIFO."""

    setter = getattr(os, "sched_setscheduler", None)
    if setter is None:
        return 0, 0, errno.ENOSYS, "platform has no sched_setscheduler"
    try:
        setter(0, os.SCHED_FIFO, os.sched_param(priority))
    except OSError as exc:
        return os.sched_getscheduler(0), 0, exc.errno or errno.EPERM, f"SCHED_FIFO refused: {exc}"
    return os.sched_getscheduler(0), os.sched_getparam(0).sched_priority, 0, "SCHED_FIFO"


def run_child(
    tty_fd: int,
    control: socket.socket,
    *,
    priority: int,
    set_realtime: Callable[[int], tuple[int, int, int, str]] = _set_realtime,
) -> int:
    """Serve one parent until SHUTDOWN or until its socket closes."""

    for signum in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        # systemd signals the whole cgroup on stop; the API still needs this
        # process to stream its stop trajectory and then closes it itself.
        signal.signal(signum, signal.SIG_IGN)
    policy, granted, sched_errno, note = set_realtime(priority)
    gc.disable()
    core = PacerCore(lambda data: write_all(tty_fd, data))
    control.setblocking(True)
    control.sendall(
        encode_hello(pid=os.getpid(), policy=policy, priority=granted, sched_errno=sched_errno, note=note)
    )
    reader = MessageReader()
    spin_ns = int(F5_PACER_SPIN_SECONDS * 1e9)
    while True:
        deadline = core.next_deadline_ns()
        timeout = None if deadline is None else max(0.0, (deadline - time.monotonic_ns() - spin_ns) / 1e9)
        readable, _, _ = select.select([control], [], [], timeout)
        if readable:
            data = control.recv(_MAX_MESSAGE_BYTES)
            if not data:
                return 0
            for body in reader.feed(data):
                kind = body[0]
                if kind == MSG_SCHEDULE:
                    receipts = core.schedule(decode_schedule(body))
                    if receipts:
                        control.sendall(encode_receipts(receipts))
                elif kind == MSG_WRITE:
                    _type, request_id, fence, not_after_ns, length = _WRITE.unpack_from(body)
                    payload = body[_WRITE.size:_WRITE.size + length]
                    reply, receipts = core.write_now(request_id, payload, fence=fence, not_after_ns=not_after_ns)
                    if receipts:
                        control.sendall(encode_receipts(receipts))
                    control.sendall(encode_reply(reply))
                elif kind == MSG_FENCE:
                    _type, request_id, fence = _FENCE.unpack(body)
                    receipts = core.fence(fence)
                    if receipts:
                        control.sendall(encode_receipts(receipts))
                    control.sendall(encode_reply(WriteReply(request_id, STATUS_SENT, 0, 0)))
                elif kind == MSG_SHUTDOWN:
                    _type, request_id = _SHUTDOWN.unpack(body)
                    receipts = core.fence(FENCE_ALL)
                    if receipts:
                        control.sendall(encode_receipts(receipts))
                    control.sendall(encode_reply(WriteReply(request_id, STATUS_SENT, 0, 0)))
                    return 0
                else:
                    raise ValueError(f"unknown pacer message type {kind}")
        deadline = core.next_deadline_ns()
        if deadline is None:
            continue
        if deadline - time.monotonic_ns() > spin_ns:
            continue
        while time.monotonic_ns() < deadline:
            pass
        receipts = core.emit_due()
        if receipts:
            control.sendall(encode_receipts(receipts))


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--tty-fd", type=int, required=True)
    parser.add_argument("--control-fd", type=int, required=True)
    parser.add_argument("--priority", type=int, default=F5_PACER_SCHED_PRIORITY)
    args = parser.parse_args(argv)
    control = socket.socket(fileno=args.control_fd)
    try:
        return run_child(args.tty_fd, control, priority=args.priority)
    except (BrokenPipeError, ConnectionResetError):
        return 0
    finally:
        control.close()
        os.close(args.tty_fd)


class _Pending:
    __slots__ = ("event", "reply")

    def __init__(self) -> None:
        self.event = threading.Event()
        self.reply: WriteReply | None = None


def _percentile(sorted_values: Sequence[int], fraction: float) -> int:
    index = min(len(sorted_values) - 1, max(0, math.ceil(fraction * len(sorted_values)) - 1))
    return sorted_values[index]


class F5Pacer:
    """Parent handle of one pacer child bound to one open SLCAN fd."""

    def __init__(
        self,
        tty_fd: int,
        *,
        priority: int = F5_PACER_SCHED_PRIORITY,
        python: str = sys.executable,
        src_root: Path | None = None,
        popen: Callable[..., subprocess.Popen[bytes]] = subprocess.Popen,
    ) -> None:
        self._tty_fd = tty_fd
        self._priority = priority
        self._python = python
        self._src_root = src_root or Path(__file__).resolve().parents[2]
        self._popen = popen
        self._process: subprocess.Popen[bytes] | None = None
        self._socket: socket.socket | None = None
        self._send_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._request_ids = itertools.count(1)
        self._pending: dict[int, _Pending] = {}
        self._receipts: deque[FrameReceipt] = deque()
        self._hello = threading.Event()
        self._reader: threading.Thread | None = None
        self._dead_reason: str | None = None
        self._closing = False
        self._closed = False
        self.pid: int | None = None
        self.sched_policy: int | None = None
        self.sched_priority: int | None = None
        self.sched_note: str | None = None
        self._counts = {
            "frames_scheduled": 0,
            "frames_sent": 0,
            "frames_fenced": 0,
            "frames_failed": 0,
            "relayed_writes": 0,
            "relayed_fencing_writes": 0,
            "relayed_expired": 0,
        }
        self._lateness_ns: deque[int] = deque(maxlen=F5_PACER_LATENESS_WINDOW)
        self._deadlines: dict[int, int] = {}

    @property
    def running(self) -> bool:
        return self._process is not None and self._dead_reason is None and not self._closed

    def start(self, *, timeout: float = F5_PACER_START_TIMEOUT_SECONDS) -> None:
        parent_socket, child_socket = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        env = dict(os.environ)
        env["PYTHONPATH"] = os.pathsep.join(
            [str(self._src_root), *filter(None, [env.get("PYTHONPATH")])]
        )
        try:
            self._process = self._popen(
                [
                    self._python,
                    "-m",
                    F5_PACER_MODULE,
                    "--tty-fd",
                    str(self._tty_fd),
                    "--control-fd",
                    str(child_socket.fileno()),
                    "--priority",
                    str(self._priority),
                ],
                pass_fds=(self._tty_fd, child_socket.fileno()),
                close_fds=True,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                env=env,
            )
        except BaseException:
            parent_socket.close()
            raise
        finally:
            child_socket.close()
        self._socket = parent_socket
        self.pid = self._process.pid
        self._reader = threading.Thread(target=self._read_loop, name="f5-pacer-rx", daemon=True)
        self._reader.start()
        if not self._hello.wait(timeout) or self._dead_reason is not None:
            reason = self._dead_reason or f"no hello within {timeout:g}s"
            self.close(timeout=0.2)
            raise F5PacerError(errno.EIO, f"F5 pacer failed to start: {reason}")

    def _read_loop(self) -> None:
        reader = MessageReader()
        sock = self._socket
        assert sock is not None
        reason = "pacer control socket closed"
        try:
            while True:
                data = sock.recv(_MAX_MESSAGE_BYTES)
                if not data:
                    break
                for body in reader.feed(data):
                    self._dispatch(body)
        except (OSError, ValueError, struct.error) as exc:
            reason = f"pacer control socket failed: {exc}"
        self._mark_dead(_CLOSED_REASON if self._closing else reason)

    def _dispatch(self, body: bytes) -> None:
        kind = body[0]
        if kind == MSG_RECEIPTS:
            receipts = decode_receipts(body)
            with self._state_lock:
                for receipt in receipts:
                    deadline = self._deadlines.pop(receipt.frame_id, None)
                    if receipt.status == STATUS_SENT:
                        self._counts["frames_sent"] += 1
                        if deadline is not None:
                            self._lateness_ns.append(receipt.write_started_ns - deadline)
                    elif receipt.status == STATUS_FENCED:
                        self._counts["frames_fenced"] += 1
                    else:
                        self._counts["frames_failed"] += 1
                self._receipts.extend(receipts)
        elif kind == MSG_REPLY:
            _type, request_id, status, started, completed, error = _REPLY.unpack(body)
            with self._state_lock:
                pending = self._pending.pop(request_id, None)
            if pending is not None:
                pending.reply = WriteReply(request_id, status, started, completed, error)
                pending.event.set()
        elif kind == MSG_HELLO:
            _type, _pid, policy, priority, _sched_errno = _HELLO.unpack_from(body)
            self.sched_policy = policy
            self.sched_priority = priority
            self.sched_note = body[_HELLO.size:].decode("utf-8", "replace")
            self._hello.set()
        else:
            raise ValueError(f"unknown pacer reply type {kind}")

    def _mark_dead(self, reason: str) -> None:
        with self._state_lock:
            if self._dead_reason is None:
                self._dead_reason = reason
            pending = list(self._pending.values())
            self._pending.clear()
        self._hello.set()
        for item in pending:
            item.event.set()

    def _require_running(self) -> None:
        if self._closed:
            raise F5PacerError(errno.EPIPE, "F5 pacer is closed")
        if self._dead_reason is not None:
            raise F5PacerError(errno.EPIPE, f"F5 pacer is not running: {self._dead_reason}")

    def _send(self, message: bytes) -> None:
        sock = self._socket
        if sock is None:
            raise F5PacerError(errno.EPIPE, "F5 pacer was never started")
        try:
            with self._send_lock:
                sock.sendall(message)
        except OSError as exc:
            self._mark_dead(f"pacer control socket write failed: {exc}")
            raise F5PacerError(errno.EPIPE, f"F5 pacer control write failed: {exc}") from exc

    def schedule(self, frames: Sequence[StreamFrame]) -> None:
        """Queue stream frames for emission at their deadlines (non-blocking)."""

        if not frames:
            return
        self._require_running()
        with self._state_lock:
            for frame in frames:
                self._deadlines[frame.frame_id] = frame.deadline_ns
            self._counts["frames_scheduled"] += len(frames)
        self._send(encode_schedule(frames))

    def _request(self, message_for: Callable[[int], bytes], wait_seconds: float) -> WriteReply:
        self._require_running()
        request_id = next(self._request_ids)
        pending = _Pending()
        with self._state_lock:
            self._pending[request_id] = pending
        self._send(message_for(request_id))
        if not pending.event.wait(wait_seconds):
            with self._state_lock:
                self._pending.pop(request_id, None)
            reason = f"no reply within {wait_seconds * 1000:.0f} ms"
            self._mark_dead(reason)
            self._kill()
            raise F5PacerError(errno.ETIMEDOUT, f"F5 pacer is wedged: {reason}")
        if pending.reply is None:
            raise F5PacerError(errno.EPIPE, f"F5 pacer stopped: {self._dead_reason}")
        return pending.reply

    def relay(self, payload: bytes, can_id: int, opcode: int | None, deadline_monotonic: float) -> None:
        """Transmit one non-stream frame now (``SlcanBus.send`` route).

        Raises TimeoutError when the frame could not start before its
        deadline (it was not written) and F5PacerError for transport failures.
        """

        fence = fence_code_for(can_id, opcode)
        not_after_ns = int(deadline_monotonic * 1e9)
        wait = max(0.0, deadline_monotonic - time.monotonic()) + F5_PACER_REPLY_GRACE_SECONDS
        reply = self._request(
            lambda request_id: encode_write(request_id, payload, fence=fence, not_after_ns=not_after_ns),
            wait,
        )
        with self._state_lock:
            self._counts["relayed_writes"] += 1
            if fence != FENCE_NONE:
                self._counts["relayed_fencing_writes"] += 1
            if reply.status == STATUS_EXPIRED:
                self._counts["relayed_expired"] += 1
        if reply.status == STATUS_EXPIRED:
            raise TimeoutError("SLCAN write deadline expired before the F5 pacer could start it")
        if reply.status != STATUS_SENT:
            raise F5PacerError(reply.error or errno.EIO, "F5 pacer write failed")

    def fence(self, node_id: int | None, *, timeout: float = F5_PACER_REPLY_GRACE_SECONDS) -> None:
        """Drop queued stream frames of one node (``None``: every node)."""

        code = FENCE_ALL if node_id is None else node_id
        self._request(lambda request_id: encode_fence(request_id, code), timeout)

    def drain_receipts(self) -> list[FrameReceipt]:
        with self._state_lock:
            receipts = list(self._receipts)
            self._receipts.clear()
        return receipts

    def status(self) -> dict[str, object]:
        with self._state_lock:
            counts = dict(self._counts)
            lateness = sorted(self._lateness_ns)
            dead_reason = self._dead_reason
        if self._closed:
            state = "stopped"
        elif dead_reason is not None:
            state = "failed"
        elif self._hello.is_set():
            state = "running"
        else:
            state = "starting"
        policy = {0: "SCHED_OTHER", 1: "SCHED_FIFO", 2: "SCHED_RR"}.get(
            self.sched_policy if self.sched_policy is not None else -1, None
        )
        return {
            "state": state,
            "pid": self.pid,
            "sched_policy": policy,
            "sched_priority": self.sched_priority,
            "sched_note": self.sched_note,
            "plan_ahead_ms": F5_PACER_PLAN_AHEAD_SECONDS * 1000.0,
            **counts,
            "emission_lateness_samples": len(lateness),
            "emission_lateness_ms_p50": None if not lateness else round(_percentile(lateness, 0.5) / 1e6, 4),
            "emission_lateness_ms_p99": None if not lateness else round(_percentile(lateness, 0.99) / 1e6, 4),
            "emission_lateness_ms_max": None if not lateness else round(lateness[-1] / 1e6, 4),
            "last_error": None if dead_reason == _CLOSED_REASON else dead_reason,
        }

    def _kill(self) -> None:
        process = self._process
        if process is None or process.poll() is not None:
            return
        try:
            process.kill()
        except OSError:
            return
        try:
            process.wait(timeout=F5_PACER_STOP_TIMEOUT_SECONDS)
        except subprocess.TimeoutExpired:
            pass

    def close(self, *, timeout: float = F5_PACER_STOP_TIMEOUT_SECONDS) -> None:
        """Stop the child and release its inherited tty fd; idempotent."""

        if self._closed:
            return
        self._closing = True
        process = self._process
        if process is not None and self._dead_reason is None:
            try:
                self._request(encode_shutdown, timeout)
            except OSError:
                pass
        self._closed = True
        if process is not None:
            try:
                process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                self._kill()
        sock = self._socket
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()
        if self._reader is not None and self._reader is not threading.current_thread():
            self._reader.join(timeout=timeout)
        self._mark_dead(_CLOSED_REASON)


if __name__ == "__main__":
    sys.exit(main())
