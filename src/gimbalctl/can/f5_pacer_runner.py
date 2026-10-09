"""Subprocess runner and I/O utilities for realtime deadline-driven transmission."""

from __future__ import annotations

import errno
import gc
import os
import select
import signal
import socket
import time
from collections.abc import Callable

from gimbalctl.can.f5_pacer_constants import (
    F5_PACER_SPIN_SECONDS,
    F5_PACER_WRITE_TIMEOUT_SECONDS,
    FENCE_ALL,
    MSG_FENCE,
    MSG_SCHEDULE,
    MSG_SHUTDOWN,
    MSG_WRITE,
    STATUS_SENT,
    _FENCE,
    _MAX_MESSAGE_BYTES,
    _SHUTDOWN,
    _WRITE,
)
from gimbalctl.can.f5_pacer_core import PacerCore
from gimbalctl.can.f5_pacer_protocol import (
    MessageReader,
    WriteReply,
    decode_schedule,
    encode_hello,
    encode_receipts,
    encode_reply,
)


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
