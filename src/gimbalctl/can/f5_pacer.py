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

A scheduled frame is either an F5 setpoint or a slot poll (``KIND_POLL``): the encoder query that rides with a slot's F5
frames, under the same deadline and behind them, so the servos answer only when the host asks and the host stays the only
active talker (no free-running 0x35 auto-return on the same CAN ID). The child treats both alike - one queue, one write per
deadline, fenced together - and reports each with its kind; the parent counts them apart (``frames_*`` stay F5 only,
``polls_*`` are the polls) and the stream (``f5_pacer_stream``) owns their tickets.

Only the standard library is imported here; the child starts with
``python3 -m gimbalctl.can.f5_pacer`` and must not pay for the motion stack.
"""

from __future__ import annotations

import argparse
import errno
import itertools
import math
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from collections.abc import Callable, Sequence
from pathlib import Path

from gimbalctl.can.f5_pacer_constants import (
    F5_PACER_LATENESS_WINDOW,
    F5_PACER_MODULE,
    F5_PACER_PLAN_AHEAD_SECONDS,
    F5_PACER_REPLY_GRACE_SECONDS,
    F5_PACER_SCHED_PRIORITY,
    F5_PACER_START_TIMEOUT_SECONDS,
    F5_PACER_STOP_TIMEOUT_SECONDS,
    FENCE_ALL,
    FENCE_NONE,
    KIND_POLL,
    MSG_HELLO,
    MSG_RECEIPTS,
    MSG_REPLY,
    STATUS_EXPIRED,
    STATUS_FENCED,
    STATUS_SENT,
    _CLOSED_REASON,
    _HELLO,
    _MAX_MESSAGE_BYTES,
    _REPLY,
)
from gimbalctl.can.f5_pacer_protocol import (
    F5PacerError,
    FrameReceipt,
    MessageReader,
    StreamFrame,
    WriteReply,
    decode_receipts,
    encode_fence,
    encode_schedule,
    encode_shutdown,
    encode_write,
    fence_code_for,
)
from gimbalctl.can.f5_pacer_runner import run_child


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


_POLL_COUNTER = {STATUS_SENT: "polls_sent", STATUS_FENCED: "polls_fenced"}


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
            # Slot polls (encoder queries riding with the F5 frames); frames_* above count F5 frames only.
            "polls_scheduled": 0,
            "polls_sent": 0,
            "polls_fenced": 0,
            "polls_failed": 0,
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
                    if receipt.kind == KIND_POLL:
                        self._counts[_POLL_COUNTER.get(receipt.status, "polls_failed")] += 1
                        continue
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
        polls = 0
        with self._state_lock:
            for frame in frames:
                if frame.kind == KIND_POLL:
                    polls += 1
                else:
                    self._deadlines[frame.frame_id] = frame.deadline_ns
            self._counts["frames_scheduled"] += len(frames) - polls
            self._counts["polls_scheduled"] += polls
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
