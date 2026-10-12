from __future__ import annotations

import errno
import fcntl
import os
import pty
import shutil
import signal
import sys
import termios
import time

import pytest

from gimbalctl.can import f5_pacer
from gimbalctl.can.f5_pacer import F5Pacer
from gimbalctl.can.f5_pacer_constants import (
    FENCE_ALL,
    FENCE_NONE,
    STATUS_ERROR,
    STATUS_EXPIRED,
    STATUS_FENCED,
    STATUS_SENT,
)
from gimbalctl.can.f5_pacer_core import PacerCore
from gimbalctl.can.f5_pacer_protocol import (
    F5PacerError,
    FrameReceipt,
    MessageReader,
    StreamFrame,
    decode_receipts,
    decode_schedule,
    encode_receipts,
    encode_schedule,
    fence_code_for,
)
from gimbalctl.can.f5_pacer_runner import write_all
from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.codec import absolute_motion_command, encode_slcan, parse_slcan, speed_command
from gimbalctl.can.frames import CanFrame
from gimbalctl.can import f5_pacer_runner

# macOS has no B460800; the pty ignores the rate either way.
PORTABLE_BAUD = 230400 if sys.platform == "darwin" else 460800
MS = 1_000_000


def f5_payload(node_id: int, counts: int) -> bytes:
    return encode_slcan(absolute_motion_command(node_id, speed_rpm=120, acceleration=0, counts=counts))


class FakeClock:
    def __init__(self) -> None:
        self.now_ns = 1_000 * MS

    def __call__(self) -> int:
        return self.now_ns


def test_only_motion_frames_fence_their_node_and_broadcasts_fence_everything() -> None:
    assert fence_code_for(1, 0x35) == FENCE_NONE
    assert fence_code_for(2, 0x31) == FENCE_NONE
    assert fence_code_for(1, 0x01) == FENCE_NONE
    assert fence_code_for(1, 0xF5) == 1
    assert fence_code_for(2, 0xF6) == 2
    assert fence_code_for(2, None) == 2
    assert fence_code_for(0, 0xF6) == FENCE_ALL
    assert fence_code_for(0, 0x35) == FENCE_NONE


def test_messages_survive_arbitrary_stream_splits() -> None:
    frames = [StreamFrame(7, 1, 123 * MS, f5_payload(1, 10)), StreamFrame(8, 2, 124 * MS, f5_payload(2, -10))]
    receipts = [FrameReceipt(7, 1, STATUS_SENT, 5, 9), FrameReceipt(8, 2, STATUS_ERROR, 0, 0, errno.EIO)]
    stream = encode_schedule(frames) + encode_receipts(receipts)
    reader = MessageReader()
    bodies: list[bytes] = []
    for index in range(len(stream)):
        bodies.extend(reader.feed(stream[index:index + 1]))
    assert decode_schedule(bodies[0]) == frames
    assert decode_receipts(bodies[1]) == receipts


def test_corrupt_message_length_is_rejected() -> None:
    with pytest.raises(ValueError):
        MessageReader().feed(b"\x00\x00\x00\x00")


def test_core_writes_every_due_frame_once_in_deadline_order() -> None:
    clock = FakeClock()
    writes: list[bytes] = []
    core = PacerCore(writes.append, clock)
    base = clock.now_ns
    frames = [
        StreamFrame(3, 1, base + 4 * MS, f5_payload(1, 3)),
        StreamFrame(1, 1, base + 2 * MS, f5_payload(1, 1)),
        StreamFrame(2, 2, base + 2 * MS, f5_payload(2, 1)),
    ]
    assert core.schedule(frames) == []
    assert core.next_deadline_ns() == base + 2 * MS
    assert core.emit_due() == []
    clock.now_ns = base + 2 * MS
    receipts = core.emit_due()
    # Both axes due at one deadline leave in a single write, submission order.
    assert writes == [f5_payload(1, 1) + f5_payload(2, 1)]
    assert [(r.frame_id, r.status) for r in receipts] == [(1, STATUS_SENT), (2, STATUS_SENT)]
    assert all(r.write_started_ns == base + 2 * MS for r in receipts)
    clock.now_ns = base + 9 * MS
    assert [r.frame_id for r in core.emit_due()] == [3]
    assert core.queued == 0


def test_fence_drops_only_the_named_node_or_everything() -> None:
    clock = FakeClock()
    core = PacerCore(lambda _data: None, clock)
    base = clock.now_ns
    core.schedule([StreamFrame(i, 1 + i % 2, base + i * MS, f5_payload(1 + i % 2, i)) for i in range(1, 7)])
    fenced = core.fence(2)
    assert [(r.frame_id, r.node_id, r.status) for r in fenced] == [(1, 2, STATUS_FENCED), (3, 2, STATUS_FENCED),
                                                                   (5, 2, STATUS_FENCED)]
    assert core.fence(FENCE_NONE) == []
    assert [r.frame_id for r in core.fence(FENCE_ALL)] == [2, 4, 6]
    assert core.queued == 0


def test_write_error_fails_in_flight_and_queued_frames_and_refuses_later_work() -> None:
    clock = FakeClock()

    def broken(_data: bytes) -> None:
        raise OSError(errno.EIO, "adapter unplugged")

    core = PacerCore(broken, clock)
    base = clock.now_ns
    core.schedule([StreamFrame(1, 1, base, f5_payload(1, 1)), StreamFrame(2, 2, base + MS, f5_payload(2, 1))])
    receipts = core.emit_due()
    assert [(r.frame_id, r.status, r.error) for r in receipts] == [(1, STATUS_ERROR, errno.EIO),
                                                                  (2, STATUS_ERROR, errno.EIO)]
    assert core.failed_errno == errno.EIO
    assert [r.status for r in core.schedule([StreamFrame(3, 1, base, b"x")])] == [STATUS_ERROR]
    reply, extra = core.write_now(9, b"t0010\r", fence=FENCE_NONE, not_after_ns=0)
    assert (reply.status, reply.error, extra) == (STATUS_ERROR, errno.EIO, [])


def test_relayed_write_fences_first_and_expires_unwritten_after_its_deadline() -> None:
    clock = FakeClock()
    writes: list[bytes] = []
    core = PacerCore(writes.append, clock)
    base = clock.now_ns
    core.schedule([StreamFrame(1, 1, base + MS, f5_payload(1, 1)), StreamFrame(2, 2, base + MS, f5_payload(2, 1))])
    stop = encode_slcan(speed_command(1, speed_rpm=0))
    reply, fenced = core.write_now(5, stop, fence=1, not_after_ns=base + MS)
    assert reply.status == STATUS_SENT and writes == [stop]
    assert [(r.frame_id, r.status) for r in fenced] == [(1, STATUS_FENCED)]
    clock.now_ns = base + 2 * MS
    reply, fenced = core.write_now(6, stop, fence=FENCE_NONE, not_after_ns=base + MS)
    assert reply.status == STATUS_EXPIRED and fenced == [] and writes == [stop]
    assert [r.frame_id for r in core.emit_due()] == [2]


def test_write_all_finishes_partial_and_blocked_writes(monkeypatch: pytest.MonkeyPatch) -> None:
    written: list[bytes] = []
    script = iter(["block", 3, 100])

    def fake_write(_fd: int, data: memoryview) -> int:
        step = next(script)
        if step == "block":
            raise BlockingIOError
        chunk = bytes(data[:step])
        written.append(chunk)
        return len(chunk)

    monkeypatch.setattr(f5_pacer.os, "write", fake_write)
    monkeypatch.setattr(f5_pacer_runner.select, "select", lambda r, w, x, t: (r, w, x))
    write_all(99, b"t0018F5\r")
    assert b"".join(written) == b"t0018F5\r"


def test_write_all_times_out_instead_of_leaving_a_partial_line(monkeypatch: pytest.MonkeyPatch) -> None:
    def blocked(_fd: int, _data: memoryview) -> int:
        raise BlockingIOError

    monkeypatch.setattr(f5_pacer.os, "write", blocked)
    monkeypatch.setattr(f5_pacer_runner.select, "select", lambda r, w, x, t: ([], [], []))
    with pytest.raises(TimeoutError):
        write_all(99, b"t001\r", timeout_seconds=0.001)


def test_realtime_refusal_is_reported_not_fatal(monkeypatch: pytest.MonkeyPatch) -> None:
    def refuse(*_args: object) -> None:
        raise PermissionError(errno.EPERM, "Operation not permitted")

    monkeypatch.setattr(f5_pacer.os, "sched_setscheduler", refuse, raising=False)
    monkeypatch.setattr(f5_pacer.os, "sched_getscheduler", lambda _pid: 0, raising=False)
    monkeypatch.setattr(f5_pacer.os, "sched_param", lambda priority: priority, raising=False)
    policy, priority, error, note = f5_pacer_runner._set_realtime(30)
    assert (policy, priority, error) == (0, 0, errno.EPERM)
    assert note.startswith("SCHED_FIFO refused")


# --- child process --------------------------------------------------------------------------


class PipeTty:
    """A pipe standing in for the SLCAN tty: the child writes, the test reads."""

    def __init__(self) -> None:
        self.read_fd, self.write_fd = os.pipe()
        os.set_blocking(self.read_fd, False)
        self.data = bytearray()

    def read_until(self, size: int, timeout: float = 2.0) -> bytes:
        deadline = time.monotonic() + timeout
        while len(self.data) < size and time.monotonic() < deadline:
            try:
                chunk = os.read(self.read_fd, 4096)
            except BlockingIOError:
                time.sleep(0.001)
                continue
            self.data.extend(chunk)
        return bytes(self.data)

    def close(self) -> None:
        os.close(self.read_fd)
        os.close(self.write_fd)


@pytest.fixture
def pipe_tty():
    tty = PipeTty()
    try:
        yield tty
    finally:
        tty.close()


@pytest.fixture
def pacer(pipe_tty: PipeTty):
    handle = F5Pacer(pipe_tty.write_fd)
    handle.start()
    try:
        yield handle
    finally:
        handle.close()
        process = handle._process
        assert process is not None and process.poll() is not None


def _receipts_until(pacer: F5Pacer, count: int, timeout: float = 2.0) -> list[FrameReceipt]:
    deadline = time.monotonic() + timeout
    receipts: list[FrameReceipt] = []
    while len(receipts) < count and time.monotonic() < deadline:
        receipts.extend(pacer.drain_receipts())
        time.sleep(0.002)
    return receipts


def test_child_reports_its_scheduling_class(pacer: F5Pacer) -> None:
    status = pacer.status()
    assert status["state"] == "running" and status["pid"] == pacer.pid != os.getpid()
    if hasattr(os, "sched_setscheduler"):
        assert status["sched_policy"] in {"SCHED_FIFO", "SCHED_OTHER"}
    else:
        assert status["sched_policy"] == "SCHED_OTHER"
        assert status["sched_note"] == "platform has no sched_setscheduler"


def test_child_emits_exact_frames_at_their_deadlines(pacer: F5Pacer, pipe_tty: PipeTty) -> None:
    start = time.monotonic_ns() + 30 * MS
    frames = [
        StreamFrame(index * 2 + node_id, node_id, start + index * 2 * MS, f5_payload(node_id, index * 7 * node_id))
        for index in range(40)
        for node_id in (1, 2)
    ]
    pacer.schedule(frames[:40])
    pacer.schedule(frames[40:])
    expected = b"".join(frame.payload for frame in frames)
    assert pipe_tty.read_until(len(expected), timeout=5.0) == expected
    receipts = _receipts_until(pacer, len(frames), timeout=5.0)
    assert [r.frame_id for r in receipts] == [frame.frame_id for frame in frames]
    assert all(r.status == STATUS_SENT for r in receipts)
    deadlines = {frame.frame_id: frame.deadline_ns for frame in frames}
    lateness = sorted(r.write_started_ns - deadlines[r.frame_id] for r in receipts)
    assert lateness[0] >= 0, "a frame left before its deadline"
    # Exact timing is a property of SCHED_FIFO on Lyra (status readback); a
    # loaded test host can preempt the child, so only bound the typical case.
    if pacer.status()["sched_policy"] == "SCHED_FIFO":
        assert lateness[len(lateness) // 2] < 2 * MS
    status = pacer.status()
    assert status["frames_scheduled"] == status["frames_sent"] == 80
    assert status["emission_lateness_samples"] == 80


def test_relayed_motion_frame_fences_only_its_nodes_queue(pacer: F5Pacer, pipe_tty: PipeTty) -> None:
    later = time.monotonic_ns() + 1500 * MS
    pacer.schedule([
        StreamFrame(1, 1, later, f5_payload(1, 1)),
        StreamFrame(2, 2, later, f5_payload(2, 2)),
    ])
    stop = encode_slcan(speed_command(1, speed_rpm=0))
    pacer.relay(stop, 1, 0xF6, time.monotonic() + 2.0)
    receipts = _receipts_until(pacer, 2, timeout=4.0)
    assert [(r.frame_id, r.status) for r in receipts] == [(1, STATUS_FENCED), (2, STATUS_SENT)]
    assert pipe_tty.read_until(len(stop) + len(f5_payload(2, 2))) == stop + f5_payload(2, 2)
    status = pacer.status()
    assert (status["relayed_writes"], status["relayed_fencing_writes"], status["frames_fenced"]) == (1, 1, 1)


def test_relayed_read_keeps_the_stream_queue(pacer: F5Pacer, pipe_tty: PipeTty) -> None:
    later = time.monotonic_ns() + 600 * MS
    pacer.schedule([StreamFrame(1, 1, later, f5_payload(1, 1))])
    poll = encode_slcan(CanFrame(1, bytes([0x35])))
    pacer.relay(poll, 1, 0x35, time.monotonic() + 2.0)
    assert pipe_tty.read_until(len(poll) + len(f5_payload(1, 1))) == poll + f5_payload(1, 1)
    assert [r.status for r in _receipts_until(pacer, 1)] == [STATUS_SENT]


def test_relay_past_its_deadline_is_not_written(pacer: F5Pacer, pipe_tty: PipeTty) -> None:
    with pytest.raises(TimeoutError):
        pacer.relay(encode_slcan(CanFrame(1, bytes([0x35]))), 1, 0x35, time.monotonic() - 0.001)
    assert pipe_tty.read_until(1, timeout=0.05) == b""
    assert pacer.status()["relayed_expired"] == 1


def test_close_drops_queued_frames_and_reaps_the_child(pipe_tty: PipeTty) -> None:
    handle = F5Pacer(pipe_tty.write_fd)
    handle.start()
    handle.schedule([StreamFrame(1, 1, time.monotonic_ns() + 10_000 * MS, f5_payload(1, 1))])
    handle.close()
    assert handle._process is not None and handle._process.returncode == 0
    assert [(r.frame_id, r.status) for r in handle.drain_receipts()] == [(1, STATUS_FENCED)]
    assert pipe_tty.read_until(1, timeout=0.05) == b""
    status = handle.status()
    assert status["state"] == "stopped" and status["last_error"] is None
    with pytest.raises(F5PacerError):
        handle.relay(b"t0011F6\r", 1, 0xF6, time.monotonic() + 2.0)
    handle.close()


def test_child_exits_when_its_parent_disappears(pipe_tty: PipeTty) -> None:
    handle = F5Pacer(pipe_tty.write_fd)
    handle.start()
    process = handle._process
    assert process is not None and handle._socket is not None
    handle._socket.shutdown(2)
    assert process.wait(timeout=2) == 0
    handle.close()


def test_child_ignores_sigterm_until_the_api_closes_it(pacer: F5Pacer, pipe_tty: PipeTty) -> None:
    assert pacer._process is not None
    pacer._process.send_signal(signal.SIGTERM)
    time.sleep(0.1)
    assert pacer._process.poll() is None
    poll = encode_slcan(CanFrame(2, bytes([0x35])))
    pacer.relay(poll, 2, 0x35, time.monotonic() + 2.0)
    assert pipe_tty.read_until(len(poll)) == poll


def test_dead_child_turns_every_write_into_a_transport_error(pacer: F5Pacer) -> None:
    assert pacer._process is not None
    pacer._process.kill()
    pacer._process.wait(timeout=2)
    deadline = time.monotonic() + 2
    while pacer.status()["state"] != "failed" and time.monotonic() < deadline:
        time.sleep(0.005)
    assert pacer.status()["state"] == "failed"
    with pytest.raises(F5PacerError):
        pacer.relay(b"t0011F6\r", 1, 0xF6, time.monotonic() + 2.0)
    with pytest.raises(OSError):
        pacer.schedule([StreamFrame(1, 1, time.monotonic_ns(), f5_payload(1, 1))])


def test_start_failure_is_reported_and_leaves_no_child(pipe_tty: PipeTty) -> None:
    # A child that exits before its hello (e.g. an import error) fails start().
    handle = F5Pacer(pipe_tty.write_fd, python=shutil.which("false") or "/usr/bin/false")
    with pytest.raises(F5PacerError, match="failed to start"):
        handle.start(timeout=5)
    assert handle._process is not None and handle._process.poll() is not None


# --- real SlcanBus over a pty -----------------------------------------------------------------


class PtyMaster:
    def __init__(self, fd: int) -> None:
        self.fd = fd
        self.buffer = bytearray()

    def lines(self, count: int, timeout: float = 2.0) -> list[bytes]:
        deadline = time.monotonic() + timeout
        while self.buffer.count(b"\r") < count and time.monotonic() < deadline:
            try:
                self.buffer.extend(os.read(self.fd, 4096))
            except (BlockingIOError, OSError):
                time.sleep(0.001)
        *complete, rest = bytes(self.buffer).split(b"\r")
        taken = complete[:count]
        consumed = sum(len(line) + 1 for line in taken)
        del self.buffer[:consumed]
        return taken


def test_bus_routes_every_write_through_the_pacer_and_reopens_after_it_closes() -> None:
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    name = os.ttyname(slave)
    tap = PtyMaster(master)
    bus = SlcanBus(name, serial_baud=PORTABLE_BAUD)
    try:
        bus.__enter__()
        assert tap.lines(5) == [b"C", b"S6", b"O", b"V", b"F"]  # setup, then the identity and status probes
        handle = F5Pacer(bus.fileno())
        handle.start()
        try:
            bus.set_tx_route(handle.relay)
            bus.send(speed_command(1, speed_rpm=0), timeout=2.0)
            deadline = time.monotonic_ns() + 20 * MS
            handle.schedule([StreamFrame(1, 2, deadline, f5_payload(2, 42))])
            sent = [parse_slcan(line) for line in tap.lines(2)]
            assert sent[0] == speed_command(1, speed_rpm=0)
            assert sent[1] == absolute_motion_command(2, speed_rpm=120, acceleration=0, counts=42)
        finally:
            bus.set_tx_route(None)
            handle.close()
        bus.close()
        if hasattr(termios, "TIOCNXCL"):
            fcntl.ioctl(slave, termios.TIOCNXCL)  # Linux keeps TIOCEXCL while the pty pair lives
        reopened = SlcanBus(name, serial_baud=PORTABLE_BAUD)
        reopened.__enter__()
        reopened.close()
    finally:
        bus.close()
        os.close(master)
        os.close(slave)
