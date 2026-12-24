from __future__ import annotations

import errno
import fcntl
import os
import pty
import shutil
import signal
import socket
import sys
import termios
import time
from collections.abc import Iterator
from contextlib import suppress
from types import SimpleNamespace

import pytest

from gimbalctl.can import f5_pacer
from gimbalctl.can.f5_pacer import F5Pacer
from gimbalctl.can.f5_pacer_constants import (
    FENCE_ALL,
    FENCE_NONE,
    KIND_F5,
    KIND_POLL,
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
from gimbalctl.can.codec import absolute_motion_command, encode_slcan, mks_command, parse_slcan, speed_command
from gimbalctl.can.frames import CanFrame
from gimbalctl.can import f5_pacer_runner

# macOS has no B460800; the pty ignores the rate either way.
PORTABLE_BAUD = 230400 if sys.platform == "darwin" else 460800
MS = 1_000_000
POLL_SECONDS = 0.002


def polls(timeout: float) -> Iterator[None]:
    """Pace a wait and end it after ``timeout`` seconds of polling, counted in polls instead of wall-clock time.

    The job queue SIGSTOPs a whole test for up to minutes when its machine runs short of memory. A wall-clock deadline
    passes meanwhile, and the wait would end before the child could act again.
    """

    for _ in range(round(timeout / POLL_SECONDS)):
        yield
        time.sleep(POLL_SECONDS)


def f5_payload(node_id: int, counts: int) -> bytes:
    return encode_slcan(absolute_motion_command(node_id, speed_rpm=120, acceleration=0, counts=counts))


def poll_payload(node_id: int) -> bytes:
    return encode_slcan(CanFrame(node_id, mks_command(node_id, 0x35)))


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
    frames = [
        StreamFrame(7, 1, 123 * MS, f5_payload(1, 10)),
        StreamFrame(8, 2, 124 * MS, f5_payload(2, -10)),
        StreamFrame(9, 1, 124 * MS, poll_payload(1), KIND_POLL),
    ]
    receipts = [
        FrameReceipt(7, 1, STATUS_SENT, 5, 9),
        FrameReceipt(8, 2, STATUS_ERROR, 0, 0, errno.EIO),
        FrameReceipt(9, 1, STATUS_FENCED, 0, 0, 0, KIND_POLL),
    ]
    stream = encode_schedule(frames) + encode_receipts(receipts)
    reader = MessageReader()
    bodies: list[bytes] = []
    for index in range(len(stream)):
        bodies.extend(reader.feed(stream[index:index + 1]))
    assert decode_schedule(bodies[0]) == frames
    assert decode_receipts(bodies[1]) == receipts


def test_wire_layout_of_a_slot_with_a_poll_is_pinned() -> None:
    """Parent and child ship together, so the layout may change, but never silently: this is the byte-exact format."""

    frames = [StreamFrame(5, 2, 1_000, b"\x01\x02", KIND_F5), StreamFrame(6, 1, -2, b"\xaa", KIND_POLL)]
    assert encode_schedule(frames).hex() == (
        "2c000000"  # length of the body
        "010200"  # MSG_SCHEDULE, two frames
        "0500000000000000" "02" "00" "e803000000000000" "02" "0102"  # frame id, node, kind F5, deadline, payload length, payload
        "0600000000000000" "01" "01" "feffffffffffffff" "01" "aa"  # a poll: kind 1, a negative deadline is legal
    )
    receipts = [FrameReceipt(5, 2, STATUS_SENT, 10, 20, 0, KIND_F5), FrameReceipt(6, 1, STATUS_ERROR, 0, 0, 5, KIND_POLL)]
    assert encode_receipts(receipts).hex() == (
        "41000000"
        "660200"  # MSG_RECEIPTS, two receipts
        "0500000000000000" "02" "00" "0a00000000000000" "1400000000000000" "00000000" "00"  # id, node, status, started, completed, errno, kind
        "0600000000000000" "01" "02" "0000000000000000" "0000000000000000" "05000000" "01"
    )
    assert decode_schedule(encode_schedule(frames)[4:]) == frames
    assert decode_receipts(encode_receipts(receipts)[4:]) == receipts
    with pytest.raises(ValueError):
        encode_schedule([StreamFrame(1, 1, 0, b"x", kind=7)])
    corrupt = bytearray(encode_schedule(frames)[4:])
    corrupt[3 + 8 + 1] = 9  # the first frame's kind byte
    with pytest.raises(ValueError, match="kind"):
        decode_schedule(bytes(corrupt))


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


def slot(first_id: int, deadline: int, counts: int) -> list[StreamFrame]:
    """One F5 slot as the stream submits it: [F5 n1][F5 n2][poll n1][poll n2], one deadline."""

    return [
        StreamFrame(first_id, 1, deadline, f5_payload(1, counts)),
        StreamFrame(first_id + 1, 2, deadline, f5_payload(2, counts)),
        StreamFrame(first_id + 2, 1, deadline, poll_payload(1), KIND_POLL),
        StreamFrame(first_id + 3, 2, deadline, poll_payload(2), KIND_POLL),
    ]


def test_core_writes_a_slots_polls_behind_its_f5_frames_in_the_same_write() -> None:
    clock = FakeClock()
    writes: list[bytes] = []
    core = PacerCore(writes.append, clock)
    base = clock.now_ns
    # The next slot is submitted first and the polls of a slot come after both its F5 frames: submission order within
    # one deadline is the wire order, whatever the heap does with the rest.
    assert core.schedule(slot(10, base + 4 * MS, 2) + slot(1, base + 2 * MS, 1)) == []
    clock.now_ns = base + 2 * MS
    receipts = core.emit_due()
    assert writes == [f5_payload(1, 1) + f5_payload(2, 1) + poll_payload(1) + poll_payload(2)]
    assert [(r.frame_id, r.kind, r.status) for r in receipts] == [
        (1, KIND_F5, STATUS_SENT), (2, KIND_F5, STATUS_SENT), (3, KIND_POLL, STATUS_SENT), (4, KIND_POLL, STATUS_SENT),
    ]
    assert len({r.write_started_ns for r in receipts}) == 1  # one write, one start time for all four
    clock.now_ns = base + 4 * MS
    core.emit_due()
    assert writes[1] == f5_payload(1, 2) + f5_payload(2, 2) + poll_payload(1) + poll_payload(2)


def test_a_poll_with_a_later_offset_leaves_in_its_own_write_after_the_slot() -> None:
    clock = FakeClock()
    writes: list[bytes] = []
    core = PacerCore(writes.append, clock)
    base = clock.now_ns
    frames = slot(1, base + 2 * MS, 1)
    late = [StreamFrame(f.frame_id, f.node_id, f.deadline_ns + MS // 2, f.payload, f.kind) if f.kind == KIND_POLL else f for f in frames]
    core.schedule(late)
    clock.now_ns = base + 2 * MS
    core.emit_due()
    clock.now_ns = base + 2 * MS + MS // 2
    core.emit_due()
    assert writes == [f5_payload(1, 1) + f5_payload(2, 1), poll_payload(1) + poll_payload(2)]


def test_a_fence_takes_the_nodes_polls_with_its_f5_frames_and_reports_their_kind() -> None:
    clock = FakeClock()
    core = PacerCore(lambda _data: None, clock)
    base = clock.now_ns
    core.schedule(slot(1, base + MS, 1))
    fenced = core.fence(1)
    assert [(r.frame_id, r.kind, r.status) for r in fenced] == [(1, KIND_F5, STATUS_FENCED), (3, KIND_POLL, STATUS_FENCED)]
    assert core.queued == 2


def test_a_write_error_fails_the_polls_in_flight_too() -> None:
    clock = FakeClock()

    def broken(_data: bytes) -> None:
        raise OSError(errno.EIO, "adapter unplugged")

    core = PacerCore(broken, clock)
    base = clock.now_ns
    core.schedule(slot(1, base, 1))
    assert [(r.kind, r.status) for r in core.emit_due()] == [
        (KIND_F5, STATUS_ERROR), (KIND_F5, STATUS_ERROR), (KIND_POLL, STATUS_ERROR), (KIND_POLL, STATUS_ERROR),
    ]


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
        for _ in polls(timeout):
            with suppress(BlockingIOError):
                self.data.extend(os.read(self.read_fd, 4096))
            if len(self.data) >= size:
                break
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
    receipts: list[FrameReceipt] = []
    for _ in polls(timeout):
        receipts.extend(pacer.drain_receipts())
        if len(receipts) >= count:
            break
    return receipts


@pytest.mark.parametrize("wait", ["receipts", "pipe", "datagrams", "pty"])
def test_a_stop_of_the_whole_test_does_not_use_up_a_wait(monkeypatch, pipe_tty: PipeTty, wait: str) -> None:
    """The job queue may SIGSTOP a test and its children; what the child does once they continue must still be seen."""

    receipt = FrameReceipt(2, 2, STATUS_SENT, 0, 0)
    arrived: list[FrameReceipt] = []
    datagrams = DatagramTty()
    now = [0.0]

    def sleep(_seconds: float) -> None:
        if not now[0]:  # stopped in the first sleep; the child acts right after both continue
            now[0] = 60.0
            arrived.append(receipt)
            os.write(pipe_tty.write_fd, b"x\r")
            datagrams.child.send(b"x\r")

    monkeypatch.setattr(sys.modules[__name__], "time", SimpleNamespace(monotonic=lambda: now[0], sleep=sleep))
    try:
        if wait == "receipts":
            assert _receipts_until(SimpleNamespace(drain_receipts=lambda: arrived[:]), 1) == [receipt]
        elif wait == "pipe":
            assert pipe_tty.read_until(2) == b"x\r"
        elif wait == "datagrams":
            assert datagrams.datagrams(1) == [b"x\r"]
        else:
            assert PtyMaster(pipe_tty.read_fd).lines(1) == [b"x"]
    finally:
        datagrams.close()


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


class DatagramTty:
    """A datagram socket pair standing in for the tty: every os.write of the child arrives as exactly one datagram."""

    def __init__(self) -> None:
        self.child, self.host = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.host.setblocking(False)

    def datagrams(self, count: int, timeout: float = 5.0) -> list[bytes]:
        got: list[bytes] = []
        for _ in polls(timeout):
            with suppress(BlockingIOError):
                while len(got) < count:
                    got.append(self.host.recv(65536))
            if len(got) >= count:
                break
        return got

    def close(self) -> None:
        self.child.close()
        self.host.close()


def test_child_writes_each_slot_with_its_polls_in_one_os_write_and_counts_them_apart() -> None:
    tty = DatagramTty()
    handle = F5Pacer(tty.child.fileno())
    handle.start()
    try:
        start = time.monotonic_ns() + 200 * MS  # a macOS child wakes from a long sleep up to ~10 ms late: slots this far apart never share a write
        slots = [slot(1 + 4 * index, start + index * 50 * MS, 10 * index) for index in range(6)]
        handle.schedule([frame for one in slots for frame in one][:12])
        handle.schedule([frame for one in slots for frame in one][12:])
        expected = [b"".join(frame.payload for frame in one) for one in slots]
        assert tty.datagrams(len(slots)) == expected  # one write per slot: F5 n1, F5 n2, poll n1, poll n2
        receipts = _receipts_until(handle, 24)
        assert [(r.frame_id, r.kind, r.status) for r in receipts] == [
            (frame.frame_id, frame.kind, STATUS_SENT) for one in slots for frame in one
        ]
        status = handle.status()
        # frames_* stay the F5 stream's own counters (the benchmark checks them against the F5 rows), polls_* are theirs
        assert (status["frames_scheduled"], status["frames_sent"], status["frames_fenced"], status["frames_failed"]) == (12, 12, 0, 0)
        assert (status["polls_scheduled"], status["polls_sent"], status["polls_fenced"], status["polls_failed"]) == (12, 12, 0, 0)
        assert status["emission_lateness_samples"] == 12  # lateness is the F5 stream's too
    finally:
        handle.close()
        tty.close()


def test_a_relayed_motion_frame_fences_the_polls_of_its_node_and_they_are_counted_as_fenced() -> None:
    tty = DatagramTty()
    handle = F5Pacer(tty.child.fileno())
    handle.start()
    try:
        later = time.monotonic_ns() + 1500 * MS
        handle.schedule(slot(1, later, 1))
        handle.relay(encode_slcan(speed_command(1, speed_rpm=0)), 1, 0xF6, time.monotonic() + 2.0)
        receipts = _receipts_until(handle, 4, timeout=4.0)
        assert sorted((r.kind, r.node_id, r.status) for r in receipts) == sorted([
            (KIND_F5, 1, STATUS_FENCED), (KIND_POLL, 1, STATUS_FENCED), (KIND_F5, 2, STATUS_SENT), (KIND_POLL, 2, STATUS_SENT),
        ])
        status = handle.status()
        assert (status["frames_fenced"], status["frames_sent"], status["polls_fenced"], status["polls_sent"]) == (1, 1, 1, 1)
    finally:
        handle.close()
        tty.close()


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
    for _ in polls(2.0):
        if pacer.status()["state"] == "failed":
            break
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
        for _ in polls(timeout):
            if self.buffer.count(b"\r") >= count:
                break
            with suppress(OSError):
                self.buffer.extend(os.read(self.fd, 4096))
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
            # a slot with its polls reaches the adapter as F5 n1, F5 n2, poll n1, poll n2
            deadline = time.monotonic_ns() + 20 * MS
            handle.schedule(slot(10, deadline, 7))
            wire = [parse_slcan(line) for line in tap.lines(4)]
            assert wire == [
                absolute_motion_command(1, speed_rpm=120, acceleration=0, counts=7),
                absolute_motion_command(2, speed_rpm=120, acceleration=0, counts=7),
                CanFrame(1, mks_command(1, 0x35)),
                CanFrame(2, mks_command(2, 0x35)),
            ]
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
