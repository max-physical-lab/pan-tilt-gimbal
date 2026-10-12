"""Message types and protocol codecs for F5 pacer subprocess communication."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from gimbalctl.can.f5_pacer_constants import (
    FENCE_ALL,
    FENCE_NONE,
    FRAME_KINDS,
    KIND_F5,
    MSG_FENCE,
    MSG_HELLO,
    MSG_RECEIPTS,
    MSG_REPLY,
    MSG_SCHEDULE,
    MSG_SHUTDOWN,
    MSG_WRITE,
    READ_ONLY_OPCODES,
    STATUS_NAMES,
    _FENCE,
    _HELLO,
    _LENGTH,
    _MAX_MESSAGE_BYTES,
    _RECEIPT,
    _RECEIPTS_HEADER,
    _REPLY,
    _SCHEDULE_ENTRY,
    _SCHEDULE_HEADER,
    _SHUTDOWN,
    _WRITE,
)


class F5PacerError(OSError):
    """The pacer cannot transmit; callers treat it like any CAN write failure."""


@dataclass(frozen=True, slots=True)
class StreamFrame:
    frame_id: int
    node_id: int
    deadline_ns: int
    payload: bytes
    kind: int = KIND_F5


@dataclass(frozen=True, slots=True)
class FrameReceipt:
    frame_id: int
    node_id: int
    status: int
    write_started_ns: int
    write_completed_ns: int
    error: int = 0
    kind: int = KIND_F5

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
        if not 1 <= frame.node_id < FENCE_ALL or len(frame.payload) > 0xFF or frame.kind not in FRAME_KINDS:
            raise ValueError("invalid stream frame")
        parts.append(
            _SCHEDULE_ENTRY.pack(frame.frame_id, frame.node_id, frame.kind, frame.deadline_ns, len(frame.payload))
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
                receipt.kind,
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
        frame_id, node_id, kind, deadline_ns, length = _SCHEDULE_ENTRY.unpack_from(body, offset)
        offset += _SCHEDULE_ENTRY.size
        payload = body[offset:offset + length]
        if len(payload) != length:
            raise ValueError("truncated stream frame")
        offset += length
        if kind not in FRAME_KINDS:
            raise ValueError(f"unknown stream frame kind {kind}")
        frames.append(StreamFrame(frame_id, node_id, deadline_ns, payload, kind))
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
