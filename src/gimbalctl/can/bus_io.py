"""SlcanBus frame I/O, receive ownership and streaming readbacks."""

from __future__ import annotations

import math
import os
import select
import time
from dataclasses import replace

from gimbalctl.can.codec import decode_encoder, decode_speed, encode_slcan, mks_command, parse_slcan
from gimbalctl.can.errors import CanProtocolError, CanReceiveOwnershipError
from gimbalctl.can.frames import CanFrame, EncoderReading, SpeedReading

BELL = b"\x07"
ADAPTER_REPLY_HEADS = frozenset({b"V", b"v", b"N", b"F"})  # answers to the version, serial number and status-flag probes


class AdapterTelemetry:
    """What the SLCAN adapter says besides CAN frames, so that a failure that is otherwise silent leaves a trace.

    A Lawicel adapter answers a rejected command with a lone BELL and a probe with a line of its own. The BELL has no
    carriage return of its own, so it used to swallow the next real frame (the line then began with it and was dropped).
    Counters are written by the single receiving thread and read for status without a lock.
    """

    def __init__(self) -> None:
        self.bell = 0
        self.unknown_lines = 0
        self.replies: dict[str, str] = {}
        self.last_bell_monotonic: float | None = None

    def note_bell(self, count: int) -> None:
        self.bell += count
        self.last_bell_monotonic = time.monotonic()

    def note_reply(self, line: bytes) -> None:
        self.replies[chr(line[0])] = line.decode("ascii", "replace")[:40]

    def snapshot(self) -> dict[str, object]:
        last = self.last_bell_monotonic
        return {
            "bell": self.bell,
            "unknown_lines": self.unknown_lines,
            "replies": dict(self.replies),
            "last_bell_age_seconds": None if last is None else round(max(0.0, time.monotonic() - last), 3),
        }


class SlcanBusFrameIOMixin:
    """Send and receive CAN frames with ownership tracking."""

    def send(
        self,
        frame: CanFrame,
        *,
        timeout: float = 1.0,
        deadline_monotonic: float | None = None,
    ) -> None:
        self._require_open()
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("SLCAN write timeout must be positive and finite")
        if deadline_monotonic is not None and not math.isfinite(deadline_monotonic):
            raise ValueError("SLCAN write deadline must be finite")
        deadline = time.monotonic() + timeout
        if deadline_monotonic is not None:
            deadline = min(deadline, deadline_monotonic)
        lock_timeout = deadline - time.monotonic()
        if lock_timeout <= 0:
            raise TimeoutError("SLCAN write deadline expired before the transmit lock")
        if not self._tx_lock.acquire(timeout=lock_timeout):
            raise TimeoutError("SLCAN write timed out waiting for the transmit lock")
        try:
            if self._tx_route is not None:
                self._tx_route(encode_slcan(frame), frame.arbitration_id, frame.data[0] if frame.data else None, deadline)
                return
            payload = memoryview(encode_slcan(frame))
            while payload:
                remaining = max(0.0, deadline - time.monotonic())
                if not remaining:
                    raise TimeoutError("SLCAN write timed out")
                _, writable, _ = select.select([], [self._fd], [], remaining)
                if not writable:
                    raise TimeoutError("SLCAN write timed out")
                # select() may return at the deadline boundary. Recheck before
                # beginning a fresh write so stale encoder polls are dropped.
                if time.monotonic() >= deadline:
                    raise TimeoutError("SLCAN write timed out")
                try:
                    written = os.write(self._fd, payload)
                except BlockingIOError:
                    continue
                if written <= 0:
                    raise OSError("SLCAN write returned no progress")
                payload = payload[written:]
        finally:
            self._tx_lock.release()

    def receive(self, timeout: float, *, owner: object | None = None) -> CanFrame | None:
        """Read one complete CAN frame, ignoring adapter feedback lines."""

        with self._rx_read_lock:
            self._require_open()
            self._require_receive_owner(owner)
            if not math.isfinite(timeout) or timeout < 0:
                raise ValueError("SLCAN receive timeout must be finite and non-negative")
            deadline = time.monotonic() + timeout
            while True:
                while b"\r" in self._rx:
                    line, _, remainder = self._rx.partition(b"\r")
                    self._rx = bytearray(remainder)
                    line = bytes(line)
                    if line[:1] == BELL:
                        bare = line.lstrip(BELL)
                        self.adapter.note_bell(len(line) - len(bare))
                        line = bare
                    if not line:
                        continue
                    head = line[:1]
                    if head in ADAPTER_REPLY_HEADS:
                        self.adapter.note_reply(line)
                        continue
                    if head == b"T":
                        continue  # extended-ID frames are not part of the MKS protocol
                    if head != b"t":
                        self.adapter.unknown_lines += 1
                        continue
                    try:
                        return replace(
                            parse_slcan(line),
                            received_at_monotonic=time.monotonic(),
                        )
                    except CanProtocolError:
                        continue
                remaining = max(0.0, deadline - time.monotonic())
                readable, _, _ = select.select([self._fd], [], [], remaining)
                if not readable:
                    break
                try:
                    chunk = os.read(self._fd, 4096)
                except BlockingIOError:
                    # A non-blocking serial fd can report readable from select()
                    # and still return EAGAIN if the adapter consumed the byte
                    # between the two syscalls. Treat this as a retryable race,
                    # not as evidence that the CAN bus or motor power failed.
                    if time.monotonic() >= deadline:
                        return None
                    continue
                if chunk:
                    self._rx.extend(chunk)
                elif time.monotonic() >= deadline:
                    return None
            return None

    def claim_receive_owner(self, owner: object) -> None:
        """Reserve frame reads for one in-process dispatcher."""

        if owner is None:
            raise ValueError("receive owner cannot be None")
        with self._rx_read_lock:
            self._require_open()
            with self._rx_owner_lock:
                if self._rx_owner is not None and self._rx_owner is not owner:
                    raise CanReceiveOwnershipError("the SLCAN bus already has a receive owner")
                self._rx_owner = owner

    def release_receive_owner(self, owner: object) -> None:
        """Release a previously claimed receive path."""

        with self._rx_read_lock:
            with self._rx_owner_lock:
                if self._rx_owner is not owner:
                    raise CanReceiveOwnershipError("only the current receiver may release CAN RX")
                self._rx_owner = None

    def _require_receive_owner(self, owner: object | None) -> None:
        with self._rx_owner_lock:
            current = self._rx_owner
        if current is not None and current is not owner:
            raise CanReceiveOwnershipError(
                "CAN RX is owned by the asynchronous dispatcher; route reads through it"
            )
        if current is None and owner is not None:
            raise CanReceiveOwnershipError("the caller does not own CAN RX")


class SlcanBusReadbackMixin:
    """Streaming readback of speed and encoder readings."""

    def start_speed_readback(self, node_id: int, *, write_timeout: float = 0.02) -> float:
        """Start a 0x32 speed request without waiting for the drive response.

        This is for time-sensitive control loops that must keep writing their
        setpoints while telemetry is in flight. The caller must serialize
        access to the bus and allow only one outstanding request at a time.
        Returns the monotonic request time used for its response deadline.
        """

        owner = self._current_receive_owner()
        if owner is not None:
            return owner.start_readback(node_id, expected_code=0x32, write_timeout=write_timeout)
        self._flush_input()
        self.send(CanFrame(node_id, mks_command(node_id, 0x32)), timeout=write_timeout)
        return time.monotonic()

    def poll_speed_readback(self, node_id: int) -> SpeedReading | None:
        """Return an already-arrived 0x32 response, never waiting for CAN."""

        owner = self._current_receive_owner()
        if owner is not None:
            return owner.poll_speed_readback(node_id)

        while True:
            reply = self.receive(0.0)
            if reply is None:
                return None
            if reply.arbitration_id != node_id or not reply.data or reply.data[0] != 0x32:
                continue
            return SpeedReading(
                node_id=node_id,
                rpm=decode_speed(reply),
                raw_frame=reply,
                observed_at=time.time(),
            )

    def start_encoder_readback(self, node_id: int, *, write_timeout: float = 0.02) -> float:
        """Start a 0x31 position request without waiting for its response.

        The caller must serialize this request with other CAN reads and use
        ``poll_encoder_readback`` to collect the response without delaying a
        time-sensitive position-control loop.
        """

        owner = self._current_receive_owner()
        if owner is not None:
            return owner.start_readback(node_id, expected_code=0x31, write_timeout=write_timeout)
        self._flush_input()
        self.send(CanFrame(node_id, mks_command(node_id, 0x31)), timeout=write_timeout)
        return time.monotonic()

    def poll_encoder_readback(self, node_id: int) -> EncoderReading | None:
        """Return an already-arrived 0x31 position response without waiting."""

        owner = self._current_receive_owner()
        if owner is not None:
            return owner.poll_encoder_readback(node_id)

        while True:
            reply = self.receive(0.0)
            if reply is None:
                return None
            if reply.arbitration_id != node_id or not reply.data or reply.data[0] != 0x31:
                continue
            return EncoderReading(
                node_id=node_id,
                axis=decode_encoder(reply),
                raw_frame=reply,
                observed_at=time.time(),
            )
