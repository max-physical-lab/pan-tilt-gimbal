"""SlcanBus request/response readers for encoder, system parameters and speed."""

from __future__ import annotations

import time
from dataclasses import replace

from gimbalctl.can.codec import (
    _validate_reply,
    decode_angle_error,
    decode_enable,
    decode_encoder,
    decode_multi_turn_encoder,
    decode_raw_encoder,
    decode_speed,
    mks_command,
    read_system_parameter_command,
)
from gimbalctl.can.errors import CanCollision, CanProtocolError, CanTimeout
from gimbalctl.can.frames import CanFrame, EncoderReading, MultiTurnEncoderReading, SpeedReading


class SlcanBusEncoderReadersMixin:
    """Encoder reading operations."""

    def read_encoder(
        self,
        node_id: int,
        *,
        timeout: float = 0.6,
        retry_timeouts: int = 0,
    ) -> EncoderReading:
        if isinstance(retry_timeouts, bool) or not isinstance(retry_timeouts, int) or retry_timeouts < 0:
            raise ValueError("encoder timeout retries must be a non-negative integer")
        frame = CanFrame(node_id, mks_command(node_id, 0x31))
        for attempt in range(1, retry_timeouts + 2):
            replies = self.request_many(frame, expected_code=0x31, timeout=timeout, collect_window=0.012)
            unique = {reply.data for reply in replies}
            if not replies:
                if attempt <= retry_timeouts:
                    continue
                raise CanTimeout(f"no encoder response from CAN ID 0x{node_id:03x}")
            if len(unique) > 1:
                values = ", ".join(f"0x{decode_encoder(CanFrame(node_id, data)):012x}" for data in unique)
                raise CanCollision(
                    f"CAN ID 0x{node_id:03x} has {len(unique)} distinct encoder responders: {values}"
                )
            reply = replies[0]
            return EncoderReading(
                node_id=node_id,
                axis=decode_encoder(reply),
                raw_frame=reply,
                observed_at=time.time(),
                request_attempts=attempt,
            )
        raise AssertionError("unreachable encoder retry state")

    def read_multi_turn_encoder(
        self, node_id: int, *, timeout: float = 0.6
    ) -> MultiTurnEncoderReading:
        """Read 0x30: single-turn absolute value plus signed turn carry."""

        frame = CanFrame(node_id, mks_command(node_id, 0x30))
        replies = self.request_many(frame, expected_code=0x30, timeout=timeout, collect_window=0.012)
        unique = {reply.data for reply in replies}
        if not replies:
            raise CanTimeout(f"no multi-turn encoder response from CAN ID 0x{node_id:03x}")
        if len(unique) > 1:
            raise CanCollision(
                f"CAN ID 0x{node_id:03x} has {len(unique)} distinct 0x30 encoder responders"
            )
        reply = replies[0]
        carry, value = decode_multi_turn_encoder(reply)
        return MultiTurnEncoderReading(
            node_id=node_id,
            carry=carry,
            value=value,
            raw_frame=reply,
            observed_at=time.time(),
        )

    def read_raw_encoder(self, node_id: int, *, timeout: float = 0.6) -> EncoderReading:
        """Read 0x35: cumulative encoder value unaffected by 0x92 zeroing."""

        frame = CanFrame(node_id, mks_command(node_id, 0x35))
        replies = self.request_many(frame, expected_code=0x35, timeout=timeout, collect_window=0.012)
        unique = {reply.data for reply in replies}
        if not replies:
            raise CanTimeout(f"no raw encoder response from CAN ID 0x{node_id:03x}")
        if len(unique) > 1:
            raise CanCollision(
                f"CAN ID 0x{node_id:03x} has {len(unique)} distinct 0x35 encoder responders"
            )
        reply = replies[0]
        return EncoderReading(
            node_id=node_id,
            axis=decode_raw_encoder(reply),
            raw_frame=reply,
            observed_at=time.time(),
        )

    def scan_encoder(self, node_id: int, *, timeout: float = 0.25) -> list[EncoderReading]:
        """Return every distinct encoder value observed for one node ID."""

        frame = CanFrame(node_id, mks_command(node_id, 0x31))
        replies = self.request_many(frame, expected_code=0x31, timeout=timeout, collect_window=max(0.012, timeout))
        seen: set[bytes] = set()
        readings: list[EncoderReading] = []
        for reply in replies:
            if reply.data in seen:
                continue
            seen.add(reply.data)
            readings.append(
                EncoderReading(
                    node_id=node_id,
                    axis=decode_encoder(reply),
                    raw_frame=reply,
                    observed_at=time.time(),
                )
            )
        return readings


class SlcanBusSystemReadersMixin:
    """System parameter and status reading operations."""

    def request_many(
        self,
        frame: CanFrame,
        *,
        expected_code: int,
        timeout: float = 0.25,
        collect_window: float = 0.0,
    ) -> list[CanFrame]:
        """Send one request and collect matching replies.

        Normal control/status traffic is latest-oriented: once the first
        valid reply arrives there is no benefit in holding the serial bus for
        the rest of the timeout.  ``collect_window`` is available for the
        explicit collision/discovery paths that need to observe duplicate
        responders.
        """

        owner = self._current_receive_owner()
        if owner is not None:
            return owner.request_many(
                frame,
                expected_code=expected_code,
                timeout=timeout,
                collect_window=collect_window,
                # A synchronous caller waits out an ambiguous earlier request
                # (bounded by its own timeout) instead of failing the motion.
                wait_for_quarantine=True,
            )
        self._flush_input()
        request_started_at = time.monotonic()
        self.send(frame)
        deadline = time.monotonic() + timeout
        replies: list[CanFrame] = []
        first_reply_at: float | None = None
        while time.monotonic() < deadline:
            wait_until = deadline
            if first_reply_at is not None:
                wait_until = min(deadline, first_reply_at + max(0.0, collect_window))
            reply = self.receive(max(0.0, wait_until - time.monotonic()))
            if reply is None:
                break
            if reply.arbitration_id != frame.arbitration_id:
                continue
            if not reply.data or reply.data[0] != expected_code:
                continue
            _validate_reply(reply, expected_code)
            replies.append(replace(
                reply,
                request_started_at_monotonic=request_started_at,
            ))
            if first_reply_at is None:
                first_reply_at = time.monotonic()
                if collect_window <= 0:
                    break
        return replies

    def read_system_parameter(
        self,
        node_id: int,
        parameter_code: int,
        *,
        timeout: float = 0.25,
    ) -> int:
        """Read one unsigned driver parameter through the existing CAN owner.

        MKS system-parameter replies encode their value in one or two bytes.
        An all-0xFF payload denotes an unsupported parameter on older firmware.
        """

        frame = read_system_parameter_command(node_id, parameter_code)
        replies = self.request_many(
            frame,
            expected_code=parameter_code,
            timeout=timeout,
            collect_window=0.012,
        )
        if not replies:
            raise CanTimeout(
                f"no response reading system parameter 0x{parameter_code:02x} "
                f"from CAN ID 0x{node_id:03x}"
            )
        reply = replies[0]
        payload = reply.data[1:-1]
        if len(payload) not in {1, 2}:
            raise CanProtocolError(
                f"system parameter 0x{parameter_code:02x} response must contain one or two value bytes"
            )
        if all(value == 0xFF for value in payload):
            raise CanProtocolError(
                f"system parameter 0x{parameter_code:02x} is unsupported by the driver"
            )
        return int.from_bytes(payload, byteorder="big", signed=False)

    def read_subdivision(self, node_id: int, *, timeout: float = 0.25) -> int:
        """Read and validate the driver's active microstep subdivision."""

        subdivision = self.read_system_parameter(node_id, 0x84, timeout=timeout)
        if not 1 <= subdivision <= 256:
            raise CanProtocolError(
                f"driver returned an invalid subdivision for CAN ID 0x{node_id:03x}: {subdivision}"
            )
        return subdivision

    def read_enable(self, node_id: int, *, timeout: float = 0.6) -> bool:
        """Read 0x3A motor enable state without changing it."""

        frame = CanFrame(node_id, mks_command(node_id, 0x3A))
        replies = self.request_many(frame, expected_code=0x3A, timeout=timeout, collect_window=0.012)
        unique = {reply.data for reply in replies}
        if not replies:
            raise CanTimeout(f"no enable-status response from CAN ID 0x{node_id:03x}")
        if len(unique) > 1:
            raise CanCollision(
                f"CAN ID 0x{node_id:03x} has {len(unique)} distinct enable responders"
            )
        return decode_enable(replies[0])

    def read_angle_error(self, node_id: int, *, timeout: float = 0.6) -> float:
        frame = CanFrame(node_id, mks_command(node_id, 0x39))
        replies = self.request_many(frame, expected_code=0x39, timeout=timeout, collect_window=0.012)
        unique = {reply.data for reply in replies}
        if not replies:
            raise CanTimeout(f"no angle-error response from CAN ID 0x{node_id:03x}")
        if len(unique) > 1:
            raise CanCollision(
                f"CAN ID 0x{node_id:03x} has {len(unique)} distinct angle-error responders"
            )
        return decode_angle_error(replies[0]) * 360.0 / 51200.0


class SlcanBusSpeedReaderMixin:
    """Speed reading operations."""

    def read_speed(
        self,
        node_id: int,
        *,
        timeout: float = 0.6,
        collect_window: float = 0.012,
    ) -> SpeedReading:
        """Read 0x32 real-time speed in signed RPM.

        The default collection window checks for duplicate CAN responders.
        A caller that has already qualified the node can set this to zero for
        a latest-oriented sample without blocking on duplicate collection.
        """

        frame = CanFrame(node_id, mks_command(node_id, 0x32))
        replies = self.request_many(
            frame,
            expected_code=0x32,
            timeout=timeout,
            collect_window=collect_window,
        )
        unique = {reply.data for reply in replies}
        if not replies:
            raise CanTimeout(f"no speed response from CAN ID 0x{node_id:03x}")
        if len(unique) > 1:
            raise CanCollision(
                f"CAN ID 0x{node_id:03x} has {len(unique)} distinct speed responders"
            )
        reply = replies[0]
        return SpeedReading(
            node_id=node_id,
            rpm=decode_speed(reply),
            raw_frame=reply,
            observed_at=time.time(),
        )
