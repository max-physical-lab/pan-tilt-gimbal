"""SlcanBus motion commands and device configuration."""

from __future__ import annotations

from gimbalctl.can.codec import (
    absolute_motion_command,
    motor_enable_command,
    relative_motion_command,
    set_can_id_command,
    set_current_position_zero_command,
    set_mode_command,
    set_response_mode_command,
    speed_command,
    stop_command,
)
from gimbalctl.can.errors import CanTimeout


class SlcanBusMotionMixin:
    """Motion control: move, stop, speed commands."""

    def move_relative(
        self,
        node_id: int,
        *,
        counts: int,
        speed_rpm: int = 30,
        acceleration: int = 32,
        timeout: float = 5.0,
        require_acknowledgement: bool = True,
    ) -> list[int]:
        """Move only after proving that the target ID is unambiguous.

        Pass ``require_acknowledgement=False`` for a drive configured not to
        acknowledge motion commands (0x8C); the caller must then verify motion
        from encoder readback.
        """

        # This read is an intentional safety interlock.  Two drivers sharing an
        # ID would both receive the motion frame.
        self.read_encoder(node_id, timeout=0.6)
        command = relative_motion_command(
            node_id,
            speed_rpm=speed_rpm,
            acceleration=acceleration,
            counts=counts,
        )
        if not require_acknowledgement:
            self.send(command)
            return []
        replies = self.request_many(command, expected_code=0xF4, timeout=timeout)
        statuses = [reply.data[1] for reply in replies if len(reply.data) >= 3]
        if not statuses:
            raise CanTimeout(f"no motion acknowledgement from CAN ID 0x{node_id:03x}")
        return statuses

    def stop(self, node_id: int, *, acceleration: int = 0) -> list[int]:
        command = stop_command(node_id, acceleration=acceleration)
        replies = self.request_many(command, expected_code=0xF4, timeout=1.0)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def set_speed(
        self,
        node_id: int,
        *,
        speed_rpm: int,
        clockwise: bool = False,
        acceleration: int = 64,
        timeout: float = 1.0,
    ) -> list[int]:
        """Run continuously at a signed direction and RPM using 0xF6."""

        command = speed_command(
            node_id,
            speed_rpm=speed_rpm,
            clockwise=clockwise,
            acceleration=acceleration,
        )
        replies = self.request_many(command, expected_code=0xF6, timeout=timeout)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def send_speed(
        self,
        node_id: int,
        *,
        speed_rpm: int,
        clockwise: bool = False,
        acceleration: int = 64,
        write_timeout: float = 1.0,
    ) -> None:
        """Send a continuous-speed command without waiting for its ACK.

        SERVO42D can emit a response with the same CAN ID as the next 0xF6
        command.  High-rate speed streams therefore use a one-way command and
        verify liveness through a separate 0x32 speed readback, matching the
        reference ESP32 implementation.
        """

        command = speed_command(
            node_id,
            speed_rpm=speed_rpm,
            clockwise=clockwise,
            acceleration=acceleration,
        )
        if self._current_receive_owner() is None:
            self._flush_input()
        self.send(command, timeout=write_timeout)

    def send_absolute_position(
        self,
        node_id: int,
        *,
        speed_rpm: int,
        acceleration: int,
        counts: int,
        write_timeout: float = 1.0,
    ) -> None:
        """Send one 0xF5 absolute target without waiting for its same-ID ACK.

        High-rate command streams must not synchronously consume 0xF5 ACKs:
        replies share the motor's CAN ID and can be mistaken for the following
        transaction. Callers should verify motion independently from encoder
        and speed readback. The caller is responsible for confirming that the
        motor's coordinate zero is valid and the target is mechanically safe.
        Preserve queued input here: the control loop demultiplexes 0xF5
        acknowledgements from an in-flight 0x32 speed response immediately
        after each write. Flushing on every setpoint would discard that
        telemetry before it can be read.
        """

        command = absolute_motion_command(
            node_id,
            speed_rpm=speed_rpm,
            acceleration=acceleration,
            counts=counts,
        )
        self.send(command, timeout=write_timeout)


class SlcanBusDeviceControlMixin:
    """Device control: enable, mode, ID, and position operations."""

    def enable(
        self, node_id: int, *, enabled: bool = True, timeout: float = 1.0
    ) -> list[int]:
        command = motor_enable_command(node_id, enabled=enabled)
        replies = self.request_many(command, expected_code=0xF3, timeout=timeout)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def set_current_position_zero(self, node_id: int) -> list[int]:
        command = set_current_position_zero_command(node_id)
        replies = self.request_many(command, expected_code=0x92, timeout=1.0)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def set_can_id(self, node_id: int, new_can_id: int) -> list[int]:
        """Persist a new CAN ID and return the driver's acknowledgement status."""

        command = set_can_id_command(node_id, new_can_id)
        replies = self.request_many(command, expected_code=0x8B, timeout=1.0)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def set_response_mode(
        self, node_id: int, *, acknowledge: bool, report_completion: bool
    ) -> list[int]:
        command = set_response_mode_command(
            node_id, acknowledge=acknowledge, report_completion=report_completion
        )
        replies = self.request_many(command, expected_code=0x8C, timeout=1.0)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]

    def read_response_mode(self, node_id: int, *, timeout: float = 0.25) -> tuple[bool, bool]:
        """Return (acknowledge, report_completion) from the 0x8C parameter."""

        value = self.read_system_parameter(node_id, 0x8C, timeout=timeout)
        return bool(value >> 8), bool(value & 0xFF)

    def set_mode(self, node_id: int, mode: int = 5) -> list[int]:
        command = set_mode_command(node_id, mode=mode)
        replies = self.request_many(command, expected_code=0x82, timeout=1.0)
        return [reply.data[1] for reply in replies if len(reply.data) >= 3]
