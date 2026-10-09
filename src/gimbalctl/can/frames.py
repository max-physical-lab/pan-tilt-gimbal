"""CAN frame and reading types together with the bus defaults they depend on."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


DEFAULT_SERIAL_BAUD = 460800
DEFAULT_CAN_BITRATE = 500_000
DEFAULT_ENCODER_COUNTS_PER_REVOLUTION = 0x4000
DEFAULT_CAN_CHANNEL = "/dev/serial/by-id/usb-Openlight_Labs_CANable2_b158aa7_github.com_normaldotcom_canable2.git_2064337C3630-if00"

CAN_BITRATE_COMMANDS = {
    125_000: "S4",
    250_000: "S5",
    500_000: "S6",
    1_000_000: "S8",
}


class AutoReturnAckStatus(Enum):
    """Status returned after accepting or rejecting a 0x01 configuration."""

    REJECTED = "rejected"
    ACCEPTED = "accepted"


@dataclass(frozen=True)
class CanFrame:
    arbitration_id: int
    data: bytes
    received_at_monotonic: float | None = field(default=None, compare=False)
    request_started_at_monotonic: float | None = field(default=None, compare=False)


@dataclass(frozen=True)
class EncoderReading:
    node_id: int
    axis: int
    raw_frame: CanFrame
    observed_at: float
    request_attempts: int = 1

    @property
    def motor_degrees(self) -> float:
        return self.axis * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION


@dataclass(frozen=True)
class MultiTurnEncoderReading:
    """The 0x30 single-turn absolute value plus MCU-maintained turn carry."""

    node_id: int
    carry: int
    value: int
    raw_frame: CanFrame
    observed_at: float

    @property
    def cumulative_counts(self) -> int:
        return self.carry * DEFAULT_ENCODER_COUNTS_PER_REVOLUTION + self.value

    @property
    def single_turn_degrees(self) -> float:
        return self.value * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION

    @property
    def cumulative_degrees(self) -> float:
        return self.cumulative_counts * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION


@dataclass(frozen=True)
class SpeedReading:
    node_id: int
    rpm: int
    raw_frame: CanFrame
    observed_at: float
