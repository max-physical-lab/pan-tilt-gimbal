"""CAN bus exceptions and error types."""

from __future__ import annotations


class GimbalCanError(RuntimeError):
    """Base class for expected gimbal CAN failures."""


class CanTimeout(GimbalCanError):
    """No matching CAN response arrived before the deadline."""


class CanCollision(GimbalCanError):
    """More than one distinct device answered the same CAN ID."""


class CanProtocolError(GimbalCanError):
    """A frame was malformed or failed its MKS checksum."""


class CanReceiveOwnershipError(GimbalCanError):
    """A caller tried to read CAN while another in-process receiver owns RX."""
