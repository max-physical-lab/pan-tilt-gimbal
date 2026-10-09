"""Auto-return stream configuration and state management."""

from __future__ import annotations

import math
from typing import Callable

from gimbalctl.can.codec import auto_return_command, decode_auto_return_ack
from gimbalctl.can.errors import CanProtocolError, CanTimeout, GimbalCanError
from gimbalctl.can.frames import AutoReturnAckStatus, CanFrame
from gimbalctl.encoder.feedback_models import (
    AUTO_RETURN_DISABLE_DRAIN_SECONDS,
    DEFAULT_AUTO_RETURN_ACK_TIMEOUT_SECONDS,
    ENCODER_PARAMETER_CODE,
)


class EncoderFeedbackAutoReturnMixin:
    """Auto-return configuration and frame routing."""

    def configure_auto_return(
        self,
        node_id: int,
        *,
        period_ms: int,
        timeout: float = DEFAULT_AUTO_RETURN_ACK_TIMEOUT_SECONDS,
        _during_close: bool = False,
    ) -> None:
        """Set the SERVO42D 0x01 interval for raw accumulated encoder 0x35."""

        axis = self._axis_for_node(node_id)
        if isinstance(period_ms, bool) or not isinstance(period_ms, int) or not 0 <= period_ms <= 0xFFFF:
            raise ValueError("period_ms must be an integer from 0 to 65535")
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be positive and finite")
        self._require_running()
        if self._closing and not _during_close:
            raise GimbalCanError("encoder feedback service is closing")

        with self._config_lock:
            with self._condition:
                if self._closing and not _during_close:
                    raise GimbalCanError("encoder feedback service is closing")
                state = self._axis_state[axis]
                if state.pending_poll is not None:
                    state.backpressure_events += 1
                    raise GimbalCanError("cannot configure auto-return while a 0x35 poll is in flight")
                previous_period = state.auto_return_period_ms
                previous_uncertain = state.auto_return_uncertain
                previous_state = state.auto_return_state
                if period_ms > 0:
                    # A lost ACK leaves the driver state uncertain, so close()
                    # must still attempt to disable this stream.
                    state.auto_return_period_ms = period_ms
                    state.auto_return_uncertain = True
                    state.auto_return_state = "uncertain"
                else:
                    # Until a disable ACK arrives, the previous device state
                    # remains unknown or potentially enabled.
                    state.auto_return_state = "uncertain"
            acknowledged_rejection = False
            try:
                replies = self.dispatcher.request_many(
                    auto_return_command(node_id, ENCODER_PARAMETER_CODE, period_ms),
                    expected_code=0x01,
                    timeout=timeout,
                    wait_for_quarantine=period_ms == 0,
                    send_frame=self._send_auto_return_frame,
                )
                if not replies:
                    raise CanTimeout(f"no 0x01 auto-return acknowledgement from CAN ID 0x{node_id:03x}")
                acknowledgement = decode_auto_return_ack(
                    replies[0], expected_code=ENCODER_PARAMETER_CODE
                )
                if acknowledgement is AutoReturnAckStatus.REJECTED:
                    acknowledged_rejection = True
                    raise GimbalCanError(
                        f"SERVO42D rejected encoder auto-return on CAN ID 0x{node_id:03x}"
                    )

            except Exception as error:
                if isinstance(error, CanProtocolError):
                    self.dispatcher.quarantine_response_key(node_id, 0x01)
                with self._condition:
                    state = self._axis_state[axis]
                    if acknowledged_rejection:
                        state.auto_return_period_ms = previous_period
                        state.auto_return_uncertain = (
                            previous_uncertain if period_ms > 0 else True
                        )
                        state.auto_return_state = (
                            previous_state if period_ms > 0 else "uncertain"
                        )
                    elif period_ms == 0:
                        # A failed or rejected disable never proves the prior
                        # stream stopped, even if it was not previously known.
                        state.auto_return_period_ms = previous_period
                        state.auto_return_uncertain = True
                        state.auto_return_state = "uncertain"
                    else:
                        # Timeout, malformed ACK, and transport write errors
                        # all leave the device state uncertain. Retain the
                        # attempted nonzero interval so close() retries disable.
                        state.auto_return_period_ms = period_ms
                        state.auto_return_uncertain = True
                        state.auto_return_state = "uncertain"
                    state.request_errors += 1
                    state.protocol_errors += int(isinstance(error, CanProtocolError))
                    state.last_error = str(error)
                raise
            with self._condition:
                state = self._axis_state[axis]
                state.auto_return_period_ms = period_ms or None
                state.auto_return_uncertain = False
                state.auto_return_state = "enabled" if period_ms > 0 else "disabled"
                if period_ms > 0:
                    # Rate measurements belong to the newly acknowledged
                    # configuration; do not mix them with earlier polling or
                    # a previous auto-return period.
                    state.auto_return_sample_count = 0
                    state.auto_return_last_sample_monotonic = None
                    state.auto_return_periods.clear()
                    state.auto_return_drain_until = 0.0
                else:
                    state.auto_return_drain_until = max(
                        state.auto_return_drain_until,
                        self._monotonic() + AUTO_RETURN_DISABLE_DRAIN_SECONDS,
                    )

    def set_auto_return_frame_sender(
        self,
        sender: Callable[[CanFrame, float], None] | None,
    ) -> None:
        """Route config writes through the owner TX arbiter when one is present."""

        self._auto_return_frame_sender = sender

    def _send_auto_return_frame(self, frame: CanFrame, timeout: float) -> None:
        sender = self._auto_return_frame_sender
        if sender is None:
            self.bus.send(frame, timeout=timeout)
        else:
            sender(frame, timeout)

    def mark_auto_return_unknown(self) -> None:
        """Invalidate device configuration knowledge after GPIO17 goes low."""

        with self._config_lock:
            with self._condition:
                now = self._monotonic()
                for state in self._axis_state.values():
                    if state.pending_poll is not None:
                        state.pending_poll.cancelled = True
                        state.pending_poll = None
                        state.poll_quarantine_until = max(
                            state.poll_quarantine_until,
                            now + self.poll_response_timeout,
                        )
                    state.auto_return_state = "unknown"
                    state.auto_return_period_ms = None
                    state.auto_return_uncertain = True
                    state.auto_return_drain_until = max(
                        state.auto_return_drain_until,
                        now + AUTO_RETURN_DISABLE_DRAIN_SECONDS,
                    )
