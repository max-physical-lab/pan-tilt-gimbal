"""Position-command write boundary used by the monolithic API.

The API owns scheduling and serialization: callers must hold its
``_position_setpoint_gate`` while invoking :meth:`write_batch`.  This module
owns the per-setpoint generation check, delegation of F5 to the injected
existing-owner transport, and the attempt evidence recorded into the motion
runtime.  It never opens CAN, chooses a CAN owner, acquires API locks, or
decides how a write failure should stop a trajectory.
"""

from __future__ import annotations

import time
from collections.abc import Callable, Iterable

from gimbalctl.can.tx_scheduler import PositionWriteReceipt
from gimbalctl.motion.send_trace import PositionWriteAttempt
from gimbalctl.motion.runtime_model import PositionSetpoint


class PositionCommandWriter:
    """Validate, send, and account for one trajectory tick's F5 attempts."""

    def __init__(
        self,
        *,
        is_current: Callable[[PositionSetpoint], bool],
        send_position: Callable[[object, PositionSetpoint, float], PositionWriteReceipt | None],
        record_attempt: Callable[[PositionSetpoint, PositionWriteAttempt], None],
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        self._is_current = is_current
        self._send_position = send_position
        self._record_attempt = record_attempt
        self._monotonic_ns = monotonic_ns

    def write_batch(
        self,
        bus: object,
        setpoints: Iterable[PositionSetpoint],
        *,
        write_timeout: float,
        successfully_sent_nodes: set[int] | None = None,
        attempted_nodes: set[int] | None = None,
    ) -> set[int]:
        """Write current setpoints and preserve attempt/success axis sets.

        Stale setpoints are skipped without creating an attempt.  A transport
        that cannot provide a TX receipt still produces an attempt envelope,
        with all wire-time fields left null.  Transport failures produce one
        failed-attempt record and propagate unchanged to API orchestration.
        """

        sent_nodes = (
            successfully_sent_nodes
            if successfully_sent_nodes is not None
            else set()
        )
        traced_nodes = attempted_nodes if attempted_nodes is not None else set()
        for setpoint in setpoints:
            if not self._is_current(setpoint):
                continue

            attempt_started_ns = self._monotonic_ns()
            try:
                receipt = self._send_position(bus, setpoint, write_timeout)
            except Exception as exc:
                attempt_completed_ns = self._monotonic_ns()
                self._record_attempt(
                    setpoint,
                    PositionWriteAttempt(
                        attempt_started_monotonic_seconds=attempt_started_ns / 1e9,
                        attempt_completed_monotonic_seconds=attempt_completed_ns / 1e9,
                        status="write_error",
                        attempt_duration_ms=(attempt_completed_ns - attempt_started_ns) / 1e6,
                        timing_source="attempt_envelope",
                        error_type=type(exc).__name__,
                        error_message=str(exc)[:512],
                    ),
                )
                traced_nodes.add(setpoint.node_id)
                raise

            attempt_completed_ns = self._monotonic_ns()
            if receipt is None:
                wire_started_seconds = None
                wire_completed_seconds = None
                can_write_duration_ms = None
                timing_source = "attempt_envelope"
            else:
                wire_started_seconds = receipt.write_started_at_monotonic_ns / 1e9
                wire_completed_seconds = receipt.write_completed_at_monotonic_ns / 1e9
                can_write_duration_ms = receipt.write_duration_ms
                timing_source = "can_tx_receipt"

            self._record_attempt(
                setpoint,
                PositionWriteAttempt(
                    attempt_started_monotonic_seconds=attempt_started_ns / 1e9,
                    attempt_completed_monotonic_seconds=attempt_completed_ns / 1e9,
                    status="success",
                    attempt_duration_ms=(attempt_completed_ns - attempt_started_ns) / 1e6,
                    write_started_monotonic_seconds=wire_started_seconds,
                    write_completed_monotonic_seconds=wire_completed_seconds,
                    can_write_duration_ms=can_write_duration_ms,
                    timing_source=timing_source,
                ),
            )
            traced_nodes.add(setpoint.node_id)
            sent_nodes.add(setpoint.node_id)
        return sent_nodes
