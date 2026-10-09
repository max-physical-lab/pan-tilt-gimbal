"""Capture paired motion feedback through an already-owned SLCAN session."""

from __future__ import annotations

import math
import time
from typing import Any

from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.motion.feedback_cycle import MotionFeedbackCycle, MotionReadbackCycleStatus
from gimbalctl.motion.runtime import PlannedMotionRuntime


def capture_motion_feedback_cycle(
    runtime: PlannedMotionRuntime,
    bus: SlcanBus,
    node_id: int,
    *,
    owner_instance_id: str,
    timeout_seconds: float,
    encoder_timeout_retries: int = 0,
) -> tuple[Any, Any, MotionFeedbackCycle]:
    """Read one fresh 0x31/0x32 pair and retain explicit incomplete attempts.

    ``bus`` is injected from the active monolithic owner context. This helper
    never opens a transport, creates an owner, sends motion, or changes axis
    state. The caller feeds a complete cycle to ``update_feedback`` so the
    controller and the evidence traces share exactly the same cycle identity.
    """

    cycle_id = runtime.next_feedback_cycle_id(node_id)
    cycle_started_ns = time.monotonic_ns()
    coordinate = None
    speed = None
    try:
        coordinate = bus.read_encoder(
            node_id,
            timeout=timeout_seconds,
            retry_timeouts=encoder_timeout_retries,
        )
        speed = bus.read_speed(node_id, timeout=timeout_seconds)
    except (GimbalCanError, OSError, TimeoutError, ValueError) as error:
        runtime.record_feedback_cycle(_cycle_from_read_attempt(
            node_id=node_id,
            read_cycle_id=cycle_id,
            owner_instance_id=owner_instance_id,
            cycle_started_monotonic_ns=cycle_started_ns,
            coordinate=coordinate,
            speed=speed,
            error=f"{type(error).__name__}: {error}",
        ))
        raise

    cycle = _cycle_from_read_attempt(
        node_id=node_id,
        read_cycle_id=cycle_id,
        owner_instance_id=owner_instance_id,
        cycle_started_monotonic_ns=cycle_started_ns,
        coordinate=coordinate,
        speed=speed,
    )
    if cycle.status is not MotionReadbackCycleStatus.COMPLETE:
        runtime.record_feedback_cycle(cycle)
    return coordinate, speed, cycle


def _cycle_from_read_attempt(
    *,
    node_id: int,
    read_cycle_id: int,
    owner_instance_id: str,
    cycle_started_monotonic_ns: int,
    coordinate: Any | None,
    speed: Any | None,
    error: str | None = None,
) -> MotionFeedbackCycle:
    coordinate_frame = None if coordinate is None else getattr(coordinate, "raw_frame", None)
    speed_frame = None if speed is None else getattr(speed, "raw_frame", None)
    encoder_request = _monotonic_ns(
        None if coordinate_frame is None else getattr(coordinate_frame, "request_started_at_monotonic", None)
    )
    encoder_received = _monotonic_ns(
        None if coordinate_frame is None else getattr(coordinate_frame, "received_at_monotonic", None)
    )
    speed_request = _monotonic_ns(
        None if speed_frame is None else getattr(speed_frame, "request_started_at_monotonic", None)
    )
    speed_received = _monotonic_ns(
        None if speed_frame is None else getattr(speed_frame, "received_at_monotonic", None)
    )
    complete = (
        error is None
        and coordinate is not None
        and speed is not None
        and None not in (encoder_request, encoder_received, speed_request, speed_received)
    )
    present = coordinate is not None or speed is not None
    return MotionFeedbackCycle(
        node_id=node_id,
        read_cycle_id=read_cycle_id,
        owner_instance_id=owner_instance_id,
        status=(
            MotionReadbackCycleStatus.COMPLETE
            if complete
            else MotionReadbackCycleStatus.PARTIAL
            if present
            else MotionReadbackCycleStatus.FAILED
        ),
        cycle_started_monotonic_ns=cycle_started_monotonic_ns,
        encoder_request_started_monotonic_ns=encoder_request,
        encoder_received_monotonic_ns=encoder_received,
        coordinate_counts=None if coordinate is None else int(coordinate.axis),
        speed_request_started_monotonic_ns=speed_request,
        speed_received_monotonic_ns=speed_received,
        speed_rpm=None if speed is None else int(speed.rpm),
        error=None if complete else error or "CAN response omitted monotonic source timestamps",
    )


def _monotonic_ns(value: float | None) -> int | None:
    if value is None or isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    if not math.isfinite(float(value)) or value < 0:
        return None
    return int(round(float(value) * 1_000_000_000))
