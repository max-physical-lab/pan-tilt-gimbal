"""Pre-test readiness verification and quiescence confirmation."""

from __future__ import annotations

import json
import time
from typing import Any

from imu_motion.definitions import NODE_ID
from imu_motion.gimbal_api import GimbalApi
from imu_motion.motion_analysis import near_zero_speed


def preflight(api: GimbalApi) -> tuple[dict[str, Any], int]:
    gimbal = api.status()
    if not gimbal.get("motor_power", {}).get("enabled"):
        raise RuntimeError("GPIO17 motor power is off; test will not toggle it")
    axes = {axis.get("node_id"): axis for axis in gimbal.get("axes", [])}
    pan = axes.get(NODE_ID, {})
    if not pan.get("online") or pan.get("can_enabled") is not True or not near_zero_speed(pan.get("speed_rpm")):
        raise RuntimeError(f"Pan must be online, CAN-enabled and stopped: {pan}")
    safety_axis = gimbal.get("safety", {}).get("axes", {}).get("1", {})
    if safety_axis.get("active"):
        raise RuntimeError("Pan already has an active speed lease")
    motion = gimbal.get("safety", {}).get("motion_health", {}).get("1", {})
    sequence = motion.get("command_sequence")
    if not isinstance(sequence, int):
        raise RuntimeError("cannot establish Pan command sequence for conflict detection")
    return gimbal, sequence


def stop_readbacks_confirmed(samples: list[dict[str, Any]]) -> bool:
    """Require a near-zero latest speed and a stable encoder across two reads.

    During deceleration, the previous 0x32 sample can lag by a few RPM even
    after the encoder has stopped changing. The final sample must be near zero
    and both encoder readings must agree; a stale speed value alone is never
    accepted as proof of a stop.
    """
    if len(samples) < 2:
        return False
    previous, latest = samples[-2:]
    previous_rpm = previous.get("rpm")
    latest_rpm = latest.get("rpm")
    previous_count = previous.get("encoder_counts")
    latest_count = latest.get("encoder_counts")
    return (
        isinstance(previous_rpm, int)
        and abs(previous_rpm) <= 3
        and near_zero_speed(latest_rpm)
        and isinstance(previous_count, int)
        and isinstance(latest_count, int)
        and abs(latest_count - previous_count) <= 3
    )


def verify_quiescent(api: GimbalApi, initial: dict[str, Any], expected_sequence: int) -> None:
    axes = {axis.get("node_id"): axis for axis in initial.get("axes", [])}
    first_count = axes[NODE_ID].get("encoder_cumulative_counts")
    counts: list[int] = []
    for _ in range(3):
        time.sleep(0.45)
        state = api.status()
        axis = next(axis for axis in state.get("axes", []) if axis.get("node_id") == NODE_ID)
        if not axis.get("online") or axis.get("can_enabled") is not True or not near_zero_speed(axis.get("speed_rpm")):
            raise RuntimeError(f"Pan is not stationary before test: {axis}")
        motion = state.get("safety", {}).get("motion_health", {}).get("1", {})
        sequence = motion.get("command_sequence")
        if isinstance(sequence, int) and sequence > expected_sequence:
            raise RuntimeError(f"a newer Pan command appeared before the test ({expected_sequence} -> {sequence})")
        count = axis.get("encoder_cumulative_counts")
        if not isinstance(count, int):
            raise RuntimeError("Pan encoder count is unavailable for stationary check")
        counts.append(count)
    if not isinstance(first_count, int) or max([first_count, *counts]) - min([first_count, *counts]) > 3:
        raise RuntimeError(f"Pan encoder moved during stationary check: {[first_count, *counts]}")
    print(json.dumps({"event": "stationary_check_passed", "encoder_counts": [first_count, *counts], "allowed_span_counts": 3}, ensure_ascii=False), flush=True)
