"""Position-mode state for the Pi-local jerk-limited motion controller.

The planner produces platform-space references; this module converts them to
SERVO42D absolute-coordinate setpoints. A reference frame is captured from the
current 0x31 encoder coordinate and never sends the driver's 0x92 zero command,
so selecting position mode does not move or home an axis.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
import threading
import time
from typing import Any

from .axis_calibration import (
    PAN_GEAR_REDUCTION_RATIO,
    TILT_GEAR_REDUCTION_RATIO,
)
from .gimbal_can import DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
from .motion import AxisLimits, JerkLimitedAxisPlanner, MotionIntent, MotionMode


POSITION_UPDATE_RATE_HZ = 100
POSITION_UPDATE_PERIOD_SECONDS = 1.0 / POSITION_UPDATE_RATE_HZ
POSITION_KEEPALIVE_SECONDS = 0.5
POSITION_F5_ACCELERATION = 255
POSITION_SPEED_HEADROOM = 1.2
POSITION_STOP_SPEED_EPSILON_DPS = 0.05
POSITION_SETTLE_VELOCITY_EPSILON_DPS = 0.01
POSITION_SETTLE_ACCELERATION_EPSILON_DPS2 = 0.05
POSITION_SETTLE_JERK_EPSILON_DPS3 = 0.5
# Keep three stable encoder samples, while allowing the 0.17-degree static
# stop residual measured on the attached gimbal; the experiment endpoint guard
# remains tighter than 0.35 degrees.
POSITION_TRACKING_TOLERANCE_DEGREES = 0.20
POSITION_TRACKING_SPEED_TOLERANCE_DPS = 0.25
POSITION_TRACKING_REQUIRED_SAMPLES = 3
POSITION_FEEDBACK_INTERVAL_SECONDS = 0.1

# Angle is expressed in the increasing SERVO42D 0x31 coordinate direction.
# The drive reports positive F6 RPM for CCW while its accumulated encoder count
# increases in the opposite direction.
F6_RPM_TO_COORDINATE_DIRECTION = -1


@dataclass(frozen=True)
class MotionAxisProfile:
    node_id: int
    name: str
    gear_reduction_ratio: float
    limits: AxisLimits

    @property
    def position_counts_per_platform_degree(self) -> float:
        return (
            DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
            * self.gear_reduction_ratio
            / 360.0
        )

    @property
    def position_speed_limit_rpm(self) -> int:
        return max(
            1,
            math.ceil(
                self.limits.max_velocity_dps
                * self.gear_reduction_ratio
                / 6.0
                * POSITION_SPEED_HEADROOM
            ),
        )

    def target_coordinate(self, reference_counts: int, position_deg: float) -> int:
        return reference_counts + round(
            position_deg * self.position_counts_per_platform_degree
        )


MOTION_AXIS_PROFILES = {
    1: MotionAxisProfile(
        node_id=1,
        name="Pan / 水平",
        gear_reduction_ratio=PAN_GEAR_REDUCTION_RATIO,
        limits=AxisLimits(
            max_velocity_dps=15.0,
            max_acceleration_dps2=20.0,
            max_jerk_dps3=80.0,
            minimum_angle_deg=-90.0,
            maximum_angle_deg=90.0,
        ),
    ),
    2: MotionAxisProfile(
        node_id=2,
        name="Tilt / 垂直",
        gear_reduction_ratio=TILT_GEAR_REDUCTION_RATIO,
        limits=AxisLimits(
            max_velocity_dps=15.0,
            max_acceleration_dps2=20.0,
            max_jerk_dps3=80.0,
            # Tilt has no mechanical home or turn limit. Its position range is
            # derived at reference capture from the signed 24-bit F5 counter.
            minimum_angle_deg=None,
            maximum_angle_deg=None,
        ),
    ),
}


@dataclass(frozen=True)
class PositionSetpoint:
    node_id: int
    target_coordinate_counts: int
    speed_limit_rpm: int
    acceleration: int
    generation: int
    mode: MotionMode
    position_deg: float
    velocity_dps: float


@dataclass
class _AxisMotionState:
    profile: MotionAxisProfile
    limits: AxisLimits | None = None
    planner: JerkLimitedAxisPlanner | None = None
    reference_coordinate_counts: int | None = None
    state: str = "speed"
    target_deg: float | None = None
    intent_sequence: int = 0
    generation: int = 0
    last_reference: Any | None = None
    last_sent_coordinate_counts: int | None = None
    last_sent_at: float = 0.0
    send_times: deque[float] = field(default_factory=lambda: deque(maxlen=256))
    sent_trace: deque[dict[str, Any]] = field(default_factory=lambda: deque(maxlen=8192))
    trace_sequence: int = 0
    trace_dropped: int = 0
    command_count: int = 0
    busy_ticks: int = 0
    missed_deadlines: int = 0
    write_error: str | None = None
    tracking_error_degrees: float | None = None
    tracking_speed_dps: float | None = None
    tracking_samples: int = 0
    last_feedback_at: float = 0.0


class PlannedMotionRuntime:
    """Thread-safe planner state; the API's one CAN owner performs each write."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._axes = {
            node_id: _AxisMotionState(profile, limits=profile.limits)
            for node_id, profile in MOTION_AXIS_PROFILES.items()
        }

    @staticmethod
    def _axis(node_id: int) -> None:
        if node_id not in MOTION_AXIS_PROFILES:
            raise ValueError(f"unknown gimbal axis ID: {node_id}")

    def capture_reference(
        self,
        node_id: int,
        *,
        coordinate_counts: int,
        speed_rpm: int,
        minimum_angle_deg: float | None = None,
        maximum_angle_deg: float | None = None,
        now: float | None = None,
    ) -> dict[str, Any]:
        """Capture current coordinates, then jerk-limit any low-speed handoff."""

        self._axis(node_id)
        if isinstance(coordinate_counts, bool) or not isinstance(coordinate_counts, int):
            raise ValueError("encoder coordinate must be an integer count")
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int):
            raise ValueError("measured motor speed must be an integer RPM")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")

        with self._lock:
            state = self._axes[node_id]
            if state.state in {"moving", "stopping", "fault"}:
                raise ValueError(f"cannot capture a position reference while axis is {state.state}")
            profile = state.profile
            base_limits = profile.limits
            if minimum_angle_deg is None and maximum_angle_deg is None:
                if base_limits.minimum_angle_deg is not None:
                    minimum = base_limits.minimum_angle_deg
                    maximum = base_limits.maximum_angle_deg
                else:
                    minimum, maximum = self._f5_relative_range(profile, coordinate_counts)
            else:
                minimum = (
                    base_limits.minimum_angle_deg
                    if minimum_angle_deg is None
                    else self._finite_angle(minimum_angle_deg, "minimum_angle_deg")
                )
                maximum = (
                    base_limits.maximum_angle_deg
                    if maximum_angle_deg is None
                    else self._finite_angle(maximum_angle_deg, "maximum_angle_deg")
                )
            if minimum is None or maximum is None:
                raise ValueError("bounded position limits are required")
            if minimum >= maximum:
                raise ValueError("minimum_angle_deg must be less than maximum_angle_deg")
            if (
                base_limits.minimum_angle_deg is not None
                and minimum < base_limits.minimum_angle_deg
            ) or (
                base_limits.maximum_angle_deg is not None
                and maximum > base_limits.maximum_angle_deg
            ):
                raise ValueError("requested motion range exceeds the configured axis envelope")
            limits = AxisLimits(
                max_velocity_dps=base_limits.max_velocity_dps,
                max_acceleration_dps2=base_limits.max_acceleration_dps2,
                max_jerk_dps3=base_limits.max_jerk_dps3,
                minimum_angle_deg=minimum,
                maximum_angle_deg=maximum,
            )
            limits.validate_angle(0.0)
            for endpoint in (minimum, maximum):
                endpoint_counts = profile.target_coordinate(coordinate_counts, endpoint)
                if not -(1 << 23) < endpoint_counts < (1 << 23):
                    raise ValueError(
                        "the captured reference and motion range do not fit the signed 24-bit F5 coordinate"
                    )
            velocity_dps = (
                F6_RPM_TO_COORDINATE_DIRECTION
                * speed_rpm
                * 6.0
                / profile.gear_reduction_ratio
            )
            if abs(velocity_dps) > profile.limits.max_velocity_dps:
                raise ValueError(
                    "measured speed exceeds the planned-position handoff limit; "
                    "reduce speed and retry"
                )

            state.generation += 1
            state.intent_sequence = 0
            state.reference_coordinate_counts = coordinate_counts
            state.limits = limits
            state.target_deg = 0.0
            state.write_error = None
            state.last_sent_coordinate_counts = coordinate_counts
            state.last_sent_at = now
            state.command_count = 0
            state.busy_ticks = 0
            state.missed_deadlines = 0
            state.send_times.clear()
            state.sent_trace.clear()
            state.trace_sequence = 0
            state.trace_dropped = 0
            state.tracking_error_degrees = None
            state.tracking_speed_dps = None
            state.tracking_samples = 0
            state.last_feedback_at = 0.0
            state.planner = JerkLimitedAxisPlanner(
                limits,
                initial_position_deg=0.0,
                initial_velocity_dps=velocity_dps,
            )
            if abs(velocity_dps) <= POSITION_STOP_SPEED_EPSILON_DPS:
                state.state = "ready"
                state.last_reference = None
            else:
                state.intent_sequence = 1
                state.planner.apply(
                    MotionIntent(
                        node_id,
                        state.intent_sequence,
                        "mode-transition",
                        MotionMode.STOP,
                        0.0,
                        1.0,
                    ),
                    received_at=now,
                )
                state.state = "stopping"
                state.last_reference = None
            return self._snapshot_axis(state, now)

    @staticmethod
    def _f5_relative_range(profile: MotionAxisProfile, coordinate_counts: int) -> tuple[float, float]:
        """Return whole-degree limits whose rounded F5 targets stay signed-24-bit."""

        f5_limit = (1 << 23) - 1
        counts_per_degree = profile.position_counts_per_platform_degree
        minimum = math.ceil((-f5_limit - coordinate_counts) / counts_per_degree)
        maximum = math.floor((f5_limit - coordinate_counts) / counts_per_degree)
        if minimum > 0 or maximum < 0 or minimum >= maximum:
            raise ValueError("captured F5 coordinate leaves no usable Tilt rotation range")
        return float(minimum), float(maximum)

    def set_target(
        self,
        node_id: int,
        target_deg: float,
        *,
        now: float | None = None,
    ) -> dict[str, Any]:
        self._axis(node_id)
        if isinstance(target_deg, bool) or not isinstance(target_deg, (int, float)):
            raise ValueError("target_degrees must be a number")
        target = float(target_deg)
        if not math.isfinite(target):
            raise ValueError("target_degrees must be finite")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")

        with self._lock:
            state = self._axes[node_id]
            if state.planner is None or state.reference_coordinate_counts is None:
                raise ValueError("capture the current position reference first")
            if state.state in {"stopping", "settling"}:
                raise ValueError("axis is still settling; wait for the planned move to finish")
            if state.state == "fault":
                raise ValueError("position controller is faulted; inspect CAN state before retrying")
            assert state.limits is not None
            state.limits.validate_angle(target)
            state.intent_sequence += 1
            state.generation += 1
            state.planner.apply(
                MotionIntent(
                    node_id,
                    state.intent_sequence,
                    "operator-panel",
                    MotionMode.ANGLE,
                    target,
                    10.0,
                ),
                received_at=now,
            )
            state.state = "moving"
            state.target_deg = target
            state.write_error = None
            state.tracking_error_degrees = None
            state.tracking_speed_dps = None
            state.tracking_samples = 0
            return self._snapshot_axis(state, now)

    def request_stop(self, node_id: int, *, now: float | None = None) -> dict[str, Any]:
        self._axis(node_id)
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            state = self._axes[node_id]
            if state.planner is None or state.state in {"speed", "fault"}:
                return self._snapshot_axis(state, now)
            if state.state == "stopping":
                return self._snapshot_axis(state, now)
            if state.state in {"ready", "settled"}:
                state.state = "settled"
                state.target_deg = state.last_reference.position_deg if state.last_reference else 0.0
                return self._snapshot_axis(state, now)
            state.intent_sequence += 1
            state.generation += 1
            position = state.last_reference.position_deg if state.last_reference else 0.0
            state.planner.apply(
                MotionIntent(
                    node_id,
                    state.intent_sequence,
                    "operator-stop",
                    MotionMode.STOP,
                    0.0,
                    1.0,
                ),
                received_at=now,
            )
            state.state = "stopping"
            state.target_deg = position
            return self._snapshot_axis(state, now)

    def release_reference(self, node_id: int, *, now: float | None = None) -> dict[str, Any]:
        self._axis(node_id)
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            state = self._axes[node_id]
            if state.state in {"moving", "stopping", "settling"}:
                return {"released": False, **self._snapshot_axis(state, now)}
            if state.state == "fault":
                raise ValueError("position controller fault must be resolved before release")
            state.generation += 1
            state.planner = None
            state.reference_coordinate_counts = None
            state.limits = state.profile.limits
            state.state = "speed"
            state.target_deg = None
            state.last_reference = None
            state.last_sent_coordinate_counts = None
            state.write_error = None
            return {"released": True, **self._snapshot_axis(state, now)}

    def step(self, dt_seconds: float, *, now: float | None = None) -> list[PositionSetpoint]:
        if not math.isfinite(dt_seconds) or dt_seconds <= 0:
            raise ValueError("dt_seconds must be finite and positive")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        outputs: list[PositionSetpoint] = []
        with self._lock:
            for state in self._axes.values():
                if state.state not in {"moving", "stopping"} or state.planner is None:
                    continue
                reference = state.planner.step(dt_seconds, now=now)
                state.last_reference = reference
                target_coordinate = state.profile.target_coordinate(
                    state.reference_coordinate_counts or 0,
                    reference.position_deg,
                )
                if not -(1 << 23) < target_coordinate < (1 << 23):
                    state.state = "fault"
                    state.generation += 1
                    state.write_error = "F5 target exceeds the signed 24-bit coordinate range"
                    continue
                outputs.append(
                    PositionSetpoint(
                        node_id=state.profile.node_id,
                        target_coordinate_counts=target_coordinate,
                        speed_limit_rpm=state.profile.position_speed_limit_rpm,
                        acceleration=POSITION_F5_ACCELERATION,
                        generation=state.generation,
                        mode=reference.active_mode,
                        position_deg=reference.position_deg,
                        velocity_dps=reference.velocity_dps,
                    )
                )
                if self._reference_is_settled(reference):
                    state.state = "settling"
                    state.target_deg = reference.position_deg
        return outputs

    @staticmethod
    def _reference_is_settled(reference: Any) -> bool:
        return (
            reference.trajectory_remaining_seconds <= 1e-9
            and abs(reference.velocity_dps) <= POSITION_SETTLE_VELOCITY_EPSILON_DPS
            and abs(reference.acceleration_dps2) <= POSITION_SETTLE_ACCELERATION_EPSILON_DPS2
            and abs(reference.jerk_dps3) <= POSITION_SETTLE_JERK_EPSILON_DPS3
        )

    def is_current(self, setpoint: PositionSetpoint) -> bool:
        with self._lock:
            state = self._axes[setpoint.node_id]
            return (
                state.generation == setpoint.generation
                and state.state in {"moving", "stopping", "settling", "settled"}
            )

    def hold_setpoint(self, node_id: int) -> PositionSetpoint | None:
        """Return the last trajectory endpoint while waiting for encoder feedback."""

        self._axis(node_id)
        with self._lock:
            state = self._axes[node_id]
            if (
                state.state not in {"settling", "settled"}
                or state.last_reference is None
                or state.reference_coordinate_counts is None
            ):
                return None
            return PositionSetpoint(
                node_id=node_id,
                target_coordinate_counts=state.profile.target_coordinate(
                    state.reference_coordinate_counts,
                    state.last_reference.position_deg,
                ),
                speed_limit_rpm=state.profile.position_speed_limit_rpm,
                acceleration=POSITION_F5_ACCELERATION,
                generation=state.generation,
                mode=state.last_reference.active_mode,
                position_deg=state.last_reference.position_deg,
                velocity_dps=state.last_reference.velocity_dps,
            )

    def update_feedback(
        self,
        node_id: int,
        *,
        coordinate_counts: int,
        speed_rpm: int,
        now: float | None = None,
    ) -> dict[str, Any]:
        """Confirm a commanded endpoint against encoder and speed readback."""

        self._axis(node_id)
        if isinstance(coordinate_counts, bool) or not isinstance(coordinate_counts, int):
            raise ValueError("encoder coordinate must be an integer count")
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int):
            raise ValueError("measured motor speed must be an integer RPM")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            state = self._axes[node_id]
            if state.state not in {"settling", "settled"} or state.last_reference is None:
                return self._snapshot_axis(state, now)
            assert state.reference_coordinate_counts is not None
            target_counts = state.profile.target_coordinate(
                state.reference_coordinate_counts,
                state.last_reference.position_deg,
            )
            error_degrees = (
                target_counts - coordinate_counts
            ) / state.profile.position_counts_per_platform_degree
            speed_dps = (
                F6_RPM_TO_COORDINATE_DIRECTION
                * speed_rpm
                * 6.0
                / state.profile.gear_reduction_ratio
            )
            state.tracking_error_degrees = error_degrees
            state.tracking_speed_dps = speed_dps
            state.last_feedback_at = now
            if (
                abs(error_degrees) <= POSITION_TRACKING_TOLERANCE_DEGREES
                and abs(speed_dps) <= POSITION_TRACKING_SPEED_TOLERANCE_DPS
            ):
                state.tracking_samples += 1
                if state.tracking_samples >= POSITION_TRACKING_REQUIRED_SAMPLES:
                    state.state = "settled"
            else:
                state.tracking_samples = 0
                state.state = "settling"
            return self._snapshot_axis(state, now)

    def mark_sent(self, setpoint: PositionSetpoint, *, sent_at: float | None = None) -> None:
        sent_at = time.monotonic() if sent_at is None else sent_at
        if not math.isfinite(sent_at):
            raise ValueError("send time must be finite monotonic time")
        with self._lock:
            state = self._axes[setpoint.node_id]
            if state.generation != setpoint.generation:
                return
            state.last_sent_coordinate_counts = setpoint.target_coordinate_counts
            state.last_sent_at = sent_at
            state.command_count += 1
            state.send_times.append(sent_at)
            state.trace_sequence += 1
            if len(state.sent_trace) == state.sent_trace.maxlen:
                state.trace_dropped += 1
            state.sent_trace.append(
                {
                    "sequence": state.trace_sequence,
                    "monotonic": round(sent_at, 6),
                    "generation": setpoint.generation,
                    "target_coordinate_counts": setpoint.target_coordinate_counts,
                    "speed_limit_rpm": setpoint.speed_limit_rpm,
                    "acceleration": setpoint.acceleration,
                    "position_degrees": round(setpoint.position_deg, 6),
                    "velocity_degrees_per_second": round(setpoint.velocity_dps, 6),
                    "mode": setpoint.mode.value,
                }
            )

    def trace_snapshot(
        self,
        node_id: int,
        *,
        after_sequence: int = 0,
        limit: int = 512,
    ) -> dict[str, Any]:
        """Return streamed F5 write evidence without delaying the control tick."""

        self._axis(node_id)
        if isinstance(after_sequence, bool) or not isinstance(after_sequence, int) or after_sequence < 0:
            raise ValueError("after_sequence must be a non-negative integer")
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 2048:
            raise ValueError("limit must be an integer from 1 to 2048")
        with self._lock:
            state = self._axes[node_id]
            samples = [
                dict(sample)
                for sample in state.sent_trace
                if sample["sequence"] > after_sequence
            ][:limit]
            oldest = state.sent_trace[0]["sequence"] if state.sent_trace else None
            latest = state.trace_sequence
            return {
                "node_id": node_id,
                "first_available_sequence": oldest,
                "latest_sequence": latest,
                "dropped_samples": state.trace_dropped,
                "samples": samples,
            }

    def note_busy_tick(self) -> None:
        with self._lock:
            for state in self._axes.values():
                if state.state in {"moving", "stopping"}:
                    state.busy_ticks += 1

    def note_missed_deadline(self, count: int = 1) -> None:
        if isinstance(count, bool) or not isinstance(count, int) or count < 1:
            raise ValueError("missed deadline count must be a positive integer")
        with self._lock:
            for state in self._axes.values():
                if state.state in {"moving", "stopping"}:
                    state.missed_deadlines += count

    def fail(self, node_id: int, error: str) -> None:
        self._axis(node_id)
        with self._lock:
            state = self._axes[node_id]
            state.generation += 1
            state.state = "fault"
            state.write_error = str(error)[:512]

    def deactivate_all(self) -> None:
        """Invalidate queued setpoints before a manual supply/drive transition."""

        with self._lock:
            for state in self._axes.values():
                state.generation += 1
                state.planner = None
                state.reference_coordinate_counts = None
                state.limits = state.profile.limits
                state.state = "speed"
                state.target_deg = None
                state.last_reference = None
                state.last_sent_coordinate_counts = None
                state.write_error = None
                state.tracking_error_degrees = None
                state.tracking_speed_dps = None
                state.tracking_samples = 0
                state.last_feedback_at = 0.0

    def has_active_motion(self, node_id: int | None = None) -> bool:
        with self._lock:
            selected = (
                (self._axes[node_id],)
                if node_id is not None
                else tuple(self._axes.values())
            )
            return any(
                state.state in {"moving", "stopping", "settling"}
                for state in selected
            )

    def has_trajectory_in_progress(self) -> bool:
        """Return whether any axis still needs time-critical trajectory setpoints."""

        with self._lock:
            return any(
                state.state in {"moving", "stopping"}
                for state in self._axes.values()
            )

    def axes_awaiting_feedback(self) -> list[int]:
        with self._lock:
            return [
                node_id
                for node_id, state in self._axes.items()
                if state.state == "settling"
            ]

    def has_reference(self, node_id: int) -> bool:
        self._axis(node_id)
        with self._lock:
            return self._axes[node_id].reference_coordinate_counts is not None

    def state_for_axis(self, node_id: int) -> str:
        self._axis(node_id)
        with self._lock:
            return self._axes[node_id].state

    def snapshot(self, *, now: float | None = None) -> dict[str, Any]:
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            axes = {
                str(node_id): self._snapshot_axis(state, now)
                for node_id, state in self._axes.items()
            }
        return {
            "status": "ok",
            "controller": "pi_jerk_limited_f5_position",
            "requested_update_rate_hz": POSITION_UPDATE_RATE_HZ,
            "axis_coordinates": "relative to captured 0x31 coordinate; no homing or 0x92 zero",
            "axes": axes,
        }

    def _snapshot_axis(self, state: _AxisMotionState, now: float) -> dict[str, Any]:
        reference = state.last_reference
        recent = [sent_at for sent_at in state.send_times if now - sent_at <= 1.0]
        rate = None
        if len(recent) >= 2 and recent[-1] > recent[0]:
            rate = (len(recent) - 1) / (recent[-1] - recent[0])
        return {
            "node_id": state.profile.node_id,
            "mode": "planned_position" if state.planner is not None else "speed",
            "state": state.state,
            "reference_captured": state.reference_coordinate_counts is not None,
            "reference_coordinate_counts": state.reference_coordinate_counts,
            "position_range_degrees": {
                "minimum": None if state.limits is None else state.limits.minimum_angle_deg,
                "maximum": None if state.limits is None else state.limits.maximum_angle_deg,
            },
            "gear_reduction_ratio_motor_rev_per_platform_rev": state.profile.gear_reduction_ratio,
            "max_velocity_degrees_per_second": state.profile.limits.max_velocity_dps,
            "max_acceleration_degrees_per_second_squared": state.profile.limits.max_acceleration_dps2,
            "max_jerk_degrees_per_second_cubed": state.profile.limits.max_jerk_dps3,
            "f5_speed_limit_rpm": state.profile.position_speed_limit_rpm,
            "f5_acceleration_parameter": POSITION_F5_ACCELERATION,
            "target_degrees": state.target_deg,
            "tracking_error_degrees": state.tracking_error_degrees,
            "tracking_speed_degrees_per_second": state.tracking_speed_dps,
            "tracking_samples": state.tracking_samples,
            "feedback_age_seconds": (
                None
                if not state.last_feedback_at
                else round(max(0.0, now - state.last_feedback_at), 3)
            ),
            "planned_position_degrees": None if reference is None else reference.position_deg,
            "planned_velocity_degrees_per_second": None if reference is None else reference.velocity_dps,
            "planned_acceleration_degrees_per_second_squared": None if reference is None else reference.acceleration_dps2,
            "planned_jerk_degrees_per_second_cubed": None if reference is None else reference.jerk_dps3,
            "trajectory_remaining_seconds": None if reference is None else reference.trajectory_remaining_seconds,
            "last_sent_coordinate_counts": state.last_sent_coordinate_counts,
            "last_send_age_seconds": None if not state.last_sent_at else round(max(0.0, now - state.last_sent_at), 3),
            "command_count": state.command_count,
            "trace_sequence": state.trace_sequence,
            "trace_dropped_samples": state.trace_dropped,
            "measured_update_rate_hz": None if rate is None else round(rate, 1),
            "position_update_rate_hz": rate,
            "busy_tick_count": state.busy_ticks,
            "missed_deadline_count": state.missed_deadlines,
            "write_error": state.write_error,
        }

    @staticmethod
    def _finite_angle(value: float, name: str) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a number")
        result = float(value)
        if not math.isfinite(result):
            raise ValueError(f"{name} must be finite")
        return result
