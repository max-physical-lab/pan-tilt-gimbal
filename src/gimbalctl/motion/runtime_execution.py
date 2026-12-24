"""F5 feedforward trajectory execution and motor command generation."""

from __future__ import annotations

import math
import time
from typing import Any

from gimbalctl.motion.f5_feedforward import F5StreamCommand, extrapolated_lead_position_deg, stream_lead_seconds
from gimbalctl.motion.position_controller import reference_is_settled
from gimbalctl.motion.runtime_model import (
    POSITION_F5_ACCELERATION,
    POSITION_F5_HOLD_ACCELERATION,
    PositionSetpoint,
    _AxisMotionState,
)


class PlannedMotionMotionExecutionMixin:
    """Mixin for trajectory stepping and F5 feedforward command generation."""

    def step(self, dt_seconds: float, *, now: float | None = None) -> list[PositionSetpoint]:
        if not math.isfinite(dt_seconds) or dt_seconds <= 0:
            raise ValueError("dt_seconds must be finite and positive")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        outputs: list[PositionSetpoint] = []
        with self._lock:
            lead_seconds = stream_lead_seconds(self._update_rate_hz)
            path_tick = self._position_controller.advance(
                dt_seconds,
                self._axes,
                lead_seconds=lead_seconds,
            )
            if path_tick is not None:
                setpoint_axes: set[int] = set()
                for node_id in path_tick.moving_axes:
                    state = self._axes[node_id]
                    reference = path_tick.references[node_id]
                    if state.reference_coordinate_counts is None:
                        state.fail(
                            "coordinated path lost its captured encoder reference",
                            invalidate_generation=False,
                        )
                        continue
                    command = self._f5_stream_command(
                        state, now, reference.position_deg, path_tick.lead_positions[node_id], lead_seconds
                    )
                    if command is None:
                        continue
                    outputs.append(
                        PositionSetpoint(
                            node_id=state.profile.node_id,
                            target_coordinate_counts=command.target_counts,
                            speed_limit_rpm=command.speed_field,
                            acceleration=POSITION_F5_ACCELERATION,
                            generation=state.generation,
                            mode=reference.active_mode,
                            position_deg=reference.position_deg,
                            velocity_dps=reference.velocity_dps,
                            acceleration_dps2=reference.acceleration_dps2,
                            jerk_dps3=reference.jerk_dps3,
                            path_id=path_tick.path_id,
                            path_progress_normalized=path_tick.normalized_progress,
                            path_segment_index=path_tick.segment_index,
                            path_segment_count=path_tick.segment_count,
                        )
                    )
                    setpoint_axes.add(node_id)
                self._position_controller.finish_tick(
                    path_tick,
                    self._axes,
                    setpoint_axes=setpoint_axes,
                )
                self._position_controller.end_if_faulted(self._axes, now=now)
                return outputs

            for state in self._axes.values():
                reference = state.advance(dt_seconds, now=now)
                if reference is None:
                    continue
                command = self._f5_stream_command(
                    state,
                    now,
                    reference.position_deg,
                    extrapolated_lead_position_deg(reference, lead_seconds),
                    lead_seconds,
                )
                if command is None:
                    continue
                outputs.append(
                    PositionSetpoint(
                        node_id=state.profile.node_id,
                        target_coordinate_counts=command.target_counts,
                        speed_limit_rpm=command.speed_field,
                        acceleration=POSITION_F5_ACCELERATION,
                        generation=state.generation,
                        mode=reference.active_mode,
                        position_deg=reference.position_deg,
                        velocity_dps=reference.velocity_dps,
                        acceleration_dps2=reference.acceleration_dps2,
                        jerk_dps3=reference.jerk_dps3,
                    )
                )
                if self._reference_is_settled(reference):
                    state.mark_trajectory_settling(reference)
            self._position_controller.end_if_faulted(self._axes, now=now)
        return outputs

    def _f5_stream_command(
        self,
        state: _AxisMotionState,
        now: float,
        position_deg: float,
        lead_position_deg: float,
        lead_seconds: float,
    ) -> F5StreamCommand | None:
        """Feedforward F5 command, or None after failing an unrepresentable target."""

        reference_counts = state.reference_coordinate_counts or 0
        current = state.profile.target_coordinate(reference_counts, position_deg)
        lead = state.profile.target_coordinate(reference_counts, lead_position_deg)
        if not (
            state.profile.coordinate_is_representable(current)
            and state.profile.coordinate_is_representable(lead)
        ):
            state.fail("F5 target exceeds the signed 24-bit coordinate range")
            return None
        return self._f5_followers[state.profile.node_id].command(
            now=now,
            current_counts=current,
            lead_counts=lead,
            lead_seconds=lead_seconds,
            motor_subdivision=state.motor_subdivision,
            max_speed_field=self._position_speed_limit_rpm(state),
        )

    @staticmethod
    def _reference_is_settled(reference: Any) -> bool:
        return reference_is_settled(reference)

    def is_current(self, setpoint: PositionSetpoint) -> bool:
        with self._lock:
            state = self._axes[setpoint.node_id]
            return state.is_current(setpoint.generation)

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
                speed_limit_rpm=self._position_speed_limit_rpm(state),
                acceleration=POSITION_F5_HOLD_ACCELERATION,
                generation=state.generation,
                mode=state.last_reference.active_mode,
                position_deg=state.last_reference.position_deg,
                velocity_dps=state.last_reference.velocity_dps,
                acceleration_dps2=state.last_reference.acceleration_dps2,
                jerk_dps3=state.last_reference.jerk_dps3,
                is_hold=True,
            )
