"""Trace snapshots, runtime instrumentation, and state introspection."""

from __future__ import annotations

import math
import time
from typing import Any

from gimbalctl.motion.axis_profiles import F5_SPEED_PARAMETER_BASE_SUBDIVISION
from gimbalctl.motion.runtime_model import (
    POSITION_F5_ACCELERATION,
    POSITION_TRACKING_TOLERANCE_DEGREES,
    PositionSetpoint,
    SUPPORTED_POSITION_UPDATE_RATES_HZ,
    _AxisMotionState,
)
from gimbalctl.motion.send_trace import PositionWriteAttempt, distribution, samples_after
from gimbalctl.motion.snapshot import MotionAxisSnapshotV1, MotionStatusSnapshotV1
from gimbalctl.motion.value_types import PathEnd


class PlannedMotionDiagnosticsMixin:
    """Mixin for tracing, timing instrumentation, and diagnostic snapshots."""

    def speed_trace_snapshot(
        self,
        node_id: int,
        *,
        after_sequence: int = 0,
        limit: int = 2048,
    ) -> dict[str, Any]:
        self._axis(node_id)
        if isinstance(after_sequence, bool) or not isinstance(after_sequence, int) or after_sequence < 0:
            raise ValueError("after_sequence must be a non-negative integer")
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 8192:
            raise ValueError("limit must be an integer from 1 to 8192")
        with self._lock:
            state = self._axes[node_id]
            samples = state.speed_trace.snapshot_samples(
                after_sequence=after_sequence,
                limit=limit,
            )
            return {
                "node_id": node_id,
                "first_available_sequence": state.speed_trace.first_available_sequence,
                "latest_sequence": state.speed_trace.sequence,
                "dropped_samples": state.speed_trace.dropped,
                "samples": samples,
                "sample_source": "SERVO42D 0x32 speed readback",
            }

    def encoder_trace_snapshot(
        self,
        node_id: int,
        *,
        after_sequence: int = 0,
        limit: int = 2048,
    ) -> dict[str, Any]:
        """Return typed 0x31 settle rows and 0x35 raw motion telemetry rows."""

        self._axis(node_id)
        if isinstance(after_sequence, bool) or not isinstance(after_sequence, int) or after_sequence < 0:
            raise ValueError("after_sequence must be a non-negative integer")
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 8192:
            raise ValueError("limit must be an integer from 1 to 8192")
        with self._lock:
            state = self._axes[node_id]
            samples = state.encoder_trace.snapshot_samples(
                after_sequence=after_sequence,
                limit=limit,
            )
            return {
                "node_id": node_id,
                "first_available_sequence": state.encoder_trace.first_available_sequence,
                "latest_sequence": state.encoder_trace.sequence,
                "dropped_samples": state.encoder_trace.dropped,
                "samples": samples,
                "sample_source": (
                    "SERVO42D 0x31 trajectory/settle readback and 0x35 raw encoder telemetry; "
                    "only 0x31 confirms endpoint settling"
                ),
            }

    def mark_sent(
        self,
        setpoint: PositionSetpoint,
        *,
        sent_at: float | None = None,
        write_duration_ms: float | None = None,
    ) -> None:
        """Record legacy success with an envelope, not a CAN wire receipt."""

        sent_at = time.monotonic() if sent_at is None else sent_at
        if not math.isfinite(sent_at):
            raise ValueError("send time must be finite monotonic time")
        if write_duration_ms is not None and (
            not math.isfinite(write_duration_ms) or write_duration_ms < 0
        ):
            raise ValueError("write_duration_ms must be finite and non-negative")
        duration_ms = 0.0 if write_duration_ms is None else write_duration_ms
        self.record_write_attempt(
            setpoint,
            attempt=PositionWriteAttempt(
                attempt_started_monotonic_seconds=sent_at - duration_ms / 1000.0,
                attempt_completed_monotonic_seconds=sent_at,
                status="success",
                attempt_duration_ms=duration_ms,
                timing_source="attempt_envelope",
            ),
        )

    def record_write_attempt(
        self,
        setpoint: PositionSetpoint,
        *,
        attempt: PositionWriteAttempt,
    ) -> None:
        """Record one started F5 attempt, including write errors."""

        sent_at = attempt.attempt_completed_monotonic_seconds
        with self._lock:
            state = self._axes[setpoint.node_id]
            stale_generation = state.generation != setpoint.generation
            if attempt.status == "success":
                state.command_metrics.record_send(
                    target_coordinate_counts=setpoint.target_coordinate_counts,
                    sent_at=sent_at,
                    stale_generation=stale_generation,
                    is_hold=setpoint.is_hold,
                    can_write_completed_at=attempt.write_completed_monotonic_seconds,
                )
            else:
                state.command_metrics.record_write_error()
            trace_fields = {
                "generation": setpoint.generation,
                "target_coordinate_counts": setpoint.target_coordinate_counts,
                "speed_limit_rpm": setpoint.speed_limit_rpm,
                "acceleration": setpoint.acceleration,
                "position_degrees": round(setpoint.position_deg, 6),
                "velocity_degrees_per_second": round(setpoint.velocity_dps, 6),
                "planned_acceleration_degrees_per_second_squared": round(
                    setpoint.acceleration_dps2, 6
                ),
                "planned_jerk_degrees_per_second_cubed": round(setpoint.jerk_dps3, 6),
                "mode": setpoint.mode.value,
                "stale_generation_at_completion": stale_generation,
                "path_id": setpoint.path_id,
                "path_progress_normalized": (
                    None
                    if setpoint.path_progress_normalized is None
                    else round(setpoint.path_progress_normalized, 9)
                ),
                "path_segment_index": setpoint.path_segment_index,
                "path_segment_count": setpoint.path_segment_count,
            }
            if setpoint.is_hold:
                trace_fields["hold"] = True
            state.position_trace.append(
                sent_at=sent_at,
                write_duration_ms=attempt.can_write_duration_ms,
                fields=trace_fields,
                attempt=attempt,
                is_hold=setpoint.is_hold,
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
            samples = samples_after(
                state.position_trace.samples,
                after_sequence=after_sequence,
                limit=limit,
            )
            oldest = (
                state.position_trace.samples[0]["sequence"]
                if state.position_trace.samples
                else None
            )
            latest = state.position_trace.sequence
            return {
                "node_id": node_id,
                "first_available_sequence": oldest,
                "latest_sequence": latest,
                "dropped_samples": state.position_trace.dropped,
                "samples": samples,
            }

    def note_busy_tick(self) -> None:
        with self._lock:
            for state in self._axes.values():
                if state.state in {"moving", "stopping"}:
                    state.command_metrics.record_busy_tick()

    def note_scheduled_tick(self) -> None:
        with self._lock:
            for state in self._axes.values():
                if state.state in {"moving", "stopping"}:
                    state.command_metrics.record_scheduled_tick()

    def note_missed_deadline(self, count: int = 1) -> None:
        if isinstance(count, bool) or not isinstance(count, int) or count < 1:
            raise ValueError("missed deadline count must be a positive integer")
        with self._lock:
            for state in self._axes.values():
                if state.state in {"moving", "stopping"}:
                    state.command_metrics.record_missed_deadlines(count)

    def note_write_error(self, node_id: int) -> None:
        self._axis(node_id)
        with self._lock:
            state = self._axes[node_id]
            if state.state in {"moving", "stopping"}:
                state.command_metrics.record_write_error()

    def fail(
        self,
        node_id: int,
        error: str,
        *,
        outcome: str = "faulted",
        reason: str = "axis_faulted",
        now: float | None = None,
    ) -> str | None:
        """Fault an axis and the path it is on; returns that path's id."""

        self._axis(node_id)
        now = time.monotonic() if now is None else now
        with self._lock:
            return self._position_controller.fail(
                node_id, self._axes, error, outcome=outcome, reason=reason, now=now
            )

    def deactivate_all(self, *, ended_by: str | None = None, now: float | None = None) -> None:
        """Invalidate queued setpoints before a manual supply/drive transition."""

        now = time.monotonic() if now is None else now
        with self._lock:
            self._position_controller.deactivate(self._axes, now=now, ended_by=ended_by)
            for state in self._axes.values():
                state.deactivate()

    @property
    def has_path_ends(self) -> bool:
        return bool(self._position_controller.path_ends)

    def take_path_ends(self) -> list[PathEnd]:
        """Hand over how paths ended since the last call, oldest first; each end is given out once."""

        with self._lock:
            ends, self._position_controller.path_ends = self._position_controller.path_ends, []
            return ends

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

    def axes_in_trajectory(self) -> list[int]:
        with self._lock:
            return [
                node_id
                for node_id, state in self._axes.items()
                if state.state in {"moving", "stopping"}
            ]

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

    def reference_generation(self, node_id: int) -> int:
        """Return the monotonic captured-reference epoch for one axis."""
        self._axis(node_id)
        with self._lock:
            return self._axes[node_id].reference_generation

    def state_for_axis(self, node_id: int) -> str:
        self._axis(node_id)
        with self._lock:
            return self._axes[node_id].state

    def last_send_age_seconds(self, node_id: int, *, now: float) -> float | None:
        """Age of the last current-generation F5 write; cheap enough for every tick."""

        with self._lock:
            sent_at = self._axes[node_id].command_metrics.last_sent_at
        return None if not sent_at else max(0.0, now - sent_at)

    def axis_snapshot(self, node_id: int, *, now: float | None = None) -> MotionAxisSnapshotV1:
        """One axis of :meth:`snapshot` without building the rest of the status."""

        self._axis(node_id)
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            return self._snapshot_axis(self._axes[node_id], now)

    def snapshot(self, *, now: float | None = None) -> MotionStatusSnapshotV1:
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            axes = {
                str(node_id): self._snapshot_axis(state, now)
                for node_id, state in self._axes.items()
            }
            update_rate_hz = self._update_rate_hz
            path_summary = self._position_controller.snapshot(axes)
        return {
            "status": "ok",
            "controller": "pi_jerk_limited_f5_position",
            "requested_update_rate_hz": update_rate_hz,
            "supported_update_rates_hz": list(SUPPORTED_POSITION_UPDATE_RATES_HZ),
            "coordinated_path": path_summary,
            "axis_coordinates": "relative to captured 0x31 coordinate; no homing or 0x92 zero",
            "axes": axes,
        }

    def _snapshot_axis(self, state: _AxisMotionState, now: float) -> MotionAxisSnapshotV1:
        reference = state.last_reference
        rate, intervals_ms, timing_sample_count, timing_status = (
            state.position_trace.update_metrics(now)
        )
        command_metrics = state.command_metrics.snapshot(now=now)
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
            "motor_subdivision": state.motor_subdivision,
            "f5_speed_command_scale": state.f5_speed_command_scale,
            "max_velocity_degrees_per_second": (
                state.limits or state.profile.limits
            ).max_velocity_dps,
            "max_acceleration_degrees_per_second_squared": (
                state.limits or state.profile.limits
            ).max_acceleration_dps2,
            "max_jerk_degrees_per_second_cubed": (
                state.limits or state.profile.limits
            ).max_jerk_dps3,
            "f5_speed_limit_rpm": self._position_speed_limit_rpm(state),
            "f5_speed_command_value": self._position_speed_limit_rpm(state),
            "f5_effective_speed_limit_motor_rpm": (
                self._position_speed_limit_rpm(state)
                * F5_SPEED_PARAMETER_BASE_SUBDIVISION
                / state.motor_subdivision
            ),
            "f5_effective_speed_limit_degrees_per_second": (
                self._position_speed_limit_rpm(state)
                * F5_SPEED_PARAMETER_BASE_SUBDIVISION
                / state.motor_subdivision
                * 6.0
                / state.profile.gear_reduction_ratio
            ),
            "f5_acceleration_parameter": POSITION_F5_ACCELERATION,
            "target_degrees": state.target_deg,
            "tracking_error_degrees": state.tracking_error_degrees,
            "position_accuracy_within_tolerance": (
                None
                if state.tracking_error_degrees is None
                else abs(state.tracking_error_degrees) <= POSITION_TRACKING_TOLERANCE_DEGREES
            ),
            "tracking_speed_degrees_per_second": state.tracking_speed_dps,
            "tracking_samples": state.tracking_samples,
            "stationary_feedback_samples": state.stationary_feedback_samples,
            "endpoint_correction_count": state.endpoint_correction_count,
            "endpoint_correction_attempts": state.endpoint_correction_attempts,
            "endpoint_correction_last_error_degrees": (
                state.endpoint_correction_last_error_degrees
            ),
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
            "planned_peak_velocity_degrees_per_second": (
                None
                if state.planned_profile is None
                else state.planned_profile.get(
                    "peak_velocity_dps",
                    state.planned_profile.get("planned_peak_velocity_dps"),
                )
            ),
            "planned_peak_acceleration_degrees_per_second_squared": (
                None
                if state.planned_profile is None
                else state.planned_profile.get(
                    "peak_acceleration_dps2",
                    state.planned_profile.get("planned_peak_acceleration_dps2"),
                )
            ),
            "planned_peak_jerk_degrees_per_second_cubed": (
                None
                if state.planned_profile is None
                else state.planned_profile.get(
                    "peak_jerk_dps3",
                    state.planned_profile.get("planned_peak_jerk_dps3"),
                )
            ),
            "velocity_cap_reached": (
                None if state.planned_profile is None else state.planned_profile.get("velocity_cap_reached")
            ),
            "observed_peak_velocity_degrees_per_second": round(
                state.speed_trace.observed_peak_velocity_dps, 4
            ),
            "last_sent_coordinate_counts": command_metrics.last_sent_coordinate_counts,
            "last_send_age_seconds": command_metrics.last_send_age_seconds,
            "last_can_write_age_seconds": command_metrics.last_can_write_age_seconds,
            "command_count": command_metrics.command_count,
            "successful_f5_write_count": command_metrics.successful_f5_write_count,
            "due_tick_count": command_metrics.due_tick_count,
            "trace_sequence": state.position_trace.sequence,
            "trace_dropped_samples": state.position_trace.dropped,
            "measured_update_rate_hz": None if rate is None else round(rate, 1),
            "position_update_rate_hz": rate,
            "update_interval_ms": distribution(intervals_ms),
            "can_write_duration_ms": distribution(list(state.position_trace.write_durations_ms)),
            "can_update_timing_sample_count": timing_sample_count,
            "can_update_timing_status": timing_status,
            "scheduled_tick_count": command_metrics.scheduled_tick_count,
            "deadline_miss_ratio": command_metrics.deadline_miss_ratio,
            "command_loss_ratio": command_metrics.command_loss_ratio,
            "busy_tick_count": command_metrics.busy_tick_count,
            "missed_deadline_count": command_metrics.missed_deadline_count,
            "f5_write_error_count": command_metrics.f5_write_error_count,
            "stale_generation_write_count": command_metrics.stale_generation_write_count,
            "encoder_feedback_sequence": state.encoder_trace.sequence,
            "encoder_feedback_dropped_samples": state.encoder_trace.dropped,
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
