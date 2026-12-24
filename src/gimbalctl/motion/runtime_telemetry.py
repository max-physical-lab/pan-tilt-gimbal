"""Motion encoder and speed feedback telemetry recording and integration."""

from __future__ import annotations

import math
import time
from typing import Any

from gimbalctl.encoder.feedback_models import EncoderSample
from gimbalctl.motion.feedback_cycle import MotionFeedbackCycle, MotionReadbackCycleStatus
from gimbalctl.motion.position_feedback import (
    F6_RPM_TO_COORDINATE_DIRECTION as F6_RPM_TO_COORDINATE_DIRECTION,
    MotionEncoderInput,
    SettleFeedbackInput,
    calculate_motion_encoder_readback,
    calculate_settle_feedback,
)
from gimbalctl.motion.runtime_model import _AxisMotionState


class PlannedMotionTelemetryMixin:
    """Mixin for recording encoder telemetry, speed feedback, and settle feedback."""

    def update_feedback(
        self,
        node_id: int,
        *,
        coordinate_counts: int,
        speed_rpm: int,
        now: float | None = None,
        readback_cycle: MotionFeedbackCycle | None = None,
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
        cycle_fields: dict[str, Any] = {}
        if readback_cycle is not None:
            if not isinstance(readback_cycle, MotionFeedbackCycle):
                raise TypeError("readback_cycle must be MotionFeedbackCycle or None")
            if (
                readback_cycle.node_id != node_id
                or readback_cycle.status is not MotionReadbackCycleStatus.COMPLETE
                or readback_cycle.coordinate_counts != coordinate_counts
                or readback_cycle.speed_rpm != speed_rpm
            ):
                raise ValueError("settle feedback must match one complete cycle for the same axis")
            self.record_feedback_cycle(readback_cycle)
            cycle_fields = {
                "read_cycle_id": readback_cycle.read_cycle_id,
                "owner_instance_id": readback_cycle.owner_instance_id,
                "encoder_request_started_monotonic_ns": readback_cycle.encoder_request_started_monotonic_ns,
                "encoder_received_monotonic_ns": readback_cycle.encoder_received_monotonic_ns,
                "speed_request_started_monotonic_ns": readback_cycle.speed_request_started_monotonic_ns,
                "speed_received_monotonic_ns": readback_cycle.speed_received_monotonic_ns,
                "sample_age_seconds": readback_cycle.encoder_sample_age_seconds,
                "is_fresh": readback_cycle.as_dict()["is_fresh"],
            }
        with self._lock:
            state = self._axes[node_id]
            if state.state not in {"settling", "settled"} or state.last_reference is None:
                return self._snapshot_axis(state, now)
            assert state.reference_coordinate_counts is not None
            target_counts = state.profile.target_coordinate(
                state.reference_coordinate_counts,
                state.last_reference.position_deg,
            )
            previous_0x31_sample = next(
                (
                    sample
                    for sample in reversed(state.encoder_trace.samples)
                    if sample.get("sample_kind") != "raw_encoder_0x35_telemetry"
                ),
                None,
            )
            # 0x35 has a distinct, unaligned raw-count coordinate frame. It
            # must not interrupt the prior-0x31 stationarity comparison.
            previous_coordinate_counts = (
                None
                if previous_0x31_sample is None
                else previous_0x31_sample.get("coordinate_counts")
            )
            feedback = calculate_settle_feedback(
                SettleFeedbackInput(
                    coordinate_counts=coordinate_counts,
                    reference_coordinate_counts=state.reference_coordinate_counts,
                    target_coordinate_counts=target_counts,
                    counts_per_platform_degree=state.profile.position_counts_per_platform_degree,
                    speed_rpm=speed_rpm,
                    gear_reduction_ratio=state.profile.gear_reduction_ratio,
                    previous_trace_coordinate_counts=previous_coordinate_counts,
                    tracking_samples=state.tracking_samples,
                    stationary_feedback_samples=state.stationary_feedback_samples,
                )
            )
            error_degrees = feedback.tracking_error_degrees
            speed_dps = feedback.speed_degrees_per_second
            self._record_speed_readback_locked(
                state,
                speed_rpm,
                speed_dps,
                now,
                **({"sample_kind": "speed_feedback", **cycle_fields} if readback_cycle is not None else {}),
            )
            feedback_sample = state.encoder_trace.append({
                "sample_kind": "settle_feedback",
                "status": "ok",
                "monotonic": round(
                    now
                    if readback_cycle is None
                    else readback_cycle.encoder_received_monotonic_ns / 1_000_000_000,
                    6,
                ),
                "coordinate_counts": coordinate_counts,
                "relative_position_degrees": round(feedback.relative_position_degrees, 6),
                "speed_rpm": speed_rpm,
                "speed_degrees_per_second": round(speed_dps, 6),
                "target_degrees": round(state.last_reference.position_deg, 6),
                "tracking_error_degrees": round(error_degrees, 6),
                "endpoint_correction_count": state.endpoint_correction_count,
                **cycle_fields,
            })
            state.update_settle_feedback(
                feedback,
                now=now,
                coordinated_path_active=self._position_controller.owns_path,
            )
            if not feedback.tracking_tolerance_met:
                corrected = self._start_endpoint_correction_locked(
                    node_id,
                    state,
                    coordinate_counts=coordinate_counts,
                    speed_dps=speed_dps,
                    error_degrees=error_degrees,
                    now=now,
                )
                if corrected:
                    feedback_sample["endpoint_correction_count"] = state.endpoint_correction_count
                    feedback_sample["endpoint_correction_applied"] = True
                    feedback_sample["endpoint_correction_error_degrees"] = round(
                        error_degrees, 6
                    )
            self._position_controller.advance_feedback_settle_barrier(self._axes, now=now)
            return self._snapshot_axis(state, now)

    def record_motion_encoder_readback(
        self,
        node_id: int,
        *,
        coordinate_counts: int,
        now: float | None = None,
    ) -> dict[str, Any]:
        """Record non-blocking encoder telemetry without changing the planner state."""

        self._axis(node_id)
        if isinstance(coordinate_counts, bool) or not isinstance(coordinate_counts, int):
            raise ValueError("encoder coordinate must be an integer count")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            state = self._axes[node_id]
            if state.reference_coordinate_counts is None or state.last_reference is None:
                return self._snapshot_axis(state, now)
            target_counts = state.profile.target_coordinate(
                state.reference_coordinate_counts,
                state.last_reference.position_deg,
            )
            previous = next(
                (
                    sample
                    for sample in reversed(state.encoder_trace.samples)
                    if sample.get("status") == "ok"
                    and isinstance(sample.get("coordinate_counts"), int)
                    and isinstance(sample.get("monotonic"), (int, float))
                ),
                None,
            )
            planned_velocity_dps = float(state.last_reference.velocity_dps)
            encoder_feedback = calculate_motion_encoder_readback(
                MotionEncoderInput(
                    coordinate_counts=coordinate_counts,
                    reference_coordinate_counts=state.reference_coordinate_counts,
                    target_coordinate_counts=target_counts,
                    counts_per_platform_degree=state.profile.position_counts_per_platform_degree,
                    monotonic=now,
                    previous_coordinate_counts=(
                        None if previous is None else int(previous["coordinate_counts"])
                    ),
                    previous_monotonic=(
                        None if previous is None else float(previous["monotonic"])
                    ),
                    planned_velocity_degrees_per_second=planned_velocity_dps,
                )
            )
            state.encoder_trace.append({
                "sample_kind": "motion_encoder",
                "status": "ok",
                "monotonic": round(now, 6),
                "coordinate_counts": coordinate_counts,
                "relative_position_degrees": round(
                    encoder_feedback.relative_position_degrees,
                    6,
                ),
                "tracking_error_degrees": round(
                    encoder_feedback.tracking_error_degrees,
                    6,
                ),
                "planned_position_degrees": round(float(state.last_reference.position_deg), 6),
                "planned_velocity_degrees_per_second": round(planned_velocity_dps, 6),
                "planned_velocity_radians_per_second": round(
                    planned_velocity_dps * math.pi / 180.0,
                    9,
                ),
                "encoder_velocity_degrees_per_second": (
                    None
                    if encoder_feedback.encoder_velocity_degrees_per_second is None
                    else round(encoder_feedback.encoder_velocity_degrees_per_second, 6)
                ),
                "encoder_velocity_radians_per_second": (
                    None
                    if encoder_feedback.encoder_velocity_degrees_per_second is None
                    else round(
                        encoder_feedback.encoder_velocity_degrees_per_second
                        * math.pi
                        / 180.0,
                        9,
                    )
                ),
                "velocity_error_degrees_per_second": (
                    None
                    if encoder_feedback.velocity_error_degrees_per_second is None
                    else round(encoder_feedback.velocity_error_degrees_per_second, 6)
                ),
                "sample_interval_seconds": (
                    None
                    if encoder_feedback.sample_interval_seconds is None
                    else round(encoder_feedback.sample_interval_seconds, 6)
                ),
                "target_degrees": round(float(state.last_reference.position_deg), 6),
                "endpoint_correction_count": state.endpoint_correction_count,
            })
            state.record_motion_encoder_metrics(
                tracking_error_degrees=encoder_feedback.tracking_error_degrees,
                now=now,
            )
            return self._snapshot_axis(state, now)

    def record_motion_encoder_telemetry(
        self,
        node_id: int,
        sample: EncoderSample,
        *,
        stream_generation: int,
        observed_at_monotonic: float | None = None,
    ) -> dict[str, Any] | None:
        """Record one sequenced raw 0x35 sample as telemetry, never as settle feedback.

        The 0x35 accumulator is not zeroed with 0x92, so it has no known
        positional offset from the 0x31 trajectory coordinate. This path
        records the raw count and offset-invariant velocity only. The separate
        0x31 endpoint and settle reads remain authoritative for arrival.
        Returns a copy of the recorded trace row, or None for a rejected sample.
        """

        self._axis(node_id)
        if not isinstance(sample, EncoderSample):
            raise TypeError("sample must be an EncoderSample")
        if sample.axis != node_id:
            raise ValueError("encoder sample axis does not match motion axis")
        if isinstance(stream_generation, bool) or not isinstance(stream_generation, int) or stream_generation < 0:
            raise ValueError("stream_generation must be a non-negative integer")
        if isinstance(sample.sequence, bool) or not isinstance(sample.sequence, int) or sample.sequence < 1:
            raise ValueError("encoder sample sequence must be a positive integer")
        if isinstance(sample.raw_counts, bool) or not isinstance(sample.raw_counts, int):
            raise ValueError("raw encoder counts must be an integer")
        if not isinstance(sample.source, str) or not sample.source:
            raise ValueError("encoder sample source must be a non-empty string")
        received_at = sample.received_at_monotonic
        if not math.isfinite(received_at):
            raise ValueError("encoder sample time must be finite monotonic time")
        observed_at = time.monotonic() if observed_at_monotonic is None else observed_at_monotonic
        if not math.isfinite(observed_at):
            raise ValueError("observation time must be finite monotonic time")
        sample_age = max(0.0, observed_at - received_at)

        with self._lock:
            cursor = self._encoder_telemetry_cursors[node_id]
            if cursor.stream_generation != stream_generation:
                cursor.stream_generation = stream_generation
                cursor.source_sequence = 0
                cursor.received_at_monotonic = None
            if sample.sequence <= cursor.source_sequence:
                return None
            # Advance the sequence even for a timestamp regression so this
            # malformed observation cannot be retried and appended later.
            previous_received_at = cursor.received_at_monotonic
            cursor.source_sequence = sample.sequence
            if previous_received_at is not None and received_at < previous_received_at:
                return None

            state = self._axes[node_id]
            if state.reference_coordinate_counts is None or state.last_reference is None:
                cursor.received_at_monotonic = received_at
                return None
            previous = next(
                (
                    row
                    for row in reversed(state.encoder_trace.samples)
                    if row.get("sample_kind") == "raw_encoder_0x35_telemetry"
                    and row.get("status") == "ok"
                    and row.get("stream_generation") == stream_generation
                    and isinstance(row.get("raw_encoder_counts_0x35"), int)
                    and isinstance(row.get("monotonic"), (int, float))
                ),
                None,
            )
            feedback = calculate_motion_encoder_readback(
                MotionEncoderInput(
                    coordinate_counts=sample.raw_counts,
                    reference_coordinate_counts=None,
                    target_coordinate_counts=None,
                    counts_per_platform_degree=state.profile.position_counts_per_platform_degree,
                    monotonic=received_at,
                    previous_coordinate_counts=(
                        None if previous is None else int(previous["raw_encoder_counts_0x35"])
                    ),
                    previous_monotonic=(
                        None if previous is None else float(previous["monotonic"])
                    ),
                    planned_velocity_degrees_per_second=None,
                )
            )
            row = state.encoder_trace.append({
                "sample_kind": "raw_encoder_0x35_telemetry",
                "status": "ok",
                "monotonic": received_at,
                "received_at_monotonic_seconds": received_at,
                "observed_at_monotonic_seconds": observed_at,
                "sample_age_seconds": sample_age,
                "raw_encoder_counts_0x35": sample.raw_counts,
                "source": sample.source,
                "source_sequence": sample.sequence,
                "stream_generation": stream_generation,
                **sample.poll_trace_fields(),
                "position_metrics_available": False,
                "planner_feedback": False,
                "encoder_velocity_degrees_per_second": (
                    None
                    if feedback.encoder_velocity_degrees_per_second is None
                    else round(feedback.encoder_velocity_degrees_per_second, 6)
                ),
                "encoder_velocity_radians_per_second": (
                    None
                    if feedback.encoder_velocity_degrees_per_second is None
                    else round(
                        feedback.encoder_velocity_degrees_per_second * math.pi / 180.0,
                        9,
                    )
                ),
                "sample_interval_seconds": (
                    None
                    if feedback.sample_interval_seconds is None
                    else round(feedback.sample_interval_seconds, 6)
                ),
            })
            cursor.received_at_monotonic = received_at
            # The recorded row, not an axis snapshot: this runs for every 0x35
            # sample inside the control loop.
            return dict(row)

    def record_motion_encoder_readback_error(
        self,
        node_id: int,
        *,
        error: str,
        now: float | None = None,
    ) -> None:
        """Preserve a missed non-blocking trajectory encoder sample."""

        self._axis(node_id)
        if not isinstance(error, str) or not error.strip():
            raise ValueError("encoder readback error must be a non-empty string")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            state = self._axes[node_id]
            state.encoder_trace.append({
                "sample_kind": "motion_encoder",
                "status": "read_error",
                "monotonic": round(now, 6),
                "error": error,
            })

    def _start_endpoint_correction_locked(
        self,
        node_id: int,
        state: _AxisMotionState,
        *,
        coordinate_counts: int,
        speed_dps: float,
        error_degrees: float,
        now: float,
    ) -> bool:
        """Replan a small stationary endpoint residual from the live encoder."""
        return state.start_endpoint_correction(
            coordinate_counts=coordinate_counts,
            speed_dps=speed_dps,
            error_degrees=error_degrees,
            now=now,
        )

    def record_speed_readback(
        self,
        node_id: int,
        *,
        speed_rpm: int,
        now: float | None = None,
        request_started_at: float | None = None,
    ) -> None:
        """Record a drive-reported speed sample during an active trajectory."""

        self._axis(node_id)
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int):
            raise ValueError("measured motor speed must be an integer RPM")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        if request_started_at is not None and (
            not math.isfinite(request_started_at) or request_started_at > now
        ):
            raise ValueError("speed request time must be finite and no later than its response")
        with self._lock:
            state = self._axes[node_id]
            speed_dps = (
                F6_RPM_TO_COORDINATE_DIRECTION
                * speed_rpm
                * 6.0
                / state.profile.gear_reduction_ratio
            )
            self._record_speed_readback_locked(
                state,
                speed_rpm,
                speed_dps,
                now,
                request_started_at=request_started_at,
            )

    def record_speed_readback_error(
        self,
        node_id: int,
        *,
        error: str,
        now: float | None = None,
        request_started_at: float | None = None,
    ) -> None:
        """Preserve a missed asynchronous telemetry sample in the speed trace."""

        self._axis(node_id)
        if not isinstance(error, str) or not error.strip():
            raise ValueError("speed readback error must be a non-empty string")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        if request_started_at is not None and (
            not math.isfinite(request_started_at) or request_started_at > now
        ):
            raise ValueError("speed request time must be finite and no later than its response")
        with self._lock:
            state = self._axes[node_id]
            state.speed_trace.append(
                {
                    "monotonic": now,
                    "status": "read_error",
                    "error": error,
                    "request_started_monotonic": request_started_at,
                    "request_round_trip_seconds": (
                        None
                        if request_started_at is None
                        else round(now - request_started_at, 6)
                    ),
                    "velocity_degrees_per_second": None,
                }
            )

    @staticmethod
    def _record_speed_readback_locked(
        state: _AxisMotionState,
        speed_rpm: int,
        speed_dps: float,
        now: float,
        *,
        request_started_at: float | None = None,
        **cycle_fields: Any,
    ) -> None:
        state.speed_trace.append(
            {
                "monotonic": now,
                "status": "ok",
                "speed_rpm": speed_rpm,
                "request_started_monotonic": request_started_at,
                "request_round_trip_seconds": (
                    None
                    if request_started_at is None
                    else round(now - request_started_at, 6)
                ),
                "velocity_degrees_per_second": speed_dps,
                **cycle_fields,
            },
            observed_velocity_dps=speed_dps,
        )
