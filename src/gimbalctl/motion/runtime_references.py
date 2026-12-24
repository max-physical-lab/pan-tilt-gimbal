"""Reference capture and pose management for coordinated motion."""

from __future__ import annotations

import math
import time
from collections.abc import Mapping, Sequence
from typing import Any

from gimbalctl.motion.axis_profiles import F5_SPEED_PARAMETER_BASE_SUBDIVISION, MotionAxisProfile, _f5_speed_limit_rpm
from gimbalctl.motion.position_controller import stationary_settle_can_be_released
from gimbalctl.motion.position_feedback import F6_RPM_TO_COORDINATE_DIRECTION as F6_RPM_TO_COORDINATE_DIRECTION
from gimbalctl.motion.runtime_model import _AxisMotionState
from gimbalctl.motion.value_types import AxisLimits, refuse_expired


class PlannedMotionReferenceManagementMixin:
    """Mixin for capturing, releasing, and commanding pose references."""

    def capture_reference(
        self,
        node_id: int,
        *,
        coordinate_counts: int,
        speed_rpm: int,
        motor_subdivision: int = F5_SPEED_PARAMETER_BASE_SUBDIVISION,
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
        if (
            isinstance(motor_subdivision, bool)
            or not isinstance(motor_subdivision, int)
            or not 1 <= motor_subdivision <= 256
        ):
            raise ValueError("motor_subdivision must be an integer from 1 to 256")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")

        with self._lock:
            state = self._axes[node_id]
            if self._position_controller.owns_path or state.state in {
                "moving", "stopping", "settling", "fault"
            }:
                raise ValueError(f"cannot capture a position reference while axis is {state.state}")
            profile = state.profile
            base_limits = profile.limits
            _f5_speed_limit_rpm(
                base_limits.max_velocity_dps,
                profile.gear_reduction_ratio,
                motor_subdivision=motor_subdivision,
                speed_command_scale=state.f5_speed_command_scale,
            )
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
                if not profile.coordinate_is_representable(endpoint_counts):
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

            self._f5_followers[node_id].reset()
            self._position_controller.forget_ended_path()
            state.capture_reference(
                coordinate_counts=coordinate_counts,
                motor_subdivision=motor_subdivision,
                limits=limits,
                initial_velocity_dps=velocity_dps,
                now=now,
            )
            return self._snapshot_axis(state, now)

    @staticmethod
    def _f5_relative_range(profile: MotionAxisProfile, coordinate_counts: int) -> tuple[float, float]:
        """Return whole-degree limits whose rounded F5 targets stay signed-24-bit."""

        limits = profile.representable_relative_degree_range(coordinate_counts)
        if limits is None:
            raise ValueError("captured F5 coordinate leaves no usable Tilt rotation range")
        return limits

    def set_target(
        self,
        node_id: int,
        target_deg: float,
        *,
        now: float | None = None,
        start_by: float | None = None,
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
            if self._position_controller.owns_path:
                raise ValueError("a coordinated waypoint path owns both planned-position axes")
            state = self._axes[node_id]
            if state.planner is None or state.reference_coordinate_counts is None:
                raise ValueError("capture the current position reference first")
            if state.state in {"stopping", "settling"}:
                raise ValueError("axis is still settling; wait for the planned move to finish")
            if state.state == "fault":
                raise ValueError("position controller is faulted; inspect CAN state before retrying")
            assert state.limits is not None
            state.limits.validate_angle(target)
            refuse_expired(start_by)
            state.accept_target(target, now=now)
            return self._snapshot_axis(state, now)

    def set_waypoints(
        self,
        destinations: Sequence[Mapping[int, float]],
        *,
        requested_duration_seconds: float | None = None,
        allow_retarget: bool = True,
        now: float | None = None,
        requested_by: str | None = None,
        start_by: float | None = None,
    ) -> dict[str, Any]:
        """Plan and start one synchronized route through exact Pan/Tilt points."""

        if not isinstance(allow_retarget, bool):
            raise ValueError("allow_retarget must be a boolean")
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            if self._position_controller.owns_path:
                if not allow_retarget:
                    raise ValueError("active path replacement is disabled for experiment-owned motion")
                result = self._position_controller.replace_active_path(
                    self._axes,
                    destinations,
                    requested_duration_seconds=requested_duration_seconds,
                    now=now,
                    requested_by=requested_by,
                    start_by=start_by,
                )
            else:
                path = self._position_controller.start(
                    self._axes,
                    destinations,
                    update_rate_hz=self._update_rate_hz,
                    requested_duration_seconds=requested_duration_seconds,
                    now=now,
                    start_by=start_by,
                )
                result = {"status": "accepted", "path": path}
            if result.get("status") == "accepted":
                result["motion"] = self.snapshot(now=now)
            return result

    def retarget_latest_pose(
        self,
        destination: Mapping[int, float],
        *,
        now: float | None = None,
        requested_by: str | None = None,
        start_by: float | None = None,
    ) -> dict[str, Any]:
        """Replace the active coupled path, rejecting idle and settle states."""

        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            result = self._position_controller.retarget_latest_pose(
                self._axes, destination, now=now, requested_by=requested_by, start_by=start_by
            )
            if result.get("status") == "accepted":
                result["motion"] = self.snapshot(now=now)
            return result

    def request_stop(
        self, node_id: int, *, now: float | None = None, requested_by: str | None = None
    ) -> dict[str, Any]:
        self._axis(node_id)
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            path_axes = self._position_controller.request_stop_if_coordinated(
                node_id,
                self._axes,
                now=now,
                requested_by=requested_by,
            )
            if path_axes is not None:
                return {
                    "coordinated_stop": True,
                    "path_id": self._axes[node_id].path_id,
                    "axes": {
                        str(path_axis): self._snapshot_axis(self._axes[path_axis], now)
                        for path_axis in path_axes
                    },
                }
            state = self._axes[node_id]
            if state.planner is None or state.state in {"speed", "fault"}:
                return self._snapshot_axis(state, now)
            if state.state == "stopping":
                return self._snapshot_axis(state, now)
            if state.state in {"ready", "settled"}:
                position = state.last_reference.position_deg if state.last_reference else 0.0
                state.begin_stationary_settle(position)
                return self._snapshot_axis(state, now)
            state.start_single_axis_stop(now=now)
            return self._snapshot_axis(state, now)

    @staticmethod
    def _stationary_settle_can_be_released(state: _AxisMotionState, now: float) -> bool:
        return stationary_settle_can_be_released(state, now)

    def release_reference(
        self, node_id: int, *, now: float | None = None, requested_by: str | None = None
    ) -> dict[str, Any]:
        self._axis(node_id)
        now = time.monotonic() if now is None else now
        if not math.isfinite(now):
            raise ValueError("motion time must be finite monotonic time")
        with self._lock:
            state = self._axes[node_id]
            path_id = state.path_id
            if (
                self._position_controller.owns_axis(node_id)
                and not self._position_controller.release_barrier_satisfied(
                    self._axes,
                    now=now,
                )
            ):
                return {"released": False, "path_id": path_id, **self._snapshot_axis(state, now)}
            if state.state in {"moving", "stopping"} or (
                state.state == "settling"
                and not self._stationary_settle_can_be_released(state, now)
            ):
                return {"released": False, "path_id": path_id, **self._snapshot_axis(state, now)}
            if state.state == "fault":
                raise ValueError("position controller fault must be resolved before release")
            self._position_controller.on_axis_released(node_id, self._axes, now=now, requested_by=requested_by)
            state.release_reference()
            self._f5_followers[node_id].reset()
            return {"released": True, "path_id": path_id, **self._snapshot_axis(state, now)}
