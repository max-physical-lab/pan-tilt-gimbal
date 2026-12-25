"""Graceful shutdown and orderly resource cleanup."""

from __future__ import annotations

import time

from control_runtime.state_constants import (
    API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS,
    API_SHUTDOWN_WORKER_JOIN_TIMEOUTS_SECONDS,
    AXES,
)


class ApiStateShutdownMixin:
    """Shutdown coordination."""

    def close(self) -> None:
        """Stop motion, then the workers, then the CAN owner; an ``AutoReturnCleanupError`` leaves the owner open for a retry."""

        if not self._shutdown_workers_stopped:
            self.position_control_service.overtake("the shutdown")
            path_id = None
            for node_id in AXES:
                if self.motion_runtime.has_active_motion(node_id):
                    with self._position_setpoint_gate:
                        stop = self.motion_runtime.request_stop(node_id, requested_by="service_shutdown")
                    path_id = stop.get("path_id")
            turning = [node_id for node_id in AXES if self.speed_lease_registry.snapshot(node_id).expires_at]
            if turning:  # nobody is left to expire the lease, and the drive would hold the speed for good
                self._stop_and_hold_power(turning, source="service_shutdown", reason="service_shutdown", details={})
            settle_deadline = time.monotonic() + API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS
            while self.motion_runtime.has_active_motion() and time.monotonic() < settle_deadline:
                time.sleep(0.01)
            if self.motion_runtime.has_active_motion():
                self._record_event(
                    "planned_position_shutdown_stop_unconfirmed",
                    source="service_shutdown",
                    reason="planned_stop_did_not_reach_encoder_confirmed_settle_before_timeout",
                    details={
                        "path_id": path_id,
                        "timeout_seconds": API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS,
                        "motor_power_cut": False,
                    },
                )
            self._safety_stop.set()
            self._motor_power_stop.set()
            self._motion_control_stop.set()
            self._speed_trace.request_stop()
            self._status_stop.set()
            self._health_stop.set()
            self._status_wakeup.set()
            (
                safety_join_timeout,
                motor_power_join_timeout,
                motion_control_join_timeout,
                motion_trace_join_timeout,
                status_join_timeout,
                health_join_timeout,
            ) = API_SHUTDOWN_WORKER_JOIN_TIMEOUTS_SECONDS
            self._safety_thread.join(timeout=safety_join_timeout)
            self._motor_power_thread.join(timeout=motor_power_join_timeout)
            self._motion_control_thread.join(timeout=motion_control_join_timeout)
            self.job_journal.close()
            self._speed_trace.join(motion_trace_join_timeout)
            self._status_thread.join(timeout=status_join_timeout)
            self._health_thread.join(timeout=health_join_timeout)
            self._shutdown_workers_stopped = True
        with self.io_lock:
            self._drop_bus()
