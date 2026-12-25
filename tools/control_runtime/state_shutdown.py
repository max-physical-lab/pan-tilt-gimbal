"""Graceful shutdown and orderly resource cleanup."""

from __future__ import annotations

import threading
import time
from typing import Mapping

from control_runtime.state_constants import (
    API_SHUTDOWN_AUTO_RETURN_RETRY_INTERVAL_SECONDS,
    API_SHUTDOWN_AUTO_RETURN_RETRY_SECONDS,
    API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS,
    API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS,
    API_SHUTDOWN_WORKER_JOIN_TIMEOUTS_SECONDS,
    API_STATIONARY_CAPTURE_REAPER_TIMEOUT_SECONDS,
    AXES,
)
from gimbalctl.encoder.feedback_models import AutoReturnCleanupError


class ApiStateShutdownMixin:
    """Shutdown coordination and capture finalization."""

    def close(self) -> None:
        if self._shutdown_started_at is None:
            self._shutdown_started_at = time.monotonic()
        # Request capture cancellation and start archival finalization before
        # the other bounded shutdown work. Capture cleanup can take seconds,
        # but must overlap runtime closes and worker joins rather than add to
        # their stop budget.
        if self.stationary_capture_reserved():
            self._invalidate_stationary_capture_for_emergency_stop(source="service_shutdown")
        if not getattr(self, "_shutdown_workers_stopped", False):
            candidate_service = getattr(self, "phase1_candidate_service", None)
            study_service = getattr(self, "phase1_study_service", None)
            if study_service is not None:
                try:
                    study_stopped = study_service.close(
                        timeout_seconds=3 * API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS
                    )
                except Exception as exc:
                    study_stopped = False
                    self._record_event(
                        "phase1_study_shutdown_cancel_failed",
                        source="service_shutdown",
                        reason="study_cancel_or_join_failed",
                        details={"error": f"{type(exc).__name__}: {exc}"},
                    )
                if not study_stopped:
                    self._record_event(
                        "phase1_study_shutdown_worker_retained",
                        source="service_shutdown",
                        reason="study_worker_not_terminal_before_shutdown_deadline",
                        details={"worker_retained": True, "can_owner_close_deferred": True},
                    )
            if candidate_service is not None:
                try:
                    candidate_stopped = candidate_service.close(
                        timeout_seconds=3 * API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS
                    )
                except Exception as exc:
                    candidate_stopped = False
                    self._record_event(
                        "phase1_candidate_shutdown_cancel_failed",
                        source="service_shutdown",
                        reason="candidate_cancel_or_join_failed",
                        details={"error": f"{type(exc).__name__}: {exc}"},
                    )
                if not candidate_stopped:
                    self._record_event(
                        "phase1_candidate_shutdown_worker_retained",
                        source="service_shutdown",
                        reason="candidate_worker_not_terminal_before_shutdown_deadline",
                        details={"worker_retained": True, "can_owner_close_deferred": True},
                    )
            self.experiment_runtime.close(timeout=API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS)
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
            with self._motor_command_gate:
                self._record_path_ends()
            self._speed_trace.join(motion_trace_join_timeout)
            self._status_thread.join(timeout=status_join_timeout)
            self._health_thread.join(timeout=health_join_timeout)
            self._shutdown_workers_stopped = True
        self._request_orderly_can_owner_close()

    def _stationary_capture_blocks_owner_close(self) -> bool:
        coordinator = getattr(self, "encoder_capture_coordinator", None)
        if coordinator is not None:
            return coordinator.owner_close_blocked()
        if self.stationary_capture_reserved():
            return True
        for capture_service in (
            getattr(self, "stationary_encoder_capture", None),
            getattr(self, "auto_return_encoder_capture", None),
        ):
            if capture_service is None:
                continue
            try:
                evidence = capture_service.status().as_dict().get("evidence")
            except Exception:
                return True
            if isinstance(evidence, Mapping) and (
                evidence.get("workers_running") is True
                or evidence.get("poll_worker_running") is True
            ):
                return True
        return False

    def _phase1_candidate_worker_running(self) -> bool:
        service = getattr(self, "phase1_candidate_service", None)
        if service is None:
            return False
        try:
            snapshot = service.snapshot().get("experiment")
        except Exception:
            return True
        return isinstance(snapshot, dict) and snapshot.get("worker_running") is True

    def _phase1_study_worker_running(self) -> bool:
        service = getattr(self, "phase1_study_service", None)
        if service is None:
            return False
        try:
            close_blocked = getattr(service, "owner_close_blocked", None)
            if callable(close_blocked):
                return bool(close_blocked())
            snapshot = service.snapshot().get("experiment")
        except Exception:
            return True
        return isinstance(snapshot, dict) and snapshot.get("worker_running") is True

    def _request_orderly_can_owner_close(self) -> None:
        deferred = False
        with self._can_owner_close_lock:
            self._can_owner_close_requested = True
            if self._can_owner_close_complete or self._can_owner_close_attempted:
                return
            if (self._stationary_capture_blocks_owner_close() or self._phase1_candidate_worker_running()
                    or self._phase1_study_worker_running()):
                deferred = True
                worker = self._can_owner_close_reaper
                if worker is None or not worker.is_alive():
                    self._can_owner_close_reaper = threading.Thread(
                        target=self._reap_can_owner_after_capture,
                        name="stationary-capture-can-owner-reaper",
                        daemon=False,
                    )
                    self._can_owner_close_reaper.start()
        if deferred:
            try:
                self._record_event(
                    "stationary_capture_shutdown_owner_close_deferred",
                    source="service_shutdown",
                    reason="CAN owner retained until active capture and candidate workers terminate",
                    details={"owner_retained": True, "candidate_worker_active": self._phase1_candidate_worker_running()},
                )
            except Exception:
                pass
            return
        self._reap_can_owner_after_capture(raise_cleanup_errors=True)

    def _reap_can_owner_after_capture(self, *, raise_cleanup_errors: bool = False) -> None:
        shutdown_started_at = self._shutdown_started_at or time.monotonic()
        deadline = shutdown_started_at + API_STATIONARY_CAPTURE_REAPER_TIMEOUT_SECONDS
        while True:
            if (self._stationary_capture_blocks_owner_close() or self._phase1_candidate_worker_running()
                    or self._phase1_study_worker_running()):
                if time.monotonic() >= deadline:
                    with self._can_owner_close_lock:
                        if self._can_owner_close_attempted or self._can_owner_close_complete:
                            return
                        self._can_owner_close_attempted = True
                    try:
                        self._record_event(
                            "stationary_capture_shutdown_owner_close_timed_out",
                            source="service_shutdown_reaper",
                            reason=(
                                "capture workers remained active for the 75-second reaper budget; "
                                "CAN owner was left open until the service stop timeout"
                            ),
                            details={"owner_retained": True},
                        )
                    except Exception:
                        pass
                    if raise_cleanup_errors:
                        raise TimeoutError(
                            "stationary capture workers remained active; CAN owner retained"
                        )
                    return
                time.sleep(0.025)
                continue

            with self._can_owner_close_lock:
                if self._can_owner_close_complete or self._can_owner_close_attempted:
                    return
                if not self._can_owner_close_requested:
                    return
                if not self._shutdown_workers_stopped:
                    return
                if self._stationary_capture_blocks_owner_close():
                    continue
                self._can_owner_close_attempted = True
            retry_deadline: float | None = None
            while True:
                try:
                    with self.io_lock:
                        if self._stationary_capture_blocks_owner_close():
                            with self._can_owner_close_lock:
                                self._can_owner_close_attempted = False
                            break
                        if not self._shutdown_workers_stopped:
                            with self._can_owner_close_lock:
                                self._can_owner_close_attempted = False
                            break
                        self._drop_bus()
                except AutoReturnCleanupError as error:
                    if raise_cleanup_errors:
                        with self._can_owner_close_lock:
                            self._can_owner_close_attempted = False
                        raise
                    now = time.monotonic()
                    if retry_deadline is None:
                        retry_deadline = min(
                            deadline,
                            now + API_SHUTDOWN_AUTO_RETURN_RETRY_SECONDS,
                        )
                    remaining = retry_deadline - now
                    if remaining < 1.1:
                        try:
                            self._record_event(
                                "stationary_capture_shutdown_owner_close_failed",
                                source="service_shutdown_reaper",
                                reason=f"{type(error).__name__}: {error}",
                                details={"owner_retained": True, "retry_deadline": retry_deadline},
                            )
                        except Exception:
                            pass
                        return
                    time.sleep(min(
                        API_SHUTDOWN_AUTO_RETURN_RETRY_INTERVAL_SECONDS,
                        remaining - 1.1,
                    ))
                    continue
                except Exception as error:
                    try:
                        self._record_event(
                            "stationary_capture_shutdown_owner_close_failed",
                            source="service_shutdown_reaper",
                            reason=f"{type(error).__name__}: {error}",
                            details={"owner_retained": True},
                        )
                    except Exception:
                        pass
                    if raise_cleanup_errors:
                        raise
                    return
                else:
                    with self._can_owner_close_lock:
                        self._can_owner_close_complete = True
                    return
            if time.monotonic() >= deadline:
                return
            continue
