"""CAN bus session management and transport health tracking."""

from __future__ import annotations

import os
import time
from contextlib import contextmanager
from typing import Any

from control_runtime.state_constants import (
    CAN_COMMAND_TIMEOUT,
    CAN_RECYCLE_BACKOFF_MAX_SECONDS,
    CAN_RX_CHECK_INTERVAL_SECONDS,
    CAN_RX_SILENCE_SECONDS,
    CAN_RECOVERY_FAILURES,
    CAN_RECYCLE_RETRY_BACKOFF_SECONDS,
    CAN_STATUS_TIMEOUT,
    SPEED_ACCELERATION,
)
from control_runtime.state_helpers import _validate_axis
from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.can.owner_runtime import CanOwnerRuntime


class ApiStateCanTransportMixin:
    """CAN ownership, error recovery, and health monitoring."""

    @contextmanager
    def bus_session(self):
        """Compatibility context for the one serialized monolithic CAN session."""

        with self._can_session.session() as bus:
            yield bus

    def _drop_bus(self) -> None:
        self._can_session.drop()

    def _drop_dead_bus(self, *, swallow: bool = False) -> None:
        """Drop a bus that failed, without waiting for the drives to confirm the auto-return disable.

        ``swallow`` keeps a caller that must not die (the motion loop) alive when even the forced drop fails.
        """

        try:
            self._can_session.drop(force=True)
        except (GimbalCanError, OSError):
            if not swallow:
                raise

    def current_can_owner(self) -> CanOwnerRuntime | None:
        """Expose the live owner to typed in-process control collaborators."""

        return self._can_session.current_owner()

    def current_can_bus(self) -> SlcanBus | None:
        """Expose the open bus for read-only transport status serialization."""

        return self._can_session.current_bus()

    def _mark_can_transport_recovering(self) -> None:
        with self._transport_lock:
            self._can_reopen_count += 1
            self._can_transport_state = "recovering"

    def _can_transport_payload(self) -> dict[str, Any]:
        now = time.monotonic()
        bus = self.current_can_bus()
        pacer = self.current_f5_pacer()
        with self._transport_lock:
            channel = getattr(self, "channel", None) or os.environ.get("GIMBAL_CAN_CHANNEL") or "auto"
            resolved_channel = None
            if channel != "auto":
                try:
                    resolved_channel = os.path.realpath(channel)
                except OSError:
                    resolved_channel = None
            return {
                "state": self._can_transport_state,
                "failure_streak": self._can_failure_streak,
                "last_success_age_seconds": (
                    None
                    if not self._can_last_success_at
                    else round(max(0.0, now - self._can_last_success_at), 3)
                ),
                "last_error": self._can_last_error,
                "reopen_count": self._can_reopen_count,
                "channel": channel,
                "resolved_channel": resolved_channel,
                "exclusive_claimed": bool(bus and getattr(bus, "exclusive_claimed", False)),
                "f5_pacer": (
                    {"state": "inline"}
                    if pacer is None
                    else {**pacer.status(), "slot_polls": dict(self._f5_stream.poll_counts)}
                ),
            }

    def _note_adapter_bells(self, bus: Any, now: float) -> None:
        """Record, at most once a second, that the adapter answered something with a BELL (it rejected a command)."""

        adapter = getattr(bus, "adapter", None)
        seen = getattr(self, "_can_adapter_bell_seen", 0)
        if adapter is None or adapter.bell <= seen or now < getattr(self, "_can_adapter_event_at", 0.0) + 1.0:
            return
        self._can_adapter_bell_seen, self._can_adapter_event_at = adapter.bell, now
        self._record_event(
            "can_adapter_bell",
            source="transport",
            reason="adapter_answered_with_bell",
            details={"bell_total": adapter.bell, "new": adapter.bell - seen, "adapter": adapter.snapshot()},
        )

    def _check_can_rx_alive(self, owner: CanOwnerRuntime) -> None:
        """Fault a running trajectory whose enabled encoder stream went silent.

        The F5 writes of a dead bus keep succeeding (they only reach the adapter's serial buffer) and the status sweep is
        suspended during motion, so without this the gimbal flies open loop until the path ends. Raises GimbalCanError,
        which the control loop turns into a stop of the streaming axes. Only axes in their trajectory are judged: the
        settle phase after it legitimately pauses its rows. An axis the pacer polls on its grid is silent when queries
        went out and nothing came back for that long (a poll the pacer never wrote does not count); an auto-return axis,
        when its stream stopped.
        """

        now = time.monotonic()
        if now < getattr(self, "_can_rx_checked_at", 0.0) + CAN_RX_CHECK_INTERVAL_SECONDS:
            return
        self._can_rx_checked_at = now
        self._note_adapter_bells(owner.bus, now)
        feedback = owner.encoder_feedback
        states = feedback.auto_return_states()
        silent: dict[int, float] = {}
        for node_id in self.motion_runtime.axes_in_trajectory():
            age = feedback.slot_poll_silence(node_id, now)
            sample = feedback.latest(node_id)
            if age is None and sample is not None and states.get(feedback.node_to_axis[node_id]) == "enabled":
                age = now - sample.received_at_monotonic
            if age is not None and age > CAN_RX_SILENCE_SECONDS:
                silent[node_id] = round(age, 3)
        if not silent:
            return
        with self._transport_lock:
            self._can_failure_streak = max(self._can_failure_streak, CAN_RECOVERY_FAILURES)  # the next sweep may recycle the bus
        self._record_event(
            "can_rx_silent",
            source="position_controller",
            reason="encoder_stream_silent_during_motion",
            details={"silent_seconds": silent, "threshold_seconds": CAN_RX_SILENCE_SECONDS},
        )
        raise GimbalCanError(
            "CAN receive path silent while the trajectory runs: no encoder frame for "
            + ", ".join(f"{age:.2f} s on node {node_id}" for node_id, age in sorted(silent.items()))
        )

    def _mark_can_success(self) -> None:
        changed = False
        with self._transport_lock:
            changed = self._can_transport_state != "ready"
            self._can_transport_state = "ready"
            self._can_last_success_at = time.monotonic()
            self._can_last_error = None
            self._can_failure_streak = 0
            self._can_recycle_backoff = CAN_RECYCLE_RETRY_BACKOFF_SECONDS
        if changed:
            self._record_event(
                "can_transport_ready",
                source="transport",
                reason="axis_response_observed",
            )

    def _mark_can_failure(self, error: str) -> None:
        changed = False
        failure_streak = 0
        with self._transport_lock:
            changed = self._can_transport_state != "degraded"
            self._can_transport_state = "degraded"
            self._can_last_error = error
            self._can_failure_streak += 1
            failure_streak = self._can_failure_streak
        if changed:
            self._record_event(
                "can_transport_degraded",
                source="transport",
                reason="no_confirmed_axis_response",
                details={"error": error, "failure_streak": failure_streak},
            )

    def _mark_can_not_required(self) -> None:
        changed = False
        with self._transport_lock:
            changed = self._can_transport_state != "not_required"
            self._can_transport_state = "not_required"
            self._can_last_error = None
            self._can_failure_streak = 0
        if changed:
            self._record_event(
                "can_transport_not_required",
                source="transport",
                reason="motor_power_off",
            )

    def _refresh_can_enabled(self, node_id: int) -> bool | None:
        """Synchronously refresh one enable bit before rejecting motion.

        The background telemetry sweep is intentionally best-effort.  A
        single missed read must not be treated as proof that an enabled motor
        became unsafe.  Give the explicit motion command one authoritative
        readback chance before applying the command guard.
        """

        try:
            with self.io_lock:
                with self.bus_session() as bus:
                    readback = bus.read_enable(node_id, timeout=CAN_STATUS_TIMEOUT)
        except (GimbalCanError, OSError) as exc:
            self._mark_can_failure(f"{type(exc).__name__}: {exc}")
            return None
        self._set_can_enabled(node_id, readback)
        with self._axis_status_lock:
            self._axis_retry_after[node_id] = 0.0
        self._mark_can_success()
        return readback

    def _recycle_bus_if_needed(self, payload: dict[str, Any]) -> None:
        axes = payload.get("axes", [])
        if not payload.get("motor_power", {}).get("enabled"):
            return
        if any(axis.get("online") for axis in axes):
            return
        if any(axis.get("collision") for axis in axes):
            return
        if time.monotonic() < getattr(self, "_can_recycle_retry_after", 0.0):
            return
        with self._transport_lock:
            should_recycle = self._can_failure_streak >= CAN_RECOVERY_FAILURES
        if not should_recycle:
            return
        # Fence recycling against workflow admission. The API acquires the
        # same command gate before publishing an experiment lease and retains
        # that lease until the operation has stopped and cleaned up. Holding
        # the gate through the drop makes owner pinning and this recovery path
        # mutually exclusive; an admitted workflow keeps its sole CAN owner.
        with self._motor_command_gate:
            with self._experiment_lock:
                workflow_session = self._experiment_session_id
                workflow_mode = self._experiment_motion_mode
            if workflow_session is not None:
                self._record_event(
                    "can_bus_recycle_deferred",
                    source="transport",
                    reason="workflow_owns_can_owner",
                    details={"session_id": workflow_session, "mode": workflow_mode},
                )
                return
            with self.io_lock:
                with self._experiment_lock:
                    if self._experiment_session_id is not None:
                        return
                try:
                    self._drop_dead_bus()
                except (GimbalCanError, OSError) as error:
                    # Not even the forced drop worked, so the tty stays as it is: this attempt is spent and
                    # failures must accumulate again before the next recycle.
                    self._record_event(
                        "can_bus_recycle_deferred",
                        source="transport",
                        reason="forced_drop_failed",
                        details={"error": f"{type(error).__name__}: {error}", "owner_retained": True},
                    )
                    with self._transport_lock:
                        self._can_failure_streak = 0
                    self._can_recycle_retry_after = time.monotonic() + CAN_RECYCLE_RETRY_BACKOFF_SECONDS
                    return
                # Silent drives (unpowered, unwired) would otherwise be recycled every few seconds: each recycle waits
                # twice as long as the last until an axis answers again.
                backoff = getattr(self, "_can_recycle_backoff", CAN_RECYCLE_RETRY_BACKOFF_SECONDS)
                self._can_recycle_retry_after = time.monotonic() + backoff
                self._can_recycle_backoff = min(backoff * 2.0, CAN_RECYCLE_BACKOFF_MAX_SECONDS)
        with self._transport_lock:
            self._can_transport_state = "recovering"
            self._can_failure_streak = 0

    def set_can_enable(self, node_id: int, enabled: bool) -> dict[str, Any]:
        _validate_axis(node_id)
        motion_runtime = getattr(self, "motion_runtime", None)
        if motion_runtime is not None and motion_runtime.has_reference(node_id):
            return {
                "status": "blocked",
                "node_id": node_id,
                "enabled": enabled,
                "reason": "release planned-position mode before changing CAN enable state",
            }
        if not self.motor_power.read().logical_on:
            self._clear_speed_leases()
            return {
                "status": "blocked",
                "node_id": node_id,
                "enabled": enabled,
                "reason": "motor_power_gpio17_is_off",
            }
        self._claim_speed(node_id)
        if not enabled:
            self._set_speed_lease(node_id, 0)
        stop_readback: Any | None = None
        with self.io_lock:
            with self.bus_session() as bus:
                try:
                    if not enabled:
                        bus.send_speed(
                            node_id,
                            speed_rpm=0,
                            clockwise=False,
                            acceleration=SPEED_ACCELERATION,
                        )
                        stop_readback, _ = self._read_speed_with_retries(bus, node_id)
                        if abs(int(stop_readback.rpm)) > 1:
                            self._record_event(
                                "can_disable_blocked_motion",
                                source="command_guard",
                                reason="can_release_requires_verified_near_zero_speed",
                                details={
                                    "node_id": node_id,
                                    "stop_readback_rpm": int(stop_readback.rpm),
                                    "motor_power_cut": False,
                                },
                            )
                            return {
                                "status": "blocked",
                                "node_id": node_id,
                                "enabled": self._get_can_enabled(node_id),
                                "stop_readback_rpm": int(stop_readback.rpm),
                                "reason": "motor_is_still_moving",
                                "recovery": "keep_can_enabled_and_retry_after_verified_stop",
                            }
                    ack_statuses = bus.enable(node_id, enabled=enabled, timeout=CAN_COMMAND_TIMEOUT)
                    readback = bus.read_enable(node_id, timeout=CAN_STATUS_TIMEOUT)
                except (GimbalCanError, OSError) as exc:
                    self._mark_can_failure(f"{type(exc).__name__}: {exc}")
                    if not enabled:
                        self._record_event(
                            "can_disable_outcome_unknown",
                            source="command_guard",
                            reason="can_disable_failed_power_kept_on",
                            details={
                                "node_id": node_id,
                                "error": f"{type(exc).__name__}: {exc}",
                                "physical_power_cut": "manual_only",
                            },
                        )
                    return {
                        "status": "can_enable_outcome_unknown",
                        "node_id": node_id,
                        "enabled": enabled,
                        "error": f"{type(exc).__name__}: {exc}",
                        "recovery": "retry_can_disable_or_manual_power_cut" if not enabled else "read_status_before_any_retry",
                    }
                if not ack_statuses:
                    self._mark_can_failure("CAN enable command received no acknowledgement")
                    if not enabled:
                        self._record_event(
                            "can_disable_outcome_unknown",
                            source="command_guard",
                            reason="can_disable_no_acknowledgement_power_kept_on",
                            details={
                                "node_id": node_id,
                                "physical_power_cut": "manual_only",
                            },
                        )
                    return {
                        "status": "can_enable_outcome_unknown",
                        "node_id": node_id,
                        "enabled": enabled,
                        "error": "CAN enable command received no acknowledgement",
                        "recovery": "retry_can_disable_or_manual_power_cut" if not enabled else "read_status_before_any_retry",
                    }
        self._set_can_enabled(node_id, readback)
        self._mark_can_success()
        return {
            "status": "ok",
            "node_id": node_id,
            "enabled": readback,
            "ack_statuses": ack_statuses,
            "stop_readback_rpm": None if stop_readback is None else stop_readback.rpm,
        }
