"""Status updates, health monitoring, and event recording."""

from __future__ import annotations

import copy
import json
import sys
import time
from datetime import datetime, timezone
from typing import Any

from control_runtime.state_constants import (
    AUTOMATIC_MOTOR_POWER_CUT,
    AXES,
    EVENT_STATUS_LIMIT,
    MAX_SPEED_RPM,
    MOTOR_POWER_GPIO,
    POWER_CUT_CAN_TIMEOUT,
    POWER_TRANSITION_EVENTS,
    STATUS_FAILSAFE_STREAK,
    STATUS_REFRESH_INTERVAL,
    SYSTEM_HEALTH_REFRESH_INTERVAL,
)
from control_runtime.state_diagnostics import _read_imu_observer_status, _read_system_health
from control_runtime.state_helpers import (
    StatusBusy,
    _error_axis,
    _fan_payload,
    _gpio_error_payload,
    _gpio_payload,
    _loading_axis,
    _power_off_axis,
    _readiness_payload,
    _status_refreshing_snapshot,
)
from gimbal_camera_host import camera_status
from gimbalctl.can.errors import GimbalCanError
from gimbalctl.hardware.gpio import GpioError, GpioState
from gimbalctl.service.release_identity import PROCESS_INSTANCE_ID


class ApiStateStatusHealthMixin:
    """Status polling, health checks, event recording, and diagnostics."""

    def _record_event(
        self,
        event: str,
        *,
        source: str,
        reason: str,
        details: dict[str, Any] | None = None,
        gpio: GpioState | None = None,
        power_transition: bool = False,
    ) -> dict[str, Any]:
        """Record a causal event in memory and in the systemd journal.

        The GPIO state is sampled after the operation whenever possible. This
        deliberately records the command's observed result, not merely the
        desired state, so a post-mortem can distinguish a requested cut from
        a failed GPIO operation.
        """

        if gpio is None:
            try:
                motor_power = getattr(self, "motor_power", None)
                if motor_power is not None:
                    gpio = motor_power.read()
            except GpioError as exc:
                details = {
                    **(details or {}),
                    "gpio_read_error": f"{type(exc).__name__}: {exc}",
                }
        def build_record(sequence: int) -> dict[str, Any]:
            record: dict[str, Any] = {
                "sequence": sequence,
                "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                "monotonic": round(time.monotonic(), 6),
                "process_instance_id": PROCESS_INSTANCE_ID,
                "event": event,
                "source": source,
                "reason": reason,
                "details": copy.deepcopy(details or {}),
            }
            if gpio is not None:
                record["gpio17"] = _gpio_payload(gpio)
            return record

        with self._event_lock:
            record = self._event_journal.append(build_record)
            if power_transition:
                self._last_power_transition = copy.deepcopy(record)
        print(f"[gimbal-event] {json.dumps(record, ensure_ascii=False, sort_keys=True)}", file=sys.stderr, flush=True)
        # An event is a state change: pollers must not see the pre-event status.
        self.invalidate_status_response()
        return record

    def _restore_last_power_transition(self) -> None:
        """Restore API-level power-transition semantics from bounded history."""
        self._last_power_transition = None
        for event in self._event_journal.history:
            if event.get("event") in POWER_TRANSITION_EVENTS:
                self._last_power_transition = copy.deepcopy(event)

    def observability_snapshot(self) -> dict[str, Any]:
        with self._event_lock:
            sequence, events = self._event_journal.snapshot(EVENT_STATUS_LIMIT)
            return {
                "event_sequence": sequence,
                "last_power_transition": copy.deepcopy(self._last_power_transition),
                "recent_events": events,
                "journal": "systemd journal + persistent JSONL + in-memory ring buffer",
                "journal_path": str(self._event_journal.path or "unconfigured"),
            }

    def events_snapshot(self, limit: int = EVENT_STATUS_LIMIT) -> dict[str, Any]:
        with self._event_lock:
            sequence, events = self._event_journal.snapshot(limit)
            return {
                "event_sequence": sequence,
                "events": events,
            }

    def _observe_status_health(self, payload: dict[str, Any]) -> None:
        """Attempt CAN recovery after repeated silence; keep GPIO17 unchanged."""

        active_nodes = set(self._active_speed_nodes())
        if not payload.get("motor_power", {}).get("enabled") or not active_nodes:
            self._status_failure_streak = 0
            return
        offline_active = {
            int(axis["node_id"])
            for axis in payload.get("axes", [])
            if not axis.get("online") and int(axis["node_id"]) in active_nodes
        }
        if offline_active == active_nodes:
            self._status_failure_streak += 1
        else:
            self._status_failure_streak = 0
        if self._status_failure_streak >= STATUS_FAILSAFE_STREAK and self._motion_evidence_is_stale(active_nodes):
            self._stop_and_hold_power(
                sorted(active_nodes),
                source="safety_watchdog",
                reason="status_watchdog_all_axes_offline_and_motion_stale",
                details={
                    "active_nodes": sorted(active_nodes),
                    "failure_streak": self._status_failure_streak,
                },
            )
            self._status_failure_streak = 0
        elif self._status_failure_streak >= STATUS_FAILSAFE_STREAK:
            self._record_event(
                "status_watchdog_deferred",
                source="safety_watchdog",
                reason="status_missed_but_motion_readback_not_stale",
                details={
                    "active_nodes": sorted(active_nodes),
                    "failure_streak": self._status_failure_streak,
                },
            )
            self._status_failure_streak = 0

    def _update_can_transport_health(self, payload: dict[str, Any]) -> None:
        if not payload.get("motor_power", {}).get("enabled"):
            self._mark_can_not_required()
            return
        axes = payload.get("axes", [])
        if any(axis.get("online") for axis in axes):
            self._mark_can_success()
            return
        collisions = [axis.get("error") for axis in axes if axis.get("collision")]
        detail = collisions[0] if collisions else "no CAN axis responded"
        self._mark_can_failure(str(detail))

    def _safe_stop_on_start(self) -> None:
        """Never inherit a motion command across an API restart."""

        self._clear_speed_leases()
        if not self.motor_power.read().logical_on:
            return
        can_safe, stop_details = self._stop_nodes_and_verify(list(AXES))
        time.sleep(stop_details.get("standing_in_seconds", 0.0))  # a drive that loses its torque no longer brakes
        try:
            with self.io_lock:
                with self.bus_session() as bus:
                    for node_id in AXES:
                        try:
                            disable_statuses = bus.enable(
                                node_id,
                                enabled=False,
                                timeout=POWER_CUT_CAN_TIMEOUT,
                            )
                            can_safe = can_safe and bool(disable_statuses)
                        except GimbalCanError:
                            can_safe = False
        except (GimbalCanError, OSError):
            can_safe = False
        if not can_safe:
            self._clear_speed_leases()
            self._record_event(
                "startup_motion_state_unconfirmed",
                source="startup_guard",
                reason="api_restart_can_stop_not_confirmed_power_unchanged",
                details={
                    "stop_details": stop_details,
                    "physical_power_cut": "manual_only",
                    "automatic_motor_power_cut": AUTOMATIC_MOTOR_POWER_CUT,
                },
            )

    def _initial_status(self) -> dict[str, Any]:
        motor_power = self.motor_power.read()
        self._publish_motor_power_observation(motor_power)
        fan = _fan_payload()
        if motor_power.logical_on:
            axes = [_loading_axis(node_id, metadata) for node_id, metadata in AXES.items()]
        else:
            axes = [_power_off_axis(node_id, metadata) for node_id, metadata in AXES.items()]
        motor_power_payload = _gpio_payload(motor_power)
        return {
            "channel": self.channel or "auto",
            "max_speed_rpm": MAX_SPEED_RPM,
            "motor_power": motor_power_payload,
            "fan": fan,
            "axes": axes,
            "readiness": _readiness_payload(motor_power_payload, axes),
            "safety": self._speed_safety_payload(),
            "can_transport": self._can_transport_payload(),
            "encoder_feedback": self._encoder_feedback_payload(),
            "system_health": self.system_health_snapshot(),
            "imu": _read_imu_observer_status(),
            "status_refreshing": True,
        }

    def system_health_snapshot(self) -> dict[str, Any]:
        with self._health_lock:
            payload = copy.deepcopy(self._system_health_payload)
            payload["age_seconds"] = round(
                max(0.0, time.monotonic() - self._system_health_updated_at), 3
            )
            return payload

    def _health_loop(self) -> None:
        while not self._health_stop.wait(SYSTEM_HEALTH_REFRESH_INTERVAL):
            payload = _read_system_health()
            with self._health_lock:
                self._system_health_payload = payload
                self._system_health_updated_at = time.monotonic()

    def request_status_refresh(self) -> None:
        with self._status_lock:
            self._status_payload = self._initial_status()
            self._status_updated_at = time.monotonic()
        self.invalidate_status_response()
        self._status_wakeup.set()

    def status_snapshot(self) -> dict[str, Any]:
        with self._status_lock:
            payload = copy.deepcopy(self._status_payload)
            age_seconds = (
                None
                if not self._status_updated_at
                else round(max(0.0, time.monotonic() - self._status_updated_at), 3)
            )
            payload["status_age_seconds"] = age_seconds
            payload["status_refreshing"] = _status_refreshing_snapshot(
                payload.get("status_refreshing"),
                age_seconds,
                self.motion_runtime.has_active_motion(),
            )
            payload["system_health"] = self.system_health_snapshot()
            payload["observability"] = self.observability_snapshot()
            payload["imu"] = _read_imu_observer_status()
            payload["motion_control"] = self.motion_runtime.snapshot()
            payload["encoder_feedback"] = self._encoder_feedback_payload()
            # In-memory counts, read for this page: the sweep behind the snapshot pauses while a path runs, and
            # status_age_seconds dates only that sweep.
            payload["can_transport"] = {**self._can_transport_payload(), "age_seconds": 0.0}
            payload["runtime_release"] = getattr(self, "runtime_identity", None)
            identity = payload["runtime_release"]
            payload["control_owner_instance_id"] = (
                identity.get("process_instance_id") if isinstance(identity, dict) else None
            )
            payload["control_owner_time_unix_ms"] = time.time_ns() // 1_000_000
            return payload

    def _build_status_response(self) -> tuple[dict[str, Any], bytes]:
        gimbal = self.status_snapshot()
        gimbal["camera"] = camera_status()
        gimbal["recording"] = {"enabled": False, "state": "錄影功能已移除"}
        payload = {"status": "ok", "gimbal": gimbal}
        return payload, json.dumps(payload, ensure_ascii=False).encode("utf-8")

    def status_response(self) -> Any:
        """Shared, pre-serialized ``/api/status`` (see ``StatusResponseCache``)."""

        return self._status_response_cache.get()

    def invalidate_status_response(self) -> None:
        cache = getattr(self, "_status_response_cache", None)
        if cache is not None:
            cache.invalidate()

    def _status_loop(self) -> None:
        while not self._status_stop.is_set():
            self._status_wakeup.wait(timeout=STATUS_REFRESH_INTERVAL)
            self._status_wakeup.clear()
            if self._status_stop.is_set():
                return
            try:
                self._refresh_status_once()
            except Exception as exc:  # noqa: BLE001 - a dead status thread freezes every readback
                try:
                    self._record_event(
                        "status_refresh_failed",
                        source="status_loop",
                        reason=f"{type(exc).__name__}: {exc}",
                        details={},
                    )
                except Exception:  # noqa: BLE001
                    pass

    def _refresh_status_once(self) -> None:
        try:
            payload = self.motor_status()
        except StatusBusy:
            # Keep the last known-good snapshot. A slider/stop/enable
            # command must not wait behind a full telemetry sweep.
            return
        except (GimbalCanError, GpioError, OSError) as exc:
            try:
                motor_power_payload = _gpio_payload(self.motor_power.read())
            except GpioError as gpio_exc:
                motor_power_payload = _gpio_error_payload(MOTOR_POWER_GPIO, gpio_exc)
            fan_payload = _fan_payload()
            payload = {
                "channel": self.channel or "auto",
                "max_speed_rpm": MAX_SPEED_RPM,
                "motor_power": motor_power_payload,
                "fan": fan_payload,
                "axes": [_error_axis(node_id, metadata, exc) for node_id, metadata in AXES.items()],
                "encoder_feedback": self._encoder_feedback_payload(),
                "status_refreshing": False,
            }
            payload["readiness"] = _readiness_payload(payload["motor_power"], payload["axes"])
        self._update_can_transport_health(payload)
        try:
            self._recycle_bus_if_needed(payload)
        except Exception as exc:  # noqa: BLE001 - recovery trouble must not stop the readback
            self._record_event(
                "can_bus_recycle_failed",
                source="transport",
                reason=f"{type(exc).__name__}: {exc}",
                details={},
            )
        self._observe_status_health(payload)
        payload["safety"] = self._speed_safety_payload()
        payload["can_transport"] = self._can_transport_payload()
        payload["encoder_feedback"] = self._encoder_feedback_payload()
        payload["status_refreshing"] = False
        with self._status_lock:
            self._status_payload = payload
            self._status_updated_at = time.monotonic()
        # The cached response may still hold the post-mutation "loading" placeholder; a
        # reader asking right after a stop must see this sweep, not wait out the cache TTL.
        self.invalidate_status_response()
