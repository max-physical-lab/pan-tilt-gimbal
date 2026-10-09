"""Motion command execution and verification."""

from __future__ import annotations

import time
from typing import Any

from gimbalctl.sweep.runtime_limits import (
    F5_ACCELERATION,
    F6_ACCELERATION,
    MAX_ENCODER_STOP_DELTA_COUNTS,
    MIN_STOP_STABLE_INTERVAL_SECONDS,
    PILOT_LEASE_RENEW_INTERVAL_SECONDS,
)
from gimbalctl.sweep.runtime_records import SweepRuntimeError


class SineSweepMotionControlMixin:
    """Motor control, speed regulation, and stop verification."""

    def _wait_for_f5_target(
        self,
        session_id: str,
        *,
        target_counts: int,
        center_angle_degrees: float,
        max_excursion_degrees: float,
        timeout_seconds: float,
        lease_speed_rpm: int,
    ) -> dict[str, Any]:
        deadline = time.monotonic() + timeout_seconds
        settled_samples = 0
        last: dict[str, Any] | None = None
        while time.monotonic() < deadline:
            if self._cancel.is_set():
                raise SweepRuntimeError("cancelled while waiting for the F5 position target")
            last = self.read_encoder(session_id)
            # CAN readback is independent of the F5 command stream and takes
            # tens of milliseconds. Refresh after each read so the 100 ms
            # watchdog lease does not stop a healthy, still-settling move.
            self.renew_lease(session_id, lease_speed_rpm)
            actual_angle = float(last["zero_relative_platform_degrees"])
            if abs(actual_angle - center_angle_degrees) > max_excursion_degrees:
                raise SweepRuntimeError(
                    "F5 pilot exceeded its ±1.5 degree bounded movement envelope: "
                    f"center={center_angle_degrees:.3f}, actual={actual_angle:.3f}"
                )
            position_error = abs(int(last["coordinate_counts"]) - target_counts)
            if position_error <= MAX_ENCODER_STOP_DELTA_COUNTS and abs(int(last["speed_rpm"])) <= 1:
                settled_samples += 1
                if settled_samples >= 2:
                    return last
            else:
                settled_samples = 0
            self._cancel.wait(PILOT_LEASE_RENEW_INTERVAL_SECONDS)
        if last is None:
            raise SweepRuntimeError("F5 position pilot produced no encoder readback")
        raise SweepRuntimeError(
            "F5 position target did not settle within 3 seconds: "
            f"target={target_counts}, actual={last['coordinate_counts']}, speed={last['speed_rpm']} RPM"
        )

    def _hold_pilot_speed(self, session_id: str, duration_seconds: float) -> None:
        """Hold a short pilot command only while continuously renewing its lease."""
        pulse_deadline = time.monotonic() + duration_seconds
        self.send_speed(session_id, 2, F6_ACCELERATION)
        self.renew_lease(session_id, 2)
        while True:
            remaining = pulse_deadline - time.monotonic()
            if remaining <= 0:
                return
            if self._cancel.wait(min(PILOT_LEASE_RENEW_INTERVAL_SECONDS, remaining)):
                raise SweepRuntimeError("cancelled during IMU axis pilot")
            if time.monotonic() < pulse_deadline:
                self.renew_lease(session_id, 2)

    def _stop_and_verify(
        self,
        session_id: str,
        *,
        motion_mode: str | None = None,
    ) -> dict[str, Any]:
        self._last_stop_result = None
        selected_mode = motion_mode or self._active_motion_mode or "speed"
        stable_delta: int | None = None
        last_error: str | None = None
        before: dict[str, Any] | None = None
        for attempt in range(1, 4):
            try:
                if selected_mode == "position":
                    self.send_position(session_id, 0, 0, F5_ACCELERATION)
                elif selected_mode == "speed":
                    self.send_speed(session_id, 0, F6_ACCELERATION)
                else:
                    raise SweepRuntimeError(f"unknown motion mode for stop: {selected_mode}")
                self.renew_lease(session_id, 0)
                first = self.read_encoder(session_id)
                time.sleep(MIN_STOP_STABLE_INTERVAL_SECONDS)
                second = self.read_encoder(session_id)
                stable_delta = int(second["coordinate_counts"]) - int(first["coordinate_counts"])
                if abs(int(second["speed_rpm"])) <= 1 and abs(stable_delta) <= MAX_ENCODER_STOP_DELTA_COUNTS:
                    result = {
                        "confirmed": True,
                        "attempts": attempt,
                        "speed_readback_rpm": second["speed_rpm"],
                        "stable_delta_counts": stable_delta,
                        "encoder_first": first,
                        "encoder_final": second,
                        "gpio17_changed": False,
                    }
                    self._last_stop_result = dict(result)
                    return result
                before = second
                last_error = f"speed={second['speed_rpm']} rpm, encoder_delta={stable_delta} counts"
            except Exception as exc:  # noqa: BLE001
                last_error = f"{type(exc).__name__}: {exc}"
            if attempt < 3:
                self._cancel.wait(0.05)
        result = {
            "confirmed": False,
            "attempts": 3,
            "speed_readback_rpm": before.get("speed_rpm") if before else None,
            "stable_delta_counts": stable_delta,
            "error": last_error or "stop verification failed",
            "gpio17_changed": False,
        }
        self._last_stop_result = dict(result)
        return result

    def _try_emergency_stop(self, run_id: str, reason: str) -> dict[str, Any] | None:
        try:
            result = self._stop_and_verify(run_id, motion_mode=self._active_motion_mode)
            self._best_effort_event("emergency_can_stop_attempted", {"reason": reason, **result})
            return result
        except Exception as exc:  # noqa: BLE001
            self._best_effort_event("emergency_can_stop_failed", {"reason": reason, "error": f"{type(exc).__name__}: {exc}"})
            return None
