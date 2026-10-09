"""Pre-run setup and sensor calibration."""

from __future__ import annotations

import math
import statistics
import time
import uuid
from pathlib import Path
from typing import Any

from gimbalctl.motion.axis_calibration import PAN_GEAR_REDUCTION_RATIO
from gimbalctl.sweep.analysis import SweepCell, platform_position_offset_to_encoder_counts
from gimbalctl.sweep.runtime_limits import (
    ENCODER_COUNTS_PER_MOTOR_REVOLUTION,
    F5_ACCELERATION,
    F5_REFERENCE_SPEED_RPM,
    F6_ACCELERATION,
    MAX_ENCODER_DEVIATION_DEGREES,
    MAX_ENCODER_STOP_DELTA_COUNTS,
    MAX_PLATFORM_ANGLE_DEGREES,
    MIN_PILOT_ENCODER_DELTA_DEGREES,
    MIN_PILOT_IMU_RATE_DPS,
    PILOT_LEASE_RENEW_INTERVAL_SECONDS,
    RUN_BASELINE_SECONDS,
    STOP_DISTANCE_MARGIN_DEGREES,
)
from gimbalctl.sweep.runtime_records import (
    SweepRuntimeError,
    _append_failure,
    _archive_capture,
    _read_jsonl,
    _utc_now,
    _write_json_atomic,
    _write_new_json,
)
from gimbalctl.sweep.runtime_signal import _estimate_stationary_baseline


class SineSweepSetupCalibrationMixin:
    """Preflight checks, sensor calibration, and reference frame verification."""

    def _check_preflight(self, *, cell: SweepCell | None = None) -> dict[str, Any]:
        state = self._check_health(self.preflight())
        if state.get("pan_online") is not True or state.get("pan_can_enabled") is not True:
            raise SweepRuntimeError("Pan CAN ID 1 is not online and CAN-enabled")
        speed = state.get("pan_speed_rpm")
        if not isinstance(speed, (int, float)) or isinstance(speed, bool) or abs(speed) > 1:
            raise SweepRuntimeError("Pan speed readback is not near zero")
        angle = state.get("pan_zero_relative_platform_degrees")
        if not isinstance(angle, (int, float)) or isinstance(angle, bool) or not math.isfinite(angle):
            raise SweepRuntimeError("Pan 0x31 encoder coordinate is unavailable")
        if cell is not None:
            # F5 holds a bounded absolute position target; a lost host stream
            # does not leave an unbounded velocity command running. Reserve
            # room for the measured tracking envelope and mechanical margin.
            margin = MAX_ENCODER_DEVIATION_DEGREES + STOP_DISTANCE_MARGIN_DEGREES
            if abs(float(angle)) + cell.amplitude_deg + margin > MAX_PLATFORM_ANGLE_DEGREES:
                raise SweepRuntimeError(
                    f"run would exceed ±90 degree travel from its measured starting pose: "
                    f"center={float(angle):.3f}, A={cell.amplitude_deg:.1f}, reserve={margin:.1f}"
                )
        return state

    def _calibrate_sensor_axis(self, session_dir: Path, session_id: str) -> dict[str, Any]:
        self._active_motion_mode = "speed"
        pilot_id = str(uuid.uuid4())
        pilot_dir = session_dir / "pilot"
        pilot_dir.mkdir(mode=0o700, exist_ok=False)
        metadata = {"kind": "pan-axis-sign-and-mount-pilot", "motor_rpm": 2, "duration_seconds": 0.35}
        capture = self._capture("start", pilot_id, session_id, metadata)
        capture_path = Path(str(capture["path"]))
        try:
            pilot_state = self._check_preflight()
            initial = self.read_encoder(session_id)
            baseline_start = time.monotonic()
            if self._cancel.wait(RUN_BASELINE_SECONDS):
                raise SweepRuntimeError("cancelled during IMU baseline collection")
            baseline_end = time.monotonic()
            self._check_preflight()
            baseline_records = _read_jsonl(capture_path)
            baseline = _estimate_stationary_baseline(
                baseline_records,
                start_monotonic=baseline_start,
                end_monotonic=baseline_end,
            )
            center = float(initial["zero_relative_platform_degrees"])
            if 1.5 + STOP_DISTANCE_MARGIN_DEGREES > MAX_PLATFORM_ANGLE_DEGREES:
                raise SweepRuntimeError(
                    f"Pan position {center:.3f} degree leaves insufficient room for the axis-direction pilot"
                )
            pulse_start = time.monotonic()
            self._last_stop_result = None
            self._hold_pilot_speed(session_id, 0.35)
        finally:
            stop_result = self._stop_and_verify(session_id, motion_mode="speed")
            capture_end = self._capture("stop", pilot_id, session_id, metadata)
        archive_info = _archive_capture(capture_path, pilot_dir / "imu.jsonl", capture_end)
        if not stop_result["confirmed"]:
            raise SweepRuntimeError("IMU axis pilot stopped without verified zero speed")
        final = stop_result["encoder_final"]
        coordinate_delta_counts = int(final["coordinate_counts"]) - int(initial["coordinate_counts"])
        delta_platform_deg = (
            coordinate_delta_counts
            * 360.0
            / ENCODER_COUNTS_PER_MOTOR_REVOLUTION
            / PAN_GEAR_REDUCTION_RATIO
        )
        if abs(delta_platform_deg) < MIN_PILOT_ENCODER_DELTA_DEGREES:
            raise SweepRuntimeError(
                f"Pan axis pilot did not produce a measurable Encoder change: {delta_platform_deg:.4f} degree"
            )
        encoder_direction = 1 if delta_platform_deg > 0 else -1
        imu_records = _read_jsonl(capture_path)
        movement_rows = [
            row for row in imu_records
            if isinstance(row.get("gyro_monotonic"), (int, float))
            and pulse_start <= float(row["gyro_monotonic"]) <= float(capture_end.get("status_monotonic", time.monotonic()))
        ]
        projected = [
            sum(
                (float(row["gyro_dps"][axis]) - baseline["gyro_mean_dps_not_proven_bias"][axis])
                * baseline["gravity_axis_unit"][axis]
                for axis in range(3)
            )
            for row in movement_rows
            if isinstance(row.get("gyro_dps"), list) and len(row["gyro_dps"]) == 3
        ]
        if len(projected) < 5:
            raise SweepRuntimeError(f"Pan pilot captured too few gyro samples: {len(projected)}")
        mean_projected = statistics.fmean(projected)
        if abs(mean_projected) < MIN_PILOT_IMU_RATE_DPS:
            raise SweepRuntimeError(
                "IMU does not show a clear Pan rotation response; it may not be mounted on the rotating platform"
            )
        imu_direction = 1 if mean_projected * encoder_direction > 0 else -1
        result = {
            "pilot_run_id": pilot_id,
            "imu_raw_path": archive_info["path"],
            "observer_capture_path": str(capture_path),
            "imu_archive": archive_info,
            "encoder_initial": initial,
            "encoder_final": final,
            "platform_delta_degrees": delta_platform_deg,
            "encoder_direction_for_positive_platform_motion": encoder_direction,
            "gyro_projection_mean_dps": mean_projected,
            "imu_direction_for_positive_platform_motion": imu_direction,
            "imu_sample_count_in_pulse": len(projected),
            "stationary_baseline": baseline,
            "gpio17_power_was_on": pilot_state.get("motor_power_enabled"),
            "motor_rpm": 2,
            "acceleration_parameter": F6_ACCELERATION,
            "stop_confirmed": stop_result["confirmed"],
            "stop_attempts": stop_result["attempts"],
            "encoder_delta_after_stop_check_counts": stop_result["stable_delta_counts"],
        }
        _write_new_json(pilot_dir / "calibration.json", result)
        return result

    def _verify_f5_coordinate_reference(self, session_dir: Path, session_id: str) -> None:
        """Verify F5's coordinate basis, then make a small out-and-back move."""

        self._active_motion_mode = "position"
        pilot_dir = session_dir / "pilot"
        started = self.read_encoder(session_id)
        start_counts = int(started["coordinate_counts"])
        start_angle = float(started["zero_relative_platform_degrees"])
        movement_offset_deg = 1.5
        if abs(start_angle) + movement_offset_deg + STOP_DISTANCE_MARGIN_DEGREES >= MAX_PLATFORM_ANGLE_DEGREES:
            raise SweepRuntimeError("F5 position pilot would enter the reserved ±90 degree boundary")
        target_counts = start_counts + platform_position_offset_to_encoder_counts(
            movement_offset_deg,
            gear_reduction_ratio=PAN_GEAR_REDUCTION_RATIO,
        )
        if not -(1 << 23) < target_counts < (1 << 23):
            raise SweepRuntimeError("F5 position pilot target is outside the signed 24-bit coordinate range")
        pilot_id = str(uuid.uuid4())
        metadata = {
            "kind": "f5-position-mode-coordinate-and-motion-pilot",
            "target_platform_offset_degrees": movement_offset_deg,
            "speed_limit_rpm": 5,
            "acceleration_parameter": F5_ACCELERATION,
        }
        capture = self._capture("start", pilot_id, session_id, metadata)
        capture_path = Path(str(capture["path"]))
        result: dict[str, Any] = {
            "schema": "pan-tilt-gimbal.f5-position-pilot.v1",
            "started_at_utc": _utc_now(),
            "start_encoder": started,
            "hold_coordinate_counts": start_counts,
            "target_coordinate_counts": target_counts,
            "target_platform_offset_degrees": movement_offset_deg,
            "speed_limit_rpm": 5,
            "acceleration_parameter": F5_ACCELERATION,
            "observer_capture_path": str(capture_path),
            "gpio17_changed": False,
            "state": "running",
        }
        _write_new_json(pilot_dir / "f5-position-pilot.json", result)
        error: str | None = None
        outbound: dict[str, Any] | None = None
        returned: dict[str, Any] | None = None
        stop_result: dict[str, Any] | None = None
        capture_end: dict[str, Any] | None = None
        archive: dict[str, Any] | None = None
        try:
            # First prove that the 0x31 coordinate is a no-op F5 target.
            self._last_stop_result = None
            self.send_position(session_id, start_counts, F5_REFERENCE_SPEED_RPM, F5_ACCELERATION)
            self.renew_lease(session_id, F5_REFERENCE_SPEED_RPM)
            hold_deadline = time.monotonic() + 0.25
            while time.monotonic() < hold_deadline:
                if self._cancel.wait(
                    min(PILOT_LEASE_RENEW_INTERVAL_SECONDS, max(0.0, hold_deadline - time.monotonic()))
                ):
                    raise SweepRuntimeError("cancelled during F5 coordinate hold check")
                held = self.read_encoder(session_id)
                # This lease is deliberately short (100 ms); keep the no-op
                # coordinate check alive while the independent CAN read runs.
                self.renew_lease(session_id, F5_REFERENCE_SPEED_RPM)
                hold_delta = int(held["coordinate_counts"]) - start_counts
                if abs(hold_delta) > MAX_ENCODER_STOP_DELTA_COUNTS:
                    raise SweepRuntimeError(
                        "F5 target at the measured live coordinate moved the Pan axis "
                        f"by {hold_delta * 360.0 / ENCODER_COUNTS_PER_MOTOR_REVOLUTION / PAN_GEAR_REDUCTION_RATIO:.3f} degree"
                    )
                hold_speed_rpm = int(held["speed_rpm"])
                if abs(hold_speed_rpm) > 1:
                    raise SweepRuntimeError(
                        "F5 target at the measured live coordinate did not settle: "
                        f"speed readback is {hold_speed_rpm} RPM"
                    )
            self.renew_lease(session_id, None)

            # Then prove that F5 can move to a known, small target and return.
            move_started = time.monotonic()
            self.send_position(session_id, target_counts, 5, F5_ACCELERATION)
            self.renew_lease(session_id, 5)
            outbound = self._wait_for_f5_target(
                session_id,
                target_counts=target_counts,
                center_angle_degrees=start_angle,
                max_excursion_degrees=movement_offset_deg + 0.75,
                timeout_seconds=3.0,
                lease_speed_rpm=5,
            )
            move_peak = max(
                abs(float(outbound["zero_relative_platform_degrees"]) - start_angle),
                0.0,
            )
            return_started = time.monotonic()
            self.send_position(session_id, start_counts, 5, F5_ACCELERATION)
            self.renew_lease(session_id, 5)
            returned = self._wait_for_f5_target(
                session_id,
                target_counts=start_counts,
                center_angle_degrees=start_angle,
                max_excursion_degrees=movement_offset_deg + 0.75,
                timeout_seconds=3.0,
                lease_speed_rpm=5,
            )
            stop_result = self._stop_and_verify(session_id, motion_mode="position")
            self.renew_lease(session_id, None)
            if not stop_result["confirmed"]:
                raise SweepRuntimeError("F5 pilot returned to its start coordinate but stop was not confirmed")
            result.update(
                {
                    "state": "passed",
                    "outbound_encoder": outbound,
                    "return_encoder": returned,
                    "outbound_delta_counts": int(outbound["coordinate_counts"]) - start_counts,
                    "outbound_delta_platform_degrees": (
                        (int(outbound["coordinate_counts"]) - start_counts)
                        * 360.0
                        / ENCODER_COUNTS_PER_MOTOR_REVOLUTION
                        / PAN_GEAR_REDUCTION_RATIO
                    ),
                    "outbound_final_readback_excursion_degrees": move_peak,
                    "outbound_duration_seconds": return_started - move_started,
                    "return_duration_seconds": time.monotonic() - return_started,
                    "stop": stop_result,
                }
            )
        except Exception as exc:
            error = f"{type(exc).__name__}: {exc}"
            try:
                stop_result = self._stop_and_verify(session_id, motion_mode="position")
            except Exception as stop_exc:  # noqa: BLE001
                stop_result = {
                    "confirmed": False,
                    "error": f"{type(stop_exc).__name__}: {stop_exc}",
                    "gpio17_changed": False,
                }
        finally:
            try:
                self.renew_lease(session_id, None)
            except Exception as exc:  # noqa: BLE001
                error = _append_failure(error, f"clear pilot lease failed: {type(exc).__name__}: {exc}")
            try:
                capture_end = self._capture("stop", pilot_id, session_id, metadata)
                archive = _archive_capture(capture_path, pilot_dir / "f5-position-pilot-imu.jsonl", capture_end)
            except Exception as exc:  # noqa: BLE001
                error = _append_failure(error, f"archive F5 pilot IMU failed: {type(exc).__name__}: {exc}")
        result.update(
            {
                "state": "failed" if error else "passed",
                "error": error,
                "stop": stop_result,
                "imu_capture_status": capture_end,
                "imu_archive": archive,
            }
        )
        _write_json_atomic(pilot_dir / "f5-position-pilot.json", result)
        if error:
            raise SweepRuntimeError(error)
