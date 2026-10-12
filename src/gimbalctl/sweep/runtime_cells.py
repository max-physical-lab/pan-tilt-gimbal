"""Measurement cell execution and data capture."""

from __future__ import annotations

import math
import statistics
import time
from dataclasses import asdict
from pathlib import Path
from typing import Any

from gimbalctl.motion.axis_calibration import PAN_GEAR_REDUCTION_RATIO
from gimbalctl.sweep.analysis import (
    SweepCell,
    fit_gyro_sine,
    platform_position_offset_to_encoder_counts,
    position_speed_limit_for_cell,
    sine_position_and_velocity,
)
from gimbalctl.sweep.runtime_limits import (
    ENCODER_COUNTS_PER_MOTOR_REVOLUTION,
    ENCODER_SAMPLE_INTERVAL_SECONDS,
    F5_ACCELERATION,
    MAX_COMMAND_WRITE_GAP_SECONDS,
    MAX_ENCODER_DEVIATION_DEGREES,
    MAX_PLATFORM_ANGLE_DEGREES,
    MIN_TRACKING_SIGNAL_TO_RESIDUAL_RATIO,
    MONITOR_INTERVAL_SECONDS,
    RUN_BASELINE_SECONDS,
    RUN_TAIL_SECONDS,
    STOP_DISTANCE_MARGIN_DEGREES,
)
from gimbalctl.sweep.runtime_records import (
    SweepRuntimeError,
    _JsonlWriter,
    _append_failure,
    _archive_capture,
    _read_jsonl,
    _utc_now,
    _write_new_json,
)
from gimbalctl.sweep.runtime_signal import _estimate_stationary_baseline, _projected_gyro_rate, _quantile


def _observer_stream_hz(state: dict[str, Any]) -> int:
    """The IMU observer's delivery rate recorded in the preflight, 52 Hz (its default) when unreported."""
    value = state.get("imu_stream_hz")
    return value if type(value) is int and value > 0 else 52


class SineSweepCellExecutionMixin:
    """Sensor data capture and measurement cell execution loop."""

    def _capture(self, action: str, run_id: str, session_id: str, metadata: dict[str, Any]) -> dict[str, Any]:
        if action not in {"start", "stop"}:
            raise ValueError(f"unsupported IMU capture action: {action}")
        expected_state = "capturing" if action == "start" else "complete"
        try:
            result = self.imu_capture(action, run_id, session_id, metadata)
        except Exception as exc:  # noqa: BLE001
            result = {"state": "request_failed", "error": f"{type(exc).__name__}: {exc}"}
        if isinstance(result, dict) and result.get("state") == expected_state and result.get("run_id") == run_id:
            return result
        error = f"IMU capture {action} was not confirmed: {result}"
        if action == "start":
            try:
                cleanup = self.imu_capture("stop", run_id, session_id, metadata)
            except Exception as exc:  # noqa: BLE001
                cleanup = {"state": "request_failed", "error": f"{type(exc).__name__}: {exc}"}
            self._best_effort_event(
                "imu_capture_start_unconfirmed_cleanup",
                {"run_id": run_id, "start_result": result, "stop_result": cleanup},
            )
        raise SweepRuntimeError(error)

    def _run_cell(
        self,
        *,
        session_dir: Path,
        session_id: str,
        seed: int,
        row: dict[str, Any],
        cell: SweepCell,
        calibration: dict[str, Any],
    ) -> dict[str, Any]:
        run_id = str(row["run_id"])
        run_dir = session_dir / "runs" / f"{int(row['index']):03d}-{run_id}"
        run_dir.mkdir(mode=0o700, parents=True, exist_ok=False)
        state = self._check_preflight(cell=cell)
        capture_metadata = {"kind": "fixed-frequency-pan-sine", **row, "session_id": session_id}
        capture = self._capture("start", run_id, session_id, capture_metadata)
        cleanup: dict[str, Any] = {
            "stop_confirmed": False,
            "capture_stopped": False,
            "capture_archived": False,
        }
        try:
            return self._run_cell_captured(
                session_dir=session_dir,
                session_id=session_id,
                seed=seed,
                row=row,
                cell=cell,
                calibration=calibration,
                run_dir=run_dir,
                state=state,
                capture=capture,
                capture_metadata=capture_metadata,
                cleanup=cleanup,
            )
        except BaseException:
            if not cleanup["stop_confirmed"]:
                try:
                    stop_result = self._stop_and_verify(session_id)
                    cleanup["stop_confirmed"] = bool(stop_result.get("confirmed"))
                    self._best_effort_event("run_cleanup_stop", {"run_id": run_id, **stop_result})
                except Exception as exc:  # noqa: BLE001
                    self._best_effort_event(
                        "run_cleanup_stop_failed",
                        {"run_id": run_id, "error": f"{type(exc).__name__}: {exc}"},
                    )
            try:
                self.renew_lease(session_id, None)
            except Exception as exc:  # noqa: BLE001
                self._best_effort_event("run_cleanup_lease_clear_failed", {"run_id": run_id, "error": f"{type(exc).__name__}: {exc}"})
            if not cleanup["capture_stopped"]:
                try:
                    capture_end = self._capture("stop", run_id, session_id, capture_metadata)
                    cleanup["capture_status"] = capture_end
                    cleanup["capture_stopped"] = True
                except Exception as exc:  # noqa: BLE001
                    self._best_effort_event(
                        "run_cleanup_capture_stop_failed",
                        {"run_id": run_id, "error": f"{type(exc).__name__}: {exc}"},
                    )
            if cleanup["capture_stopped"] and not cleanup["capture_archived"]:
                try:
                    _archive_capture(
                        Path(str(capture["path"])),
                        run_dir / "imu.jsonl",
                        cleanup["capture_status"],
                    )
                    cleanup["capture_archived"] = True
                except Exception as exc:  # noqa: BLE001
                    self._best_effort_event(
                        "run_cleanup_capture_archive_failed",
                        {"run_id": run_id, "error": f"{type(exc).__name__}: {exc}"},
                    )
            raise

    def _run_cell_captured(
        self,
        *,
        session_dir: Path,
        session_id: str,
        seed: int,
        row: dict[str, Any],
        cell: SweepCell,
        calibration: dict[str, Any],
        run_dir: Path,
        state: dict[str, Any],
        capture: dict[str, Any],
        capture_metadata: dict[str, Any],
        cleanup: dict[str, Any],
    ) -> dict[str, Any]:
        run_id = str(row["run_id"])
        imu_path = Path(str(capture["path"]))
        raw_start = self.read_encoder(session_id)
        baseline_start = time.monotonic()
        if self._cancel.wait(RUN_BASELINE_SECONDS):
            raise SweepRuntimeError("cancelled during run baseline collection")
        baseline_end = time.monotonic()
        baseline_rows = _read_jsonl(imu_path)
        baseline = _estimate_stationary_baseline(
            baseline_rows,
            start_monotonic=baseline_start,
            end_monotonic=baseline_end,
        )
        calibrated_axis = calibration["stationary_baseline"]["gravity_axis_unit"]
        alignment = sum(baseline["gravity_axis_unit"][index] * calibrated_axis[index] for index in range(3))
        if alignment < 0.98:
            raise SweepRuntimeError(f"IMU gravity-axis orientation changed between runs: dot={alignment:.4f}")

        command_times: list[float] = []
        command_intervals_ms: list[float] = []
        lateness_ms: list[float] = []
        command_count = 0
        missed_count = 0
        failed_count = 0
        peak_queue_depth = 0
        run_started_at = time.monotonic()
        run_started_ns = time.monotonic_ns()
        self._last_stop_result = None
        run_deadline_ns = run_started_ns + round(cell.duration_seconds * 1e9)
        period_ns = round(1e9 / cell.update_rate_hz)
        position_speed_limit_rpm = position_speed_limit_for_cell(
            cell,
            gear_reduction_ratio=PAN_GEAR_REDUCTION_RATIO,
        )
        start_coordinate_counts = int(raw_start["coordinate_counts"])
        tick_index = 0
        next_encoder_at = run_started_at
        next_monitor_at = run_started_at
        self._consecutive_stale_imu_checks = 0
        previous_success_at: float | None = None
        encoder_min_margin: float | None = None
        last_encoder = raw_start
        run_error: str | None = None
        run_outcome = "valid"
        run_meta = {
            "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.run.v1",
            "session_id": session_id,
            "run_id": run_id,
            "created_at_utc": _utc_now(),
            "plan": row,
            "software": self._software_fingerprint,
            "hardware_configuration": {
                "pan_node_id": 1,
                "tilt_node_id": 2,
                "gear_reduction_ratio_motor_rev_per_platform_rev": PAN_GEAR_REDUCTION_RATIO,
                "motion_protocol": "SERVO42D 0xF5 absolute coordinate targets; internal position loop",
                "f5_speed_limit_rpm": position_speed_limit_rpm,
                "f5_acceleration_parameter": F5_ACCELERATION,
                "motor_power_enabled_at_preflight": state.get("motor_power_enabled"),
                "imu_model_and_odr": f"LSM6DS3; configured observer sampling about {_observer_stream_hz(state)} Hz",
                "servo_microstep_and_mode_readback": "not exposed by preflight; must remain unchanged and be recorded externally",
                "observed_preflight": state,
            },
            "gear_reduction_ratio_motor_rev_per_platform_rev": PAN_GEAR_REDUCTION_RATIO,
            "imu_direction_for_positive_platform_motion": calibration["imu_direction_for_positive_platform_motion"],
            "position_coordinate_start_counts": start_coordinate_counts,
            "position_counts_per_platform_degree": (
                ENCODER_COUNTS_PER_MOTOR_REVOLUTION
                * PAN_GEAR_REDUCTION_RATIO
                / 360.0
            ),
            "f5_speed_limit_rpm": position_speed_limit_rpm,
            "f5_acceleration_parameter": F5_ACCELERATION,
            "theta_center_platform_degrees": raw_start["zero_relative_platform_degrees"],
            "encoder_start": raw_start,
            "imu_raw_path": str(imu_path),
            "stationary_baseline": baseline,
            "planned_duration_seconds": cell.duration_seconds,
            "planned_update_period_ms": 1000.0 / cell.update_rate_hz,
            "status_before_run": state,
        }
        _write_new_json(run_dir / "run.json", run_meta)
        command_log = _JsonlWriter(run_dir / "commands.jsonl")
        try:
            encoder_log = _JsonlWriter(run_dir / "encoder.jsonl")
        except Exception:
            command_log.close()
            raise

        def append_command(record: dict[str, Any]) -> None:
            nonlocal peak_queue_depth
            command_log.append(record)
            peak_queue_depth = max(peak_queue_depth, command_log._peak_depth)

        try:
            self._set_state("running", current={"index": row["index"], "run_id": run_id, **asdict(cell)})
            while time.monotonic_ns() < run_deadline_ns:
                if self._cancel.is_set():
                    run_outcome = "cancelled"
                    break
                deadline_ns = run_started_ns + tick_index * period_ns
                now_ns = time.monotonic_ns()
                wait_seconds = (deadline_ns - now_ns) / 1e9
                if wait_seconds > 0 and self._cancel.wait(wait_seconds):
                    run_outcome = "cancelled"
                    break
                now_ns = time.monotonic_ns()
                if now_ns >= run_deadline_ns:
                    break
                missed_slots = max(0, (now_ns - deadline_ns) // period_ns)
                if missed_slots:
                    for offset in range(int(missed_slots)):
                        skipped_deadline_ns = deadline_ns + offset * period_ns
                        skipped_elapsed = (skipped_deadline_ns - run_started_ns) / 1e9
                        skipped_position, skipped_velocity = sine_position_and_velocity(cell, skipped_elapsed)
                        append_command({
                            "status": "deadline_missed_no_send",
                            "tick_index": tick_index + offset,
                            "scheduled_monotonic_ns": skipped_deadline_ns,
                            "observed_monotonic_ns": now_ns,
                            "lateness_ms": (now_ns - skipped_deadline_ns) / 1e6,
                            "target_platform_position_offset_degrees": skipped_position,
                            "target_platform_velocity_dps": skipped_velocity,
                        })
                        missed_count += 1
                    tick_index += int(missed_slots)
                    deadline_ns = run_started_ns + tick_index * period_ns
                now_ns = time.monotonic_ns()
                elapsed = (now_ns - run_started_ns) / 1e9
                target_position, target_velocity = sine_position_and_velocity(cell, elapsed)
                target_coordinate_counts = start_coordinate_counts + platform_position_offset_to_encoder_counts(
                    target_position,
                    gear_reduction_ratio=PAN_GEAR_REDUCTION_RATIO,
                )
                target_absolute_platform_degrees = (
                    float(run_meta["theta_center_platform_degrees"]) + target_position
                )
                if abs(target_absolute_platform_degrees) > (
                    MAX_PLATFORM_ANGLE_DEGREES - STOP_DISTANCE_MARGIN_DEGREES
                ):
                    raise SweepRuntimeError(
                        "F5 target would cross the reserved ±90 degree boundary: "
                        f"{target_absolute_platform_degrees:.3f} degree"
                    )
                if time.monotonic() >= next_monitor_at:
                    health = self.monitor()
                    self._check_runtime_health(health)
                    next_monitor_at = time.monotonic() + MONITOR_INTERVAL_SECONDS
                    if time.monotonic() - (previous_success_at or run_started_at) > MAX_COMMAND_WRITE_GAP_SECONDS:
                        raise SweepRuntimeError("no successful Pan speed write for 100 ms")
                    expected_center = float(run_meta["theta_center_platform_degrees"])
                    current = last_encoder
                    actual_angle = float(current["zero_relative_platform_degrees"])
                    if abs(actual_angle - expected_center) > cell.amplitude_deg + MAX_ENCODER_DEVIATION_DEGREES:
                        raise SweepRuntimeError(
                            f"Pan encoder left run envelope: center={expected_center:.3f}, actual={actual_angle:.3f}, A={cell.amplitude_deg:.1f}"
                        )
                    if abs(actual_angle) > MAX_PLATFORM_ANGLE_DEGREES - STOP_DISTANCE_MARGIN_DEGREES:
                        raise SweepRuntimeError(
                            f"Pan Encoder reached the reserved ±90 degree boundary: {actual_angle:.3f} degree"
                        )
                    _ = health
                if self._cancel.is_set():
                    run_outcome = "cancelled"
                    break
                write_started_ns = time.monotonic_ns()
                try:
                    response = self.send_position(
                        session_id,
                        target_coordinate_counts,
                        position_speed_limit_rpm,
                        F5_ACCELERATION,
                    )
                    write_done_ns = int(response.get("write_done_monotonic_ns", time.monotonic_ns()))
                    self.renew_lease(session_id, position_speed_limit_rpm)
                except Exception as exc:  # noqa: BLE001
                    write_done_ns = time.monotonic_ns()
                    failed_count += 1
                    append_command({
                        "status": "write_failed",
                        "tick_index": tick_index,
                        "scheduled_monotonic_ns": deadline_ns,
                        "write_started_monotonic_ns": write_started_ns,
                        "write_done_monotonic_ns": write_done_ns,
                        "target_platform_position_offset_degrees": target_position,
                        "target_platform_velocity_dps": target_velocity,
                        "target_coordinate_counts": target_coordinate_counts,
                        "f5_speed_limit_rpm": position_speed_limit_rpm,
                        "error": f"{type(exc).__name__}: {exc}",
                    })
                    raise SweepRuntimeError(f"CAN write failed; no retry: {type(exc).__name__}: {exc}") from exc
                write_done_seconds = write_done_ns / 1e9
                command_times.append(write_done_seconds)
                lateness = max(0.0, (write_started_ns - deadline_ns) / 1e6)
                lateness_ms.append(lateness)
                if previous_success_at is not None:
                    command_intervals_ms.append((write_done_seconds - previous_success_at) * 1000.0)
                previous_success_at = write_done_seconds
                success_monotonic = time.monotonic()
                if success_monotonic >= next_encoder_at:
                    encoder_start_ns = time.monotonic_ns()
                    try:
                        sample = self.read_encoder(session_id)
                    except Exception as exc:  # noqa: BLE001
                        raise SweepRuntimeError(f"Pan encoder read failed: {type(exc).__name__}: {exc}") from exc
                    encoder_done_ns = time.monotonic_ns()
                    sample["read_duration_ms"] = (encoder_done_ns - encoder_start_ns) / 1e6
                    observed_elapsed = max(0.0, encoder_done_ns / 1e9 - run_started_ns / 1e9)
                    observed_position, observed_velocity = sine_position_and_velocity(cell, observed_elapsed)
                    sample["expected_platform_position_degrees"] = float(run_meta["theta_center_platform_degrees"]) + observed_position
                    sample["target_platform_velocity_dps"] = observed_velocity
                    encoder_log.append(sample)
                    last_encoder = sample
                    center = float(run_meta["theta_center_platform_degrees"])
                    margin = MAX_PLATFORM_ANGLE_DEGREES - abs(
                        float(sample["zero_relative_platform_degrees"]) - center
                    )
                    encoder_min_margin = margin if encoder_min_margin is None else min(encoder_min_margin, margin)
                    if abs(float(sample["zero_relative_platform_degrees"]) - center) > cell.amplitude_deg + MAX_ENCODER_DEVIATION_DEGREES:
                        raise SweepRuntimeError("Pan Encoder exceeded amplitude plus 5 degree tracking margin")
                    next_encoder_at = success_monotonic + ENCODER_SAMPLE_INTERVAL_SECONDS
                append_command({
                    "status": "tty_write_complete",
                    "tick_index": tick_index,
                    "scheduled_monotonic_ns": deadline_ns,
                    "write_started_monotonic_ns": write_started_ns,
                    "write_done_monotonic_ns": write_done_ns,
                    "call_returned_monotonic_ns": time.monotonic_ns(),
                    "deadline_lateness_ms": lateness,
                    "target_platform_center_degrees": run_meta["theta_center_platform_degrees"],
                    "target_absolute_platform_degrees": target_absolute_platform_degrees,
                    "target_platform_position_offset_degrees": target_position,
                    "target_platform_velocity_dps": target_velocity,
                    "target_coordinate_counts": target_coordinate_counts,
                    "f5_speed_limit_rpm": position_speed_limit_rpm,
                    "f5_acceleration_parameter": F5_ACCELERATION,
                    "write_result": response,
                })
                command_count += 1
                tick_index += 1
            if failed_count:
                run_outcome = "failed"
        except Exception as exc:  # noqa: BLE001
            run_error = f"{type(exc).__name__}: {exc}"
            run_outcome = "cancelled" if self._cancel.is_set() else "failed"
        finally:
            cleanup_errors: list[str] = []
            stop_result: dict[str, Any] = {"confirmed": False, "error": "stop was not attempted"}
            capture_end: dict[str, Any] | None = None
            imu_archive: dict[str, Any] | None = None
            command_info: dict[str, Any] | None = None
            encoder_info: dict[str, Any] | None = None
            try:
                self._set_state("stopping", current={"index": row["index"], "run_id": run_id, **asdict(cell)})
            except Exception as exc:  # noqa: BLE001
                cleanup_errors.append(f"publish stopping state failed: {type(exc).__name__}: {exc}")
            try:
                stop_result = self._stop_and_verify(session_id, motion_mode="position")
            except Exception as exc:  # noqa: BLE001
                cleanup_errors.append(f"CAN stop verification failed: {type(exc).__name__}: {exc}")
            cleanup["stop_confirmed"] = bool(stop_result.get("confirmed"))
            try:
                self.renew_lease(session_id, None)
            except Exception as exc:  # noqa: BLE001
                cleanup_errors.append(f"speed lease clear failed: {type(exc).__name__}: {exc}")
            if not cleanup["stop_confirmed"]:
                cleanup_errors.append("CAN stop not confirmed")
            if cleanup_errors:
                run_error = _append_failure(run_error, "; ".join(cleanup_errors))
                run_outcome = "failed"
            if run_outcome == "valid" and self._cancel.is_set():
                run_outcome = "cancelled"
            try:
                time.sleep(RUN_TAIL_SECONDS)
                capture_end = self._capture("stop", run_id, session_id, capture_metadata)
                cleanup["capture_status"] = capture_end
                cleanup["capture_stopped"] = True
            except Exception as exc:  # noqa: BLE001
                cleanup_errors.append(f"stop IMU capture failed: {type(exc).__name__}: {exc}")
            if capture_end is not None:
                try:
                    imu_archive = _archive_capture(imu_path, run_dir / "imu.jsonl", capture_end)
                    cleanup["capture_archived"] = True
                except Exception as exc:  # noqa: BLE001
                    cleanup_errors.append(f"archive IMU capture failed: {type(exc).__name__}: {exc}")
            for writer_name, writer in (("command", command_log), ("encoder", encoder_log)):
                try:
                    info = writer.close()
                    if writer_name == "command":
                        command_info = info
                    else:
                        encoder_info = info
                except Exception as exc:  # noqa: BLE001
                    cleanup_errors.append(f"close {writer_name} log failed: {type(exc).__name__}: {exc}")
            if cleanup_errors:
                run_outcome = "failed"
                run_error = _append_failure(run_error, "; ".join(cleanup_errors))
                self._best_effort_event(
                    "run_cleanup_failed",
                    {"run_id": run_id, "errors": cleanup_errors},
                )
            if not cleanup["capture_archived"] or command_info is None or encoder_info is None:
                raise SweepRuntimeError(run_error or "run cleanup did not produce a complete data archive")

        imu_records = _read_jsonl(imu_path)
        motion_start = run_started_ns / 1e9
        steady_start = motion_start + cell.period_seconds
        steady_end = motion_start + 4.0 * cell.period_seconds
        projected_samples = [
            (float(row["gyro_monotonic"]), value)
            for row in imu_records
            if isinstance(row.get("gyro_monotonic"), (int, float))
            and steady_start <= float(row["gyro_monotonic"]) <= steady_end
            and (value := _projected_gyro_rate(
                row,
                baseline,
                int(calibration["imu_direction_for_positive_platform_motion"]),
            )) is not None
        ]
        tracking_fit = fit_gyro_sine(
            projected_samples,
            expected_omega_rad_s=cell.omega_rad_s,
            expected_velocity_peak_dps=cell.amplitude_deg * cell.omega_rad_s,
            phase_origin_seconds=motion_start,
        )
        actual_intervals = command_intervals_ms
        achieved_rate = (
            1000.0 / statistics.fmean(actual_intervals)
            if actual_intervals and statistics.fmean(actual_intervals) > 0 else None
        )
        interval_deadlines_missed = sum(1 for value in lateness_ms if value > 1000.0 / cell.update_rate_hz)
        if run_outcome == "valid" and tracking_fit.get("state") != "ok":
            run_outcome = "invalid_imu_fit"
            run_error = f"IMU fit unavailable: {tracking_fit.get('state')}"
        elif run_outcome == "valid" and (
            not isinstance(tracking_fit.get("tracking_signal_to_residual_ratio"), (int, float))
            or isinstance(tracking_fit.get("tracking_signal_to_residual_ratio"), bool)
            or not math.isfinite(float(tracking_fit["tracking_signal_to_residual_ratio"]))
            or float(tracking_fit["tracking_signal_to_residual_ratio"])
            < MIN_TRACKING_SIGNAL_TO_RESIDUAL_RATIO
        ):
            run_outcome = "invalid_imu_fit"
            run_error = (
                "Pan-axis sinusoidal response is not distinguishable from residual noise: "
                f"signal/residual={tracking_fit.get('tracking_signal_to_residual_ratio')}"
            )
        if command_count == 0:
            run_outcome = "failed"
            run_error = run_error or "no velocity commands reached the CANable tty"
        summary = {
            "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.summary.v1",
            "session_id": session_id,
            "run_id": run_id,
            "index": row["index"],
            "outcome": run_outcome,
            "error": run_error,
            "plan": row,
            "tty_write_success_count": command_count,
            "missed_deadline_slot_count": missed_count,
            "failed_write_count": failed_count,
            "late_by_at_least_one_period_count": interval_deadlines_missed,
            "requested_update_rate_hz": cell.update_rate_hz,
            "achieved_tty_write_rate_hz": achieved_rate,
            "tty_write_interval_ms": {
                "p50": _quantile(actual_intervals, 0.50),
                "p95": _quantile(actual_intervals, 0.95),
                "p99": _quantile(actual_intervals, 0.99),
                "max": max(actual_intervals) if actual_intervals else None,
            },
            "deadline_lateness_ms": {
                "p50": _quantile(lateness_ms, 0.50),
                "p95": _quantile(lateness_ms, 0.95),
                "p99": _quantile(lateness_ms, 0.99),
                "max": max(lateness_ms) if lateness_ms else None,
            },
            "imu_sample_count": len(imu_records),
            "imu_capture_sha256": capture_end.get("sha256") if capture_end else None,
            "imu_steady_sample_count": tracking_fit.get("sample_count"),
            "imu_gyro_tracking_fit": tracking_fit,
            "encoder_sample_count": encoder_info["record_count"],
            "encoder_min_remaining_degrees_to_plus_or_minus_90": encoder_min_margin,
            "stop": stop_result,
            "data_files": {"commands": command_info, "encoder": encoder_info, "imu": imu_archive},
            "command_log_peak_queue_depth": peak_queue_depth,
            "session_elapsed_seconds": time.monotonic() - run_started_at,
            "imu_raw_path": imu_archive["path"],
            "observer_capture_path": str(imu_path),
            "imu_capture_status": capture_end,
        }
        _write_new_json(run_dir / "summary.json", summary)
        return summary
