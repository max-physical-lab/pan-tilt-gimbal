"""Run orchestration and failure handling."""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any

from gimbalctl.sweep.analysis import SweepCell
from gimbalctl.sweep.runtime_records import (
    SweepRuntimeError,
    _append_failure,
    _read_partial_jsonl,
    _write_new_json,
    sha256_file,
)


class SineSweepRunExecutionMixin:
    """Run session orchestration and failure analysis/archival."""

    def _run_session(self, plan_rows: list[dict[str, Any]]) -> None:
        session_dir = self._session_dir
        session_id = self._session_id
        seed = self._seed
        assert session_dir is not None and session_id is not None and seed is not None
        session_started = time.monotonic()
        self._last_stop_result = None
        active_run_id: str | None = None
        final_state = "failed"
        failure: str | None = None
        post_use_release: dict[str, Any] | None = None
        try:
            self._set_state("preflight")
            self._check_preflight()
            if self._cancel.is_set():
                raise SweepRuntimeError("cancelled before Pan-axis calibration; no pilot motion was sent")
            self.set_active(session_id)
            self._set_state("calibrating")
            calibration = self._calibrate_sensor_axis(session_dir, session_id)
            self._append_event("imu_pan_axis_calibrated", calibration)
            self._verify_f5_coordinate_reference(session_dir, session_id)
            self._set_state("running")
            for plan_row in plan_rows:
                if self._cancel.is_set():
                    break
                cell = SweepCell(
                    amplitude_deg=float(plan_row["amplitude_deg"]),
                    omega_rad_s=float(plan_row["omega_rad_s"]),
                    update_rate_hz=int(plan_row["update_rate_hz"]),
                    repeat=int(plan_row["repeat"]),
                )
                run_id = str(plan_row["run_id"])
                active_run_id = run_id
                try:
                    run_result = self._run_cell(
                        session_dir=session_dir,
                        session_id=session_id,
                        seed=seed,
                        row=plan_row,
                        cell=cell,
                        calibration=calibration,
                    )
                except Exception as exc:  # noqa: BLE001
                    stop_result = self._try_emergency_stop(session_id, "run_exception")
                    run_result = self._record_failed_run(
                        session_dir=session_dir,
                        session_id=session_id,
                        row=plan_row,
                        error=f"{type(exc).__name__}: {exc}",
                        stop_result=stop_result,
                    )
                active_run_id = None
                with self._lock:
                    self._finished_count += 1
                    if run_result.get("outcome") == "valid":
                        self._valid_count += 1
                    elif run_result.get("outcome") == "invalid_imu_fit":
                        self._invalid_count += 1
                    elif run_result.get("outcome") == "cancelled":
                        self._cancelled_run_count += 1
                    else:
                        self._failed_count += 1
                self._append_event("run_finished", run_result)
                if run_result.get("outcome") not in {"valid", "invalid_imu_fit", "cancelled"}:
                    raise SweepRuntimeError(
                        f"run {plan_row['index']} ended as {run_result.get('outcome')}: {run_result.get('error')}"
                    )
                if run_result.get("outcome") == "cancelled":
                    self._cancel.set()
                    break
            if self._cancel.is_set():
                final_state = "cancelled"
            elif self._finished_count == self._planned_count:
                final_state = "completed"
            else:
                final_state = "failed"
                raise SweepRuntimeError("matrix ended before all planned runs completed")
        except Exception as exc:  # noqa: BLE001
            failure = f"{type(exc).__name__}: {exc}"
            if active_run_id is not None:
                self._try_emergency_stop(session_id, "session_exception")
            final_state = "cancelled" if self._cancel.is_set() else "failed"
            try:
                self._append_event("session_failed_or_cancelled", {"error": failure, "state": final_state})
            except Exception as event_exc:  # noqa: BLE001
                failure = _append_failure(
                    failure,
                    f"event journal write failed: {type(event_exc).__name__}: {event_exc}",
                )
        finally:
            try:
                self.renew_lease(session_id, None)
            except Exception as exc:  # noqa: BLE001
                failure = _append_failure(failure, f"lease clear failed: {type(exc).__name__}: {exc}")
                final_state = "failed"
                self._best_effort_event("lease_clear_failed", {"error": f"{type(exc).__name__}: {exc}"})
            stop_result = self._last_stop_result
            if isinstance(stop_result, dict) and stop_result.get("confirmed") is True:
                try:
                    post_use_release = self.relax_after_use(session_id, dict(stop_result))
                    release_confirmed = (
                        post_use_release.get("state") == "relaxed"
                        and post_use_release.get("can_enabled") is False
                        and post_use_release.get("gpio17_enabled") is True
                        and post_use_release.get("gpio17_changed") is False
                    )
                    self._best_effort_event("post_use_relaxation", post_use_release)
                    if not release_confirmed:
                        failure = _append_failure(failure, "Pan CAN relaxation after use was not confirmed; GPIO17 was not changed")
                        final_state = "failed"
                except Exception as exc:  # noqa: BLE001
                    post_use_release = {
                        "state": "unconfirmed",
                        "error": f"{type(exc).__name__}: {exc}",
                        "gpio17_changed": False,
                    }
                    failure = _append_failure(failure, f"post-use Pan CAN relaxation failed: {type(exc).__name__}: {exc}")
                    final_state = "failed"
                    self._best_effort_event("post_use_relaxation_failed", post_use_release)
            else:
                post_use_release = {
                    "state": "skipped",
                    "reason": "no_confirmed_stop",
                    "gpio17_changed": False,
                }
                self._best_effort_event("post_use_relaxation_skipped", post_use_release)
            with self._lock:
                self._post_use_release = dict(post_use_release)
            try:
                self.set_active(None)
            except Exception as exc:  # noqa: BLE001
                failure = _append_failure(failure, f"control lease clear failed: {type(exc).__name__}: {exc}")
                final_state = "failed"
                self._best_effort_event("active_lease_clear_failed", {"error": f"{type(exc).__name__}: {exc}"})
            self._best_effort_event("session_finalizing", {"state": final_state, "error": failure})
            try:
                self._close_events()
            except Exception as exc:  # noqa: BLE001
                failure = _append_failure(failure, f"event journal close failed: {type(exc).__name__}: {exc}")
                final_state = "failed"
            try:
                self._finalize_session(
                    session_dir,
                    final_state,
                    session_started,
                    error=failure,
                    post_use_release=post_use_release,
                )
            except Exception as exc:  # noqa: BLE001
                failure = _append_failure(failure, f"archive finalization failed: {type(exc).__name__}: {exc}")
                final_state = "failed"
            self._set_final_state(final_state, error=failure if final_state == "failed" else None)

    def _record_failed_run(
        self,
        *,
        session_dir: Path,
        session_id: str,
        row: dict[str, Any],
        error: str,
        stop_result: dict[str, Any] | None,
    ) -> dict[str, Any]:
        """Seal setup/runtime failures as explicit run outcomes when storage allows."""
        run_id = str(row["run_id"])
        run_dir = session_dir / "runs" / f"{int(row['index']):03d}-{run_id}"
        run_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        cancelled = self._cancel.is_set() and isinstance(stop_result, dict) and stop_result.get("confirmed") is True
        data_files: dict[str, dict[str, Any]] = {}
        scan_errors: list[str] = []
        jsonl_records: dict[str, list[dict[str, Any]]] = {}
        try:
            run_paths = sorted(run_dir.iterdir())
        except OSError as exc:
            run_paths = []
            scan_errors.append(f"could not list run artifacts: {type(exc).__name__}: {exc}")
        for path in run_paths:
            if path.name == "summary.json":
                continue
            if path.is_symlink():
                scan_errors.append(f"ignored symbolic link: {path.name}")
                continue
            if not path.is_file():
                scan_errors.append(f"ignored non-file run artifact: {path.name}")
                continue
            try:
                info: dict[str, Any] = {
                    "path": str(path),
                    "bytes": path.stat().st_size,
                    "sha256": sha256_file(path),
                }
                data_files[path.stem] = info
            except OSError as exc:
                scan_errors.append(f"could not hash {path.name}: {type(exc).__name__}: {exc}")
                continue
            if path.suffix == ".jsonl":
                try:
                    records, malformed_lines = _read_partial_jsonl(path)
                    jsonl_records[path.stem] = records
                    info.update({
                        "record_count": len(records),
                        "peak_queue_depth": None,
                        "malformed_line_count": malformed_lines,
                    })
                except OSError as exc:
                    info["parse_error"] = f"{type(exc).__name__}: {exc}"
                    scan_errors.append(f"could not parse {path.name}: {type(exc).__name__}: {exc}")
        command_records = jsonl_records.get("commands", [])
        successful_records = [
            record for record in command_records if record.get("status") == "tty_write_complete"
        ]
        known_command_statuses = {
            "tty_write_complete",
            "deadline_missed_no_send",
            "write_failed",
        }
        invalid_command_records = sum(
            not isinstance(record.get("status"), str)
            or record.get("status") not in known_command_statuses
            for record in command_records
        )
        commands_available = "commands" in jsonl_records
        commands_malformed = int(data_files.get("commands", {}).get("malformed_line_count", 0))
        if commands_available:
            data_files["commands"]["invalid_record_count"] = invalid_command_records
        if commands_available:
            commands_log_state = (
                "invalid" if commands_malformed or invalid_command_records
                else "closure_unverified"
            )
        elif "parse_error" in data_files.get("commands", {}):
            commands_log_state = "unreadable"
        elif any("commands.jsonl" in error for error in scan_errors) or any(
            error.startswith("could not list run artifacts:") for error in scan_errors
        ):
            commands_log_state = "unavailable"
        else:
            commands_log_state = "missing"

        def observed_sample_count(name: str) -> int | None:
            if name not in jsonl_records:
                return None
            return len(jsonl_records[name])

        partial_observations = {
            "commands_log_state": commands_log_state,
            "commands_log_closure_verified": False,
            "commands_invalid_record_count": invalid_command_records if commands_available else None,
            "tty_write_success_count": len(successful_records) if commands_available else None,
            "missed_deadline_slot_count": (
                sum(record.get("status") == "deadline_missed_no_send" for record in command_records)
                if commands_available else None
            ),
            "failed_write_count": (
                sum(record.get("status") == "write_failed" for record in command_records)
                if commands_available else None
            ),
            "imu_sample_count": observed_sample_count("imu"),
            "encoder_sample_count": observed_sample_count("encoder"),
            "tty_write_rate_hz": None,
            "deadline_lateness_ms": {"p50": None, "p95": None, "p99": None, "max": None},
        }
        summary = {
            "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.summary.v1",
            "session_id": session_id,
            "run_id": run_id,
            "index": row["index"],
            "outcome": "cancelled" if cancelled else "failed",
            "error": error,
            "failure_stage": "run_setup_or_unhandled_runtime_error",
            "plan": row,
            "requested_update_rate_hz": row["update_rate_hz"],
            "tty_write_success_count": None,
            "missed_deadline_slot_count": None,
            "failed_write_count": None,
            "late_by_at_least_one_period_count": None,
            "achieved_tty_write_rate_hz": None,
            "tty_write_interval_ms": {"p50": None, "p95": None, "p99": None, "max": None},
            "deadline_lateness_ms": {
                "p50": None,
                "p95": None,
                "p99": None,
                "max": None,
            },
            "imu_sample_count": None,
            "encoder_sample_count": None,
            "imu_gyro_tracking_fit": {"state": "not_run"},
            "stop": stop_result or {"confirmed": False, "error": "CAN stop attempt raised before producing evidence"},
            "data_files": data_files,
            "partial_observations": partial_observations,
        }
        if scan_errors:
            summary["artifact_scan_errors"] = scan_errors
        _write_new_json(run_dir / "summary.json", summary)
        return summary
