"""Bounded, observable runtime for a Pan-axis sine-tracking matrix.

The caller supplies the existing API process as the sole CAN owner and the
read-only IMU observer as the sole I2C owner. This runtime never controls
GPIO17, never zeroes an encoder, and never retries a failed non-zero CAN write.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import queue
import shutil
import statistics
import sys
import threading
import time
import uuid
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable

from .axis_calibration import PAN_GEAR_REDUCTION_RATIO
from .gimbal_sweep import (
    REPEAT_COUNT,
    SweepCell,
    fit_gyro_sine,
    make_sweep_plan,
    platform_position_offset_to_encoder_counts,
    position_speed_limit_for_cell,
    sine_position_and_velocity,
)


ENCODER_COUNTS_PER_MOTOR_REVOLUTION = 16_384
F6_ACCELERATION = 255
F5_ACCELERATION = 255
F5_REFERENCE_SPEED_RPM = 1
EXPERIMENT_SPEED_LEASE_SECONDS = 0.1
PILOT_LEASE_RENEW_INTERVAL_SECONDS = EXPERIMENT_SPEED_LEASE_SECONDS / 3.0
MAX_PLATFORM_ANGLE_DEGREES = 90.0
STOP_DISTANCE_MARGIN_DEGREES = 5.0
RUN_BASELINE_SECONDS = 2.0
RUN_TAIL_SECONDS = 0.25
ENCODER_SAMPLE_INTERVAL_SECONDS = 0.1
MONITOR_INTERVAL_SECONDS = 0.1
MAX_SENSOR_SAMPLE_AGE_SECONDS = 0.15
MAX_CPU_TEMPERATURE_C = 75.0
MAX_COMMAND_WRITE_GAP_SECONDS = 0.1
MAX_ENCODER_DEVIATION_DEGREES = 5.0
MAX_ENCODER_STOP_DELTA_COUNTS = 50
MIN_STOP_STABLE_INTERVAL_SECONDS = 0.1
MIN_IMU_BASELINE_SAMPLES = 80
MAX_IMU_BASELINE_GYRO_SIGMA_DPS = 1.5
MIN_TRACKING_SIGNAL_TO_RESIDUAL_RATIO = 3.0
MIN_PILOT_ENCODER_DELTA_DEGREES = 0.1
MIN_PILOT_IMU_RATE_DPS = 0.5
MIN_FREE_BYTES = 1_073_741_824
WRITER_QUEUE_CAPACITY = 8192


class SweepRuntimeError(RuntimeError):
    pass


class _JsonlWriter:
    """Bounded async append-only JSONL writer; queue overflow fails the run."""

    def __init__(self, path: Path) -> None:
        self.path = path
        path.parent.mkdir(parents=True, exist_ok=True)
        self._queue: queue.Queue[dict[str, Any] | None] = queue.Queue(maxsize=WRITER_QUEUE_CAPACITY)
        self._closing = threading.Event()
        self._error: str | None = None
        self._accepted = 0
        self._written = 0
        self._peak_depth = 0
        self._thread = threading.Thread(target=self._write_loop, name=f"capture-{path.name}", daemon=True)
        self._thread.start()

    def append(self, record: dict[str, Any]) -> None:
        if self._error:
            raise SweepRuntimeError(self._error)
        if self._closing.is_set():
            raise SweepRuntimeError("attempted to append to a closed experiment log")
        try:
            self._queue.put_nowait(record)
        except queue.Full as exc:
            raise SweepRuntimeError(f"experiment log queue overflow: {self.path.name}") from exc
        self._accepted += 1
        self._peak_depth = max(self._peak_depth, self._queue.qsize())

    def _write_loop(self) -> None:
        try:
            with self.path.open("xb", buffering=64 * 1024) as output:
                last_flush = time.monotonic()
                while not self._closing.is_set() or not self._queue.empty():
                    try:
                        record = self._queue.get(timeout=0.1)
                    except queue.Empty:
                        record = None
                    if record is not None:
                        line = json.dumps(record, separators=(",", ":"), allow_nan=False).encode("utf-8") + b"\n"
                        output.write(line)
                        self._written += 1
                    now = time.monotonic()
                    if now - last_flush >= 1.0:
                        output.flush()
                        last_flush = now
                output.flush()
                os.fsync(output.fileno())
        except (OSError, ValueError, TypeError) as exc:
            self._error = f"{type(exc).__name__}: {exc}"

    def close(self) -> dict[str, Any]:
        self._closing.set()
        self._thread.join(timeout=10.0)
        if self._thread.is_alive():
            self._error = self._error or "experiment log writer did not close within 10 seconds"
        if self._error:
            raise SweepRuntimeError(f"failed to finalize {self.path.name}: {self._error}")
        if self._accepted != self._written:
            raise SweepRuntimeError(
                f"experiment log count mismatch for {self.path.name}: "
                f"accepted={self._accepted}, written={self._written}"
            )
        return {
            "path": str(self.path),
            "record_count": self._written,
            "peak_queue_depth": self._peak_depth,
            "sha256": sha256_file(self.path),
            "bytes": self.path.stat().st_size,
        }


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _read_partial_jsonl(path: Path) -> tuple[list[dict[str, Any]], int]:
    """Return complete object records and malformed/non-object line count."""
    records: list[dict[str, Any]] = []
    malformed_lines = 0
    with path.open("rb") as source:
        for raw_line in source:
            try:
                line = raw_line.decode("utf-8")
            except UnicodeDecodeError:
                malformed_lines += 1
                continue
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                malformed_lines += 1
                continue
            if isinstance(record, dict):
                records.append(record)
            else:
                malformed_lines += 1
    return records, malformed_lines


def _write_new_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as output:
        output.write((json.dumps(payload, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False) + "\n").encode("utf-8"))
        output.flush()
        os.fsync(output.fileno())


def _write_json_atomic(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{uuid.uuid4().hex}.tmp")
    try:
        with temporary.open("xb") as output:
            output.write(
                (json.dumps(payload, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False) + "\n").encode("utf-8")
            )
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, path)
        directory_fd = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    finally:
        temporary.unlink(missing_ok=True)


def _archive_capture(source: Path, destination: Path, capture_status: dict[str, Any]) -> dict[str, Any]:
    """Copy the observer's closed raw capture into the self-contained session."""
    expected = capture_status.get("sha256")
    if capture_status.get("state") != "complete" or not isinstance(expected, str):
        raise SweepRuntimeError(f"IMU capture is not complete and hashed: {capture_status}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with source.open("rb") as input_file, destination.open("xb") as output_file:
        shutil.copyfileobj(input_file, output_file, length=1024 * 1024)
        output_file.flush()
        os.fsync(output_file.fileno())
    actual = sha256_file(destination)
    if actual != expected:
        raise SweepRuntimeError(
            f"archived IMU hash mismatch: observer={expected}, archive={actual}"
        )
    return {"path": str(destination), "bytes": destination.stat().st_size, "sha256": actual}


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def _append_failure(current: str | None, message: str) -> str:
    return f"{current}; {message}" if current else message


def _quantile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = (len(ordered) - 1) * fraction
    lower = math.floor(index)
    upper = math.ceil(index)
    if lower == upper:
        return ordered[lower]
    weight = index - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def _unit_vector(vector: tuple[float, float, float]) -> tuple[float, float, float]:
    magnitude = math.sqrt(sum(value * value for value in vector))
    if magnitude <= 1e-9:
        raise SweepRuntimeError("IMU stationary gravity vector is zero")
    return tuple(value / magnitude for value in vector)


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as source:
        for line_number, line in enumerate(source, start=1):
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError as exc:
                raise SweepRuntimeError(f"invalid JSONL at {path}:{line_number}: {exc}") from exc
            if not isinstance(record, dict):
                raise SweepRuntimeError(f"invalid JSONL record at {path}:{line_number}")
            records.append(record)
    return records


def _estimate_stationary_baseline(
    records: list[dict[str, Any]],
    *,
    start_monotonic: float,
    end_monotonic: float,
) -> dict[str, Any]:
    selected = [
        row for row in records
        if start_monotonic <= row.get("monotonic", -1.0) <= end_monotonic
        and isinstance(row.get("gyro_dps"), list)
        and isinstance(row.get("accel_g"), list)
    ]
    if len(selected) < MIN_IMU_BASELINE_SAMPLES:
        raise SweepRuntimeError(
            f"stationary IMU baseline too short: {len(selected)} samples, "
            f"need {MIN_IMU_BASELINE_SAMPLES}"
        )
    times = [float(row["gyro_monotonic"]) for row in selected if isinstance(row.get("gyro_monotonic"), (int, float))]
    if len(times) != len(selected) or max(times) - min(times) < 1.5:
        raise SweepRuntimeError("stationary IMU baseline span is shorter than 1.5 seconds")
    gaps = [right - left for left, right in zip(times, times[1:])]
    if not gaps or max(gaps) > 0.1:
        raise SweepRuntimeError(f"stationary IMU baseline has a sample gap over 100 ms: {max(gaps, default=0.0):.3f}s")
    gyro_mean = tuple(statistics.fmean(float(row["gyro_dps"][axis]) for row in selected) for axis in range(3))
    gyro_sigma = tuple(statistics.pstdev(float(row["gyro_dps"][axis]) for row in selected) for axis in range(3))
    if max(gyro_sigma) > MAX_IMU_BASELINE_GYRO_SIGMA_DPS:
        raise SweepRuntimeError(f"stationary gyro variation too high: {max(gyro_sigma):.3f} dps")
    accel_mean = tuple(statistics.fmean(float(row["accel_g"][axis]) for row in selected) for axis in range(3))
    gravity_magnitude = math.sqrt(sum(value * value for value in accel_mean))
    if not 0.9 <= gravity_magnitude <= 1.1:
        raise SweepRuntimeError(f"stationary accelerometer magnitude is implausible: {gravity_magnitude:.3f} g")
    return {
        "sample_count": len(selected),
        "start_monotonic": min(times),
        "end_monotonic": max(times),
        "gyro_mean_dps_not_proven_bias": gyro_mean,
        "gyro_sigma_dps": gyro_sigma,
        "gravity_mean_g": accel_mean,
        "gravity_axis_unit": _unit_vector(accel_mean),
        "gravity_magnitude_g": gravity_magnitude,
        "max_gyro_sample_gap_seconds": max(gaps),
    }


def _projected_gyro_rate(row: dict[str, Any], baseline: dict[str, Any], imu_direction: int) -> float | None:
    vector = row.get("gyro_dps")
    if not isinstance(vector, list) or len(vector) != 3:
        return None
    mean = baseline["gyro_mean_dps_not_proven_bias"]
    axis = baseline["gravity_axis_unit"]
    return imu_direction * sum((float(vector[index]) - mean[index]) * axis[index] for index in range(3))


class SineSweepRuntime:
    """Run pilot calibration then the randomized 96-cell fixed-frequency matrix."""

    def __init__(
        self,
        *,
        experiment_root: Path,
        preflight: Callable[[], dict[str, Any]],
        monitor: Callable[[], dict[str, Any]],
        read_encoder: Callable[[str], dict[str, Any]],
        send_speed: Callable[[str, int, int], dict[str, Any]],
        send_position: Callable[[str, int, int, int], dict[str, Any]],
        renew_lease: Callable[[str, int | None], None],
        set_active: Callable[[str | None], None],
        relax_after_use: Callable[[str, dict[str, Any]], dict[str, Any]],
        imu_capture: Callable[[str, str, str, dict[str, Any]], dict[str, Any]],
    ) -> None:
        self.experiment_root = experiment_root
        self.preflight = preflight
        self.monitor = monitor
        self.read_encoder = read_encoder
        self.send_speed = send_speed
        self.send_position = send_position
        self.renew_lease = renew_lease
        self.set_active = set_active
        self.relax_after_use = relax_after_use
        self.imu_capture = imu_capture
        repo_root = Path(__file__).resolve().parents[2]
        source_files = {
            "gimbal_sweep_runtime.py": Path(__file__).resolve(),
            "gimbal_sweep.py": Path(__file__).with_name("gimbal_sweep.py"),
            "gimbal_control_api.py": repo_root / "tools" / "gimbal_control_api.py",
            "gimbal_imu_observer.py": repo_root / "tools" / "gimbal_imu_observer.py",
        }
        self._software_fingerprint = {
            "python_version": sys.version.split()[0],
            "build_revision": os.environ.get("PAN_TILT_GIMBAL_BUILD_REVISION"),
            "source_sha256": {
                name: sha256_file(path) for name, path in source_files.items() if path.is_file()
            },
        }
        self._lock = threading.RLock()
        self._state = "idle"
        self._session_id: str | None = None
        self._session_dir: Path | None = None
        self._seed: int | None = None
        self._planned_count = 0
        self._finished_count = 0
        self._valid_count = 0
        self._invalid_count = 0
        self._failed_count = 0
        self._cancelled_run_count = 0
        self._current: dict[str, Any] | None = None
        self._error: str | None = None
        self._post_use_release: dict[str, Any] | None = None
        self._last_stop_result: dict[str, Any] | None = None
        self._cancel = threading.Event()
        self._active_motion_mode: str | None = None
        self._thread: threading.Thread | None = None
        self._events = None

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "state": self._state,
                "session_id": self._session_id,
                "seed": self._seed,
                "planned_runs": self._planned_count,
                # completed_runs remains a compatibility alias for attempts that
                # produced a summary; validity is reported separately.
                "completed_runs": self._finished_count,
                "finished_runs": self._finished_count,
                "valid_runs": self._valid_count,
                "invalid_runs": self._invalid_count,
                "failed_runs": self._failed_count,
                "cancelled_runs": self._cancelled_run_count,
                "current_run": dict(self._current) if self._current else None,
                "error": self._error,
                "session_path": str(self._session_dir) if self._session_dir else None,
                "physical_power_controlled_by_experiment": False,
                "post_use_release": dict(self._post_use_release) if self._post_use_release else None,
            }

    def start(self, seed: int) -> dict[str, Any]:
        if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed <= 2**31 - 1:
            raise ValueError("seed must be an integer from 0 to 2^31-1")
        with self._lock:
            if self._state in {"preflight", "calibrating", "running", "stopping"}:
                raise SweepRuntimeError("a sine-matrix session is already active")
            self.experiment_root.mkdir(parents=True, exist_ok=True)
            if shutil.disk_usage(self.experiment_root).free < MIN_FREE_BYTES:
                raise SweepRuntimeError("less than 1 GiB is free in the experiment data volume")
            self._session_id = str(uuid.uuid4())
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            session_dir = self.experiment_root / f"session-{stamp}-{self._session_id}"
            session_dir.mkdir(mode=0o700, parents=False, exist_ok=False)
            self._session_dir = session_dir
            self._seed = seed
            self._planned_count = 96
            self._finished_count = 0
            self._valid_count = 0
            self._invalid_count = 0
            self._failed_count = 0
            self._cancelled_run_count = 0
            self._current = None
            self._error = None
            self._post_use_release = {"state": "pending"}
            self._last_stop_result = None
            self._cancel = threading.Event()
            plan = make_sweep_plan(seed)
            run_ids = [str(uuid.uuid4()) for _ in plan]
            plan_rows = [
                {"index": index + 1, "run_id": run_ids[index], **asdict(cell)}
                for index, cell in enumerate(plan)
            ]
            _write_new_json(session_dir / "plan.json", {
                "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.plan.v1",
                "session_id": self._session_id,
                "seed": seed,
                "planned_runs": plan_rows,
            })
            _write_new_json(session_dir / "session.json", {
                "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.session.v1",
                "session_id": self._session_id,
                "seed": seed,
                "created_at_utc": _utc_now(),
                "status": "preflight",
                "planned_runs": 96,
                "factor_levels": {
                    "amplitude_deg": [5.0, 15.0, 30.0],
                    "omega_rad_s": [0.5, 1.0, 2.0, 4.0],
                    "command_update_rate_hz": [50, 100, 200, 500],
                    "repeats": REPEAT_COUNT,
                },
            })
            self._events = (session_dir / "events.jsonl").open("x", encoding="utf-8", buffering=1)
            self._append_event("session_created", {"seed": seed, "planned_runs": 96})
            self._state = "preflight"
            self._thread = threading.Thread(
                target=self._run_session,
                args=(plan_rows,),
                name="gimbal-sine-matrix",
                daemon=True,
            )
            started_at = time.monotonic()
            active_acquired = False
            try:
                self.set_active(self._session_id)
                active_acquired = True
                self._thread.start()
            except BaseException as exc:
                error = f"{type(exc).__name__}: {exc}"
                if active_acquired:
                    try:
                        self.set_active(None)
                    except Exception as cleanup_exc:  # noqa: BLE001
                        error += f"; control lease cleanup failed: {type(cleanup_exc).__name__}: {cleanup_exc}"
                try:
                    self._append_event("session_start_failed", {"error": error})
                    self._close_events()
                    self._finalize_session(session_dir, "failed", started_at, error=error)
                except Exception as archive_exc:  # noqa: BLE001
                    error += f"; failure archive incomplete: {type(archive_exc).__name__}: {archive_exc}"
                self._set_final_state("failed", error=error)
                raise
            return self.snapshot()

    def cancel(self) -> dict[str, Any]:
        with self._lock:
            if self._state not in {"preflight", "calibrating", "running"}:
                return self.snapshot()
            self._cancel.set()
            self._state = "stopping"
            self._append_event("cancel_requested", {})
            return self.snapshot()

    def close(self, timeout: float = 5.0) -> None:
        self.cancel()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=timeout)

    def _append_event(self, event: str, details: dict[str, Any]) -> None:
        with self._lock:
            if self._events is None:
                return
            line = json.dumps({"timestamp_utc": _utc_now(), "event": event, "details": details}, ensure_ascii=False, allow_nan=False)
            self._events.write(line + "\n")
            self._events.flush()

    def _set_state(self, state: str, *, current: dict[str, Any] | None = None, error: str | None = None) -> None:
        with self._lock:
            self._state = state
            self._current = dict(current) if current else self._current
            self._error = error
            self._append_event("state_changed", {"state": state, "current": current, "error": error})

    def _set_final_state(self, state: str, *, error: str | None = None) -> None:
        """Publish final in-memory state after the archive hash is sealed."""
        with self._lock:
            self._state = state
            self._error = error

    def _check_health(
        self,
        state: dict[str, Any],
        *,
        allow_stale_imu: bool = False,
    ) -> dict[str, Any]:
        """Check fast host/sensor interlocks without issuing CAN reads."""
        if state.get("motor_power_enabled") is not True:
            raise SweepRuntimeError("GPIO17 motor power is off; experiment will not enable it automatically")
        if not allow_stale_imu and not self._imu_health_is_fresh(state):
            raise SweepRuntimeError("IMU sample is stale or observer is not sampling")
        health_age = state.get("health_age_seconds", math.inf)
        if (
            not isinstance(health_age, (int, float))
            or isinstance(health_age, bool)
            or not math.isfinite(health_age)
            or health_age < 0
            or health_age > 6.0
        ):
            raise SweepRuntimeError("system voltage/temperature observation is stale")
        if state.get("undervoltage_now") is not False or state.get("throttled_now") is not False:
            raise SweepRuntimeError("Pi reports or cannot rule out undervoltage/throttling")
        temperature = state.get("temperature_c")
        if (
            not isinstance(temperature, (int, float))
            or isinstance(temperature, bool)
            or not math.isfinite(temperature)
            or temperature >= MAX_CPU_TEMPERATURE_C
        ):
            raise SweepRuntimeError("Pi temperature is unavailable or at/above 75 C")
        return state

    @staticmethod
    def _imu_health_is_fresh(state: dict[str, Any]) -> bool:
        age = state.get("imu_sample_age_seconds")
        return (
            state.get("imu_state") == "sampling_52hz"
            and isinstance(age, (int, float))
            and not isinstance(age, bool)
            and math.isfinite(age)
            and 0.0 <= age <= MAX_SENSOR_SAMPLE_AGE_SECONDS
        )

    def _check_runtime_health(self, state: dict[str, Any]) -> bool:
        """Check all interlocks and apply the documented two-sample IMU stale gate."""
        imu_fresh = self._imu_health_is_fresh(state)
        if imu_fresh:
            self._consecutive_stale_imu_checks = 0
        else:
            self._consecutive_stale_imu_checks += 1
        self._check_health(state, allow_stale_imu=True)
        if self._consecutive_stale_imu_checks >= 2:
            raise SweepRuntimeError("IMU sample is stale or observer is not sampling on two consecutive health checks")
        return imu_fresh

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

    def _best_effort_event(self, event: str, details: dict[str, Any]) -> None:
        try:
            self._append_event(event, details)
        except Exception:  # noqa: BLE001
            pass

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

    def _close_events(self) -> None:
        with self._lock:
            events = self._events
            self._events = None
            if events is None:
                return
            try:
                events.flush()
                os.fsync(events.fileno())
            finally:
                events.close()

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
                "imu_model_and_odr": "LSM6DS3; configured observer sampling about 52 Hz",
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

    def _finalize_session(
        self,
        session_dir: Path,
        state: str,
        started_at: float,
        *,
        error: str | None = None,
        post_use_release: dict[str, Any] | None = None,
    ) -> None:
        session_path = session_dir / "session-final.json"
        if session_path.exists():
            return
        files = []
        for path in sorted(session_dir.rglob("*")):
            if not path.is_file() or path.name in {"SHA256SUMS", "session-final.json", "manifest.sha256"}:
                continue
            files.append({
                "path": str(path.relative_to(session_dir)),
                "bytes": path.stat().st_size,
                "sha256": sha256_file(path),
            })
        sums_path = session_dir / "SHA256SUMS"
        with sums_path.open("xb") as output:
            for item in files:
                output.write(f"{item['sha256']}  {item['path']}  {item['bytes']} bytes\n".encode("utf-8"))
            output.flush()
            os.fsync(output.fileno())
        _write_new_json(session_path, {
            "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.archive.v1",
            "session_id": self._session_id,
            "seed": self._seed,
            "state": state,
            "error": error,
            "created_at_utc": _utc_now(),
            "elapsed_seconds": time.monotonic() - started_at,
            "completed_runs": self._finished_count,
            "finished_runs": self._finished_count,
            "valid_runs": self._valid_count,
            "invalid_runs": self._invalid_count,
            "failed_runs": self._failed_count,
            "cancelled_runs": self._cancelled_run_count,
            "planned_runs": self._planned_count,
            "files": files,
            "sha256sums_sha256": sha256_file(sums_path),
            "post_use_release": post_use_release,
        })
        (session_dir / "manifest.sha256").write_text(
            f"{sha256_file(session_path)}  session-final.json\n",
            encoding="utf-8",
        )
        with (session_dir / "manifest.sha256").open("rb") as output:
            os.fsync(output.fileno())


def _peak_profile_velocity(cell: SweepCell, samples: int = 20_001) -> float:
    return max(
        abs(sine_position_and_velocity(cell, cell.duration_seconds * index / (samples - 1))[1])
        for index in range(samples)
    )
