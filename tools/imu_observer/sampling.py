"""Sensor sampling loops, rate settings and raw capture for the IMU observer.

Two read paths feed one downstream pipeline. The legacy polling loop (52 Hz) reads data-ready
registers. The FIFO loop drains the sensor's hardware FIFO in short batches at up to 1.66 kHz,
reconstructs per-sample times from the sample count, and averages sets down to the operator-selected
stream rate (`stream_hz`, default 52). Everything downstream (window summaries, SSE, experiment
capture, release gates) sees that one stream; window sizes and thresholds follow it through
`StreamTiming`. The full-rate sets are kept only in the short raw capture.
"""

from __future__ import annotations

import json
import math
import os
import struct
import threading
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from gimbalctl.hardware.imu import IMU_ODR_HZ, ImuSample, vector_norm
from gimbalctl.hardware.imu_fifo import (
    FIFO_ACCEL_G_PER_LSB,
    ODR_NOMINAL_HZ,
    RAW_FLAG_GAP_BEFORE,
    RAW_RECORD_HEADER,
    FifoClock,
    STREAM_HZ_CHOICES,
    STREAM_SETTINGS_FILE,
    TriangleReducer,
    ImuRateSettings,
    save_rate_settings,
)
from gimbalctl.hardware.imu_timing import StreamTiming
from gimbalctl.hardware.sensor_history import NAN, TieredHistory
from imu_observer.config import BASELINE_WINDOW_SECONDS, RAW_CAPTURE_MAX_SECONDS

POLL_SECONDS = 1.0 / (IMU_ODR_HZ * 2)
SUMMARY_PERIOD_SECONDS = 1.0
HOUSEKEEPING_SECONDS = 0.05
BASELINE_GYRO_RATE_AMBIGUITY_DPS = 3.0
RAW_KEEP_FILES = 10
HISTORY_FINE_ROWS = 26_000  # a minute of full stream rows at the highest delivery rate (416 Hz)
HISTORY_SIGNALS = {"gyro": ("dps", slice(0, 3)), "accel": ("g", slice(3, 6))}
HISTORY_AXES = ("x", "y", "z")
HISTORY_COLUMNS = tuple(f"{signal}.{axis}" for signal in HISTORY_SIGNALS for axis in HISTORY_AXES)
MAX_HISTORY_POINTS = 1000
MAX_HISTORY_WINDOW_SECONDS = 3600.0
MIN_SETTINGS_INTERVAL_SECONDS = 2.0  # a reconfigure restarts the sensor (about 0.2 s of no samples)
EXPERIMENT_ACTIVE_STATES = {"preflight", "calibrating", "running", "stopping"}


class SamplingMixin:
    """Mixed into Observer; relies on its stream, capture, window and status members."""

    # --- settings and raw-capture control (called from the HTTP thread) -------------------

    def init_sampling(self, rate_settings: ImuRateSettings, settings_path: Path, bus_hz: int) -> None:
        self.rate_settings = rate_settings
        self.settings_path = settings_path
        self.stream_settings_path = settings_path.with_name(STREAM_SETTINGS_FILE)
        self.bus_hz = bus_hz
        self._timing = StreamTiming(rate_settings.stream_hz)
        self._history = TieredHistory(HISTORY_COLUMNS, fine_rows=HISTORY_FINE_ROWS)
        self._history_errors = 0
        self._last_settings_change = -MIN_SETTINGS_INTERVAL_SECONDS
        self.reconfigure_event = threading.Event()
        self._control_lock = threading.Lock()
        self._raw_request: float | None = None
        self._raw_state: dict[str, Any] = {"state": "idle"}
        self._raw_file = None
        self._raw_path: Path | None = None
        self._raw_deadline = 0.0
        self._raw_sets = 0
        self._raw_gap_pending = False
        self._fifo_stats = self._new_fifo_stats()
        self._cpu_mark = (time.monotonic(), time.process_time())
        self._cpu_percent: float | None = None

    @staticmethod
    def _new_fifo_stats() -> dict[str, Any]:
        return {"sets": 0, "batches": 0, "overruns": 0, "max_backlog_sets": 0,
                "max_batch_sets": 0, "late_batches": 0, "measured_odr_hz": None,
                "max_loop_gap_ms": 0.0, "max_window_close_ms": 0.0}

    def get_settings(self) -> dict[str, Any]:
        return {"status": "ok", **self.rate_settings.as_dict(), "bus_clock_hz": self.bus_hz,
                "bus_occupancy_estimate": round(self.rate_settings.occupancy(self.bus_hz), 3),
                "supported_odr_hz": sorted(ODR_NOMINAL_HZ),
                "supported_stream_hz": list(STREAM_HZ_CHOICES)}

    def _experiment_is_active(self) -> bool:
        """True when the gimbal API reports a live experiment. An unreadable status does not block."""
        latest, _history, _error = self.api.snapshot()
        gimbal = latest.get("gimbal") if isinstance(latest, dict) else None
        experiment = gimbal.get("experiment") if isinstance(gimbal, dict) else None
        return isinstance(experiment, dict) and experiment.get("state") in EXPERIMENT_ACTIVE_STATES

    def _refuse_if_busy(self) -> None:
        if self._capture_file is not None:
            raise PermissionError("an experiment capture is active; rates cannot change now")
        if self._experiment_is_active():
            raise PermissionError("an experiment is running; rates cannot change now")
        with self._control_lock:
            if self._raw_request is not None or self._raw_file is not None:
                raise PermissionError("a raw capture is in progress; rates cannot change now")
        wait = self._last_settings_change + MIN_SETTINGS_INTERVAL_SECONDS - time.monotonic()
        if wait > 0:
            raise PermissionError(f"rates were just changed; wait {wait:.1f} s")

    def set_settings(self, payload: object) -> dict[str, Any]:
        new = ImuRateSettings.from_mapping(payload, base=self.rate_settings)
        new.validate_for_bus(self.bus_hz)
        if new != self.rate_settings:
            self._refuse_if_busy()
        with self._control_lock:
            save_rate_settings(self.settings_path, new, stream_path=self.stream_settings_path)
            changed = new != self.rate_settings
            self.rate_settings = new
            if changed:
                self._last_settings_change = time.monotonic()
        if changed:
            self.journal.append("imu_rate_settings_changed", {**new.as_dict(), "bus_clock_hz": self.bus_hz})
            self.reconfigure_event.set()
        return self.get_settings()

    def get_history(self, query: dict[str, str]) -> dict[str, Any]:
        """Chart history of one signal (gyro or accel) for the web page; see `TieredHistory.read`."""
        unknown = set(query) - {"window", "max_points", "since", "signal"}
        if unknown:
            raise ValueError(f"unknown parameter(s): {', '.join(sorted(unknown))}")
        signal = query.get("signal", "gyro")
        if signal not in HISTORY_SIGNALS:
            raise ValueError(f"signal must be one of {list(HISTORY_SIGNALS)}")
        try:
            window = float(query.get("window", "60"))
            max_points = int(query.get("max_points", "600"))
            since = float(query["since"]) if "since" in query else None
        except ValueError:
            raise ValueError("window and since must be numbers and max_points an integer") from None
        if not 0 < window <= MAX_HISTORY_WINDOW_SECONDS:
            raise ValueError(f"window must be 0..{MAX_HISTORY_WINDOW_SECONDS:g} seconds")
        if not 1 <= max_points <= MAX_HISTORY_POINTS:
            raise ValueError(f"max_points must be 1..{MAX_HISTORY_POINTS}")
        if since is not None and not math.isfinite(since):
            raise ValueError("since must be a finite time")
        unit, _columns = HISTORY_SIGNALS[signal]
        names = [f"{signal}.{axis}" for axis in HISTORY_AXES]
        read = self._history.read(window=window, max_points=max_points, since=since, columns=names)
        return {
            "status": "ok",
            "source_id": self.sample_stream.source_id,
            "server_monotonic": time.monotonic(),
            "stream_hz": self.sample_stream.stream_hz,
            "rate_epoch": self.sample_stream.rate_epoch,
            "signal": signal,
            "unit": unit,
            "axes": list(HISTORY_AXES),
            "tier": read["tier"],
            "cursor": read["last_t"] if read["last_t"] is not None else since,
            "t": read["t"],
            "series": {
                axis: {key: read[key][f"{signal}.{axis}"] for key in ("mean", "min", "max")}
                for axis in HISTORY_AXES
            },
        }

    def start_raw_capture(self, payload: object) -> dict[str, Any]:
        if not isinstance(payload, dict) or set(payload) - {"seconds"}:
            raise ValueError("body must be {\"seconds\": N}")
        seconds = payload.get("seconds")
        if isinstance(seconds, bool) or not isinstance(seconds, (int, float)):
            raise ValueError("seconds must be a number")
        if not 0.5 <= seconds <= RAW_CAPTURE_MAX_SECONDS:
            raise ValueError(f"seconds must be 0.5..{RAW_CAPTURE_MAX_SECONDS}")
        if self.rate_settings.mode != "fifo":
            raise ValueError("raw capture needs a FIFO rate (odr_hz >= 104)")
        with self._control_lock:
            if self._raw_request is not None or self._raw_file is not None:
                raise PermissionError("a raw capture is already running")
            self._raw_request = float(seconds)
            self._raw_state = {"state": "requested", "seconds": float(seconds)}
        return self.raw_capture_status()

    def raw_capture_status(self) -> dict[str, Any]:
        with self._control_lock:
            return {"status": "ok", **self._raw_state}

    def rate_status(self) -> dict[str, Any]:
        stats = dict(self._fifo_stats)
        return {
            **self.rate_settings.as_dict(),
            "bus_clock_hz": self.bus_hz,
            "bus_occupancy_estimate": round(self.rate_settings.occupancy(self.bus_hz), 3),
            "fifo": stats,
            "process_cpu_percent": self._cpu_percent,
            "history_errors": self._history_errors,
            "raw_capture": self.raw_capture_status(),
        }

    # --- sample ingestion ---------------------------------------------------------------

    def _begin_windows(self) -> None:
        self._window_start = time.monotonic()
        self._timing = StreamTiming(self.rate_settings.stream_hz)
        self._latest_1s: deque[ImuSample] = deque(maxlen=self._timing.summary_window_samples)
        self._baseline_window: deque[ImuSample] = deque(maxlen=self._timing.baseline_window_samples)

    def _ingest(self, sample: ImuSample) -> None:
        self.recent_raw.append(sample)
        self.sample_stream.publish(sample)
        self._record_history(sample)
        self._capture_imu_sample(sample)
        self._latest_1s.append(sample)
        self._baseline_window.append(sample)
        self.last_sample_monotonic = sample.monotonic
        if sample.gyro_monotonic is not None:
            self.last_gyro_sample_monotonic = sample.gyro_monotonic
        if sample.accel_monotonic is not None:
            self.last_accel_sample_monotonic = sample.accel_monotonic

    def _record_history(self, sample: ImuSample) -> None:
        """Best effort: a history failure is counted and never interrupts sampling."""
        try:
            gyro = sample.gyro_dps if sample.gyro_dps is not None else (NAN, NAN, NAN)
            accel = sample.accel_g if sample.accel_g is not None else (NAN, NAN, NAN)
            self._history.append(sample.monotonic, (*gyro, *accel))
        except Exception:  # noqa: BLE001
            self._history_errors += 1

    def _close_window_if_due(self, now: float) -> None:
        if now < self._window_start + SUMMARY_PERIOD_SECONDS:
            return
        self._observe_window(now, list(self._latest_1s), list(self._baseline_window))
        mark_time, mark_cpu = self._cpu_mark
        if now > mark_time:
            self._cpu_percent = round(100.0 * (time.process_time() - mark_cpu) / (now - mark_time), 1)
        self._cpu_mark = (now, time.process_time())
        self._write_status({
            "state": self.sensor_state,
            "latest": self.latest_summary,
            "latest_classification": self.latest_classification,
            "baseline_valid": self.baseline_gyro is not None,
            "baseline_gyro_mean_dps_not_proven_bias": self.baseline_gyro,
            # The TFT attitude estimator takes its gravity reference from this status file.
            "baseline_gravity_g": self.baseline_gravity,
            "yaw_reference_confidence": (
                "ambiguous_bias_or_steady_yaw"
                if self.baseline_gyro is not None
                and (vector_norm(self.baseline_gyro) or 0.0) > BASELINE_GYRO_RATE_AMBIGUITY_DPS
                else "low_rate_candidate_not_proven_bias"
                if self.baseline_gyro is not None
                else "unavailable"
            ),
            "sample_age_seconds": round(max(0.0, now - self.last_sample_monotonic), 3)
            if self.last_sample_monotonic is not None else None,
            "gyro_sample_age_seconds": round(max(0.0, now - self.last_gyro_sample_monotonic), 3)
            if self.last_gyro_sample_monotonic is not None else None,
            "accel_sample_age_seconds": round(max(0.0, now - self.last_accel_sample_monotonic), 3)
            if self.last_accel_sample_monotonic is not None else None,
            "imu_data_fresh": self.imu_data_fresh,
            "gyro_data_fresh": self.latest_summary.get("gyro_data_fresh") if self.latest_summary else None,
            "accel_data_fresh": self.latest_summary.get("accel_data_fresh") if self.latest_summary else None,
            "motor_commands": "none",
            "gpio17": "untouched",
            "stream": {
                **self.sample_stream.snapshot(),
                "state": "listening" if self.stream_server is not None else "unavailable",
                "error": self.stream_error,
            },
        })
        self._latest_1s.clear()
        self._baseline_window = deque(
            (item for item in self._baseline_window if now - item.monotonic <= BASELINE_WINDOW_SECONDS),
            maxlen=self._timing.baseline_window_samples,
        )
        self._window_start = now

    # --- loops --------------------------------------------------------------------------

    def _sample_loop(self, sensor: Any) -> None:
        self._begin_windows()
        if getattr(sensor, "mode", "poll") == "fifo":
            self._fifo_loop(sensor)
        else:
            self._poll_loop(sensor)

    def _poll_loop(self, sensor: Any) -> None:
        next_sample = time.monotonic()
        while not self.stop_event.is_set() and not self.reconfigure_event.is_set():
            self._handle_capture_request()
            self._close_orphaned_capture_if_needed()
            sample = sensor.read_sample()
            now = time.monotonic()
            if sample is not None:
                self._ingest(sample)
            self._close_window_if_due(now)
            next_sample += POLL_SECONDS
            delay = next_sample - time.monotonic()
            if delay > 0:
                self.stop_event.wait(delay)
            else:
                next_sample = time.monotonic()

    def _fifo_loop(self, sensor: Any) -> None:
        settings: ImuRateSettings = sensor.settings
        clock = FifoClock(ODR_NOMINAL_HZ[settings.odr_hz])
        reducer = TriangleReducer(settings.decimation)
        period = settings.batch_ms / 1000.0
        sensor.reset_fifo()  # sets queued during start-up settling are old; time them from an empty FIFO
        stats = self._fifo_stats = self._new_fifo_stats()
        next_read = next_housekeeping = previous_start = time.monotonic()
        while not self.stop_event.is_set() and not self.reconfigure_event.is_set():
            now = time.monotonic()
            stats["max_loop_gap_ms"] = max(stats["max_loop_gap_ms"], round(1000 * (now - previous_start), 2))
            previous_start = now
            if now >= next_housekeeping:
                self._handle_capture_request()
                self._close_orphaned_capture_if_needed()
                self._service_raw_capture(now, settings, clock)
                next_housekeeping = now + HOUSEKEEPING_SECONDS
            batch = sensor.read_fifo_batch()
            if batch.overrun:
                stats["overruns"] += 1
                sensor.reset_fifo()
                clock.reset()
                reducer.reset()
                self._raw_gap_pending = True
            elif batch.sets:
                times = clock.stamp(batch.read_done, len(batch.sets))
                stats["sets"] += len(batch.sets)
                stats["batches"] += 1
                stats["max_batch_sets"] = max(stats["max_batch_sets"], len(batch.sets))
                stats["max_backlog_sets"] = max(stats["max_backlog_sets"], batch.backlog_sets)
                stats["measured_odr_hz"] = round(clock.measured_hz, 2)
                if self._raw_file is not None:
                    self._write_raw_record(batch.sets, times, clock.period)
                for sample in reducer.push(batch.sets, times, read_seconds=batch.read_seconds):
                    self._ingest(sample)
            now = time.monotonic()
            self._close_window_if_due(now)
            stats["max_window_close_ms"] = max(stats["max_window_close_ms"], round(1000 * (time.monotonic() - now), 2))
            next_read += period
            delay = next_read - now
            if delay > 0:
                self.stop_event.wait(delay)
            else:
                stats["late_batches"] += 1
                next_read = now

    # --- raw capture --------------------------------------------------------------------

    def _service_raw_capture(self, now: float, settings: ImuRateSettings, clock: FifoClock) -> None:
        with self._control_lock:
            request, self._raw_request = self._raw_request, None
        if request is not None and self._raw_file is None:
            self._open_raw_capture(now, request, settings)
        if self._raw_file is not None and now >= self._raw_deadline:
            self._close_raw_capture(clock)

    def _raw_directory(self) -> Path:
        return self.experiment_root.parent / "raw"

    def _open_raw_capture(self, now: float, seconds: float, settings: ImuRateSettings) -> None:
        directory = self._raw_directory()
        try:
            directory.mkdir(mode=0o700, parents=True, exist_ok=True)
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%f")[:-3]
            path = directory / f"imu-raw-{stamp}-{settings.odr_hz}hz.bin"
            descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            self._raw_file = os.fdopen(descriptor, "wb")
        except OSError as exc:
            with self._control_lock:
                self._raw_state = {"state": "error", "error": f"{type(exc).__name__}: {exc}"}
            return
        self._raw_path = path
        self._raw_deadline = now + seconds
        self._raw_sets = 0
        self._raw_gap_pending = True
        with self._control_lock:
            self._raw_state = {"state": "recording", "seconds": seconds, "path": str(path)}

    def _write_raw_record(self, sets: list[tuple[int, ...]], times: list[float], period: float) -> None:
        flags = RAW_FLAG_GAP_BEFORE if self._raw_gap_pending else 0
        self._raw_gap_pending = False
        count = len(sets)
        body = struct.pack(f"<{count * 6}h", *(word for item in sets for word in item))
        try:
            self._raw_file.write(RAW_RECORD_HEADER.pack(times[0], count, flags, period) + body)
            self._raw_sets += count
        except OSError as exc:
            self._finish_raw(state="error", error=f"{type(exc).__name__}: {exc}")

    def _close_raw_capture(self, clock: FifoClock) -> None:
        self._finish_raw(state="complete", period=clock.period)

    def _finish_raw(self, *, state: str, period: float | None = None, error: str | None = None) -> None:
        handle, path, sets = self._raw_file, self._raw_path, self._raw_sets
        self._raw_file = None
        try:
            if handle is not None:
                handle.flush()
                os.fsync(handle.fileno())
                handle.close()
            if path is not None:
                sidecar = path.with_suffix(".json")
                sidecar.write_text(json.dumps({
                    "file": path.name,
                    "record": "<dHHf header (first-set monotonic s, set count, flags bit0=gap before, set period s) "
                              "then count x 6 little-endian int16 (gyro xyz, accel xyz)",
                    "odr_hz": self.rate_settings.odr_hz,
                    "set_period_seconds": period,
                    "gyro_dps_per_lsb": 0.00875,
                    "accel_g_per_lsb": FIFO_ACCEL_G_PER_LSB if self.rate_settings.mode == "fifo" else 0.000061,
                    "sets": sets,
                    "fifo_overruns_total": self._fifo_stats["overruns"],
                }) + "\n", encoding="utf-8")
                self._prune_raw_files(path.parent)
        except OSError as exc:
            state, error = "error", f"{type(exc).__name__}: {exc}"
        with self._control_lock:
            self._raw_state = {"state": state, "path": str(path) if path else None, "sets": sets,
                               **({"error": error} if error else {})}

    @staticmethod
    def _prune_raw_files(directory: Path) -> None:
        files = sorted(directory.glob("imu-raw-*.bin"), key=lambda item: item.stat().st_mtime)
        for stale in files[:-RAW_KEEP_FILES]:
            stale.unlink(missing_ok=True)
            stale.with_suffix(".json").unlink(missing_ok=True)
