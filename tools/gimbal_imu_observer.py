#!/usr/bin/env python3
"""Continuous, non-actuating IMU/encoder observer for the Pan-Tilt Gimbal.

This process owns only the LSM6DS3 I2C sensor and performs GET requests to the
gimbal API for encoder context. It never opens CAN, writes motor commands, or
changes GPIO. The sensor is sampled at its configured 52 Hz output rate; only
motion transitions and a low-rate health heartbeat are persisted.
"""

from __future__ import annotations

import argparse
import ctypes
import json
import signal
import sys
import threading
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

SOURCE_ROOT = Path(__file__).resolve().parents[1] / "src"
TOOLS_ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(SOURCE_ROOT))
from gimbalctl.hardware import imu as imu_domain  # noqa: E402
from gimbalctl.hardware.imu import (  # noqa: E402
    IMU_ODR_HZ,
    ImuSample,
    classify_evidence,
    imu_channel_is_fresh,
    summarize_window,
    vector_norm,
)

# Keep the historical observer module constants importable while the shared
# domain implementation now lives in gimbalctl.hardware.imu.
ACCEL_ACTIVITY_G = imu_domain.ACCEL_ACTIVITY_G
ACCEL_G_PER_LSB = imu_domain.ACCEL_G_PER_LSB
GYRO_ACTIVITY_DPS = imu_domain.GYRO_ACTIVITY_DPS
GYRO_DPS_PER_LSB = imu_domain.GYRO_DPS_PER_LSB
MAX_SAMPLE_AGE_SECONDS = imu_domain.MAX_SAMPLE_AGE_SECONDS
MIN_FRESH_SAMPLES_PER_WINDOW = imu_domain.MIN_FRESH_SAMPLES_PER_WINDOW
UNBASELINED_GYRO_VARIATION_DPS = imu_domain.UNBASELINED_GYRO_VARIATION_DPS
from gimbalctl.service.release_identity import runtime_release_identity  # noqa: E402
from gimbalctl.hardware.imu_stream import (  # noqa: E402
    DEFAULT_STREAM_HOST,
    DEFAULT_STREAM_PORT,
    ImuSampleBroadcaster,
    create_imu_stream_server,
)

from imu_observer.capture import CaptureHandlerMixin  # noqa: E402
from imu_observer.config import BASELINE_WINDOW_SECONDS, IMU_CONFIGURATION  # noqa: E402
from imu_observer.i2c_driver import I2CDevice, LSM6DS3, _LIBC  # noqa: E402
from imu_observer.observation_support import (  # noqa: E402
    ApiStatusPoller,
    EventJournal,
    _actuator_context,
    _fresh_gimbal,
    _pan,
    _stationary_baseline,
)


SAMPLE_POLL_SECONDS = 1.0 / (IMU_ODR_HZ * 2)
SUMMARY_PERIOD_SECONDS = 1.0
SENSOR_STARTUP_SETTLE_SECONDS = 0.2
BASELINE_GYRO_RATE_AMBIGUITY_DPS = 3.0
EVENT_QUIET_SECONDS = 2.0
HEARTBEAT_SECONDS = 60.0
RUNTIME_ARTIFACT_PATHS = (
    SOURCE_ROOT / "gimbalctl" / "__init__.py",
    SOURCE_ROOT / "gimbalctl" / "hardware" / "__init__.py",
    SOURCE_ROOT / "gimbalctl" / "service" / "__init__.py",
    SOURCE_ROOT / "gimbalctl" / "hardware" / "imu.py",
    SOURCE_ROOT / "gimbalctl" / "hardware" / "imu_stream.py",
    SOURCE_ROOT / "gimbalctl" / "service" / "release_identity.py",
    TOOLS_ROOT / "imu_observer" / "__init__.py",
    TOOLS_ROOT / "imu_observer" / "capture.py",
    TOOLS_ROOT / "imu_observer" / "config.py",
    TOOLS_ROOT / "imu_observer" / "i2c_driver.py",
    TOOLS_ROOT / "imu_observer" / "observation_support.py",
)


_LIBC.ioctl.argtypes = [ctypes.c_int, ctypes.c_ulong, ctypes.c_void_p]
_LIBC.ioctl.restype = ctypes.c_int


class Observer(CaptureHandlerMixin):
    def __init__(
        self,
        *,
        api_url: str,
        journal_path: Path,
        runtime_dir: Path,
        status_path: Path,
        experiment_root: Path | None = None,
        runtime_identity: dict[str, Any] | None = None,
        stream_host: str = DEFAULT_STREAM_HOST,
        stream_port: int = DEFAULT_STREAM_PORT,
    ) -> None:
        self.api_url = api_url
        self.journal = EventJournal(journal_path)
        self.runtime_dir = runtime_dir
        self.status_path = status_path
        self.experiment_root = experiment_root or Path("/var/lib/pan-tilt-gimbal-imu-observer/experiments")
        self.runtime_identity = dict(runtime_identity or {})
        self.stream_host = stream_host
        self.stream_port = stream_port
        self.sample_stream = ImuSampleBroadcaster()
        self.stream_server = None
        self.stream_thread: threading.Thread | None = None
        self.stream_error: str | None = None
        self.capture_request_path = runtime_dir / "experiment-capture-request.json"
        self.capture_status_path = runtime_dir / "experiment-capture-status.json"
        self._capture_request_id: str | None = None
        self._capture_pending_request_id: str | None = None
        self._capture_pending_status_at = 0.0
        self._capture_run_id: str | None = None
        self._capture_session_id: str | None = None
        self._capture_path: Path | None = None
        self._capture_file = None
        self._capture_samples = 0
        self._capture_buffered_samples = 0
        self._capture_error: str | None = None
        self.stop_event = threading.Event()
        self.api = ApiStatusPoller(api_url, self.stop_event)
        self.baseline_gyro: tuple[float, float, float] | None = None
        self.baseline_gravity: tuple[float, float, float] | None = None
        self.recent_raw: deque[ImuSample] = deque(maxlen=104)
        self.last_sample_monotonic: float | None = None
        self.last_gyro_sample_monotonic: float | None = None
        self.last_accel_sample_monotonic: float | None = None
        self.previous_encoder: int | None = None
        self.encoder_active_since: float | None = None
        self.encoder_start_count: int | None = None
        self.encoder_observation_gap_open = False
        self.imu_active_since: float | None = None
        self.encoder_quiet_since: float | None = None
        self.imu_quiet_since: float | None = None
        self.last_heartbeat_at = 0.0
        self.latest_summary: dict[str, Any] | None = None
        self.latest_classification = "warming_up"
        self.api_error: str | None = None
        self.sensor_state = "starting"
        self.imu_data_fresh: bool | None = None
        self.imu_data_quality: tuple[bool, bool] | None = None

    def request_stop(self, *_: Any) -> None:
        self.stop_event.set()

    def _write_status(self, details: dict[str, Any]) -> None:
        self.status_path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.status_path.with_suffix(".tmp")
        payload = {
            **details,
            "status_monotonic": time.monotonic(),
            "runtime_release": self.runtime_identity,
            "stream": {
                **self.sample_stream.snapshot(),
                "state": "listening" if self.stream_server is not None else "unavailable",
                "error": self.stream_error,
            },
        }
        temporary.write_text(json.dumps(payload, ensure_ascii=False) + "\n", encoding="utf-8")
        temporary.replace(self.status_path)

    def _record_motion_start(
        self,
        event: str,
        details: dict[str, Any],
    ) -> None:
        details = {
            **details,
            "gpio17": "not touched by observer",
            "motor_commands": "none",
            "recent_imu_samples": [
                {
                    "t": round(sample.monotonic, 6),
                    "gyro_dps": [round(value, 3) for value in sample.gyro_dps]
                    if sample.gyro_dps is not None else None,
                    "accel_g": [round(value, 4) for value in sample.accel_g]
                    if sample.accel_g is not None else None,
                }
                for sample in self.recent_raw
            ],
        }
        self.journal.append(event, details)

    def _observe_window(
        self,
        now: float,
        window: list[ImuSample],
        baseline_window: list[ImuSample],
    ) -> None:
        latest, api_history, error = self.api.snapshot()
        gimbal = _fresh_gimbal(latest)
        axis = _pan(gimbal)
        if axis is None or axis.get("online") is not True:
            axis = None
        current_count = axis.get("encoder_cumulative_counts") if axis else None
        current_count = current_count if isinstance(current_count, int) else None
        current_speed = axis.get("speed_rpm") if axis else None
        current_speed = current_speed if isinstance(current_speed, int) else None
        previous_encoder = self.previous_encoder
        encoder_delta = (
            current_count - previous_encoder
            if current_count is not None and previous_encoder is not None
            else None
        )
        if current_count is not None:
            self.previous_encoder = current_count

        if self.baseline_gyro is None or self.baseline_gravity is None:
            candidate = _stationary_baseline(baseline_window, api_history)
            if candidate is not None:
                self.baseline_gyro, self.baseline_gravity = candidate
                self.journal.append(
                    "imu_stationary_baseline_candidate",
                    {
                        "gyro_mean_dps_not_proven_bias": [round(value, 3) for value in self.baseline_gyro],
                        "gyro_mean_magnitude_dps": round(vector_norm(self.baseline_gyro) or 0.0, 3),
                        "yaw_reference_confidence": (
                            "ambiguous_bias_or_steady_yaw"
                            if (vector_norm(self.baseline_gyro) or 0.0) > BASELINE_GYRO_RATE_AMBIGUITY_DPS
                            else "low_rate_candidate_not_proven_bias"
                        ),
                        "gravity_vector_g": [round(value, 4) for value in self.baseline_gravity],
                        "encoder_counts": current_count,
                        "interpretation": "encoder and gravity were stable across the sample window; without an external yaw reference a constant gyro offset cannot be proven to be sensor bias",
                    },
                )

        metrics = summarize_window(
            window,
            baseline_gyro_dps=self.baseline_gyro,
            baseline_gravity_g=self.baseline_gravity,
        )
        gyro_data_fresh = imu_channel_is_fresh(
            window,
            channel="gyro_dps",
            now=now,
            last_sample_monotonic=self.last_gyro_sample_monotonic,
        )
        accel_data_fresh = imu_channel_is_fresh(
            window,
            channel="accel_g",
            now=now,
            last_sample_monotonic=self.last_accel_sample_monotonic,
        )
        imu_data_fresh = gyro_data_fresh and accel_data_fresh
        gyro_sample_age = (
            max(0.0, now - self.last_gyro_sample_monotonic)
            if self.last_gyro_sample_monotonic is not None else None
        )
        accel_sample_age = (
            max(0.0, now - self.last_accel_sample_monotonic)
            if self.last_accel_sample_monotonic is not None else None
        )
        sample_age = max(
            (age for age in (gyro_sample_age, accel_sample_age) if age is not None),
            default=None,
        )
        data_quality = (gyro_data_fresh, accel_data_fresh)
        if self.imu_data_quality != data_quality:
            if self.imu_data_quality is not None:
                event = "imu_data_quality_recovered" if imu_data_fresh else "imu_data_quality_degraded"
            else:
                event = "imu_data_quality_degraded_at_start" if not imu_data_fresh else None
            if event is not None:
                self.journal.append(
                    event,
                    {
                        "gyro_data_fresh": gyro_data_fresh,
                        "accel_data_fresh": accel_data_fresh,
                        "gyro_samples_1s": metrics["gyro_sample_count"],
                        "accel_samples_1s": metrics["accel_sample_count"],
                        "gyro_sample_age_seconds": round(gyro_sample_age, 3) if gyro_sample_age is not None else None,
                        "accel_sample_age_seconds": round(accel_sample_age, 3) if accel_sample_age is not None else None,
                        "cause": "not_inferred",
                    },
                )
            self.imu_data_quality = data_quality
            self.imu_data_fresh = imu_data_fresh
        classification, encoder_motion, imu_motion = classify_evidence(
            encoder_delta_counts=encoder_delta,
            speed_rpm=current_speed,
            imu_baseline_valid=self.baseline_gyro is not None,
            gyro_data_fresh=gyro_data_fresh,
            accel_data_fresh=accel_data_fresh,
            metrics=metrics,
        )
        self.latest_summary = {
            "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "sample_window_seconds": SUMMARY_PERIOD_SECONDS,
            "metrics": metrics,
            "pan": {
                "online": axis.get("online") if axis else None,
                "speed_rpm": current_speed,
                "encoder_cumulative_counts": current_count,
                "encoder_delta_counts": encoder_delta,
                "encoder_delta_motor_degrees": round(encoder_delta * 360 / 16384, 3) if encoder_delta is not None else None,
                "status_age_seconds": gimbal.get("status_age_seconds") if gimbal else None,
            },
            "actuator": _actuator_context(gimbal, axis),
            "baseline_valid": self.baseline_gyro is not None,
            "imu_data_fresh": imu_data_fresh,
            "gyro_data_fresh": gyro_data_fresh,
            "accel_data_fresh": accel_data_fresh,
            "sample_age_seconds": round(sample_age, 3) if sample_age is not None else None,
            "gyro_sample_age_seconds": round(gyro_sample_age, 3) if gyro_sample_age is not None else None,
            "accel_sample_age_seconds": round(accel_sample_age, 3) if accel_sample_age is not None else None,
            "classification": classification,
            "api_error": error or self.api_error,
        }
        self.latest_classification = classification

        if encoder_motion:
            self.encoder_quiet_since = None
            self.encoder_observation_gap_open = False
            motion_started = False
            if self.encoder_active_since is None:
                self.encoder_active_since = now
                motion_started = True
                # Include the first encoder delta that triggered detection;
                # using current_count here would silently drop that movement.
                self.encoder_start_count = (
                    previous_encoder if previous_encoder is not None else current_count
                )
                self._record_motion_start(
                    "encoder_motion_observed",
                    {
                        "classification": classification,
                        "pan": self.latest_summary["pan"],
                        "start_encoder_counts": self.encoder_start_count,
                        "trigger_encoder_delta_counts": encoder_delta,
                        "actuator": self.latest_summary["actuator"],
                        "imu_metrics": metrics,
                        "axis_name": axis.get("name") if axis else None,
                        "cause": "not_inferred",
                    },
                )
            if not motion_started:
                self.journal.append(
                    "encoder_motion_sample",
                    {
                        "classification": classification,
                        "motion_detected_this_window": True,
                        "pan": self.latest_summary["pan"],
                        "actuator": self.latest_summary["actuator"],
                        "imu_metrics": metrics,
                    },
                )
        elif self.encoder_active_since is not None:
            if axis is None:
                # Missing/offline/stale encoder data cannot establish that
                # movement stopped, so keep the event open across the gap.
                if not self.encoder_observation_gap_open:
                    self.journal.append(
                        "encoder_observation_gap",
                        {
                            "duration_seconds": round(now - self.encoder_active_since, 3),
                            "classification": classification,
                            "cause": "encoder_observation_unavailable; event remains open",
                        },
                    )
                    self.encoder_observation_gap_open = True
                self.encoder_quiet_since = None
            else:
                if self.encoder_observation_gap_open:
                    self.journal.append(
                        "encoder_observation_recovered",
                        {
                            "duration_seconds": round(now - self.encoder_active_since, 3),
                            "encoder_counts": current_count,
                            "encoder_delta_counts": encoder_delta,
                        },
                    )
                    self.encoder_observation_gap_open = False
                self.journal.append(
                    "encoder_motion_sample",
                    {
                        "classification": classification,
                        "motion_detected_this_window": False,
                        "pan": self.latest_summary["pan"],
                        "actuator": self.latest_summary["actuator"],
                        "imu_metrics": metrics,
                    },
                )
                if self.encoder_quiet_since is None:
                    self.encoder_quiet_since = now
                elif now - self.encoder_quiet_since >= EVENT_QUIET_SECONDS:
                    self.journal.append(
                        "encoder_motion_window_ended",
                        {
                            "duration_seconds": round(now - self.encoder_active_since, 3),
                            "start_encoder_counts": self.encoder_start_count,
                            "final_encoder_counts": current_count,
                            "net_encoder_delta_counts": (
                                current_count - self.encoder_start_count
                                if current_count is not None and self.encoder_start_count is not None
                                else None
                            ),
                            "net_motor_degrees": (
                                round((current_count - self.encoder_start_count) * 360 / 16384, 3)
                                if current_count is not None and self.encoder_start_count is not None
                                else None
                            ),
                            "actuator": _actuator_context(gimbal, axis),
                        },
                    )
                    self.encoder_active_since = None
                    self.encoder_start_count = None
                    self.encoder_quiet_since = None
                    self.encoder_observation_gap_open = False

        if (gyro_data_fresh or accel_data_fresh) and imu_motion:
            self.imu_quiet_since = None
            if self.imu_active_since is None:
                self.imu_active_since = now
                self._record_motion_start(
                    "imu_activity_observed",
                    {
                        "classification": classification,
                        "pan": self.latest_summary["pan"],
                        "imu_metrics": metrics,
                        "cause": "sensor movement, vibration, mount movement, or unmeasured yaw are not distinguishable from this signal alone",
                    },
                )
        elif (gyro_data_fresh or accel_data_fresh) and self.imu_active_since is not None:
            if self.imu_quiet_since is None:
                self.imu_quiet_since = now
            elif now - self.imu_quiet_since >= EVENT_QUIET_SECONDS:
                self.journal.append(
                    "imu_activity_window_ended",
                    {"duration_seconds": round(now - self.imu_active_since, 3), "classification": classification},
                )
                self.imu_active_since = None
                self.imu_quiet_since = None

        if now - self.last_heartbeat_at >= HEARTBEAT_SECONDS:
            self.journal.append(
                "imu_observer_heartbeat",
                {
                    "sensor_state": self.sensor_state,
                    "baseline_valid": self.baseline_gyro is not None,
                    "baseline_gyro_mean_dps_not_proven_bias": self.baseline_gyro,
                    "baseline_gravity_g": self.baseline_gravity,
                    "classification": classification,
                    "latest": self.latest_summary,
                },
            )
            self.last_heartbeat_at = now

    def run(self) -> int:
        self.api.start()
        sensor: LSM6DS3 | None = None
        try:
            self.stream_server = create_imu_stream_server(
                self.sample_stream,
                host=self.stream_host,
                port=self.stream_port,
            )
            self.stream_thread = threading.Thread(
                target=self.stream_server.serve_forever,
                name="imu-sample-stream",
                daemon=True,
            )
            self.stream_thread.start()
        except OSError as exc:
            self.stream_server = None
            self.stream_error = f"{type(exc).__name__}: {exc}"
            print(f"[gimbal-imu] live stream unavailable: {self.stream_error}", file=sys.stderr, flush=True)
        self._write_status({
            "state": self.sensor_state,
            "motor_commands": "none",
            "gpio17": "untouched",
        })
        try:
            while not self.stop_event.is_set():
                try:
                    i2c = I2CDevice()
                    try:
                        sensor = LSM6DS3(i2c, self.runtime_dir)
                    except Exception:
                        i2c.close()
                        raise
                    sensor.configure()
                    self.sensor_state = "warming_up"
                    self._write_status({
                        "state": self.sensor_state,
                        "startup_settle_seconds": SENSOR_STARTUP_SETTLE_SECONDS,
                        "motor_commands": "none",
                        "gpio17": "untouched",
                    })
                    if self.stop_event.wait(SENSOR_STARTUP_SETTLE_SECONDS):
                        sensor.restore()
                        sensor.i2c.close()
                        sensor = None
                        break
                    self.sensor_state = "sampling_52hz"
                    self.journal.append(
                        "imu_sensor_ready",
                        {
                            "who_am_i": f"0x{sensor.identity:02x}",
                            "sensor_configuration": {f"0x{key:02x}": f"0x{value:02x}" for key, value in IMU_CONFIGURATION.items()},
                            "sampling": "independent data-ready reads; configured accelerometer and gyro ODR=52Hz",
                            "startup_settle_seconds": SENSOR_STARTUP_SETTLE_SECONDS,
                            "api_url": self.api_url,
                            "motor_commands": "none",
                        },
                    )
                    self._sample_loop(sensor)
                    sensor.restore()
                    sensor.i2c.close()
                    sensor = None
                except Exception as exc:  # noqa: BLE001
                    self.sensor_state = "unavailable"
                    self.journal.append(
                        "imu_sensor_unavailable",
                        {"error": f"{type(exc).__name__}: {exc}", "retry_seconds": 5},
                    )
                    self._write_status({
                        "state": self.sensor_state,
                        "error": f"{type(exc).__name__}: {exc}",
                        "retry_seconds": 5,
                        "motor_commands": "none",
                        "gpio17": "untouched",
                    })
                    if sensor is not None:
                        try:
                            sensor.restore()
                        except Exception as restore_error:  # noqa: BLE001
                            print(f"[gimbal-imu] restore failed: {type(restore_error).__name__}: {restore_error}", file=sys.stderr, flush=True)
                        finally:
                            sensor.i2c.close()
                        sensor = None
                    if not self.stop_event.wait(5.0):
                        continue
            return 0
        finally:
            self.stop_event.set()
            if self.stream_server is not None:
                self.stream_server.shutdown()
                self.stream_server.server_close()
            if self.stream_thread is not None:
                self.stream_thread.join(timeout=2.0)
            self.api.thread.join(timeout=2.0)
            if self._capture_file is not None:
                self._finalize_capture("interrupted")
            if sensor is not None:
                try:
                    sensor.restore()
                finally:
                    sensor.i2c.close()
            self.sensor_state = "stopped"
            self._write_status({"state": "stopped", "motor_commands": "none", "gpio17": "untouched"})

    def _sample_loop(self, sensor: LSM6DS3) -> None:
        window_start = time.monotonic()
        latest_1s: deque[ImuSample] = deque(maxlen=104)
        baseline_window: deque[ImuSample] = deque(maxlen=520)
        next_sample = time.monotonic()
        while not self.stop_event.is_set():
            self._handle_capture_request()
            self._close_orphaned_capture_if_needed()
            sample = sensor.read_sample()
            now = time.monotonic()
            if sample is not None:
                self.recent_raw.append(sample)
                self.sample_stream.publish(sample)
                self._capture_imu_sample(sample)
                latest_1s.append(sample)
                baseline_window.append(sample)
                self.last_sample_monotonic = sample.monotonic
                if sample.gyro_monotonic is not None:
                    self.last_gyro_sample_monotonic = sample.gyro_monotonic
                if sample.accel_monotonic is not None:
                    self.last_accel_sample_monotonic = sample.accel_monotonic
            if now >= window_start + SUMMARY_PERIOD_SECONDS:
                self._observe_window(now, list(latest_1s), list(baseline_window))
                self._write_status({
                    "state": self.sensor_state,
                    "latest": self.latest_summary,
                    "latest_classification": self.latest_classification,
                    "baseline_valid": self.baseline_gyro is not None,
                    "baseline_gyro_mean_dps_not_proven_bias": self.baseline_gyro,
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
                latest_1s.clear()
                baseline_window = deque(
                    (item for item in baseline_window if now - item.monotonic <= BASELINE_WINDOW_SECONDS),
                    maxlen=520,
                )
                window_start = now
            next_sample += SAMPLE_POLL_SECONDS
            delay = next_sample - time.monotonic()
            if delay > 0:
                self.stop_event.wait(delay)
            else:
                next_sample = time.monotonic()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--api-url", default="http://100.99.30.38:8765/api/status")
    parser.add_argument("--journal", type=Path, default=Path(__file__).resolve().parents[1] / "var" / "imu-observer-events.jsonl")
    parser.add_argument("--runtime-dir", type=Path, default=Path("/run/pan-tilt-gimbal-imu-observer"))
    parser.add_argument("--status-file", type=Path, default=Path("/run/pan-tilt-gimbal-imu-observer/status.json"))
    parser.add_argument("--experiment-root", type=Path, default=Path("/var/lib/pan-tilt-gimbal-imu-observer/experiments"))
    parser.add_argument("--stream-host", default=DEFAULT_STREAM_HOST)
    parser.add_argument("--stream-port", type=int, default=DEFAULT_STREAM_PORT)
    args = parser.parse_args()
    runtime_identity = runtime_release_identity(
        Path(__file__), component="imu-observer", artifact_paths=RUNTIME_ARTIFACT_PATHS
    )
    print(
        "Pan-Tilt Gimbal IMU observer "
        f"runtime={json.dumps(runtime_identity, sort_keys=True, separators=(',', ':'))}",
        flush=True,
    )
    observer = Observer(
        api_url=args.api_url,
        journal_path=args.journal,
        runtime_dir=args.runtime_dir,
        status_path=args.status_file,
        experiment_root=args.experiment_root,
        runtime_identity=runtime_identity,
        stream_host=args.stream_host,
        stream_port=args.stream_port,
    )
    signal.signal(signal.SIGTERM, observer.request_stop)
    signal.signal(signal.SIGINT, observer.request_stop)
    return observer.run()


if __name__ == "__main__":
    raise SystemExit(main())
