"""Supporting services for continuous IMU observation: API status polling, event journaling, and gimbal analysis helpers."""

from __future__ import annotations

import json
import statistics
import sys
import threading
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from typing import Any
from urllib.error import URLError
from urllib.request import Request, urlopen

from gimbalctl.hardware.imu import ENCODER_MOTION_COUNTS, ImuSample, angle_between_degrees, mean_vector
from imu_observer.config import (
    API_POLL_SECONDS,
    API_TIMEOUT_SECONDS,
    BASELINE_MIN_SAMPLES,
    GRAVITY_EDGE_SAMPLES,
    BASELINE_WINDOW_SECONDS,
    JOURNAL_KEEP_RECORDS,
    JOURNAL_MAX_BYTES,
    TILT_ACTIVITY_DEGREES,
)


class ApiStatusPoller:
    """Independent, low-rate read-only poller; never blocks IMU sampling."""

    def __init__(self, url: str, stop_event: threading.Event) -> None:
        self.url = url
        self.stop_event = stop_event
        self.lock = threading.Lock()
        self.latest: dict[str, Any] | None = None
        self.history: deque[dict[str, Any]] = deque(maxlen=32)
        self.error: str | None = None
        self.thread = threading.Thread(target=self._run, name="imu-api-readback", daemon=True)

    def start(self) -> None:
        self.thread.start()

    def _run(self) -> None:
        while not self.stop_event.is_set():
            try:
                request = Request(self.url, headers={"Cache-Control": "no-cache"}, method="GET")
                with urlopen(request, timeout=API_TIMEOUT_SECONDS) as response:
                    payload = json.loads(response.read())
                gimbal = payload.get("gimbal")
                if payload.get("status") != "ok" or not isinstance(gimbal, dict):
                    raise ValueError("gimbal API returned an invalid status document")
                observation = {"received_monotonic": time.monotonic(), "gimbal": gimbal}
                with self.lock:
                    self.latest = observation
                    self.history.append(observation)
                    self.error = None
            except (OSError, URLError, TimeoutError, ValueError, json.JSONDecodeError) as exc:
                with self.lock:
                    self.error = f"{type(exc).__name__}: {exc}"
            self.stop_event.wait(API_POLL_SECONDS)

    def snapshot(self) -> tuple[dict[str, Any] | None, list[dict[str, Any]], str | None]:
        with self.lock:
            return self.latest, list(self.history), self.error


class EventJournal:
    def __init__(self, path: Path) -> None:
        self.path = path
        self.lock = threading.Lock()

    def append(self, event: str, details: dict[str, Any]) -> dict[str, Any]:
        record = {
            "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "monotonic": round(time.monotonic(), 6),
            "event": event,
            "source": "gimbal_imu_observer",
            "details": details,
        }
        encoded = json.dumps(record, ensure_ascii=False, separators=(",", ":"))
        with self.lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open("a", encoding="utf-8") as handle:
                handle.write(encoded + "\n")
            if self.path.stat().st_size > JOURNAL_MAX_BYTES:
                lines = self.path.read_text(encoding="utf-8").splitlines()
                retained: list[str] = []
                retained_bytes = 0
                for line in reversed(lines):
                    line_bytes = len(line.encode("utf-8")) + 1
                    if retained and (
                        retained_bytes + line_bytes > JOURNAL_MAX_BYTES
                        or len(retained) >= JOURNAL_KEEP_RECORDS
                    ):
                        break
                    retained.append(line)
                    retained_bytes += line_bytes
                temporary = self.path.with_suffix(".jsonl.tmp")
                temporary.write_text("\n".join(reversed(retained)) + "\n", encoding="utf-8")
                temporary.replace(self.path)
        print(f"[gimbal-imu] {encoded}", file=sys.stdout, flush=True)
        return record


def _fresh_gimbal(observation: dict[str, Any] | None, *, max_age: float = 1.5) -> dict[str, Any] | None:
    if observation is None:
        return None
    gimbal = observation.get("gimbal")
    received = observation.get("received_monotonic")
    api_age = gimbal.get("status_age_seconds") if isinstance(gimbal, dict) else None
    receive_age = time.monotonic() - received if isinstance(received, (int, float)) else None
    if not isinstance(receive_age, (int, float)) or not 0 <= receive_age <= max_age:
        return None
    if not isinstance(api_age, (int, float)) or not 0 <= api_age or receive_age + api_age > max_age:
        return None
    return gimbal


def _fresh_at_capture(observation: dict[str, Any], *, max_age: float = 1.5) -> bool:
    """Validate a stored API sample using the server age recorded at receipt.

    Historical poller entries naturally become old in wall time. They are
    still valid evidence for a past baseline if the API snapshot itself was
    fresh when captured.
    """
    gimbal = observation.get("gimbal")
    api_age = gimbal.get("status_age_seconds") if isinstance(gimbal, dict) else None
    return isinstance(api_age, (int, float)) and 0 <= api_age <= max_age


def _pan(gimbal: dict[str, Any] | None) -> dict[str, Any] | None:
    if gimbal is None:
        return None
    return next((axis for axis in gimbal.get("axes", []) if axis.get("node_id") == 1), None)


def _actuator_context(
    gimbal: dict[str, Any] | None,
    axis: dict[str, Any] | None,
) -> dict[str, Any] | None:
    if gimbal is None:
        return None
    safety_axis = gimbal.get("safety", {}).get("axes", {}).get("1", {})
    motion_health = gimbal.get("safety", {}).get("motion_health", {}).get("1", {})
    return {
        "can_enabled": axis.get("can_enabled") if axis else None,
        "speed_rpm": axis.get("speed_rpm") if axis else None,
        "gpio17_motor_power_enabled": gimbal.get("motor_power", {}).get("enabled"),
        "last_speed_command_age_seconds": safety_axis.get("last_command_age_seconds"),
        "motion_command_sequence": motion_health.get("command_sequence"),
        "last_requested_speed_rpm": motion_health.get("last_requested_speed_rpm"),
        "last_request_id": motion_health.get("last_request_id"),
        "can_transport_state": gimbal.get("can_transport", {}).get("state"),
    }


def _stationary_baseline(
    samples: list[ImuSample],
    api_history: list[dict[str, Any]],
    *,
    edge_samples: int = GRAVITY_EDGE_SAMPLES,
) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
    gyro_samples = [sample for sample in samples if sample.gyro_dps is not None]
    accel_samples = [sample for sample in samples if sample.accel_g is not None]
    if len(gyro_samples) < BASELINE_MIN_SAMPLES or len(accel_samples) < BASELINE_MIN_SAMPLES:
        return None
    sample_start = samples[0].monotonic
    sample_end = samples[-1].monotonic
    recent_api = [
        item
        for item in api_history
        if isinstance(item.get("received_monotonic"), (int, float))
        and sample_start - API_POLL_SECONDS <= item["received_monotonic"] <= sample_end + API_POLL_SECONDS
        and _fresh_at_capture(item)
    ]
    if len(recent_api) < 4:
        return None
    # With the motor supply off (GPIO17 low) no actuator can move the platform, so the
    # axes are legitimately offline and have no encoder evidence. The IMU window checks
    # still reject hand-moved or vibrating platforms. Any window that saw the supply on,
    # or whose power state is unknown, keeps the strict encoder gate.
    if all(item["gimbal"].get("motor_power", {}).get("enabled") is False for item in recent_api):
        return _imu_stationary_baseline(samples, gyro_samples, accel_samples, edge_samples)
    stationary_axes: dict[int, list[dict[str, Any]]] = {1: [], 2: []}
    for item in recent_api:
        gimbal = item["gimbal"]
        by_id = {axis.get("node_id"): axis for axis in gimbal.get("axes", [])}
        if any(
            by_id.get(node_id) is None
            or by_id[node_id].get("online") is not True
            or not isinstance(by_id[node_id].get("speed_rpm"), int)
            or abs(by_id[node_id]["speed_rpm"]) > 1
            or gimbal.get("safety", {}).get("axes", {}).get(str(node_id), {}).get("active")
            for node_id in (1, 2)
        ):
            return None
        for node_id in (1, 2):
            stationary_axes[node_id].append(by_id[node_id])
    for node_id, axes in stationary_axes.items():
        counts = [axis.get("encoder_cumulative_counts") for axis in axes]
        if not all(isinstance(value, int) for value in counts):
            return None
        if max(counts) - min(counts) > ENCODER_MOTION_COUNTS:
            return None
    return _imu_stationary_baseline(samples, gyro_samples, accel_samples, edge_samples)


def _imu_stationary_baseline(
    samples: list[ImuSample],
    gyro_samples: list[ImuSample],
    accel_samples: list[ImuSample],
    edge_samples: int = GRAVITY_EDGE_SAMPLES,
) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
    span = samples[-1].monotonic - samples[0].monotonic
    if span < BASELINE_WINDOW_SECONDS * 0.8:
        return None
    gyro_sigma = [
        statistics.pstdev(sample.gyro_dps[index] for sample in gyro_samples if sample.gyro_dps is not None)
        for index in range(3)
    ]
    if max(gyro_sigma) > 1.5:
        return None
    gravity_start = mean_vector([
        sample.accel_g for sample in accel_samples[: min(edge_samples, len(accel_samples))]
        if sample.accel_g is not None
    ])
    gravity_end = mean_vector([
        sample.accel_g for sample in accel_samples[-min(edge_samples, len(accel_samples)):]
        if sample.accel_g is not None
    ])
    tilt = angle_between_degrees(gravity_start, gravity_end)
    if tilt is None or tilt > TILT_ACTIVITY_DEGREES:
        return None
    gyro_mean = mean_vector([sample.gyro_dps for sample in gyro_samples if sample.gyro_dps is not None])
    gravity_mean = mean_vector([sample.accel_g for sample in accel_samples if sample.accel_g is not None])
    if gyro_mean is None or gravity_mean is None:
        return None
    return gyro_mean, gravity_mean
