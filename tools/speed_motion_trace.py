"""RAM-only trace of manual speed commands and their 0x35 encoder samples.

The service owns the bounded trace buffer, the per-axis sampling window and the
background sampler thread. It never creates a CAN owner: every bus access goes
through the injected ``bus_session`` and ``raw_encoder_observation`` ports, and
sampling yields to control traffic, planned motion and research sessions.
"""

from __future__ import annotations

import copy
import os
import threading
import time
from collections import deque
from collections.abc import Callable, Sequence
from contextlib import AbstractContextManager
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Protocol

from gimbalctl.gimbal_can import GimbalCanError


class LeaseState(Protocol):
    expires_at: float
    speed_rpm: int


class LockPort(Protocol):
    def acquire(self, blocking: bool = True, timeout: float = -1) -> bool: ...

    def release(self) -> None: ...


@dataclass(frozen=True)
class SpeedMotionTraceConfig:
    sample_interval_seconds: float
    stop_tail_seconds: float
    speed_lease_seconds: float
    read_error_backoff_seconds: float
    max_samples: int
    can_status_timeout_seconds: float
    encoder_counts_per_revolution: int


@dataclass(frozen=True)
class SpeedMotionTracePorts:
    axes: Sequence[int]
    lease_snapshot: Callable[[int], LeaseState]
    experiment_active: Callable[[], bool]
    motion_active: Callable[[], bool]
    control_priority_is_set: Callable[[], bool]
    io_lock: LockPort
    bus_session: Callable[[], AbstractContextManager[Any]]
    raw_encoder_observation: Callable[..., Any | None]
    rpm_to_platform_degrees_per_second: Callable[[int, float | None], float | None]
    platform_scale_payload: Callable[[int], dict[str, Any]]
    validate_axis: Callable[[int], None]


class SpeedMotionTrace:
    def __init__(self, ports: SpeedMotionTracePorts, config: SpeedMotionTraceConfig) -> None:
        self._ports = ports
        self._config = config
        self._axes = tuple(ports.axes)
        self._sample_lock = threading.Lock()
        self._sample_until = {node_id: 0.0 for node_id in self._axes}
        self._lock = threading.Lock()
        self._trace: deque[dict[str, Any]] = deque(maxlen=config.max_samples)
        self._dropped = 0
        self._previous: dict[int, tuple[float, int, int | None]] = {}
        self._retry_after = {node_id: 0.0 for node_id in self._axes}
        self._session_id = f"{os.getpid()}-{time.time_ns():x}"
        self._started_at = time.monotonic()
        self._sequence = 0
        self._metrics = {"encoder_samples": 0, "busy_skips": 0, "read_errors": 0}
        self._stop = threading.Event()
        self._wakeup = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="gimbal-motion-trace", daemon=True)

    # -- lifecycle -------------------------------------------------------

    def start(self) -> None:
        self._thread.start()

    def request_stop(self) -> None:
        self._stop.set()
        self._wakeup.set()

    def join(self, timeout: float) -> None:
        self._thread.join(timeout=timeout)

    # -- sampling window -------------------------------------------------

    def extend_sample_window(self, node_id: int, now: float) -> None:
        """Sample while the lease is live and through the stop tail."""

        with self._sample_lock:
            self._sample_until[node_id] = (
                now + self._config.speed_lease_seconds + self._config.stop_tail_seconds
            )
        self._wakeup.set()

    def wake(self) -> None:
        self._wakeup.set()

    def clear_sample_window(self, node_ids: Sequence[int] | None = None) -> None:
        with self._sample_lock:
            for node_id in self._axes if node_ids is None else node_ids:
                self._sample_until[node_id] = 0.0
        self._wakeup.set()

    # -- recording -------------------------------------------------------

    def _append(self, sample: dict[str, Any]) -> None:
        with self._lock:
            self._sequence += 1
            sample["trace_sequence"] = self._sequence
            sample["session_id"] = self._session_id
            if len(self._trace) == self._trace.maxlen:
                self._dropped += 1
            self._trace.append(sample)

    def record_command(
        self,
        node_id: int,
        speed_rpm: int,
        result: dict[str, Any],
        *,
        request_id: str | None,
        client: str | None,
        started_at: float,
        error: str | None = None,
    ) -> None:
        to_dps = self._ports.rpm_to_platform_degrees_per_second
        now = time.monotonic()
        timing = result.get("command_timing")
        sent_at = result.get("command_sent_monotonic")
        event_at = sent_at if isinstance(sent_at, (int, float)) else now
        self._append(
            {
                "kind": "command",
                "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                "monotonic": round(event_at, 6),
                "request_monotonic": round(started_at, 6),
                "command_sent_monotonic": sent_at,
                "response_monotonic": round(now, 6),
                "command_transmitted": sent_at is not None,
                "node_id": node_id,
                "target_rpm": speed_rpm,
                "target_platform_degrees_per_second": to_dps(node_id, speed_rpm),
                "driver_rpm": result.get("speed_readback_rpm"),
                "driver_platform_degrees_per_second": to_dps(
                    node_id, result.get("speed_readback_rpm")
                ),
                "command_sequence": result.get("command_sequence"),
                "request_id": request_id,
                "client": client,
                "status": result.get("status", "error" if error else "unknown"),
                "verification": result.get("verification"),
                "command_transport": result.get("command_transport"),
                "latency_ms": round((now - started_at) * 1000.0, 1),
                "command_timing": copy.deepcopy(timing) if isinstance(timing, dict) else None,
                "error": error or result.get("error"),
            }
        )

    # -- sampling --------------------------------------------------------

    def targets(self, now: float) -> list[tuple[int, int, bool, float | None]]:
        targets: list[tuple[int, int, bool, float | None]] = []
        with self._lock:
            retry_after = dict(self._retry_after)
        with self._sample_lock:
            sample_until = dict(self._sample_until)
        for node_id in self._axes:
            state = self._ports.lease_snapshot(node_id)
            remaining = state.expires_at - now
            active = remaining > 0
            if (active or sample_until[node_id] > now) and now >= retry_after[node_id]:
                targets.append(
                    (
                        node_id,
                        state.speed_rpm if active else 0,
                        active,
                        round(remaining, 3) if active else 0.0,
                    )
                )
        return targets

    def sample_encoder(
        self,
        node_id: int,
        target_rpm: int,
        lease_active: bool,
        lease_remaining: float | None,
    ) -> None:
        ports = self._ports
        to_dps = ports.rpm_to_platform_degrees_per_second
        started_at = time.monotonic()
        if (
            ports.control_priority_is_set()
            or ports.motion_active()
            or not ports.io_lock.acquire(blocking=False)
        ):
            with self._lock:
                self._metrics["busy_skips"] += 1
            self._append(
                {
                    "kind": "encoder",
                    "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                    "monotonic": round(started_at, 6),
                    "node_id": node_id,
                    "target_rpm": target_rpm,
                    "target_platform_degrees_per_second": to_dps(node_id, target_rpm),
                    "lease_active": lease_active,
                    "lease_remaining_seconds": lease_remaining,
                    "status": "skipped_control_busy",
                }
            )
            return

        raw_counts: int | None = None
        raw_received_at: float | None = None
        raw_sequence: int | None = None
        raw_source: str | None = None
        error: str | None = None
        try:
            if ports.control_priority_is_set():
                status = "skipped_control_busy"
            else:
                with ports.bus_session() as bus:
                    reading = ports.raw_encoder_observation(
                        bus,
                        node_id,
                        timeout=self._config.can_status_timeout_seconds,
                        request_next=True,
                    )
                if reading is None:
                    status = "sample_unavailable"
                elif isinstance(reading, dict):
                    raw_counts = int(reading["raw_counts_0x35"])
                    raw_received_at = reading["received_at_monotonic_seconds"]
                    raw_sequence = reading["sequence"]
                    raw_source = reading["source"]
                    status = "ok"
                else:
                    raw_counts = int(reading.axis)
                    raw_received_at = time.monotonic()
                    status = "ok"
        except (GimbalCanError, OSError) as exc:
            status = "read_error"
            error = f"{type(exc).__name__}: {exc}"
        finally:
            ports.io_lock.release()

        observed_at = time.monotonic()
        elapsed_ms = round((observed_at - started_at) * 1000.0, 1)
        encoder_rpm: float | None = None
        delta_counts: int | None = None
        sample_gap_ms: float | None = None
        if raw_counts is not None:
            with self._lock:
                self._retry_after[node_id] = 0.0
            previous = self._previous.get(node_id)
            is_new_sample = previous is None or raw_sequence is None or previous[2] != raw_sequence
            sample_at = observed_at if raw_received_at is None else raw_received_at
            if is_new_sample:
                self._previous[node_id] = (sample_at, raw_counts, raw_sequence)
            else:
                status = "duplicate_sample"
            if previous is not None and is_new_sample:
                previous_at, previous_counts, _previous_sequence = previous
                span = sample_at - previous_at
                sample_gap_ms = round(span * 1000.0, 1)
                if 0 < span <= 1.0:
                    delta_counts = raw_counts - previous_counts
                    encoder_rpm = round(
                        delta_counts * 60.0 / self._config.encoder_counts_per_revolution / span,
                        3,
                    )
            if is_new_sample:
                with self._lock:
                    self._metrics["encoder_samples"] += 1
        elif status == "read_error":
            with self._lock:
                self._metrics["read_errors"] += 1
                self._retry_after[node_id] = observed_at + self._config.read_error_backoff_seconds
        else:
            with self._lock:
                self._metrics["busy_skips"] += 1

        self._append(
            {
                "kind": "encoder",
                "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                "monotonic": round(observed_at, 6),
                "node_id": node_id,
                "target_rpm": target_rpm,
                "target_platform_degrees_per_second": to_dps(node_id, target_rpm),
                "lease_active": lease_active,
                "lease_remaining_seconds": lease_remaining,
                "status": status,
                "encoder_counts": raw_counts,
                "encoder_sample_sequence": raw_sequence,
                "encoder_sample_source": raw_source,
                "encoder_received_monotonic": raw_received_at,
                "encoder_age_seconds": (
                    None if raw_received_at is None else max(0.0, observed_at - raw_received_at)
                ),
                "encoder_delta_counts": delta_counts,
                "encoder_rpm": encoder_rpm,
                "platform_degrees_per_second": to_dps(node_id, encoder_rpm),
                "sample_gap_ms": sample_gap_ms,
                "read_ms": elapsed_ms,
                "error": error,
            }
        )

    def _loop(self) -> None:
        interval = self._config.sample_interval_seconds
        while not self._stop.is_set():
            self._wakeup.clear()
            if self._ports.experiment_active() or self._ports.motion_active():
                self._wakeup.wait(interval)
                continue
            started_at = time.monotonic()
            targets = self.targets(started_at)
            if not targets:
                self._wakeup.wait(1.0)
                continue
            for node_id, target_rpm, lease_active, lease_remaining in targets:
                self.sample_encoder(node_id, target_rpm, lease_active, lease_remaining)
            elapsed = time.monotonic() - started_at
            self._wakeup.wait(max(0.0, interval - elapsed))

    # -- snapshot --------------------------------------------------------

    def snapshot(self, *, limit: int = 512, node_id: int | None = None) -> dict[str, Any]:
        safe_limit = max(1, min(4096, int(limit)))
        if node_id is not None:
            self._ports.validate_axis(node_id)
        calibration = self._ports.platform_scale_payload(node_id) if node_id is not None else {}
        with self._lock:
            samples = [
                copy.deepcopy(sample)
                for sample in self._trace
                if node_id is None or sample.get("node_id") == node_id
            ][-safe_limit:]
            metrics = dict(self._metrics)
            dropped = self._dropped
            retained = len(self._trace)
        return {
            **calibration,
            "samples": samples,
            "sample_interval_ms": round(self._config.sample_interval_seconds * 1000),
            "capacity": self._config.max_samples,
            "retained": retained,
            "dropped": dropped,
            "metrics": metrics,
            "session_id": self._session_id,
            "latest_sequence": self._sequence,
            "session_age_seconds": round(time.monotonic() - self._started_at, 1),
            "server_monotonic": round(time.monotonic(), 6),
            "server_timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "storage": "RAM only; sampled during motion and stop tail; no SD writes",
        }
