"""Read-only IMU SSE transport and encoder-derived Pan-rate tracking."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import queue
import threading
import time
from urllib.request import Request, urlopen


DEFAULT_IMU_STREAM_URL = "http://127.0.0.1:8767/stream"
MAX_QUEUED_IMU_SAMPLES = 512
MAX_SSE_EVENT_BYTES = 16 * 1024
IMU_STREAM_READ_TIMEOUT_SECONDS = 3.0
CLOSE_JOIN_TIMEOUT_SECONDS = 4.0


@dataclass(frozen=True, slots=True)
class ImuStreamStatus:
    connected: bool
    error: str | None
    reconnects: int
    received_samples: int
    dropped_local_samples: int
    last_received_monotonic: float | None
    source_id: str | None
    last_sequence: int | None


class ImuSseClient:
    """A bounded subscriber; sensor acquisition remains owned by the observer."""

    def __init__(self, url: str = DEFAULT_IMU_STREAM_URL, *, queue_size: int = MAX_QUEUED_IMU_SAMPLES) -> None:
        if queue_size < 1:
            raise ValueError("queue_size must be positive")
        self.url = url
        self.samples: queue.Queue[tuple[dict[str, object], float]] = queue.Queue(maxsize=queue_size)
        self.stop_event = threading.Event()
        self._lock = threading.Lock()
        self._connected = False
        self._error: str | None = None
        self._reconnects = 0
        self._received = 0
        self._dropped_local = 0
        self._last_received: float | None = None
        self._source_id: str | None = None
        self._sequence: int | None = None
        self._thread = threading.Thread(target=self._run, name="tft-imu-sse", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def close(self) -> bool:
        self.stop_event.set()
        if self._thread.is_alive():
            # Exceed urlopen's read timeout so a blocked SSE readline gets a
            # chance to raise and observe stop_event before we return.
            self._thread.join(timeout=CLOSE_JOIN_TIMEOUT_SECONDS)
        return not self._thread.is_alive()

    def drain(self, limit: int = MAX_QUEUED_IMU_SAMPLES) -> list[tuple[dict[str, object], float]]:
        output = []
        for _ in range(max(0, limit)):
            try:
                output.append(self.samples.get_nowait())
            except queue.Empty:
                break
        return output

    def status(self) -> ImuStreamStatus:
        with self._lock:
            return ImuStreamStatus(
                self._connected,
                self._error,
                self._reconnects,
                self._received,
                self._dropped_local,
                self._last_received,
                self._source_id,
                self._sequence,
            )

    def _run(self) -> None:
        reconnect_delay = 0.25
        while not self.stop_event.is_set():
            try:
                request = Request(self.url, headers={"Accept": "text/event-stream", "Cache-Control": "no-cache"})
                with urlopen(request, timeout=IMU_STREAM_READ_TIMEOUT_SECONDS) as response:
                    if response.status != 200:
                        raise OSError(f"IMU stream returned HTTP {response.status}")
                    self._set_connection(True, None)
                    reconnect_delay = 0.25
                    event_lines: list[bytes] = []
                    event_bytes = 0
                    while not self.stop_event.is_set():
                        line = response.readline(MAX_SSE_EVENT_BYTES + 1)
                        if len(line) > MAX_SSE_EVENT_BYTES:
                            raise ValueError("IMU SSE line exceeded the size limit")
                        if not line:
                            raise ConnectionError("IMU SSE stream closed")
                        event_bytes += len(line)
                        if event_bytes > MAX_SSE_EVENT_BYTES:
                            raise ValueError("IMU SSE event exceeded the size limit")
                        if line in (b"\n", b"\r\n"):
                            self._accept_event(event_lines)
                            event_lines = []
                            event_bytes = 0
                        elif line.startswith(b"data:"):
                            event_lines.append(line[5:].strip())
            except Exception as error:
                if not self.stop_event.is_set():
                    self._set_connection(False, f"{type(error).__name__}: {error}")
                    self.stop_event.wait(reconnect_delay)
                    reconnect_delay = min(3.0, reconnect_delay * 1.7)
            finally:
                self._set_connection(False, self._error)

    def _accept_event(self, data_lines: list[bytes]) -> None:
        if not data_lines:
            return
        try:
            payload = json.loads(b"\n".join(data_lines))
        except (UnicodeDecodeError, json.JSONDecodeError):
            with self._lock:
                self._error = "invalid_json_event"
            return
        if not isinstance(payload, dict) or not _valid_sample(payload):
            with self._lock:
                self._error = "invalid_imu_sample"
            return
        received = time.monotonic()
        with self._lock:
            self._received += 1
            self._last_received = received
            self._source_id = payload["source_id"]
            self._sequence = payload["sequence"]
            self._error = None
        item = (payload, received)
        if self.samples.full():
            try:
                self.samples.get_nowait()
            except queue.Empty:
                pass
            else:
                with self._lock:
                    self._dropped_local += 1
        try:
            self.samples.put_nowait(item)
        except queue.Full:
            with self._lock:
                self._dropped_local += 1

    def _set_connection(self, connected: bool, error: str | None) -> None:
        with self._lock:
            if connected and not self._connected and self._received:
                self._reconnects += 1
            self._connected = connected
            self._error = error


class PanRateTracker:
    """Differentiate cumulative encoder angle only across fresh API samples."""

    def __init__(
        self,
        *,
        max_age_seconds: float = 1.5,
        max_sample_interval_seconds: float = 1.5,
        max_rate_dps: float = 20_000.0,
    ) -> None:
        if max_age_seconds <= 0 or max_sample_interval_seconds <= 0 or max_rate_dps <= 0:
            raise ValueError("Pan-rate limits must be positive")
        self.max_age_seconds = max_age_seconds
        self.max_sample_interval_seconds = max_sample_interval_seconds
        self.max_rate_dps = max_rate_dps
        self._previous: tuple[float, float] | None = None
        self.rate_dps: float | None = None
        self.sampled_monotonic: float | None = None
        self.error: str | None = "encoder_unavailable"

    def update(self, angle_degrees: object, sample_monotonic: object) -> float | None:
        angle = _finite(angle_degrees)
        sampled = _finite(sample_monotonic)
        if angle is None or sampled is None:
            self._previous = None
            self.rate_dps = None
            self.sampled_monotonic = None
            self.error = "encoder_unavailable"
            return None
        if self._previous is not None:
            prior_angle, prior_time = self._previous
            elapsed = sampled - prior_time
            if elapsed <= 0:
                self._previous = None
                self.rate_dps = None
                self.sampled_monotonic = None
                self.error = "non_monotonic_encoder_sample"
                return None
            if elapsed > self.max_sample_interval_seconds:
                self._previous = angle, sampled
                self.rate_dps = None
                self.sampled_monotonic = sampled
                self.error = "encoder_sample_gap"
                return None
            rate = (angle - prior_angle) / elapsed
            self.rate_dps = rate if abs(rate) <= self.max_rate_dps else None
            self.error = None if self.rate_dps is not None else "encoder_rate_out_of_range"
        self._previous = angle, sampled
        self.sampled_monotonic = sampled
        if self.rate_dps is None and self.error is None:
            self.error = "awaiting_second_encoder_sample"
        return self.rate_dps

    def current(self, now_monotonic: float) -> tuple[float | None, bool]:
        fresh = (
            self.sampled_monotonic is not None
            and 0 <= now_monotonic - self.sampled_monotonic <= self.max_age_seconds
            and self.rate_dps is not None
        )
        return (self.rate_dps if fresh else None), fresh


def _finite(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _valid_sample(payload: dict[str, object]) -> bool:
    source_id, sequence, monotonic = payload.get("source_id"), payload.get("sequence"), _finite(payload.get("monotonic"))
    gyro = payload.get("gyro_dps")
    accel = payload.get("accel_g")
    if not isinstance(source_id, str) or not source_id or not isinstance(sequence, int) or sequence < 1 or monotonic is None:
        return False
    return _valid_vector(gyro) and (accel is None or _valid_vector(accel))


def _valid_vector(value: object) -> bool:
    return (
        isinstance(value, (tuple, list))
        and len(value) == 3
        and all(_finite(component) is not None for component in value)
    )
