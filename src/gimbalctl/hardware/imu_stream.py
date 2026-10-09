"""Bounded, read-only server-sent event transport for live IMU samples."""

from __future__ import annotations

from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import queue
import threading
import time
from typing import Any
from urllib.parse import urlsplit
import uuid

from gimbalctl.hardware.imu import IMU_SAMPLE_PERIOD_SECONDS, ImuSample


DEFAULT_STREAM_HOST = "127.0.0.1"
DEFAULT_STREAM_PORT = 8767
SUBSCRIBER_QUEUE_SIZE = 128
MAX_SUBSCRIBERS = 8
SSE_HEARTBEAT_SECONDS = 10.0
SAMPLE_GAP_FACTOR = 1.5


def _observed_rate(timestamps: deque[float]) -> float | None:
    if len(timestamps) < 2:
        return None
    span = timestamps[-1] - timestamps[0]
    return round((len(timestamps) - 1) / span, 2) if span > 0 else None


class StreamUnavailable(RuntimeError):
    """The bounded live stream cannot accept another subscriber."""


class ImuSampleBroadcaster:
    """Fan out each sensor observation without blocking the I2C sampling loop.

    Each browser subscriber has an independent bounded queue. A slow reader
    loses only its oldest queued samples; the sensor owner never waits for a
    network client, and the skipped sequence numbers make loss observable.
    """

    def __init__(
        self,
        *,
        queue_size: int = SUBSCRIBER_QUEUE_SIZE,
        max_subscribers: int = MAX_SUBSCRIBERS,
        source_id: str | None = None,
    ) -> None:
        if queue_size < 1 or max_subscribers < 1:
            raise ValueError("stream limits must be positive")
        self.queue_size = queue_size
        self.max_subscribers = max_subscribers
        self.source_id = source_id or uuid.uuid4().hex
        self._lock = threading.Lock()
        self._subscribers: set[queue.Queue[tuple[dict[str, Any], int]]] = set()
        self._rate_timestamps: deque[float] = deque(maxlen=104)
        self._gyro_timestamps: deque[float] = deque(maxlen=104)
        self._accel_timestamps: deque[float] = deque(maxlen=104)
        self._sequence = 0
        self._sample_count = 0
        self._last_sample_at: float | None = None
        self._last_gyro_at: float | None = None
        self._last_accel_at: float | None = None
        self._gyro_gap_estimate = 0
        self._accel_gap_estimate = 0

    def publish(self, sample: ImuSample, *, timestamp_ms: float | None = None) -> dict[str, Any]:
        """Publish one actual sensor sample and return its wire payload."""
        timestamp = time.time_ns() / 1_000_000 if timestamp_ms is None else timestamp_ms
        with self._lock:
            self._sequence += 1
            self._sample_count += 1
            self._last_sample_at = sample.monotonic
            self._rate_timestamps.append(sample.monotonic)
            if sample.gyro_monotonic is not None:
                self._gyro_gap_estimate += _estimate_missing_samples(
                    self._last_gyro_at, sample.gyro_monotonic,
                )
                self._last_gyro_at = sample.gyro_monotonic
                self._gyro_timestamps.append(sample.gyro_monotonic)
            if sample.accel_monotonic is not None:
                self._accel_gap_estimate += _estimate_missing_samples(
                    self._last_accel_at, sample.accel_monotonic,
                )
                self._last_accel_at = sample.accel_monotonic
                self._accel_timestamps.append(sample.accel_monotonic)
            observed_rate = _observed_rate(self._rate_timestamps)
            payload = {
                "source_id": self.source_id,
                "sequence": self._sequence,
                "timestamp_ms": round(timestamp, 3),
                "monotonic": round(sample.monotonic, 6),
                "gyro_monotonic": sample.gyro_monotonic,
                "accel_monotonic": sample.accel_monotonic,
                "gyro_dps": list(sample.gyro_dps) if sample.gyro_dps is not None else None,
                "accel_g": list(sample.accel_g) if sample.accel_g is not None else None,
                "observed_rate_hz": observed_rate,
                "gyro_rate_hz": _observed_rate(self._gyro_timestamps),
                "accel_rate_hz": _observed_rate(self._accel_timestamps),
                "gyro_gap_estimate": self._gyro_gap_estimate,
                "accel_gap_estimate": self._accel_gap_estimate,
            }
            for subscriber in tuple(self._subscribers):
                dropped = 0
                if subscriber.full():
                    try:
                        subscriber.get_nowait()
                        dropped = 1
                    except queue.Empty:
                        pass
                try:
                    previous = getattr(subscriber, "dropped_samples", 0)
                    subscriber.dropped_samples = previous + dropped  # type: ignore[attr-defined]
                    subscriber.put_nowait((payload, subscriber.dropped_samples))  # type: ignore[attr-defined]
                except queue.Full:
                    subscriber.dropped_samples = getattr(subscriber, "dropped_samples", 0) + 1  # type: ignore[attr-defined]
            return payload

    def subscribe(self) -> queue.Queue[tuple[dict[str, Any], int]]:
        with self._lock:
            if len(self._subscribers) >= self.max_subscribers:
                raise StreamUnavailable("subscriber_limit_reached")
            subscriber: queue.Queue[tuple[dict[str, Any], int]] = queue.Queue(self.queue_size)
            subscriber.dropped_samples = 0  # type: ignore[attr-defined]
            self._subscribers.add(subscriber)
            return subscriber

    def unsubscribe(self, subscriber: queue.Queue[tuple[dict[str, Any], int]]) -> None:
        with self._lock:
            self._subscribers.discard(subscriber)

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            timestamps = tuple(self._rate_timestamps)
            return {
                "status": "ok",
                "source_id": self.source_id,
                "sequence": self._sequence,
                "sample_count": self._sample_count,
                "observed_rate_hz": _observed_rate(deque(timestamps)),
                "gyro_rate_hz": _observed_rate(self._gyro_timestamps),
                "accel_rate_hz": _observed_rate(self._accel_timestamps),
                "gyro_gap_estimate": self._gyro_gap_estimate,
                "accel_gap_estimate": self._accel_gap_estimate,
                "subscriber_count": len(self._subscribers),
                "last_sample_monotonic": self._last_sample_at,
            }


def _estimate_missing_samples(previous: float | None, current: float) -> int:
    """Estimate ODR slots overwritten before polling; never claim exact hardware loss."""
    if previous is None:
        return 0
    elapsed = current - previous
    if elapsed <= IMU_SAMPLE_PERIOD_SECONDS * SAMPLE_GAP_FACTOR:
        return 0
    return max(1, round(elapsed / IMU_SAMPLE_PERIOD_SECONDS) - 1)


def create_imu_stream_server(
    broadcaster: ImuSampleBroadcaster,
    *,
    host: str = DEFAULT_STREAM_HOST,
    port: int = DEFAULT_STREAM_PORT,
) -> ThreadingHTTPServer:
    """Create the loopback read-only health and SSE listener."""

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def do_GET(self) -> None:  # noqa: N802
            path = urlsplit(self.path).path
            if path == "/healthz":
                body = json.dumps(broadcaster.snapshot(), separators=(",", ":")).encode()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return
            if path != "/stream":
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            try:
                subscriber = broadcaster.subscribe()
            except StreamUnavailable:
                self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, "subscriber limit reached")
                return

            self.close_connection = True
            self.connection.settimeout(SSE_HEARTBEAT_SECONDS + 5)
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache, no-transform")
            self.send_header("Connection", "close")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()
            self.wfile.write(b": connected\n\n")
            self.wfile.flush()
            try:
                while True:
                    try:
                        payload, dropped = subscriber.get(timeout=SSE_HEARTBEAT_SECONDS)
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
                        continue
                    event_payload = {**payload, "dropped_before": dropped}
                    event = (
                        f"id: {payload['source_id']}:{payload['sequence']}\n"
                        f"data: {json.dumps(event_payload, separators=(',', ':'))}\n\n"
                    ).encode("utf-8")
                    self.wfile.write(event)
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                pass
            finally:
                broadcaster.unsubscribe(subscriber)

        def log_message(self, format: str, *args: object) -> None:
            return

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    server.block_on_close = False
    return server
