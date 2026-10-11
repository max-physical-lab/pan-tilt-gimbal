"""Bounded, read-only server-sent event transport for live IMU samples."""

from __future__ import annotations

from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import queue
import threading
import time
from typing import Any, Protocol
from urllib.parse import urlsplit
import uuid

from gimbalctl.hardware.imu import IMU_SAMPLE_PERIOD_SECONDS, ImuSample


DEFAULT_STREAM_HOST = "127.0.0.1"
DEFAULT_STREAM_PORT = 8767
SUBSCRIBER_QUEUE_SIZE = 128
MAX_SUBSCRIBERS = 8
SSE_HEARTBEAT_SECONDS = 10.0
SAMPLE_GAP_FACTOR = 1.5
MAX_CONTROL_BODY_BYTES = 1024


def _observed_rate(timestamps: deque[float]) -> float | None:
    if len(timestamps) < 2:
        return None
    span = timestamps[-1] - timestamps[0]
    return round((len(timestamps) - 1) / span, 2) if span > 0 else None


class StreamControl(Protocol):
    """Loopback operator controls served next to the read-only stream."""

    def get_settings(self) -> dict[str, Any]: ...

    def set_settings(self, payload: object) -> dict[str, Any]: ...

    def start_raw_capture(self, payload: object) -> dict[str, Any]: ...

    def raw_capture_status(self) -> dict[str, Any]: ...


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

    def note_discontinuity(self) -> None:
        """A deliberate sensor restart (rate change, re-init) is not lost data: do not count its gap."""
        with self._lock:
            self._last_gyro_at = None
            self._last_accel_at = None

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
    control: StreamControl | None = None,
) -> ThreadingHTTPServer:
    """Create the loopback health and SSE listener; `control` adds the settings endpoints."""

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def _send_json(self, status: HTTPStatus, document: dict[str, Any]) -> None:
            body = json.dumps(document, separators=(",", ":")).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _read_object(self) -> object:
            try:
                length = int(self.headers.get("Content-Length", ""))
            except ValueError:
                raise ValueError("Content-Length is required") from None
            if not 1 <= length <= MAX_CONTROL_BODY_BYTES:
                raise ValueError("body must be 1..1024 bytes")
            return json.loads(self.rfile.read(length))

        def _control(self, action: Any, payload: object | None = None) -> None:
            try:
                document = action() if payload is None else action(payload)
            except (ValueError, TypeError) as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(exc)})
            except PermissionError as exc:
                self._send_json(HTTPStatus.CONFLICT, {"status": "error", "message": str(exc)})
            else:
                self._send_json(HTTPStatus.OK, document)

        def do_POST(self) -> None:  # noqa: N802
            path = urlsplit(self.path).path
            actions = {
                "/settings": getattr(control, "set_settings", None),
                "/raw-capture": getattr(control, "start_raw_capture", None),
            }
            action = actions.get(path)
            if action is None:
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            try:
                payload = self._read_object()
            except (ValueError, json.JSONDecodeError) as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"status": "error", "message": str(exc)})
                return
            self._control(action, payload)

        def do_GET(self) -> None:  # noqa: N802
            path = urlsplit(self.path).path
            if control is not None and path in ("/settings", "/raw-capture"):
                self._control(control.get_settings if path == "/settings" else control.raw_capture_status)
                return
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
