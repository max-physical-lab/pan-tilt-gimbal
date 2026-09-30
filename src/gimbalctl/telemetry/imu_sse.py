"""Bounded, read-only client for the IMU observer's existing SSE stream."""

from __future__ import annotations

import json
import math
import queue
from http.client import HTTPConnection, HTTPSConnection
import socket
import threading
import time
from dataclasses import dataclass
from typing import Any
from urllib.parse import urlsplit, urlunsplit


DEFAULT_IMU_STREAM_URL = "http://127.0.0.1:8767/stream"
MAX_QUEUED_IMU_SAMPLES = 512
MAX_SSE_EVENT_BYTES = 16 * 1024
IMU_STREAM_READ_TIMEOUT_SECONDS = 15.0
CLOSE_JOIN_TIMEOUT_SECONDS = 4.0


def resolve_imu_stream_url(observer_url: str) -> str:
    """Resolve an observer origin or preserve an explicit SSE endpoint URL."""
    parts = urlsplit(observer_url)
    if parts.scheme not in {"http", "https"} or not parts.hostname:
        raise ValueError("IMU stream URL must use HTTP or HTTPS and include a host")
    try:
        parts.port
    except ValueError as error:
        raise ValueError("IMU stream URL must include a valid port") from error
    path = parts.path
    if path in {"", "/"}:
        path = "/stream"
    return urlunsplit((parts.scheme, parts.netloc, path, parts.query, ""))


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
    """Observe samples without owning the sensor or controlling hardware."""

    def __init__(self, url: str = DEFAULT_IMU_STREAM_URL, *, queue_size: int = MAX_QUEUED_IMU_SAMPLES) -> None:
        if queue_size < 1:
            raise ValueError("queue_size must be positive")
        self.url = url
        self.samples: queue.Queue[tuple[dict[str, Any], float]] = queue.Queue(maxsize=queue_size)
        self.stop_event = threading.Event()
        self._lock = threading.Lock()
        self._response_lock = threading.Lock()
        self._active_response: HTTPConnection | HTTPSConnection | None = None
        self._active_socket: socket.socket | None = None
        self._connected = False
        self._error: str | None = None
        self._reconnects = 0
        self._received = 0
        self._dropped_local = 0
        self._last_received: float | None = None
        self._source_id: str | None = None
        self._sequence: int | None = None
        self._thread = threading.Thread(target=self._run, name="panel-imu-sse", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def close(self) -> bool:
        self.stop_event.set()
        with self._response_lock:
            connection = self._active_response
            active_socket = self._active_socket
        if connection is not None:
            try:
                if active_socket is not None:
                    active_socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                connection.close()
            except OSError:
                pass
        if self._thread.is_alive():
            self._thread.join(timeout=CLOSE_JOIN_TIMEOUT_SECONDS)
        return not self._thread.is_alive()

    def drain(self, limit: int = MAX_QUEUED_IMU_SAMPLES) -> list[tuple[dict[str, Any], float]]:
        output = []
        for _ in range(max(0, limit)):
            try:
                output.append(self.samples.get_nowait())
            except queue.Empty:
                break
        return output

    def status(self) -> ImuStreamStatus:
        with self._lock:
            return ImuStreamStatus(self._connected, self._error, self._reconnects, self._received,
                                   self._dropped_local, self._last_received, self._source_id, self._sequence)

    def _run(self) -> None:
        reconnect_delay = 0.25
        while not self.stop_event.is_set():
            connection: HTTPConnection | HTTPSConnection | None = None
            try:
                parts = urlsplit(self.url)
                if parts.scheme not in {"http", "https"} or not parts.hostname:
                    raise ValueError("IMU stream URL must use HTTP or HTTPS")
                connection_type = HTTPSConnection if parts.scheme == "https" else HTTPConnection
                connection = connection_type(parts.hostname, parts.port, timeout=IMU_STREAM_READ_TIMEOUT_SECONDS)
                with self._response_lock:
                    self._active_response = connection
                target = urlunsplit(("", "", parts.path or "/", parts.query, ""))
                connection.request("GET", target, headers={
                    "Accept": "text/event-stream", "Cache-Control": "no-cache", "Connection": "close",
                })
                with self._response_lock:
                    self._active_socket = connection.sock
                response = connection.getresponse()
                if response.status != 200:
                    if parts.path in {"", "/"}:
                        endpoint_label = "observer root path"
                    elif parts.path == "/stream":
                        endpoint_label = "standard stream path"
                    else:
                        endpoint_label = "configured custom path"
                    raise OSError(f"IMU {endpoint_label} returned HTTP {response.status}")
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
                if connection is not None:
                    with self._response_lock:
                        if self._active_response is connection:
                            self._active_response = None
                        self._active_socket = None
                    try:
                        connection.close()
                    except OSError:
                        pass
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
        if self.samples.full():
            try:
                self.samples.get_nowait()
            except queue.Empty:
                pass
            else:
                with self._lock:
                    self._dropped_local += 1
        try:
            self.samples.put_nowait((payload, received))
        except queue.Full:
            with self._lock:
                self._dropped_local += 1

    def _set_connection(self, connected: bool, error: str | None) -> None:
        with self._lock:
            if connected and not self._connected and self._received:
                self._reconnects += 1
            self._connected = connected
            self._error = error


def _valid_sample(payload: dict[str, Any]) -> bool:
    source_id, sequence, timestamp = payload.get("source_id"), payload.get("sequence"), payload.get("timestamp_ms")
    if not isinstance(source_id, str) or not source_id or len(source_id) > 128:
        return False
    if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 1:
        return False
    if isinstance(timestamp, bool) or not isinstance(timestamp, (int, float)):
        return False
    for key in ("gyro_dps", "accel_g"):
        vector = payload.get(key)
        if not isinstance(vector, list) or len(vector) != 3:
            return False
        if any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
               for value in vector):
            return False
    return True
