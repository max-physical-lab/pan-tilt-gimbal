"""Read existing Lyra HTTP/SSE telemetry sources into an in-memory store."""

from __future__ import annotations

import json
import logging
import threading
import time
from datetime import datetime, timezone
from typing import Any, Callable
from urllib.error import URLError
from urllib.request import Request, urlopen

from .history import TelemetryHistory
from .imu_sse import ImuSseClient


LOG = logging.getLogger("gimbal_panel_telemetry")
HTTP_TIMEOUT_SECONDS = 2.0
DEFAULT_POLL_SECONDS = 5.0
MAX_TELEMETRY_RESPONSE_BYTES = 4 * 1024 * 1024


def _now_ms() -> int:
    return round(datetime.now(timezone.utc).timestamp() * 1000)


def _get_json(url: str, timeout: float = HTTP_TIMEOUT_SECONDS) -> dict[str, Any]:
    request = Request(url, method="GET", headers={"Accept": "application/json", "Cache-Control": "no-cache"})
    with urlopen(request, timeout=timeout) as response:
        if response.status != 200:
            raise OSError(f"telemetry source returned HTTP {response.status}")
        raw = response.read(MAX_TELEMETRY_RESPONSE_BYTES + 1)
    if len(raw) > MAX_TELEMETRY_RESPONSE_BYTES:
        raise ValueError("telemetry source response exceeded the size limit")
    payload = json.loads(raw)
    if not isinstance(payload, dict):
        raise ValueError("telemetry source returned a non-object JSON payload")
    return payload


class TelemetryCollector:
    """Collect through the existing read-only IMU SSE and panel API GET routes."""

    def __init__(
        self,
        history: TelemetryHistory,
        *,
        imu_url: str = "http://127.0.0.1:8767/stream",
        api_url: str = "http://100.99.30.38:8765",
        poll_seconds: float = DEFAULT_POLL_SECONDS,
        get_json: Callable[[str], dict[str, Any]] = _get_json,
        imu_client_factory: Callable[..., Any] = ImuSseClient,
    ) -> None:
        if poll_seconds <= 0:
            raise ValueError("poll_seconds must be positive")
        self.history = history
        self.api_url = api_url.rstrip("/")
        self.poll_seconds = poll_seconds
        self.get_json = get_json
        self.imu_stream = imu_client_factory(imu_url)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="panel-telemetry-collector", daemon=True)
        self._started = False

    def start(self) -> None:
        if self._started:
            return
        self._started = True
        self.imu_stream.start()
        self._thread.start()

    def close(self) -> bool:
        self._stop.set()
        if self._started:
            self.imu_stream.close()
            self._thread.join(timeout=HTTP_TIMEOUT_SECONDS * 2 + 1)
        return not self._thread.is_alive()

    def _run(self) -> None:
        next_poll = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= next_poll:
                self._poll_snapshot()
                next_poll = now + self.poll_seconds
            self._drain_imu()
            self._update_imu_connection()
            self._stop.wait(0.02)

    def _poll_snapshot(self) -> None:
        try:
            payload = self.get_json(f"{self.api_url}/api/status")
            gimbal = payload.get("gimbal")
            health = gimbal.get("system_health") if isinstance(gimbal, dict) else None
            age = health.get("age_seconds") if isinstance(health, dict) else None
            received_at_ms = _now_ms()
            self.history.append_system(received_at_ms, health if isinstance(health, dict) else None, age_seconds=age)
        except (OSError, URLError, TimeoutError, ValueError, RecursionError) as error:
            self.history.append_system(_now_ms(), None, age_seconds=None)
            self.history.set_source_status("system", connected=False, error=f"{type(error).__name__}: {error}")
            LOG.warning("system telemetry read failed: %s: %s", type(error).__name__, error)
        try:
            payload = self.get_json(f"{self.api_url}/api/events?limit=256")
            records = payload.get("events")
            self.history.append_events(
                records if isinstance(records, list) else [],
                event_sequence=payload.get("event_sequence"),
                observed_at_ms=_now_ms(),
            )
        except (OSError, URLError, TimeoutError, ValueError, RecursionError) as error:
            self.history.set_source_status("events", connected=False, error=f"{type(error).__name__}: {error}")
            LOG.warning("event history read failed: %s: %s", type(error).__name__, error)

    def _drain_imu(self) -> None:
        for payload, _received_monotonic in self.imu_stream.drain(limit=512):
            self.history.append_imu(payload)

    def _update_imu_connection(self) -> None:
        status = self.imu_stream.status()
        self.history.set_source_status(
            "imu",
            connected=status.connected,
            error=status.error,
            reconnects=status.reconnects,
            received_samples=status.received_samples,
            dropped_local_samples=status.dropped_local_samples,
            source_id=status.source_id,
            sequence=status.last_sequence,
        )
