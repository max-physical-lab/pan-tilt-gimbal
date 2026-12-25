#!/usr/bin/env python3
"""Local host adapter for the optional live camera service.

This module owns camera-only systemd and MediaMTX readiness operations. It has
no CAN, motor-control, or recording responsibility.
"""

from __future__ import annotations

import subprocess
import threading
import time
from typing import Any
from urllib.error import URLError
from urllib.request import urlopen

from gimbalctl.hardware.gpio import GpioError


CAMERA_SERVICE = "pan-tilt-gimbal-camera.service"
CAMERA_STREAM_PATH = "/cam/"
CAMERA_READY_URL = "http://127.0.0.1:8889/cam/"
CAMERA_READY_TIMEOUT = 12.0
CAMERA_READY_POLL_INTERVAL = 0.25


def _camera_service_state() -> str:
    try:
        result = subprocess.run(
            ["/usr/bin/systemctl", "show", CAMERA_SERVICE, "--property=LoadState,ActiveState"],
            capture_output=True,
            text=True,
            timeout=2,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return f"error: {exc}"
    unit = dict(line.split("=", 1) for line in result.stdout.splitlines() if "=" in line)
    if unit.get("LoadState") == "loaded":
        return unit["ActiveState"]
    return unit.get("LoadState") or f"error: {result.stderr.strip()}"  # "not-found": the unit is not installed


class CameraStatusCache:
    """Keep a bounded systemd probe off the high-frequency status request path."""

    def __init__(self, *, refresh_interval: float = 1.0) -> None:
        self._refresh_interval = refresh_interval
        self._lock = threading.Lock()
        self._refresh_lock = threading.Lock()
        self._stop = threading.Event()
        self._state = "checking"
        self._updated_at: float | None = None
        self._refreshing = False
        self._thread: threading.Thread | None = None

    def refresh(self) -> dict[str, Any]:
        with self._refresh_lock:
            with self._lock:
                self._refreshing = True
            try:
                state = _camera_service_state()
            except Exception as exc:  # keep status requests available on probe failures
                state = f"error: {type(exc).__name__}: {exc}"
            with self._lock:
                self._state = state
                self._updated_at = time.monotonic()
                self._refreshing = False
                return self._payload_locked()

    def snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            return self._payload_locked(now)

    def start(self) -> None:
        self.refresh()
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._refresh_loop,
            name="gimbal-camera-status",
            daemon=True,
        )
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.5)
            self._thread = None

    def _refresh_loop(self) -> None:
        while not self._stop.wait(self._refresh_interval):
            self.refresh()

    def _payload_locked(self, now: float | None = None) -> dict[str, Any]:
        current = time.monotonic() if now is None else now
        age = None if self._updated_at is None else round(max(0.0, current - self._updated_at), 3)
        return {
            "enabled": self._state == "active",
            "state": self._state,
            "stream_path": CAMERA_STREAM_PATH,
            "recording": False,
            "status_age_seconds": age,
            "status_refreshing": self._refreshing,
        }


CAMERA_STATUS_CACHE = CameraStatusCache()


def camera_status() -> dict[str, Any]:
    return CAMERA_STATUS_CACHE.snapshot()


def _camera_stream_ready() -> bool:
    try:
        with urlopen(CAMERA_READY_URL, timeout=1.0) as response:
            response.read(32)
            return 200 <= response.status < 400
    except (OSError, URLError, TimeoutError):
        return False


def _wait_camera_stream_ready() -> None:
    deadline = time.monotonic() + CAMERA_READY_TIMEOUT
    while time.monotonic() < deadline:
        if _camera_stream_ready():
            return
        time.sleep(CAMERA_READY_POLL_INTERVAL)
    raise GpioError(
        "camera service is active but MediaMTX /cam/ did not become ready "
        f"within {CAMERA_READY_TIMEOUT:.0f}s"
    )


def set_camera_power(enabled: bool) -> dict[str, Any]:
    action = "start" if enabled else "stop"
    try:
        result = subprocess.run(
            ["/usr/bin/sudo", "-n", "/usr/bin/systemctl", action, CAMERA_SERVICE],
            capture_output=True,
            text=True,
            timeout=15,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise GpioError(f"camera service {action} failed: {exc}") from exc
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip()
        raise GpioError(f"camera service {action} failed: {detail or f'exit {result.returncode}'}")
    if enabled:
        try:
            _wait_camera_stream_ready()
        except GpioError:
            subprocess.run(
                ["/usr/bin/sudo", "-n", "/usr/bin/systemctl", "stop", CAMERA_SERVICE],
                capture_output=True,
                text=True,
                timeout=5,
                check=False,
            )
            raise
    state = CAMERA_STATUS_CACHE.refresh()
    if state["enabled"] is not enabled:
        raise GpioError(f"camera service did not reach the requested state: {state['state']}")
    return {"status": "ok", "camera": state, "meaning": "live camera only; recording disabled"}
