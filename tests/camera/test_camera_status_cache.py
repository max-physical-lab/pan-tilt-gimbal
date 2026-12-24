from __future__ import annotations

import threading

import gimbal_camera_host as camera_host
from waiting import join, wait_until


def test_camera_status_snapshot_uses_the_cached_service_state(monkeypatch) -> None:
    calls = 0

    def read_service_state() -> str:
        nonlocal calls
        calls += 1
        return "inactive"

    monkeypatch.setattr(camera_host, "_camera_service_state", read_service_state)
    cache = camera_host.CameraStatusCache()
    cache.start()
    try:
        assert calls == 1

        snapshot = cache.snapshot()

        assert calls == 1
        assert snapshot["state"] == "inactive"
        assert snapshot["enabled"] is False
        assert snapshot["status_refreshing"] is False
    finally:
        cache.close()


def test_camera_status_snapshot_does_not_wait_for_a_slow_refresh(monkeypatch) -> None:
    monkeypatch.setattr(camera_host, "_camera_service_state", lambda: "inactive")
    cache = camera_host.CameraStatusCache()
    cache.refresh()

    refresh_started = threading.Event()
    allow_refresh_to_finish = threading.Event()

    def slow_service_state() -> str:
        refresh_started.set()
        wait_until(allow_refresh_to_finish.is_set)
        return "active"

    monkeypatch.setattr(camera_host, "_camera_service_state", slow_service_state)
    worker = threading.Thread(target=cache.refresh)
    worker.start()
    snapshot_result: dict[str, object] = {}
    snapshot_finished = threading.Event()

    def read_snapshot() -> None:
        snapshot_result.update(cache.snapshot())
        snapshot_finished.set()

    snapshot_worker = threading.Thread(target=read_snapshot)
    snapshot_worker.start()
    try:
        wait_until(refresh_started.is_set)
        wait_until(snapshot_finished.is_set)
        snapshot = snapshot_result
        assert snapshot["state"] == "inactive"
        assert snapshot["status_refreshing"] is True
    finally:
        allow_refresh_to_finish.set()
        join(worker)
        join(snapshot_worker)

    assert not worker.is_alive()
    assert not snapshot_worker.is_alive()
    assert cache.snapshot()["state"] == "active"
