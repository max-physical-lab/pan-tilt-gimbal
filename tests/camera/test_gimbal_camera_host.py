from __future__ import annotations

import ast
from pathlib import Path
import subprocess

import pytest

import gimbal_camera_host as camera_host


class FakeCache:
    def __init__(self, *, enabled: bool) -> None:
        self.enabled = enabled
        self.refresh_calls = 0

    def refresh(self) -> dict[str, object]:
        self.refresh_calls += 1
        return {"enabled": self.enabled, "state": "active" if self.enabled else "inactive"}


def test_camera_host_adapter_has_no_can_imports() -> None:
    path = Path(camera_host.__file__)
    tree = ast.parse(path.read_text(encoding="utf-8"))
    imported = {
        node.module
        for node in ast.walk(tree)
        if isinstance(node, ast.ImportFrom) and node.module is not None
    }
    imported.update(
        alias.name
        for node in ast.walk(tree)
        if isinstance(node, ast.Import)
        for alias in node.names
    )

    assert not any("can" in name.casefold() for name in imported)
    assert not any("motor" in name.casefold() for name in imported)


@pytest.mark.parametrize(
    ("answer", "state"),
    [
        ("LoadState=loaded\nActiveState=inactive\n", "inactive"),
        ("LoadState=loaded\nActiveState=active\n", "active"),
        ("LoadState=loaded\nActiveState=failed\n", "failed"),
        ("LoadState=not-found\nActiveState=inactive\n", "not-found"),
        ("", "error: no answer"),
    ],
)
def test_a_missing_camera_service_is_not_reported_as_switched_off(monkeypatch: pytest.MonkeyPatch, answer: str, state: str) -> None:
    monkeypatch.setattr(
        camera_host.subprocess,
        "run",
        lambda command, **_kwargs: subprocess.CompletedProcess(command, 0, answer, "no answer\n"),
    )
    assert camera_host._camera_service_state() == state


def test_camera_power_starts_service_waits_for_stream_and_refreshes_status(monkeypatch: pytest.MonkeyPatch) -> None:
    commands: list[list[str]] = []
    cache = FakeCache(enabled=True)
    monkeypatch.setattr(camera_host, "CAMERA_STATUS_CACHE", cache)

    def run(command: list[str], **kwargs: object) -> subprocess.CompletedProcess[str]:
        commands.append(command)
        return subprocess.CompletedProcess(command, 0, "", "")

    ready: list[bool] = []
    monkeypatch.setattr(camera_host.subprocess, "run", run)
    monkeypatch.setattr(camera_host, "_wait_camera_stream_ready", lambda: ready.append(True))

    result = camera_host.set_camera_power(True)

    assert commands == [["/usr/bin/sudo", "-n", "/usr/bin/systemctl", "start", camera_host.CAMERA_SERVICE]]
    assert ready == [True]
    assert cache.refresh_calls == 1
    assert result["camera"]["enabled"] is True
    assert result["meaning"] == "live camera only; recording disabled"


def test_camera_power_stops_service_without_waiting_for_stream(monkeypatch: pytest.MonkeyPatch) -> None:
    commands: list[list[str]] = []
    cache = FakeCache(enabled=False)
    monkeypatch.setattr(camera_host, "CAMERA_STATUS_CACHE", cache)
    monkeypatch.setattr(
        camera_host.subprocess,
        "run",
        lambda command, **_kwargs: commands.append(command) or subprocess.CompletedProcess(command, 0, "", ""),
    )
    monkeypatch.setattr(camera_host, "_wait_camera_stream_ready", lambda: pytest.fail("stop must not wait for stream"))

    result = camera_host.set_camera_power(False)

    assert commands == [["/usr/bin/sudo", "-n", "/usr/bin/systemctl", "stop", camera_host.CAMERA_SERVICE]]
    assert cache.refresh_calls == 1
    assert result["camera"]["enabled"] is False


def test_camera_start_readiness_failure_stops_service_and_preserves_error(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    commands: list[list[str]] = []
    cache = FakeCache(enabled=False)
    monkeypatch.setattr(camera_host, "CAMERA_STATUS_CACHE", cache)
    monkeypatch.setattr(
        camera_host.subprocess,
        "run",
        lambda command, **_kwargs: commands.append(command) or subprocess.CompletedProcess(command, 0, "", ""),
    )
    monkeypatch.setattr(
        camera_host,
        "_wait_camera_stream_ready",
        lambda: (_ for _ in ()).throw(camera_host.GpioError("stream not ready")),
    )

    with pytest.raises(camera_host.GpioError, match="stream not ready") as error:
        camera_host.set_camera_power(True)

    assert type(error.value).__name__ == "GpioError"
    assert commands == [
        ["/usr/bin/sudo", "-n", "/usr/bin/systemctl", "start", camera_host.CAMERA_SERVICE],
        ["/usr/bin/sudo", "-n", "/usr/bin/systemctl", "stop", camera_host.CAMERA_SERVICE],
    ]
    assert cache.refresh_calls == 0
