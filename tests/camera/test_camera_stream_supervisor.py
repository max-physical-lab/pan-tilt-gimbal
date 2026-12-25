from __future__ import annotations

import threading
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import urlopen

import pytest

from tools import gimbal_camera_stream_supervisor as supervisor
from waiting import LONGER_THAN_A_STOP, join


def test_readiness_check_probes_tailnet_media_socket(monkeypatch: pytest.MonkeyPatch) -> None:
    observed: dict[str, object] = {}

    class FakeConnection:
        def __init__(self, host: str, port: int, *, timeout: float) -> None:
            observed.update(host=host, port=port, timeout=timeout)

        def request(self, method: str, path: str, *, headers: dict[str, str]) -> None:
            observed.update(method=method, path=path, headers=headers)

        def getresponse(self):
            return SimpleNamespace(status=200, read=lambda _size: b"<")

        def close(self) -> None:
            observed["closed"] = True

    monkeypatch.setattr(supervisor, "HTTPConnection", FakeConnection)

    assert supervisor._media_stream_ready() is True
    assert observed == {
        "host": "100.99.30.38",
        "port": 8889,
        "timeout": 0.8,
        "method": "GET",
        "path": "/cam/",
        "headers": {"Connection": "close"},
        "closed": True,
    }


def test_loopback_readiness_endpoint_reflects_stream_health(monkeypatch: pytest.MonkeyPatch) -> None:
    readiness: list[bool] = [False]
    monkeypatch.setattr(supervisor, "_media_stream_ready", lambda: readiness[0])
    server = supervisor.LoopbackReadinessServer(("127.0.0.1", 0), supervisor.ReadinessHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    address = f"http://127.0.0.1:{server.server_port}"
    try:
        with pytest.raises(HTTPError) as not_ready:
            urlopen(address + "/cam/", timeout=LONGER_THAN_A_STOP)
        try:
            assert not_ready.value.code == 503
        finally:
            not_ready.value.close()

        readiness[0] = True
        with urlopen(address + "/cam/", timeout=LONGER_THAN_A_STOP) as response:
            assert response.status == 204

        with pytest.raises(HTTPError) as wrong_path:
            urlopen(address + "/", timeout=LONGER_THAN_A_STOP)
        try:
            assert wrong_path.value.code == 404
        finally:
            wrong_path.value.close()
        assert server.server_address[0] == "127.0.0.1"
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_the_stream_is_reachable_on_the_tailnet_only_never_recorded_and_off_at_boot() -> None:
    lines = [line.split("#")[0].strip() for line in supervisor.CONFIG.read_text(encoding="utf-8").splitlines()]
    settings = dict(line.split(": ", 1) for line in lines if ": " in line)
    assert not [line for line in lines if line.lower().startswith("record")]
    assert {settings[f"webrtc{name}"].split(":")[0] for name in ("Address", "LocalUDPAddress", "LocalTCPAddress")} == {supervisor.TAILSCALE_IPV4}
    assert settings["webrtcIPsFromInterfaces"] == "false"
    for other in ("rtsp", "rtmp", "hls", "srt", "moq", "api", "metrics", "pprof", "playback"):
        assert settings[other] == "false", other
    unit = supervisor.CONFIG.parents[1] / "units" / "pan-tilt-gimbal-camera.service"
    assert "[Install]" not in unit.read_text(encoding="utf-8")
