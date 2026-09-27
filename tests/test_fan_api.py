from __future__ import annotations

import json
import sys
import threading
from collections.abc import Iterator
from contextlib import contextmanager
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))

import gimbal_fan_api
from gimbal_fan_api import Handler, serve_with_retry


@contextmanager
def running_server(controller: object) -> Iterator[str]:
    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.controller = controller  # type: ignore[attr-defined]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield f"http://127.0.0.1:{server.server_port}"
    finally:
        server.shutdown()
        thread.join(timeout=1)
        server.server_close()


class FakeFan:
    def __init__(self) -> None:
        self.mode = "auto"
        self.settings: dict[str, object] = {"target_temperature_c": 50.0}

    def status(self) -> dict[str, object]:
        return {"pin": 26, "mode": self.mode, "duty_percent": 100.0}

    def set_mode(self, mode: str) -> dict[str, object]:
        if mode not in {"auto", "on", "off"}:
            raise ValueError("mode must be one of: auto, on, off")
        self.mode = mode
        return self.status()

    def set_enabled(self, enabled: bool) -> dict[str, object]:
        return self.set_mode("on" if enabled else "off")

    def update_settings(self, payload: dict[str, object]) -> dict[str, object]:
        self.settings.update(payload)
        return self.status()


def post(base_url: str, path: str, payload: object) -> dict[str, object]:
    request = Request(
        f"{base_url}{path}",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urlopen(request, timeout=2) as response:
        return json.load(response)


def test_status_returns_current_pi_cooling_controller_state() -> None:
    with running_server(FakeFan()) as base_url, urlopen(
        f"{base_url}/api/fan/status", timeout=2
    ) as response:
        payload = json.load(response)

    assert payload == {
        "status": "ok",
        "fan": {"pin": 26, "mode": "auto", "duty_percent": 100.0},
    }


def test_mode_endpoint_supports_auto_on_off() -> None:
    fan = FakeFan()
    with running_server(fan) as base_url:
        payload = post(base_url, "/api/fan/mode", {"mode": "on"})
        assert payload["fan"]["mode"] == "on"
        payload = post(base_url, "/api/fan/mode", {"mode": "off"})
        assert payload["fan"]["mode"] == "off"
        payload = post(base_url, "/api/fan/mode", {"mode": "auto"})
        assert payload["fan"]["mode"] == "auto"


def test_settings_endpoint_passes_profile_to_controller() -> None:
    fan = FakeFan()
    with running_server(fan) as base_url:
        payload = post(
            base_url,
            "/api/fan/settings",
            {"target_temperature_c": 52.0},
        )

    assert payload["status"] == "ok"
    assert fan.settings["target_temperature_c"] == 52.0


def test_legacy_power_endpoint_maps_to_manual_modes() -> None:
    fan = FakeFan()
    with running_server(fan) as base_url:
        assert post(base_url, "/api/fan/power", {"enabled": True})["fan"]["mode"] == "on"
        assert post(base_url, "/api/fan/power", {"enabled": False})["fan"]["mode"] == "off"


def test_listener_retries_address_errors_without_stopping_temperature_control() -> None:
    attempts = []
    sleeps = []
    controller = FakeFan()

    class Server:
        def __init__(self, address, _handler):
            attempts.append(address)
            self.closed = False

        def serve_forever(self):
            self.served = True

        def server_close(self):
            self.closed = True

    def factory(address, handler):
        if len(attempts) == 0:
            attempts.append(address)
            raise OSError("Tailscale address is not assigned yet")
        return Server(address, handler)

    assert serve_with_retry(
        controller,
        "100.99.30.38",
        8766,
        server_factory=factory,
        sleep=sleeps.append,
    ) == 0
    assert len(attempts) == 2
    assert sleeps == [2.0]
    assert controller.status()["mode"] == "auto"


def test_fan_service_does_not_wait_for_network_or_tailscale_before_cooling() -> None:
    service = (Path(__file__).parents[1] / "deploy" / "pan-tilt-gimbal-fan-api.service").read_text()
    unit = service.split("[Service]", 1)[0]

    assert "After=local-fs.target systemd-modules-load.service" in unit
    assert "network-online.target" not in unit
    assert "tailscaled.service" not in unit


def test_main_starts_local_temperature_control_before_network_listener(monkeypatch) -> None:
    events = []

    class Controller:
        def __init__(self, *, state_path):
            events.append(("create", state_path))

        def start(self):
            events.append("start")

        def close(self):
            events.append("close")

    def serve(controller, host, port):
        assert events[-1] == "start"
        events.append(("serve", host, port))
        return 0

    monkeypatch.setattr(gimbal_fan_api, "FanController", Controller)
    monkeypatch.setattr(gimbal_fan_api, "serve_with_retry", serve)
    monkeypatch.setattr(
        sys,
        "argv",
        ["gimbal_fan_api", "--host", "100.99.30.38", "--port", "8766"],
    )

    assert gimbal_fan_api.main() == 0
    assert [event if isinstance(event, str) else event[0] for event in events] == [
        "create",
        "start",
        "serve",
        "close",
    ]


@pytest.mark.parametrize(
    ("path", "payload", "message"),
    [
        ("/api/fan/mode", {"mode": "turbo"}, "auto, on, off"),
        ("/api/fan/mode", {"mode": 1}, "mode must be a string"),
        ("/api/fan/power", {"enabled": "true"}, "JSON boolean"),
        ("/api/fan/settings", ["not", "an", "object"], "JSON object"),
    ],
)
def test_invalid_commands_are_rejected(
    path: str, payload: object, message: str
) -> None:
    with running_server(FakeFan()) as base_url:
        request = Request(
            f"{base_url}{path}",
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            urlopen(request, timeout=2)
        except HTTPError as exc:
            assert exc.code == 400
            assert message in json.load(exc)["message"]
        else:
            raise AssertionError("invalid fan command was accepted")
