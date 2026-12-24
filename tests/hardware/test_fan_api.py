from __future__ import annotations

import json
import hashlib
import sys
import threading
from collections.abc import Iterator
from contextlib import contextmanager
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

import gimbal_fan_api
from gimbalctl.hardware.fan_constants import PWM_PERIOD_NS
from gimbal_fan_api import Handler, serve_with_retry
from waiting import LONGER_THAN_A_STOP, join


@contextmanager
def running_server(controller: object, nidec_controller: object | None = None) -> Iterator[str]:
    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.controller = controller  # type: ignore[attr-defined]
    server.nidec_controller = nidec_controller  # type: ignore[attr-defined]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield f"http://127.0.0.1:{server.server_port}"
    finally:
        server.shutdown()
        join(thread)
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


class FakeNidecFan:
    def __init__(self) -> None:
        self.mode = "auto"
        self.duty = 100
        self.duty_ns = PWM_PERIOD_NS
        self.power_enabled = True

    def status(self) -> dict[str, object]:
        return {
            "pin": 18,
            "mode": self.mode,
            "requested_duty_percent": self.duty,
            "requested_pwm_duty_ns": self.duty_ns,
            "power_enabled": self.power_enabled,
        }

    def set_mode(self, mode: str) -> dict[str, object]:
        self.mode = "on" if mode == "on" else mode
        self.duty = 100 if mode in {"on", "auto"} else 0 if mode == "off" else self.duty
        self.duty_ns = self.duty * 400
        if mode == "off":
            self.power_enabled = False
        elif mode in {"on", "auto"}:
            self.power_enabled = True
        return self.status()

    def set_manual_duty(self, duty: int) -> dict[str, object]:
        self.mode = "manual"
        self.duty = duty
        self.duty_ns = duty * 400
        return self.status()

    def set_manual_pwm_duty_ns(self, duty_ns: int) -> dict[str, object]:
        self.mode = "manual"
        self.duty_ns = duty_ns
        self.duty = round(duty_ns / 400)
        return self.status()

    def set_power_enabled(self, enabled: bool) -> dict[str, object]:
        self.power_enabled = enabled
        return self.status()

    def update_settings(self, payload: dict[str, object]) -> dict[str, object]:
        return {**self.status(), "settings": payload}


def post(base_url: str, path: str, payload: object) -> dict[str, object]:
    request = Request(
        f"{base_url}{path}",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
        return json.load(response)


def test_status_returns_current_pi_cooling_controller_state() -> None:
    with running_server(FakeFan()) as base_url, urlopen(
        f"{base_url}/api/fan/status", timeout=LONGER_THAN_A_STOP
    ) as response:
        payload = json.load(response)

    assert payload == {
        "status": "ok",
        "fan": {"pin": 26, "mode": "auto", "duty_percent": 100.0},
    }


def test_release_endpoint_reports_the_loaded_fan_runtime_artifacts() -> None:
    with running_server(FakeFan()) as base_url, urlopen(
        f"{base_url}/api/fan/release", timeout=LONGER_THAN_A_STOP
    ) as response:
        release = json.load(response)["release"]

    service_path = Path(__file__).parents[2] / "deploy" / "units" / "pan-tilt-gimbal-fan-api.service"
    service_digest = hashlib.sha256(service_path.read_bytes()).hexdigest()
    assert release["component"] == "fan-control"
    assert release["process_id"] > 0
    assert release["artifacts"][str(service_path.resolve())] == service_digest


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


def test_nidec_endpoints_report_status_and_map_power_cutoff_modes() -> None:
    fan = FakeNidecFan()
    with running_server(FakeFan(), fan) as base_url:
        with urlopen(f"{base_url}/api/nidec-fan/status", timeout=LONGER_THAN_A_STOP) as response:
            status = json.load(response)
        full = post(base_url, "/api/nidec-fan/mode", {"mode": "full"})
        stopped = post(base_url, "/api/nidec-fan/mode", {"mode": "stop"})
        manual = post(base_url, "/api/nidec-fan/duty", {"duty_percent": 37})
        gate_on = post(base_url, "/api/nidec-fan/power", {"enabled": True})
        fine_pwm = post(base_url, "/api/nidec-fan/pwm", {"duty_ns": 1})
        gate_off = post(base_url, "/api/nidec-fan/power", {"enabled": False})
        automatic = post(base_url, "/api/nidec-fan/mode", {"mode": "auto"})

    assert status["fan"]["pin"] == 18
    assert full["fan"]["mode"] == "on"
    assert full["fan"]["requested_duty_percent"] == 100
    assert stopped["fan"]["mode"] == "off"
    assert stopped["fan"]["requested_duty_percent"] == 0
    assert manual["fan"]["requested_duty_percent"] == 37
    assert gate_on["fan"]["power_enabled"] is True
    assert fine_pwm["fan"]["requested_pwm_duty_ns"] == 1
    assert fine_pwm["fan"]["power_enabled"] is True
    assert gate_off["fan"]["requested_pwm_duty_ns"] == 1
    assert gate_off["fan"]["power_enabled"] is False
    assert automatic["fan"]["mode"] == "auto"


@pytest.mark.parametrize(
    ("path", "payload", "message"),
    [
        ("/api/nidec-fan/pwm", {"duty_ns": True}, "duty_ns must be an integer"),
        ("/api/nidec-fan/pwm", {"duty_ns": PWM_PERIOD_NS + 1}, f"between 0 and {PWM_PERIOD_NS}"),
        ("/api/nidec-fan/power", {"enabled": 1}, "JSON boolean"),
    ],
)
def test_nidec_independent_control_endpoints_validate_input(
    path: str, payload: dict[str, object], message: str
) -> None:
    with running_server(FakeFan(), FakeNidecFan()) as base_url:
        request = Request(
            f"{base_url}{path}",
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            urlopen(request, timeout=LONGER_THAN_A_STOP)
        except HTTPError as exc:
            assert exc.code == 400
            assert message in json.load(exc)["message"]
        else:
            raise AssertionError("invalid Nidec control value was accepted")


@pytest.mark.parametrize("duty", [True, -1, 101, 1.5, "50"])
def test_nidec_manual_duty_rejects_values_outside_integer_percent(duty: object) -> None:
    with running_server(FakeFan(), FakeNidecFan()) as base_url:
        request = Request(
            f"{base_url}/api/nidec-fan/duty",
            data=json.dumps({"duty_percent": duty}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            urlopen(request, timeout=LONGER_THAN_A_STOP)
        except HTTPError as exc:
            assert exc.code == 400
            assert "integer from 0 to 100" in json.load(exc)["message"]
        else:
            raise AssertionError("invalid Nidec duty was accepted")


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
    service = (Path(__file__).parents[2] / "deploy" / "units" / "pan-tilt-gimbal-fan-api.service").read_text()
    unit = service.split("[Service]", 1)[0]

    assert "After=local-fs.target systemd-modules-load.service" in unit
    assert "network-online.target" not in unit
    assert "tailscaled.service" not in unit


def test_main_starts_local_control_before_network_listener_and_retires_temperature_era_state(monkeypatch, tmp_path) -> None:
    events = []

    class Controller:
        def __init__(self, *, state_path, power_source=None):
            events.append(("create", state_path))

        def start(self):
            events.append("start")

        def close(self):
            events.append("close")

    class NidecController(Controller):
        pass

    state_dir = tmp_path / "state"
    state_dir.mkdir()
    for retired in ("nidec-settings.json", "cooling-history-motor.jsonl"):
        (state_dir / retired).write_text("{}")

    def serve(controller, host, port):
        assert events[-1] == "start"
        events.append(("serve", host, port))
        return 0

    monkeypatch.setattr(gimbal_fan_api, "FanController", Controller)
    monkeypatch.setattr(gimbal_fan_api, "NidecFanController", NidecController)
    monkeypatch.setattr(gimbal_fan_api, "serve_with_retry", serve)
    monkeypatch.setattr(
        sys,
        "argv",
        ["gimbal_fan_api", "--host", "100.99.30.38", "--port", "8766", "--state-dir", str(state_dir)],
    )

    assert gimbal_fan_api.main() == 0
    assert not (state_dir / "nidec-settings.json").exists() and not (state_dir / "cooling-history-motor.jsonl").exists()
    assert ("create", state_dir / "nidec-power.json") in events
    assert [event if isinstance(event, str) else event[0] for event in events] == [
        "create",
        "create",
        "start",
        "start",
        "serve",
        "close",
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
            urlopen(request, timeout=LONGER_THAN_A_STOP)
        except HTTPError as exc:
            assert exc.code == 400
            assert message in json.load(exc)["message"]
        else:
            raise AssertionError("invalid fan command was accepted")


def test_cooling_history_endpoint_serves_snapshots_and_rejects_bad_queries() -> None:
    from gimbalctl.hardware.cooling_api import CoolingHistory

    class Stub:
        def status(self) -> dict[str, object]:
            return {"mode": "auto", "duty_percent": 5.0, "requested_duty_percent": 5, "temperature_c": 31.0}

    host = FakeFan()
    server_history = CoolingHistory("host", Stub(), interval=1)
    server_history.record()
    with running_server(host, FakeNidecFan()) as base:
        # the handler reads histories from its server; running_server has none, so it answers unavailable
        with pytest.raises(HTTPError) as unavailable:
            urlopen(base + "/api/cooling/host/history")
        assert unavailable.value.code == 503
    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.controller, server.nidec_controller = host, None  # type: ignore[attr-defined]
    server.cooling_histories = {"host": server_history}  # type: ignore[attr-defined]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        url = f"http://127.0.0.1:{server.server_port}/api/cooling/host/history"
        with urlopen(url + "?window=60&max_points=10") as response:
            body = json.load(response)
        assert body["status"] == "ok" and body["samples"][0]["duty"] == 5.0
        with pytest.raises(HTTPError) as bad:
            urlopen(url + "?window=abc")
        assert bad.value.code == 400
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_motor_power_source_sums_the_motor_channels_and_is_blind_without_a_monitor() -> None:
    class Monitor:
        def channel_watts(self, ids):
            assert ids == ("motor_1", "motor_2")
            return 12.5

        def wait_first_sample(self, timeout):
            self.waited = timeout

    monitor = Monitor()
    source = gimbal_fan_api.MotorPowerSource(monitor)  # type: ignore[arg-type]
    assert source() == 12.5
    source.wait_first_sample(2.0)
    assert monitor.waited == 2.0
    with pytest.raises(ValueError, match="not running"):
        gimbal_fan_api.MotorPowerSource(None)()
    gimbal_fan_api.MotorPowerSource(None).wait_first_sample(1.0)


# ---- power monitor settings and samples -------------------------------------------------


class FakePowerMonitor:
    def __init__(self) -> None:
        self.read_hz = 2
        self.cooling_down = False

    def status(self) -> dict[str, object]:
        return {"available": True, "rate": self.settings_view()}

    def settings_view(self) -> dict[str, object]:
        return {"read_hz": self.read_hz, "supported_read_hz": [2, 800]}

    def update_settings(self, payload: object) -> dict[str, object]:
        if not isinstance(payload, dict) or payload.get("read_hz") not in (2, 800):
            raise ValueError("read_hz must be one of [2, 800]")
        if self.cooling_down:
            raise PermissionError("read rate was just changed; wait 1.0 s")
        self.read_hz = payload["read_hz"]
        return self.settings_view()

    def recent_samples(self, count: int) -> dict[str, object]:
        if count > 2048:
            raise ValueError("count must be 1..2048")
        return {"shunt_counts": [[1, 2, 3]] * min(count, 3)}

    def history(self, *, window: float, max_points: int, since: float | None, signal: str) -> dict[str, object]:
        if signal not in ("amps", "volts", "watts"):
            raise ValueError("signal must be one of ['amps', 'volts', 'watts']")
        return {"signal": signal, "window": window, "max_points": max_points, "since": since, "t": []}


def _power_server(monitor: object | None):
    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.controller = FakeFan()  # type: ignore[attr-defined]
    server.nidec_controller = None  # type: ignore[attr-defined]
    server.power_monitor = monitor  # type: ignore[attr-defined]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, thread


def _request(url: str, body: object | None = None) -> tuple[int, dict]:
    data = None if body is None else json.dumps(body).encode()
    try:
        with urlopen(Request(url, data=data, method="GET" if data is None else "POST"), timeout=LONGER_THAN_A_STOP) as response:
            return response.status, json.loads(response.read())
    except HTTPError as exc:
        return exc.code, json.loads(exc.read())


def test_power_monitor_rate_can_be_read_changed_and_rejected() -> None:
    server, thread = _power_server(FakePowerMonitor())
    base = f"http://127.0.0.1:{server.server_port}/api/power-monitor"
    try:
        assert _request(f"{base}/settings")[1]["settings"]["read_hz"] == 2
        status, document = _request(f"{base}/settings", {"read_hz": 800})
        assert status == 200 and document["settings"]["read_hz"] == 800
        status, document = _request(f"{base}/settings", {"read_hz": 5})
        assert status == 400 and "read_hz" in document["message"]
        assert _request(f"{base}/status")[1]["power"]["rate"]["read_hz"] == 800
        assert len(_request(f"{base}/samples?count=2")[1]["shunt_counts"]) == 2
        assert _request(f"{base}/samples?count=99999")[0] == 400
        assert _request(f"{base}/samples?count=abc")[0] == 400
        assert _request(f"{base}/nothing")[0] == 404
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_power_monitor_endpoints_report_unavailable_without_a_monitor() -> None:
    server, thread = _power_server(None)
    base = f"http://127.0.0.1:{server.server_port}/api/power-monitor"
    try:
        assert _request(f"{base}/settings")[0] == 503
        assert _request(f"{base}/settings", {"read_hz": 2})[0] == 503
        assert _request(f"{base}/status")[0] == 503
    finally:
        server.shutdown()
        join(thread)
        server.server_close()


def test_power_monitor_history_endpoint_passes_the_query_and_reports_bad_requests() -> None:
    server, thread = _power_server(FakePowerMonitor())
    base = f"http://127.0.0.1:{server.server_port}/api/power-monitor"
    try:
        status, document = _request(f"{base}/history?window=30&max_points=100&since=12.5&signal=amps")
        assert status == 200 and (document["window"], document["max_points"], document["since"]) == (30.0, 100, 12.5)
        assert _request(f"{base}/history")[1]["signal"] == "watts"  # defaults
        assert _request(f"{base}/history?signal=ohms")[0] == 400
        assert _request(f"{base}/history?window=abc")[0] == 400
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_a_too_soon_rate_change_is_a_409_with_the_reason() -> None:
    monitor = FakePowerMonitor()
    server, thread = _power_server(monitor)
    base = f"http://127.0.0.1:{server.server_port}/api/power-monitor"
    try:
        monitor.cooling_down = True
        status, document = _request(f"{base}/settings", {"read_hz": 800})
        assert status == 409 and "wait" in document["message"]
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_a_saved_800hz_power_rate_survives_a_restart(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Startup must validate with the configured channel count, as the live settings path does."""
    started: list[object] = []

    class FakeMonitor:
        def __init__(self, config, *, settings, settings_path, bus_hz) -> None:
            started.append(settings)

        def start(self) -> None:
            pass

    (tmp_path / gimbal_fan_api.POWER_RATE_FILE).write_text(json.dumps({"read_hz": 800}))
    monkeypatch.setattr(gimbal_fan_api, "read_bus_clock_hz", lambda: 400_000)
    monkeypatch.setattr(gimbal_fan_api, "PowerMonitor", FakeMonitor)
    assert gimbal_fan_api.start_power_monitor(tmp_path) is not None
    assert started[0].read_hz == 800
