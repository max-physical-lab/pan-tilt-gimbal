from __future__ import annotations

import json
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from gimbalctl.cooling_api import cooling_view
from gimbalctl.fan import PWM_PERIOD_NS
from test_fan_api import running_server


class FakeCooling:
    def __init__(self, **extra: object) -> None:
        self.mode, self.duty, self.extra = "auto", 100, extra
        self.calls: list[tuple[str, object]] = []

    def status(self) -> dict[str, object]:
        return {"mode": self.mode, "duty_percent": self.duty, "temperature_c": 41.5, **self.extra}

    def set_mode(self, mode: str) -> dict[str, object]:
        self.mode = mode
        return self.status()

    def set_manual_duty(self, duty: int) -> dict[str, object]:
        self.mode, self.duty = "manual", duty
        self.calls.append(("duty", duty))
        return self.status()

    def set_manual_pwm_duty_ns(self, duty_ns: int) -> dict[str, object]:
        self.mode, self.duty = "manual", duty_ns * 100 / PWM_PERIOD_NS
        self.calls.append(("ns", duty_ns))
        return self.status()

    def update_settings(self, payload: dict[str, object]) -> dict[str, object]:
        self.calls.append(("settings", payload))
        return self.status()


TACH_A = {"gpio": 21, "available": True, "rpm": 15600, "pulses_per_revolution": 1, "signal_state": "pulses_detected"}
TACH_B = {"gpio": 20, "available": False, "rpm": None, "pulses_per_revolution": 1, "signal_state": "line_not_acquired"}


def post(base: str, path: str, body: dict[str, object]) -> dict[str, object]:
    request = Request(base + path, json.dumps(body).encode(), {"Content-Type": "application/json"}, method="POST")
    with urlopen(request) as response:
        return json.load(response)


def test_motor_view_lists_both_fans_and_hides_q3() -> None:
    view = cooling_view("motor", {"mode": "on", "tachometer": TACH_A, "tachometer_b": TACH_B, "power_gate": {"enabled": True}})
    assert view["mode"] == "full" and view["actuator"] == "pwm_wire" and view["frequency_hz"] == 10.0
    assert [fan["id"] for fan in view["fans"]] == ["A", "B"]
    assert view["fans"][0]["fg_hz"] == 260.0 and view["fans"][1]["fg_hz"] is None
    assert "power_gate" not in view and view["stall_percent"] == 12


def test_host_view_is_a_mosfet_without_tachometers() -> None:
    view = cooling_view("host", {"mode": "off", "driver": "gpio_on_off", "pin": 18})
    assert view["mode"] == "stop" and view["actuator"] == "mosfet_onoff" and view["fans"] == []
    assert view["frequency_hz"] is None and view["frequency_choices_hz"] == []


def test_status_mode_duty_and_settings_route_to_the_right_controller() -> None:
    host, motor = FakeCooling(driver="gpio_on_off"), FakeCooling(tachometer=TACH_A, tachometer_b=TACH_B)
    with running_server(host, motor) as base:
        with urlopen(base + "/api/cooling/motor/status") as response:
            assert json.load(response)["cooling"]["fans"][0]["rpm"] == 15600
        assert post(base, "/api/cooling/host/mode", {"mode": "full"})["cooling"]["mode"] == "full"
        assert host.mode == "on" and motor.mode == "auto"
        post(base, "/api/cooling/motor/duty", {"duty_percent": 12.5})
        assert motor.calls == [("ns", PWM_PERIOD_NS // 8)]
        assert post(base, "/api/cooling/host/duty", {"duty_percent": 40.4})["cooling"]["duty_percent"] == 40
        post(base, "/api/cooling/host/settings", {"hysteresis_c": 2.0})
        assert host.calls[-1] == ("settings", {"hysteresis_c": 2.0})


@pytest.mark.parametrize(
    ("path", "body", "code"),
    [
        ("/api/cooling/host/mode", {"mode": "turbo"}, 400),
        ("/api/cooling/host/duty", {"duty_percent": 101}, 400),
        ("/api/cooling/motor/frequency", {"hz": 1000}, 404),
        ("/api/cooling/gpu/mode", {"mode": "auto"}, 404),
    ],
)
def test_bad_commands_are_rejected(path: str, body: dict[str, object], code: int) -> None:
    with running_server(FakeCooling(), FakeCooling()) as base, pytest.raises(HTTPError) as error:
        post(base, path, body)
    assert error.value.code == code


def test_stream_emits_server_sent_status_events() -> None:
    with running_server(FakeCooling(), FakeCooling()) as base, urlopen(base + "/api/cooling/host/stream") as response:
        assert response.headers["Content-Type"] == "text/event-stream"
        line = response.readline().decode()
        assert line.startswith("data: ") and json.loads(line[6:])["cooling"]["id"] == "host"


def test_motor_view_lists_each_probe_and_blanks_the_unreadable_ones() -> None:
    sensors = {"readings": [
        {"id": "28-a", "temperature_c": 31.5, "available": True},
        {"id": "28-b", "temperature_c": None, "available": False},
    ]}
    view = cooling_view("motor", {"mode": "auto", "temperature_sensors": sensors})
    assert [(p["id"], p["available"], p["temperature_c"]) for p in view["probes"]] == [
        ("28-a", True, 31.5), ("28-b", False, None),
    ]
    assert view["controlling_probe"] == "28-a"
    host = cooling_view("host", {"mode": "off"})
    assert host["probes"] == [] and host["controlling_probe"] is None
