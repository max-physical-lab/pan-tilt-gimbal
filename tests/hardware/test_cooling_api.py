from __future__ import annotations

import json
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from gimbalctl.hardware.cooling_api import cooling_view
from gimbalctl.hardware.fan_constants import PWM_PERIOD_NS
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
    assert view["frequency_hz"] is None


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


def test_motor_view_reports_power_not_temperature_and_host_the_reverse() -> None:
    motor = cooling_view("motor", {
        "mode": "auto", "power_w": 18.4, "power_raw_w": 22.0, "power_available": True, "power_error": None,
        "power_source": "INA3221 motor_1 + motor_2", "temperature_c": 99.0, "temperature_sensors": {"readings": [{"id": "28-a"}]},
    })
    assert motor["signal"] == "power" and motor["power_w"] == 18.4 and motor["power_raw_w"] == 22.0 and motor["power_available"] is True
    assert not any(key.startswith("temperature") or key in {"probes", "controlling_probe", "over_target"} for key in motor)
    host = cooling_view("host", {"mode": "off", "temperature_c": 41.5, "temperature_available": True, "power_w": 5.0})
    assert host["signal"] == "temperature" and host["temperature_c"] == 41.5
    assert "power_w" not in host and "probes" not in host and "controlling_probe" not in host


class SteppedClock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


class PowerController:
    def __init__(self) -> None:
        self.watts = 30.0

    def status(self) -> dict:
        return {
            "mode": "auto", "duty_percent": 10.0, "requested_duty_percent": 10, "power_w": self.watts,
            "tachometer": {"available": True, "rpm": 600, "pulses_per_revolution": 1, "gpio": 21},
            "tachometer_b": {"available": False, "gpio": 20},
        }


def test_history_records_ages_and_bucket_averages_per_signal_and_fan() -> None:
    from gimbalctl.hardware.cooling_api import CoolingHistory

    clock, controller = SteppedClock(), PowerController()
    history = CoolingHistory("motor", controller, interval=0.5, seconds=100, clock=clock)
    for index in range(40):
        controller.watts = 30.0 + index * 0.1
        history.record()
        clock.now += 0.5
    snap = history.snapshot(window=20, max_points=4)
    assert len(snap["samples"]) <= 4 and snap["samples"][0]["age"] > snap["samples"][-1]["age"]  # oldest first
    first = snap["samples"][0]
    assert first["power"] is not None and first["temp"] is None  # a motor sample carries power, never temperature
    assert "probes" not in first
    assert first["fg"]["A"] == 10.0 and first["fg"]["B"] is None  # a fan with no tachometer stays a gap
    # the ring is bounded by its configured span, and old samples fall out of a short window
    assert len(history.snapshot(window=5, max_points=900)["samples"]) <= 11


def test_history_ring_is_bounded_and_a_failing_controller_leaves_a_gap() -> None:
    from gimbalctl.hardware.cooling_api import CoolingHistory

    class Broken:
        def status(self) -> dict:
            raise RuntimeError("boom")

    clock = SteppedClock()
    history = CoolingHistory("motor", Broken(), interval=1, seconds=3, clock=clock)
    history.record()
    assert history.snapshot()["samples"] == []
    ok = CoolingHistory("motor", PowerController(), interval=1, seconds=3, clock=clock)
    for _ in range(10):
        ok.record()
        clock.now += 1
    assert len(ok._samples) == 3


def test_history_survives_a_restart_through_the_disk_file(tmp_path) -> None:
    import json as _json

    from gimbalctl.hardware.cooling_api import CoolingHistory

    path = tmp_path / "state" / "history.jsonl"
    clock, controller = SteppedClock(), PowerController()
    first = CoolingHistory("motor", controller, interval=0.5, seconds=3600, clock=clock, path=path)
    for index in range(60):  # 30 s of samples
        controller.watts = 30.0 + index * 0.1
        first.record()
        clock.now += 0.5
    first.close()  # the final flush on shutdown
    assert path.exists() and 1 <= len(path.read_text().splitlines()) <= 8  # thinned to 5 s points

    clock.now += 120  # the service is down for two minutes
    second = CoolingHistory("motor", PowerController(), interval=0.5, seconds=3600, clock=clock, path=path)
    restored = second.snapshot(window=3600, max_points=900)["samples"]
    assert restored and all(point["age"] >= 120 for point in restored)
    assert restored[0]["power"] is not None and "probes" not in restored[0]
    assert restored[0]["fg"]["A"] == 10.0

    # points older than the retained window are dropped on load
    clock.now += 7200
    assert CoolingHistory("motor", PowerController(), interval=0.5, seconds=3600, clock=clock, path=path).snapshot()["samples"] == []

    # a torn last line (power cut) and garbage lines cost only themselves
    with path.open("a", encoding="utf-8") as handle:
        handle.write('{"t": 1, "du')
    assert isinstance(CoolingHistory("motor", PowerController(), clock=clock, path=path).snapshot()["samples"], list)
    _json.loads(path.read_text().splitlines()[0])


def test_history_file_trims_itself_and_an_unwritable_path_never_raises(tmp_path) -> None:
    from gimbalctl.hardware.cooling_api import CoolingHistory

    clock, controller = SteppedClock(), PowerController()
    path = tmp_path / "h.jsonl"
    history = CoolingHistory("motor", controller, interval=1, seconds=60, clock=clock, path=path, flush_seconds=1)
    for _ in range(400):  # far more than the 60 s window holds at 5 s resolution
        history.record()
        clock.now += 1
        if int(clock.now) % 5 == 0:
            history.flush()
    history.flush()
    assert len(path.read_text().splitlines()) <= 2 * 60 / 5 + 6

    blocked = tmp_path / "file-not-dir"
    blocked.write_text("x")
    broken = CoolingHistory("motor", controller, interval=1, seconds=60, clock=clock, path=blocked / "h.jsonl")
    broken.record()
    broken.flush()  # must only warn
