from __future__ import annotations

import json
import struct
import importlib.util
import os
from types import SimpleNamespace
from pathlib import Path
import sys
import time

import pytest

from gimbalctl.display.canvas import Canvas
from gimbalctl.display.widgets import ERROR, draw_dashboard

_MODULE_PATH = Path(__file__).parents[2] / "tools" / "gimbal_tft_display.py"
_SPEC = importlib.util.spec_from_file_location("gimbal_tft_display", _MODULE_PATH)
assert _SPEC is not None and _SPEC.loader is not None
display = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = display
_SPEC.loader.exec_module(display)


def rendered_texts(snapshot: dict) -> list[tuple[str, tuple]]:
    """Every (text, colour) the dashboard draws for one snapshot."""
    captured = []

    class RecordingCanvas(Canvas):
        def text(self, x, y, text, color, scale=1):
            captured.append((text, color))
            super().text(x, y, text, color, scale)

    draw_dashboard(RecordingCanvas(display.WIDTH, display.HEIGHT), snapshot)
    return captured


def bare_collector() -> "display.TelemetryCollector":
    """A collector without pollers, threads or a real IMU stream."""
    collector = object.__new__(display.TelemetryCollector)
    collector.imu_stream = SimpleNamespace(
        status=lambda: SimpleNamespace(
            source_id=None, connected=False, error=None,
            dropped_local_samples=0, received_samples=0, reconnects=0,
        ),
        drain=lambda: [],
        samples=SimpleNamespace(qsize=lambda: 0),
    )
    collector.attitude_estimator = display.RelativeAttitudeEstimator()
    collector.pan_rate_tracker = display.PanRateTracker()
    collector.pan_direction_verified = False
    collector._imu_reference_source = None
    collector._imu_reference_value = None
    collector._history_output = None
    collector._last_pan_sample_monotonic = None
    collector._host_sample_monotonic = None
    collector._host_sample = {}
    collector.histories = {}
    return collector


def parse_commands(firmware: bytes) -> list[tuple[int, bytes]]:
    assert firmware[:15] == display.FIRMWARE_MAGIC
    assert firmware[15] == display.FIRMWARE_VERSION
    commands = []
    cursor = 16
    while cursor < len(firmware):
        command, parameter_count = firmware[cursor : cursor + 2]
        cursor += 2
        parameters = firmware[cursor : cursor + parameter_count]
        assert len(parameters) == parameter_count
        cursor += parameter_count
        commands.append((command, parameters))
    assert cursor == len(firmware)
    return commands


def test_init_firmware_has_valid_container_and_st7789_setup() -> None:
    commands = parse_commands(display.encode_firmware())
    assert commands[0] == (0x01, b"")
    assert (0x00, b"\x96") in commands
    assert (0x11, b"") in commands
    assert (0x3A, b"\x55") in commands
    assert (0x2A, b"\x00\x00\x00\xef") in commands
    assert (0x2B, b"\x00\x00\x01\x3f") in commands
    assert commands[-2:] == [(0x29, b""), (0x00, b"\x14")]


def test_tft_writer_lock_prevents_a_second_concurrent_writer(tmp_path: Path) -> None:
    lock_path = tmp_path / "renderer.lock"
    first = display.acquire_framebuffer_writer_lock(lock_path)
    try:
        with pytest.raises(RuntimeError, match="another TFT renderer"):
            display.acquire_framebuffer_writer_lock(lock_path)
    finally:
        os.close(first)

    second = display.acquire_framebuffer_writer_lock(lock_path)
    os.close(second)


def test_tft_writer_lock_is_outside_service_runtime_directory() -> None:
    unit = (Path(__file__).parents[2] / "deploy" / "units" / "pan-tilt-gimbal-tft-display.service").read_text(
        encoding="utf-8"
    )

    assert display.FRAMEBUFFER_LOCK_PATH == Path(
        "/run/lock/pan-tilt-gimbal-tft-display-framebuffer.lock"
    )
    assert "RuntimeDirectoryPreserve=restart" in unit
    assert "ReadWritePaths=/run/lock" in unit


def test_tft_writer_releases_process_lock_if_framebuffer_close_fails(tmp_path: Path) -> None:
    class BrokenMapping:
        def close(self) -> None:
            raise OSError("simulated mmap close failure")

    lock_path = tmp_path / "renderer.lock"
    writer = display.FramebufferWriter.__new__(display.FramebufferWriter)
    writer.lock_fd = display.acquire_framebuffer_writer_lock(lock_path)
    writer.fd = os.open(os.devnull, os.O_RDONLY)
    writer.mapping = BrokenMapping()
    writer._closed = False

    with pytest.raises(OSError, match="simulated mmap close failure"):
        writer.close()

    retry = display.acquire_framebuffer_writer_lock(lock_path)
    os.close(retry)


def test_init_encoder_rejects_invalid_commands() -> None:
    with pytest.raises(ValueError, match="command byte"):
        display.encode_firmware(((256, b""),))
    with pytest.raises(ValueError, match="255 parameters"):
        display.encode_firmware(((0x2C, bytes(256)),))
    with pytest.raises(ValueError, match="at least one"):
        display.encode_firmware(())


def test_status_labels_gpio_outputs_and_unavailable_axes_explicitly() -> None:
    captured = rendered_texts({
        "clock": "12:34:56",
        "motor_power": True,
        "can_state": "ready",
        "fan_mode": "auto",
        "fan_driver": "linux_pwm_sysfs",
        "fan_duty_percent": 45.0,
        "fan_failsafe": True,
        "fan_output_error": False,
        "fan_over_target": False,
        "axes": {"1": {"online": True, "encoder_cumulative_degrees": 1.0}},
        "imu": {"fresh": False},
        "host": {},
        "ages": {},
    })
    captured = [text for text, _color in captured]

    assert "MOT EN ON" in captured and "CAN OK" in captured
    assert "FAN AUTO PWM 45%!" in captured
    assert "TILT" in captured
    assert "BASE TILT" in captured
    assert "12:34" in captured


def test_frame_diff_scans_only_merged_canvas_damage_regions() -> None:
    width, height = 8, 4
    previous = bytearray(width * height * 3)
    current = bytearray(previous)
    offset = (1 * width + 2) * 3
    current[offset : offset + 3] = bytes((10, 20, 30))

    rectangles, changed, compared = display.changed_rectangles(
        previous, current, width, height, ((1, 0, 4, 3), (3, 0, 3, 3))
    )
    empty_rectangles, empty_changed, empty_compared = display.changed_rectangles(
        previous, current, width, height, ()
    )

    assert rectangles == ((2, 1, 1, 1),)
    assert changed == 1
    assert compared == 15
    assert empty_rectangles == ()
    assert empty_changed == 0
    assert empty_compared == 0


def test_cpu_usage_uses_counter_deltas_and_handles_first_sample() -> None:
    assert display.cpu_usage_percent(None, (100, 50)) is None
    assert display.cpu_usage_percent((100, 50), (200, 100)) == 50.0
    assert display.cpu_usage_percent((100, 50), (200, 70)) == 80.0
    assert display.cpu_usage_percent((200, 70), (200, 70)) is None


def test_host_sampler_finds_cpu_sensor_by_type_not_zone_number(tmp_path) -> None:
    thermal_root = tmp_path / "thermal"
    gpu = thermal_root / "thermal_zone0"
    cpu = thermal_root / "thermal_zone7"
    gpu.mkdir(parents=True)
    cpu.mkdir()
    (gpu / "type").write_text("gpu-thermal\n", encoding="ascii")
    (gpu / "temp").write_text("73000\n", encoding="ascii")
    (cpu / "type").write_text("cpu_thermal\n", encoding="ascii")
    (cpu / "temp").write_text("42125\n", encoding="ascii")

    sampler = display.LocalHostSampler(proc_root=tmp_path, thermal_root=thermal_root)

    assert sampler.sample()["temperature_c"] == 42.1


def test_fan_failsafe_is_carried_to_tft_as_a_warning(tmp_path) -> None:
    captured = rendered_texts({
        "motor_power": None,
        "can_state": None,
        "fan_mode": "auto",
        "fan_driver": "linux_pwm_sysfs",
        "fan_duty_percent": 100.0,
        "fan_failsafe": True,
        "axes": {},
        "imu": {"fresh": False},
        "host": {},
        "ages": {},
    })

    assert any("FAN AUTO PWM 100%!" in text and color == ERROR for text, color in captured)


def test_fan_output_failure_is_not_rendered_as_a_valid_duty(tmp_path) -> None:
    captured = rendered_texts({
        "motor_power": None,
        "can_state": None,
        "fan_mode": "auto",
        "fan_duty_percent": None,
        "fan_failsafe": False,
        "fan_output_error": True,
        "fan_over_target": False,
        "axes": {},
        "imu": {"fresh": False},
        "host": {},
        "ages": {},
    })

    assert any("FAN ERR" in text and color == ERROR for text, color in captured)


def test_imu_error_reports_stream_failure_even_when_observer_status_is_fresh() -> None:
    disconnected = SimpleNamespace(connected=False, error="connection reset")
    connected = SimpleNamespace(connected=True, error=None)

    assert display.imu_source_error(disconnected, True, "fresh") == "connection reset"
    assert display.imu_source_error(connected, False, "fresh") == "observer_stale"
    assert display.imu_source_error(connected, True, "stale") == "stream_stale"
    assert display.imu_source_error(connected, True, "fresh") is None


def test_display_layout_keeps_system_title_separate_from_charts() -> None:
    from gimbalctl.display.layout import DEFAULT_LAYOUT

    title_bottom = DEFAULT_LAYOUT.system.y + 7
    assert title_bottom < DEFAULT_LAYOUT.charts[0].y
    assert DEFAULT_LAYOUT.charts[-1].bottom <= DEFAULT_LAYOUT.system.bottom


def test_warning_glyph_is_supported() -> None:
    from gimbalctl.display.canvas import FONT_5X7

    assert "!" in FONT_5X7


def test_live_snapshot_uses_fresh_motor_fan_imu_and_health_data(tmp_path) -> None:
    class Source:
        def __init__(self, payload, age):
            self.payload = payload
            self.age = age

        def snapshot(self):
            return self.payload, self.age, None

    imu_path = tmp_path / "imu.json"
    imu_path.write_text(
        json.dumps({
            "state": "sampling_52hz",
            "status_monotonic": time.monotonic(),
            "sample_age_seconds": 0.01,
            "baseline_valid": True,
            "latest": {
                "gyro_data_fresh": True,
                "accel_data_fresh": True,
                "metrics": {"gyro_tilt_change_peak_dps": 1.2},
            },
        }),
        encoding="utf-8",
    )
    collector = bare_collector()
    collector.gimbal = Source(
        {
            "status": "ok",
            "gimbal": {
                "status_age_seconds": 0.1,
                "motor_power": {"enabled": True},
                "axes": [{"node_id": 1, "online": True, "encoder_cumulative_degrees": 21.5}],
                "can_transport": {"state": "ready"},
                "system_health": {
                    "age_seconds": 0.1,
                    "tailscale_backend": "Running",
                    "undervoltage_now": False,
                    "throttled_raw": "0x0",
                },
            },
        },
        0.1,
    )
    collector.fan = Source({"status": "ok", "fan": {"enabled": True, "mode": "auto", "duty_percent": 45.0, "failsafe": True, "over_target": False, "output_configured": True}}, 0.1)
    collector.imu_status_path = imu_path
    collector.host = type("Host", (), {"sample": lambda self: {"cpu_percent": 12.0}})()

    snapshot = collector.collect()

    assert snapshot["motor_power"] is True
    assert snapshot["can_state"] == "ready"
    assert snapshot["fan_mode"] == "auto"
    assert snapshot["fan_duty_percent"] == 45.0
    assert snapshot["fan_failsafe"] is True
    assert snapshot["fan_output_error"] is False
    assert snapshot["fan_over_target"] is False
    assert snapshot["axes"]["1"]["encoder_cumulative_degrees"] == 21.5
    # (the attitude comes from the sample stream: test_imu_baseline_contract.py)
    assert snapshot["imu"]["observer_fresh"] is True
    assert snapshot["imu"]["metrics"] == {"gyro_tilt_change_peak_dps": 1.2}
    assert snapshot["imu"]["baseline_valid"] is True
    assert snapshot["tailscale"] is True
    assert snapshot["undervoltage"] is False


def test_digital_auto_fan_is_shown_as_gpio_state_not_pwm_percent() -> None:
    captured = rendered_texts({
        "clock": "12:34:56",
        "motor_power": True,
        "can_state": "ready",
        "fan_mode": "auto",
        "fan_driver": "gpio_on_off",
        "fan_duty_percent": 100.0,
        "axes": {},
        "imu": {"fresh": False},
        "host": {},
        "ages": {},
    })
    captured = [text for text, _color in captured]

    assert "MOT EN ON" in captured and "CAN OK" in captured
    assert "FAN AUTO ON" in captured
    assert not any("100%" in line for line in captured)


def test_fan_manual_modes_are_not_rendered_with_duplicate_state_words() -> None:
    captured = rendered_texts({
        "fan_mode": "off", "fan_driver": "gpio_on_off", "fan_duty_percent": 0,
        "axes": {}, "imu": {"attitude": {"quality": "fresh"}}, "host": {},
    })
    captured = [text for text, _color in captured]

    assert "FAN OFF" in captured
    assert "FAN OFF OFF" not in captured
    by_hand = rendered_texts({"fan_mode": "manual", "fan_driver": "linux_pwm_sysfs", "fan_duty_percent": 30, "axes": {}, "imu": {}, "host": {}})
    assert "FAN MAN PWM 30%" in [text for text, _color in by_hand]


def test_fan_percent_requires_a_verified_pwm_driver() -> None:
    captured = rendered_texts({
        "fan_mode": "auto", "fan_driver": "unknown", "fan_duty_percent": 45,
        "axes": {}, "imu": {"attitude": {"quality": "fresh"}}, "host": {},
    })
    captured = [text for text, _color in captured]

    assert "FAN AUTO --" in captured
    assert not any("45%" in line for line in captured)


def test_stale_sources_do_not_present_old_values_as_live(tmp_path) -> None:
    class Source:
        def __init__(self, payload, age):
            self.payload = payload
            self.age = age

        def snapshot(self):
            return self.payload, self.age, "connection timeout"

    imu_path = tmp_path / "imu.json"
    imu_path.write_text(
        json.dumps({
            "state": "sampling_52hz",
            "status_monotonic": time.monotonic() - 4.0,
            "sample_age_seconds": 0.01,
            "baseline_valid": True,
            "latest": {"gyro_data_fresh": True, "accel_data_fresh": True, "metrics": {}},
        }),
        encoding="utf-8",
    )
    os.utime(imu_path, (time.time() + 10_000, time.time() + 10_000))
    collector = bare_collector()
    collector.gimbal = Source(
        {
            "status": "ok",
            "gimbal": {
                "status_age_seconds": 6.0,
                "motor_power": {"enabled": True},
                "axes": [{"node_id": 1, "online": True, "encoder_cumulative_degrees": 99.0}],
                "can_transport": {"state": "ready"},
                "system_health": {"age_seconds": 60, "tailscale_backend": "Running"},
            },
        },
        0.5,
    )
    collector.fan = Source({"status": "ok", "fan": {"enabled": True, "mode": "auto", "duty_percent": 45.0}}, 4.0)
    collector.imu_status_path = imu_path
    collector.host = type("Host", (), {"sample": lambda self: {}})()

    snapshot = collector.collect()

    assert snapshot["motor_power"] is None
    assert snapshot["axes"] == {}
    assert snapshot["fan_mode"] is None
    assert snapshot["fan_duty_percent"] is None
    assert snapshot["fan_failsafe"] is None
    assert snapshot["fan_output_error"] is None
    assert snapshot["fan_over_target"] is None
    assert snapshot["imu"]["observer_fresh"] is False
    assert snapshot["imu"]["baseline_valid"] is False
    assert snapshot["tailscale"] is None


def test_service_is_continuous() -> None:
    service = (Path(__file__).parents[2] / "deploy" / "units" / "pan-tilt-gimbal-tft-display.service").read_text(encoding="utf-8")

    assert "Type=simple" in service
    assert "Restart=always" in service
    assert "monitor --interval 0.1" in service
    assert "RestrictAddressFamilies=AF_UNIX AF_INET AF_INET6" in service


def test_rgb565_channel_packing() -> None:
    var = display._FbVarInfo()
    var.bits_per_pixel = 16
    var.red.offset, var.red.length = 11, 5
    var.green.offset, var.green.length = 5, 6
    var.blue.offset, var.blue.length = 0, 5
    assert display.pack_pixel((255, 0, 0), var) == struct.pack("<H", 0xF800)
    assert display.pack_pixel((0, 255, 0), var) == struct.pack("<H", 0x07E0)
    assert display.pack_pixel((0, 0, 255), var) == struct.pack("<H", 0x001F)


def test_xrgb8888_channel_packing() -> None:
    var = display._FbVarInfo()
    var.bits_per_pixel = 32
    var.red.offset, var.red.length = 16, 8
    var.green.offset, var.green.length = 8, 8
    var.blue.offset, var.blue.length = 0, 8
    assert display.pack_pixel((0x12, 0x34, 0x56), var) == b"\x56\x34\x12\x00"


def test_framebuffer_discovery_requires_matching_spi_device(tmp_path) -> None:
    graphics = tmp_path / "graphics"
    devices = tmp_path / "dev"
    graphics.mkdir()
    devices.mkdir()
    (graphics / "fb0").mkdir()
    (graphics / "fb1").mkdir()
    sys_devices = tmp_path / "sys-devices"
    unrelated = sys_devices / "platform" / "hdmi"
    tft = sys_devices / "platform" / "spi0.0" / "graphics" / "fb1"
    unrelated.mkdir(parents=True)
    tft.mkdir(parents=True)
    (graphics / "fb0" / "device").symlink_to(unrelated)
    (graphics / "fb1" / "device").symlink_to(tft)
    (devices / "fb0").touch()
    (devices / "fb1").touch()
    assert display.find_tft_framebuffer(graphics, devices) == devices / "fb1"


def test_framebuffer_discovery_does_not_fall_back_to_wrong_display(tmp_path) -> None:
    graphics = tmp_path / "graphics"
    devices = tmp_path / "dev"
    graphics.mkdir()
    devices.mkdir()
    (graphics / "fb0").mkdir()
    sys_device = tmp_path / "hdmi"
    sys_device.mkdir()
    (graphics / "fb0" / "device").symlink_to(sys_device)
    (devices / "fb0").touch()
    with pytest.raises(FileNotFoundError, match="spi0.0"):
        display.find_tft_framebuffer(graphics, devices)


def _unblank_writer(tmp_path: Path) -> display.FramebufferWriter:
    writer = display.FramebufferWriter.__new__(display.FramebufferWriter)
    writer.path = tmp_path / "fb0"
    writer.fd = 7
    writer.previous = bytearray(b"stale")
    return writer


def test_ensure_unblanked_wakes_powered_down_panel_and_forces_full_redraw(tmp_path, monkeypatch) -> None:
    calls: list[tuple[int, int, int]] = []
    monkeypatch.setattr(display.fcntl, "ioctl", lambda fd, req, arg: calls.append((fd, req, arg)))
    monkeypatch.setattr(display.Path, "read_text", lambda self, *a, **k: "4\n")
    writer = _unblank_writer(tmp_path)

    assert writer.ensure_unblanked() is True
    assert calls == [(7, display.FBIOBLANK, display.FB_BLANK_UNBLANK)]
    assert writer.previous is None


def test_ensure_unblanked_is_idle_when_panel_is_awake_unless_forced(tmp_path, monkeypatch) -> None:
    calls: list[int] = []
    monkeypatch.setattr(display.fcntl, "ioctl", lambda fd, req, arg: calls.append(req))
    monkeypatch.setattr(display.Path, "read_text", lambda self, *a, **k: "0\n")
    writer = _unblank_writer(tmp_path)

    assert writer.ensure_unblanked() is False
    assert calls == []
    assert writer.previous == bytearray(b"stale")
    assert writer.ensure_unblanked(force=True) is True
    assert calls == [display.FBIOBLANK]


def test_ensure_unblanked_never_raises(tmp_path, monkeypatch) -> None:
    def boom(*_args):
        raise OSError("simulated ioctl failure")

    def unreadable(self, *a, **k):
        raise OSError("no sysfs")

    monkeypatch.setattr(display.fcntl, "ioctl", boom)
    monkeypatch.setattr(display.Path, "read_text", unreadable)
    writer = _unblank_writer(tmp_path)

    assert writer.ensure_unblanked() is False
    assert writer.previous == bytearray(b"stale")


def _recording_writer(width: int = 240, height: int = 320):
    class Mapping:
        def __init__(self) -> None:
            self.data = bytearray(width * height * 2)
            self.flushes: list[tuple[int, int]] = []

        def __setitem__(self, key, value) -> None:
            self.data[key] = value

        def flush(self, offset: int, length: int) -> None:
            self.flushes.append((offset, length))

    writer = display.FramebufferWriter.__new__(display.FramebufferWriter)
    writer.var = display._FbVarInfo()
    writer.var.xres, writer.var.yres, writer.var.bits_per_pixel = width, height, 16
    writer.var.red.offset, writer.var.red.length = 11, 5
    writer.var.green.offset, writer.var.green.length = 5, 6
    writer.var.blue.offset, writer.var.blue.length = 0, 5
    writer.fixed = display._FbFixInfo()
    writer.fixed.line_length = width * 2
    writer.fixed.smem_len = width * height * 2
    writer.fixed.id = b"test"
    writer.pixel_size = 2
    writer.mapping = Mapping()
    writer.previous = bytearray(width * height * 3)
    return writer


def test_flush_bands_keep_distant_rectangles_apart_and_merge_when_over_the_limit() -> None:
    kwargs = {"line_length": 480, "pixel_size": 2, "x_offset": 0, "y_offset": 0, "page_size": 4096}
    near = [(0, 80, 10, 4), (50, 82, 10, 4)]
    far = (0, 250, 10, 4)

    bands = display.flush_bands([*near, far], limit=6, **kwargs)
    assert [len(group) for group, _first, _last in bands] == [2, 1]
    assert bands[0][2] < bands[1][1]

    merged = display.flush_bands([*near, far], limit=1, **kwargs)
    assert len(merged) == 1 and len(merged[0][0]) == 3
    assert merged[0][1] == bands[0][1] and merged[0][2] == bands[1][2]


def test_writer_never_falls_back_to_a_full_frame_for_many_scattered_changes() -> None:
    writer = _recording_writer()
    frame = bytearray(writer.previous)
    for index in range(80):  # more distinct runs than the old 48-rectangle full-frame limit
        offset = ((index * 3) * 240 + (index * 2) % 200) * 3
        frame[offset : offset + 3] = b"\xff\x00\x00"

    result = writer.write(frame)

    assert result.full_frame is False
    assert result.pixels_written == 80
    assert 1 <= result.flush_bands <= display.FramebufferWriter.MAX_FLUSH_BANDS
    assert len(writer.mapping.flushes) == result.flush_bands


def test_writer_flushes_header_and_attitude_changes_as_separate_bands() -> None:
    writer = _recording_writer()
    frame = bytearray(writer.previous)
    for y in (5, 100):
        offset = (y * 240 + 10) * 3
        frame[offset : offset + 3] = b"\x00\xff\x00"

    result = writer.write(frame)

    assert result.flush_bands == 2
    (first_offset, first_length), (second_offset, _second_length) = writer.mapping.flushes
    assert first_offset + first_length <= second_offset


def test_first_write_after_unblank_is_the_only_full_frame() -> None:
    writer = _recording_writer()
    writer.previous = None

    result = writer.write(bytearray(240 * 320 * 3))

    assert result.full_frame is True and result.pixels_written == 240 * 320
