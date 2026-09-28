#!/usr/bin/env python3
"""Build the ST7789 init firmware and paint a small status screen via DRM fbdev."""

from __future__ import annotations

import argparse
import ctypes
import fcntl
import hashlib
import json
import logging
import math
import mmap
import os
from pathlib import Path
import re
import signal
import sys
import threading
import time
import struct
import zlib
from datetime import datetime
from collections.abc import Iterable
from typing import Any
from urllib.request import Request, urlopen

LOG = logging.getLogger("gimbal_tft_display")
CPU_THERMAL_TYPES = {"cpu-thermal", "cpu_thermal"}
FIRMWARE_MAGIC = b"MIPI DBI\0\0\0\0\0\0\0"
FIRMWARE_VERSION = 1
WIDTH = 240
HEIGHT = 320
PIXEL_BYTES = 5
BACKGROUND = (7, 11, 20)
PANEL = (16, 24, 39)
FOREGROUND = (224, 233, 248)
SECONDARY = (139, 154, 180)
ACCENT = (105, 225, 194)
WARNING = (255, 190, 86)
ERROR = (255, 111, 124)
RULE = (41, 54, 76)
GIMBAL_URL = "http://100.99.30.38:8765/api/status"
FAN_URL = "http://100.99.30.38:8766/api/fan/status"
IMU_STATUS_PATH = Path("/run/pan-tilt-gimbal-imu-observer/status.json")
DISPLAY_STATUS_PATH = Path("/run/pan-tilt-gimbal-tft-display/status.json")
DISPLAY_FRAME_PATH = Path("/run/pan-tilt-gimbal-tft-display/frame.png")
SOURCE_MAX_AGE_SECONDS = 2.5

# The generic ST7789 init sequence used by Adafruit's 240x320 driver.
# The display board is identified as ST7789, 240x320, 4-line SPI.
INIT_COMMANDS: tuple[tuple[int, bytes], ...] = (
    (0x01, b""),              # software reset
    (0x00, b"\x96"),          # wait 150 ms
    (0x11, b""),              # sleep out
    (0x00, b"\x78"),          # wait 120 ms
    (0x3A, b"\x55"),          # RGB565
    (0x00, b"\x0a"),          # wait 10 ms
    (0x36, b"\x08"),          # generic ST7789 BGR orientation
    (0x2A, b"\x00\x00\x00\xef"),  # columns 0..239
    (0x2B, b"\x00\x00\x01\x3f"),  # rows 0..319
    (0x21, b""),              # display inversion used by generic panels
    (0x00, b"\x0a"),
    (0x13, b""),              # normal display mode
    (0x00, b"\x0a"),
    (0x29, b""),              # display on
    (0x00, b"\x14"),
)

# 5x7 uppercase glyphs; the renderer stays dependency-free on the Pi.
FONT_5X7: dict[str, tuple[str, ...]] = {
    "A": ("01110", "10001", "10001", "11111", "10001", "10001", "10001"),
    "B": ("11110", "10001", "10001", "11110", "10001", "10001", "11110"),
    "C": ("01111", "10000", "10000", "10000", "10000", "10000", "01111"),
    "D": ("11110", "10001", "10001", "10001", "10001", "10001", "11110"),
    "E": ("11111", "10000", "10000", "11110", "10000", "10000", "11111"),
    "F": ("11111", "10000", "10000", "11110", "10000", "10000", "10000"),
    "G": ("01111", "10000", "10000", "10111", "10001", "10001", "01111"),
    "H": ("10001", "10001", "10001", "11111", "10001", "10001", "10001"),
    "I": ("01110", "00100", "00100", "00100", "00100", "00100", "01110"),
    "J": ("00111", "00010", "00010", "00010", "10010", "10010", "01100"),
    "K": ("10001", "10010", "10100", "11000", "10100", "10010", "10001"),
    "L": ("10000", "10000", "10000", "10000", "10000", "10000", "11111"),
    "M": ("10001", "11011", "10101", "10101", "10001", "10001", "10001"),
    "N": ("10001", "11001", "10101", "10011", "10001", "10001", "10001"),
    "O": ("01110", "10001", "10001", "10001", "10001", "10001", "01110"),
    "P": ("11110", "10001", "10001", "11110", "10000", "10000", "10000"),
    "Q": ("01110", "10001", "10001", "10001", "10101", "10010", "01101"),
    "R": ("11110", "10001", "10001", "11110", "10100", "10010", "10001"),
    "S": ("01111", "10000", "10000", "01110", "00001", "00001", "11110"),
    "T": ("11111", "00100", "00100", "00100", "00100", "00100", "00100"),
    "U": ("10001", "10001", "10001", "10001", "10001", "10001", "01110"),
    "V": ("10001", "10001", "10001", "10001", "10001", "01010", "00100"),
    "W": ("10001", "10001", "10001", "10101", "10101", "10101", "01010"),
    "X": ("10001", "10001", "01010", "00100", "01010", "10001", "10001"),
    "Y": ("10001", "10001", "01010", "00100", "00100", "00100", "00100"),
    "Z": ("11111", "00001", "00010", "00100", "01000", "10000", "11111"),
    "0": ("01110", "10001", "10011", "10101", "11001", "10001", "01110"),
    "1": ("00100", "01100", "00100", "00100", "00100", "00100", "01110"),
    "2": ("01110", "10001", "00001", "00010", "00100", "01000", "11111"),
    "3": ("11110", "00001", "00001", "01110", "00001", "00001", "11110"),
    "4": ("00010", "00110", "01010", "10010", "11111", "00010", "00010"),
    "5": ("11111", "10000", "10000", "11110", "00001", "00001", "11110"),
    "6": ("01110", "10000", "10000", "11110", "10001", "10001", "01110"),
    "7": ("11111", "00001", "00010", "00100", "01000", "01000", "01000"),
    "8": ("01110", "10001", "10001", "01110", "10001", "10001", "01110"),
    "9": ("01110", "10001", "10001", "01111", "00001", "00001", "01110"),
    "-": ("00000", "00000", "00000", "11111", "00000", "00000", "00000"),
    "+": ("00000", "00100", "00100", "11111", "00100", "00100", "00000"),
    ".": ("00000", "00000", "00000", "00000", "00000", "00110", "00110"),
    ":": ("00000", "00110", "00110", "00000", "00110", "00110", "00000"),
    "/": ("00001", "00010", "00010", "00100", "01000", "01000", "10000"),
    "%": ("11001", "11010", "00100", "01000", "10110", "00110", "00000"),
    "?": ("01110", "10001", "00001", "00010", "00100", "00000", "00100"),
}


def encode_firmware(commands: Iterable[tuple[int, bytes]] = INIT_COMMANDS) -> bytes:
    """Encode the kernel panel-mipi-dbi firmware container (format v1)."""
    encoded = bytearray(FIRMWARE_MAGIC)
    encoded.append(FIRMWARE_VERSION)
    for command, parameters in commands:
        if not 0 <= command <= 0xFF:
            raise ValueError(f"command byte out of range: {command}")
        if len(parameters) > 0xFF:
            raise ValueError("a command cannot have more than 255 parameters")
        encoded.extend((command, len(parameters)))
        encoded.extend(parameters)
    if len(encoded) == len(FIRMWARE_MAGIC) + 1:
        raise ValueError("at least one panel command is required")
    return bytes(encoded)


class Canvas:
    def __init__(self, width: int, height: int) -> None:
        self.width = width
        self.height = height
        self.rgb = bytearray(BACKGROUND * (width * height))

    def rectangle(self, x: int, y: int, width: int, height: int, color: tuple[int, int, int]) -> None:
        left, right = max(0, x), min(self.width, x + width)
        top, bottom = max(0, y), min(self.height, y + height)
        row = bytes(color) * max(0, right - left)
        for current_y in range(top, bottom):
            start = (current_y * self.width + left) * 3
            self.rgb[start : start + len(row)] = row

    def text(self, x: int, y: int, value: str, color: tuple[int, int, int], scale: int = 1) -> None:
        cursor = x
        for char in value.upper():
            glyph = FONT_5X7.get(char)
            if glyph is not None:
                for row_index, row in enumerate(glyph):
                    for column_index, on in enumerate(row):
                        if on == "1":
                            self.rectangle(
                                cursor + column_index * scale,
                                y + row_index * scale,
                                scale,
                                scale,
                                color,
                            )
            cursor += 6 * scale

    def rule(self, y: int) -> None:
        self.rectangle(8, y, self.width - 16, 1, RULE)


def _display_number(value: Any, digits: int = 1, signed: bool = False) -> str:
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        return "--"
    return f"{value:+.{digits}f}" if signed else f"{value:.{digits}f}"


def _motor_angle(value: Any) -> str:
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        return "--"
    magnitude = abs(value)
    if magnitude < 1000:
        return f"{value:+.1f}"
    if magnitude < 100_000:
        return f"{value:+.0f}"
    if magnitude < 1_000_000:
        return f"{value / 1000:+.1f}K"
    return f"{value / 1_000_000:+.1f}M"


def _axis_data(snapshot: dict[str, Any], node_id: int) -> dict[str, Any] | None:
    axis = snapshot.get("axes", {}).get(str(node_id))
    return axis if isinstance(axis, dict) and axis.get("online") is True else None


def draw_status_frame(snapshot: dict[str, Any], width: int = WIDTH, height: int = HEIGHT) -> bytearray:
    """Compose a dense portrait screen from normalized read-only telemetry."""
    if width <= 0 or height <= 0:
        raise ValueError("frame dimensions must be positive")
    canvas = Canvas(width, height)
    clock = str(snapshot.get("clock", datetime.now().strftime("%H:%M:%S")))[:8]
    canvas.rectangle(0, 0, width, 24, PANEL)
    canvas.text(8, 4, "Pan-Tilt Gimbal", ACCENT, scale=2)
    canvas.text(74, 7, "LIVE", SECONDARY)
    canvas.text(width - 58, 7, clock, FOREGROUND)
    canvas.rule(23)

    power = snapshot.get("motor_power")
    can_state = snapshot.get("can_state")
    fan_mode = snapshot.get("fan_mode")
    fan_driver = snapshot.get("fan_driver")
    fan_duty = snapshot.get("fan_duty_percent")
    fan_failsafe = snapshot.get("fan_failsafe") is True
    fan_output_error = snapshot.get("fan_output_error") is True
    fan_over_target = snapshot.get("fan_over_target") is True
    if fan_output_error:
        fan_label = "FAN ERR"
    elif fan_mode == "gpio":
        fan_label = "FAN GPIO ON" if fan_duty == 100 else "FAN GPIO OFF" if fan_duty == 0 else "FAN GPIO --"
    elif fan_driver == "gpio_on_off" and fan_mode in {"auto", "on", "off"}:
        fan_state = "ON" if isinstance(fan_duty, (int, float)) and fan_duty > 0 else "OFF"
        fan_label = f"FAN { {'auto': 'AUTO', 'on': 'FULL', 'off': 'OFF'}[fan_mode] } {fan_state}"
    elif fan_mode in {"auto", "on", "off"} and isinstance(fan_duty, (int, float)):
        fan_label = (
            f"FAN { {'auto': 'AUTO', 'on': 'FULL', 'off': 'OFF'}[fan_mode] } "
            f"{'!' if fan_failsafe else ''}{fan_duty:.0f}%"
        )
    else:
        fan_label = "FAN --"
    can_failed = isinstance(can_state, str) and can_state not in {"ready", "not_required"}
    state_color = (
        ERROR if power is False or can_failed or fan_failsafe or fan_output_error
        else WARNING if fan_over_target
        else ACCENT
    )
    can_label = (
        "OK" if can_state == "ready"
        else "NA" if can_state == "not_required"
        else "ERR" if isinstance(can_state, str)
        else "--"
    )
    state_line = (
        f"G17 {'ON' if power is True else 'OFF' if power is False else '--'} "
        f"CAN {can_label} {fan_label}"
    )
    canvas.text(8, 29, state_line, state_color)
    canvas.rule(42)

    for node_id, label, y in ((1, "PAN", 49), (2, "TILT", 79)):
        axis = _axis_data(snapshot, node_id)
        if axis is None:
            angle, rpm, hold, encoder = "--", "--", "--", None
        else:
            angle = _motor_angle(axis.get("encoder_cumulative_degrees"))
            rpm_value = axis.get("speed_rpm")
            rpm = f"{rpm_value:d}RPM" if isinstance(rpm_value, int) else "--RPM"
            hold = "HLD" if axis.get("can_enabled") is True else "FREE" if axis.get("can_enabled") is False else "--"
            encoder = axis
        canvas.text(8, y, f"{label if axis is not None else label + '?'} {angle}D", ACCENT, scale=2)
        canvas.text(151, y + 4, f"{rpm} {hold}", FOREGROUND)
        if encoder is None:
            encoder_line = "ENC -- T--"
        else:
            absolute = encoder.get("encoder_absolute_value")
            carry = encoder.get("encoder_turn_carry")
            encoder_line = (
                f"ENC {absolute:d} T{carry:+d}"
                if isinstance(absolute, int) and isinstance(carry, int)
                else "ENC -- T--"
            )
        canvas.text(8, y + 16, encoder_line, SECONDARY)
    canvas.rule(109)

    imu = snapshot.get("imu", {})
    if imu.get("fresh"):
        metrics = imu.get("metrics", {})
        rate = _display_number(metrics.get("gyro_sample_rate_hz"), 0)
        reference = "REF" if imu.get("baseline_valid") else "WAIT"
        canvas.text(8, 116, f"IMU {rate}HZ {reference}", ACCENT if imu.get("baseline_valid") else WARNING)
        tilt_rate = _display_number(metrics.get("gyro_tilt_change_peak_dps"), 1)
        gravity_angle = _display_number(metrics.get("gravity_direction_change_peak_degrees"), 1)
        accel_delta = _display_number(metrics.get("accel_deviation_from_baseline_g"), 3)
        canvas.text(8, 128, f"TILT REL {tilt_rate}D/S {gravity_angle}D", FOREGROUND)
        canvas.text(8, 140, f"ACCD {accel_delta}G", SECONDARY)
    else:
        canvas.text(8, 116, "IMU STALE / OFF", ERROR)
        canvas.text(8, 128, "TILT REL --/--", SECONDARY)
        canvas.text(8, 140, "ACCD --G", SECONDARY)
    canvas.rule(153)

    host = snapshot.get("host", {})
    cpu = _display_number(host.get("cpu_percent"), 0)
    temp = _display_number(host.get("temperature_c"), 0)
    memory = _display_number(host.get("memory_percent"), 0)
    canvas.text(8, 161, f"CPU {cpu}%  TEMP {temp}C", FOREGROUND)
    canvas.text(8, 173, f"RAM {memory}%  LOAD {_display_number(host.get('load_1m'), 1)}", FOREGROUND)
    uptime = host.get("uptime_text", "--")
    network = snapshot.get("tailscale")
    uv = snapshot.get("undervoltage")
    throttle = snapshot.get("throttled_raw")
    canvas.text(
        8,
        185,
        f"UP {uptime} TS {'UP' if network is True else 'DOWN' if network is False else '--'}",
        ACCENT if network is True else WARNING if network is False else SECONDARY,
    )
    canvas.text(
        8,
        197,
        f"UV {'1' if uv is True else '0' if uv is False else '-'} TH {throttle or '--'}",
        ERROR if uv is True else SECONDARY,
    )
    canvas.rule(210)
    ages = snapshot.get("ages", {})
    canvas.text(
        8,
        218,
        f"API {_display_number(ages.get('api_seconds'), 1)}S "
        f"IMU {_display_number(ages.get('imu_seconds'), 1)}S "
        f"FAN {_display_number(ages.get('fan_seconds'), 1)}S",
        SECONDARY,
    )
    canvas.text(8, 232, "TILT REL* PAN~VERT", SECONDARY)
    if snapshot.get("display_error"):
        canvas.text(8, height - 16, "DISPLAY ERR", ERROR)
    else:
        canvas.text(8, height - 16, "LYRA / Pan-Tilt Gimbal", SECONDARY)
        canvas.text(width - 68, height - 16, "1S LIVE", ACCENT)
    return canvas.rgb


def make_rgb_frame(width: int = WIDTH, height: int = HEIGHT) -> bytearray:
    """Create an offline-safe status frame for boot and diagnostics."""
    return draw_status_frame(
        {
            "clock": "--:--:--",
            "motor_power": None,
            "can_state": None,
            "fan_mode": None,
            "fan_driver": None,
            "fan_duty_percent": None,
            "fan_failsafe": False,
            "fan_output_error": False,
            "fan_over_target": False,
            "axes": {},
            "imu": {"fresh": False},
            "host": {},
            "ages": {},
            "tailscale": None,
            "undervoltage": None,
            "throttled_raw": None,
        },
        width,
        height,
    )


class _BitField(ctypes.Structure):
    _fields_ = [("offset", ctypes.c_uint), ("length", ctypes.c_uint), ("msb_right", ctypes.c_uint)]


class _FbVarInfo(ctypes.Structure):
    _fields_ = [
        ("xres", ctypes.c_uint), ("yres", ctypes.c_uint),
        ("xres_virtual", ctypes.c_uint), ("yres_virtual", ctypes.c_uint),
        ("xoffset", ctypes.c_uint), ("yoffset", ctypes.c_uint),
        ("bits_per_pixel", ctypes.c_uint), ("grayscale", ctypes.c_uint),
        ("red", _BitField), ("green", _BitField), ("blue", _BitField), ("transp", _BitField),
        ("nonstd", ctypes.c_uint), ("activate", ctypes.c_uint),
        ("height", ctypes.c_int), ("width", ctypes.c_int), ("accel_flags", ctypes.c_uint),
        ("pixclock", ctypes.c_uint), ("left_margin", ctypes.c_uint),
        ("right_margin", ctypes.c_uint), ("upper_margin", ctypes.c_uint),
        ("lower_margin", ctypes.c_uint), ("hsync_len", ctypes.c_uint),
        ("vsync_len", ctypes.c_uint), ("sync", ctypes.c_uint), ("vmode", ctypes.c_uint),
        ("rotate", ctypes.c_uint), ("colorspace", ctypes.c_uint),
        ("reserved", ctypes.c_uint * 4),
    ]


class _FbFixInfo(ctypes.Structure):
    _fields_ = [
        ("id", ctypes.c_char * 16), ("smem_start", ctypes.c_ulong),
        ("smem_len", ctypes.c_uint), ("type", ctypes.c_uint),
        ("type_aux", ctypes.c_uint), ("visual", ctypes.c_uint),
        ("xpanstep", ctypes.c_ushort), ("ypanstep", ctypes.c_ushort),
        ("ywrapstep", ctypes.c_ushort), ("line_length", ctypes.c_uint),
        ("mmio_start", ctypes.c_ulong), ("mmio_len", ctypes.c_uint),
        ("accel", ctypes.c_uint), ("capabilities", ctypes.c_ushort),
        ("reserved", ctypes.c_ushort * 2),
    ]


FBIOGET_VSCREENINFO = 0x4600
FBIOGET_FSCREENINFO = 0x4602


def pack_channel(value: int, bitfield: _BitField) -> int:
    if bitfield.length == 0:
        return 0
    maximum = (1 << bitfield.length) - 1
    scaled = (value * maximum + 127) // 255
    return (scaled & maximum) << bitfield.offset


def pack_pixel(rgb: tuple[int, int, int], var: _FbVarInfo) -> bytes:
    packed = (
        pack_channel(rgb[0], var.red)
        | pack_channel(rgb[1], var.green)
        | pack_channel(rgb[2], var.blue)
    )
    size = (var.bits_per_pixel + 7) // 8
    if size not in (2, 3, 4):
        raise ValueError(f"unsupported framebuffer pixel depth: {var.bits_per_pixel}")
    return packed.to_bytes(size, byteorder="little")


def unpack_pixel(pixel: bytes, var: _FbVarInfo) -> tuple[int, int, int]:
    """Decode one native little-endian framebuffer pixel to RGB888."""
    packed = int.from_bytes(pixel, byteorder="little")
    channels = []
    for field in (var.red, var.green, var.blue):
        if field.length == 0:
            channels.append(0)
            continue
        maximum = (1 << field.length) - 1
        value = (packed >> field.offset) & maximum
        channels.append((value * 255 + maximum // 2) // maximum)
    return channels[0], channels[1], channels[2]


def validate_framebuffer_pixel_layout(var: _FbVarInfo) -> None:
    """Reject bit layouts the evidence reader/writer cannot faithfully decode."""
    for name in ("red", "green", "blue"):
        field = getattr(var, name)
        if field.length <= 0 or field.offset + field.length > var.bits_per_pixel or field.msb_right:
            raise RuntimeError(f"unsupported framebuffer {name} channel layout")


def find_tft_framebuffer(
    graphics_root: Path = Path("/sys/class/graphics"),
    device_root: Path = Path("/dev"),
    device_hint: str = "spi0.0",
) -> Path:
    """Select only a framebuffer attached to the TFT's SPI device."""
    candidates = sorted(graphics_root.glob("fb[0-9]*"))
    for candidate in candidates:
        if not re.fullmatch(r"fb\d+", candidate.name):
            continue
        device_link = candidate / "device"
        try:
            resolved = os.path.realpath(device_link)
        except OSError:
            continue
        if f"/{device_hint}/" not in f"{resolved.rstrip('/')}/":
            continue
        framebuffer = device_root / candidate.name
        if framebuffer.exists():
            return framebuffer
    raise FileNotFoundError(f"no framebuffer associated with SPI device {device_hint}")


def render_framebuffer(framebuffer: Path, frame: bytes | bytearray | None = None) -> tuple[int, int, str]:
    """Write one status frame to an already initialized Linux framebuffer."""
    fd = os.open(framebuffer, os.O_RDWR | os.O_CLOEXEC)
    try:
        var = _FbVarInfo()
        fixed = _FbFixInfo()
        fcntl.ioctl(fd, FBIOGET_VSCREENINFO, var, True)
        fcntl.ioctl(fd, FBIOGET_FSCREENINFO, fixed, True)
        if (var.xres, var.yres) != (WIDTH, HEIGHT):
            raise RuntimeError(
                f"unexpected TFT framebuffer mode {var.xres}x{var.yres}; expected {WIDTH}x{HEIGHT}"
            )
        pixel_size = (var.bits_per_pixel + 7) // 8
        if pixel_size not in (2, 3, 4):
            raise RuntimeError(f"unsupported framebuffer pixel depth: {var.bits_per_pixel}")
        validate_framebuffer_pixel_layout(var)
        if fixed.line_length < (var.xoffset + var.xres) * pixel_size:
            raise RuntimeError("framebuffer line stride is smaller than the visible display width")
        last_byte = (var.yoffset + var.yres - 1) * fixed.line_length + (var.xoffset + var.xres) * pixel_size
        if fixed.smem_len < last_byte:
            raise RuntimeError("framebuffer memory is smaller than its reported visible mode")

        rgb_frame = make_rgb_frame(var.xres, var.yres) if frame is None else frame
        if len(rgb_frame) != var.xres * var.yres * 3:
            raise RuntimeError("RGB frame length does not match the visible framebuffer mode")
        colors = {
            tuple(rgb_frame[offset : offset + 3])
            for offset in range(0, len(rgb_frame), 3)
        }
        palette = {color: pack_pixel(color, var) for color in colors}
        row = bytearray(var.xres * pixel_size)
        with mmap.mmap(fd, fixed.smem_len, access=mmap.ACCESS_WRITE) as mapped:
            for y in range(var.yres):
                source_row = y * var.xres * 3
                for x in range(var.xres):
                    source = source_row + x * 3
                    color = tuple(rgb_frame[source : source + 3])
                    pixel_bytes = palette.get(color)
                    if pixel_bytes is None:
                        pixel_bytes = pack_pixel(color, var)
                        palette[color] = pixel_bytes
                    start = x * pixel_size
                    row[start : start + pixel_size] = pixel_bytes
                destination = (y + var.yoffset) * fixed.line_length + var.xoffset * pixel_size
                mapped[destination : destination + len(row)] = row
            mapped.flush()
        return var.xres, var.yres, fixed.id.decode(errors="replace").rstrip("\0")
    finally:
        os.close(fd)


def capture_framebuffer_ppm(framebuffer: Path) -> bytes:
    """Read the visible TFT framebuffer into an uncompressed PPM evidence image."""
    fd = os.open(framebuffer, os.O_RDONLY | os.O_CLOEXEC)
    try:
        var = _FbVarInfo()
        fixed = _FbFixInfo()
        fcntl.ioctl(fd, FBIOGET_VSCREENINFO, var, True)
        fcntl.ioctl(fd, FBIOGET_FSCREENINFO, fixed, True)
        if (var.xres, var.yres) != (WIDTH, HEIGHT):
            raise RuntimeError(
                f"unexpected TFT framebuffer mode {var.xres}x{var.yres}; expected {WIDTH}x{HEIGHT}"
            )
        pixel_size = (var.bits_per_pixel + 7) // 8
        if pixel_size not in (2, 3, 4):
            raise RuntimeError(f"unsupported framebuffer pixel depth: {var.bits_per_pixel}")
        validate_framebuffer_pixel_layout(var)
        if fixed.line_length < (var.xoffset + var.xres) * pixel_size:
            raise RuntimeError("framebuffer line stride is smaller than the visible display width")
        last_byte = (var.yoffset + var.yres - 1) * fixed.line_length + (var.xoffset + var.xres) * pixel_size
        if fixed.smem_len < last_byte or fixed.smem_len > 64 * 1024 * 1024:
            raise RuntimeError("framebuffer memory length is invalid for its reported mode")
        with mmap.mmap(fd, fixed.smem_len, access=mmap.ACCESS_READ) as mapped:
            rgb = bytearray(var.xres * var.yres * 3)
            for y in range(var.yres):
                source_row = (y + var.yoffset) * fixed.line_length + var.xoffset * pixel_size
                output_row = y * var.xres * 3
                for x in range(var.xres):
                    start = source_row + x * pixel_size
                    red, green, blue = unpack_pixel(mapped[start : start + pixel_size], var)
                    target = output_row + x * 3
                    rgb[target : target + 3] = bytes((red, green, blue))
        return f"P6\n{var.xres} {var.yres}\n255\n".encode("ascii") + bytes(rgb)
    finally:
        os.close(fd)


def write_framebuffer_capture(framebuffer: Path, output: Path) -> None:
    payload = capture_framebuffer_ppm(framebuffer)
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_name(f".{output.name}.{os.getpid()}.tmp")
    try:
        temporary.write_bytes(payload)
        os.chmod(temporary, 0o640)
        os.replace(temporary, output)
    finally:
        temporary.unlink(missing_ok=True)


PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


def _png_chunk(kind: bytes, payload: bytes) -> bytes:
    body = kind + payload
    return struct.pack(">I", len(payload)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)


def encode_rgb_png(width: int, height: int, rgb: bytes | bytearray) -> bytes:
    """Encode the exact RGB raster supplied to the TFT writer as a dependency-free PNG."""
    if width <= 0 or height <= 0 or len(rgb) != width * height * 3:
        raise ValueError("RGB image dimensions do not match its pixel data")
    stride = width * 3
    scanlines = b"".join(b"\x00" + bytes(rgb[row * stride : (row + 1) * stride]) for row in range(height))
    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return PNG_SIGNATURE + _png_chunk(b"IHDR", header) + _png_chunk(b"IDAT", zlib.compress(scanlines, 6)) + _png_chunk(b"IEND", b"")


def write_display_frame(path: Path, width: int, height: int, rgb: bytes | bytearray, sequence: int) -> dict[str, Any]:
    """Publish a complete mirror frame atomically; the runtime directory is volatile (/run)."""
    payload = encode_rgb_png(width, height, rgb)
    digest = hashlib.sha256(payload).hexdigest()
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        with temporary.open("xb") as image_file:
            image_file.write(payload)
            image_file.flush()
        os.chmod(temporary, 0o640)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)
    return {
        "sequence": sequence,
        "sha256": digest,
        "bytes": len(payload),
        "rendered_at": datetime.now().astimezone().isoformat(timespec="milliseconds"),
    }


class JsonPoller:
    """Isolated read-only HTTP poller; a slow endpoint never stalls the display loop."""

    def __init__(self, url: str, interval: float = 0.8, timeout: float = 1.0) -> None:
        self.url = url
        self.interval = interval
        self.timeout = timeout
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.payload: dict[str, Any] | None = None
        self.received: float | None = None
        self.error: str | None = None
        self.thread = threading.Thread(target=self._run, name="tft-api-poll", daemon=True)

    def start(self) -> None:
        self.thread.start()

    def _run(self) -> None:
        while not self.stop_event.is_set():
            try:
                request = Request(
                    self.url,
                    headers={"Accept": "application/json", "Cache-Control": "no-cache"},
                )
                with urlopen(request, timeout=self.timeout) as response:
                    body = response.read(128 * 1024 + 1)
                if len(body) > 128 * 1024:
                    raise ValueError("telemetry response exceeded 128 KiB")
                payload = json.loads(body)
                if not isinstance(payload, dict) or payload.get("status") != "ok":
                    raise ValueError("telemetry endpoint returned an invalid status")
                with self.lock:
                    self.payload = payload
                    self.received = time.monotonic()
                    self.error = None
            except Exception as error:
                with self.lock:
                    self.error = f"{type(error).__name__}: {error}"
            self.stop_event.wait(self.interval)

    def snapshot(self) -> tuple[dict[str, Any] | None, float | None, str | None]:
        with self.lock:
            age = max(0.0, time.monotonic() - self.received) if self.received is not None else None
            return self.payload, age, self.error

    def close(self) -> None:
        self.stop_event.set()
        if self.thread.is_alive():
            self.thread.join(timeout=self.timeout + 0.2)


def cpu_counters(path: Path = Path("/proc/stat")) -> tuple[int, int] | None:
    try:
        fields = path.read_text(encoding="ascii").splitlines()[0].split()
        values = [int(value) for value in fields[1:9]]
    except (OSError, ValueError, IndexError):
        return None
    if len(values) < 4:
        return None
    return sum(values), values[3] + (values[4] if len(values) > 4 else 0)


def cpu_usage_percent(
    previous: tuple[int, int] | None,
    current: tuple[int, int] | None,
) -> float | None:
    if previous is None or current is None:
        return None
    total_delta = current[0] - previous[0]
    idle_delta = current[1] - previous[1]
    if total_delta <= 0 or idle_delta < 0:
        return None
    return round(100.0 * max(0, total_delta - idle_delta) / total_delta, 1)


def format_uptime(seconds: float) -> str:
    minutes = max(0, int(seconds // 60))
    days, minutes = divmod(minutes, 1440)
    hours, minutes = divmod(minutes, 60)
    return f"{days}D{hours}H" if days else f"{hours}H{minutes:02d}M"


class LocalHostSampler:
    def __init__(
        self,
        proc_root: Path = Path("/proc"),
        thermal_path: Path | None = None,
        thermal_root: Path = Path("/sys/class/thermal"),
    ) -> None:
        self.proc_root = proc_root
        self.thermal_path = thermal_path
        self.thermal_root = thermal_root
        self.previous_cpu: tuple[int, int] | None = None

    def _cpu_thermal_path(self) -> Path | None:
        if self.thermal_path is not None:
            return self.thermal_path
        for zone in sorted(self.thermal_root.glob("thermal_zone*")):
            try:
                sensor_type = (zone / "type").read_text(encoding="ascii").strip()
            except OSError:
                continue
            if sensor_type in CPU_THERMAL_TYPES and (zone / "temp").is_file():
                return zone / "temp"
        return None

    def sample(self) -> dict[str, Any]:
        current_cpu = cpu_counters(self.proc_root / "stat")
        cpu = cpu_usage_percent(self.previous_cpu, current_cpu)
        self.previous_cpu = current_cpu
        memory: dict[str, int] = {}
        try:
            for line in (self.proc_root / "meminfo").read_text(encoding="ascii").splitlines():
                key, value = line.split(":", 1)
                if key in {"MemTotal", "MemAvailable"}:
                    memory[key] = int(value.strip().split()[0])
        except (OSError, ValueError, IndexError):
            memory = {}
        total, available = memory.get("MemTotal"), memory.get("MemAvailable")
        memory_percent = (
            round(100.0 * (total - available) / total, 1)
            if total and available is not None and 0 <= available <= total
            else None
        )
        try:
            thermal_path = self._cpu_thermal_path()
            temperature = (
                int(thermal_path.read_text(encoding="ascii").strip()) / 1000.0
                if thermal_path is not None
                else None
            )
        except (OSError, ValueError, OverflowError):
            temperature = None
        try:
            uptime = float((self.proc_root / "uptime").read_text(encoding="ascii").split()[0])
        except (OSError, ValueError, IndexError):
            uptime = None
        try:
            load_1m = os.getloadavg()[0]
        except (OSError, NotImplementedError):
            load_1m = None
        return {
            "cpu_percent": cpu,
            "temperature_c": round(temperature, 1) if temperature is not None else None,
            "memory_percent": memory_percent,
            "load_1m": round(load_1m, 2) if load_1m is not None else None,
            "uptime_seconds": round(uptime, 1) if uptime is not None else None,
            "uptime_text": format_uptime(uptime) if uptime is not None else "--",
        }


class TelemetryCollector:
    def __init__(
        self,
        gimbal_url: str = GIMBAL_URL,
        fan_url: str = FAN_URL,
        imu_status_path: Path = IMU_STATUS_PATH,
    ) -> None:
        self.gimbal = JsonPoller(gimbal_url)
        self.fan = JsonPoller(fan_url)
        self.imu_status_path = imu_status_path
        self.host = LocalHostSampler()
        self.gimbal.start()
        self.fan.start()

    def close(self) -> None:
        self.gimbal.close()
        self.fan.close()

    def collect(self) -> dict[str, Any]:
        payload, receive_age, api_error = self.gimbal.snapshot()
        gimbal = payload.get("gimbal") if isinstance(payload, dict) else None
        service_age = gimbal.get("status_age_seconds") if isinstance(gimbal, dict) else None
        api_age = (
            receive_age + service_age
            if isinstance(receive_age, (int, float)) and isinstance(service_age, (int, float))
            else None
        )
        api_fresh = (
            isinstance(gimbal, dict)
            and isinstance(api_age, (int, float))
            and api_age <= SOURCE_MAX_AGE_SECONDS
            and gimbal.get("status_refreshing") is not True
        )
        health = gimbal.get("system_health") if isinstance(gimbal, dict) else None
        health_age = health.get("age_seconds") if isinstance(health, dict) else None
        health_fresh = (
            isinstance(health, dict)
            and isinstance(receive_age, (int, float))
            and isinstance(health_age, (int, float))
            and receive_age + health_age <= 10.0
        )
        axes: dict[str, Any] = {}
        power = can_state = None
        if api_fresh:
            motor = gimbal.get("motor_power")
            power = motor.get("enabled") if isinstance(motor, dict) else None
            axes = {
                str(axis.get("node_id")): axis
                for axis in gimbal.get("axes", [])
                if isinstance(axis, dict) and axis.get("node_id") in (1, 2)
            }
            can = gimbal.get("can_transport")
            can_state = can.get("state") if isinstance(can, dict) else None

        fan_doc, fan_age, fan_error = self.fan.snapshot()
        fan_data = fan_doc.get("fan") if isinstance(fan_doc, dict) else None
        fan_fresh = (
            isinstance(fan_data, dict)
            and isinstance(fan_age, (int, float))
            and fan_age <= 3.0
        )
        fan_mode = fan_data.get("mode") if fan_fresh else None
        fan_driver = fan_data.get("driver") if fan_fresh else None
        fan_duty_percent = fan_data.get("duty_percent") if fan_fresh else None
        fan_failsafe = fan_data.get("failsafe") is True if fan_fresh else None
        fan_over_target = fan_data.get("over_target") is True if fan_fresh else None
        legacy_gpio_fan = (
            fan_fresh
            and fan_data.get("mode") == "gpio_controlled"
            and fan_data.get("software_controlled") is True
        )
        if legacy_gpio_fan:
            # Older Lyra service exposes a verified digital GPIO switch only.
            # Report the level truthfully; never render it as PWM capability.
            fan_mode = "gpio"
            fan_driver = "gpio_on_off"
            enabled = fan_data.get("enabled")
            fan_duty_percent = 100.0 if enabled is True else 0.0 if enabled is False else None
            fan_failsafe = False
            fan_over_target = False
        fan_output_error = (
            fan_fresh and (
                fan_data.get("output_configured") is not True
                or bool(fan_data.get("output_error"))
            )
        ) if fan_fresh else None
        if fan_mode not in {"auto", "on", "off", "gpio"}:
            fan_mode = None
        if isinstance(fan_duty_percent, bool) or not isinstance(fan_duty_percent, (int, float)):
            fan_duty_percent = None
        try:
            imu_doc = json.loads(self.imu_status_path.read_text(encoding="utf-8"))
        except (OSError, ValueError, json.JSONDecodeError):
            imu_doc = {}
        latest = imu_doc.get("latest") if isinstance(imu_doc, dict) else None
        recorded_age = imu_doc.get("sample_age_seconds") if isinstance(imu_doc, dict) else None
        status_monotonic = imu_doc.get("status_monotonic") if isinstance(imu_doc, dict) else None
        status_age = (
            time.monotonic() - status_monotonic
            if isinstance(status_monotonic, (int, float))
            else None
        )
        imu_age = (
            status_age + recorded_age
            if isinstance(status_age, (int, float))
            and status_age >= 0
            and isinstance(recorded_age, (int, float))
            and recorded_age >= 0
            else None
        )
        imu_fresh = (
            isinstance(latest, dict)
            and imu_doc.get("state") == "sampling_52hz"
            and latest.get("gyro_data_fresh") is True
            and latest.get("accel_data_fresh") is True
            and isinstance(imu_age, (int, float))
            and imu_age <= SOURCE_MAX_AGE_SECONDS
        )
        metrics = latest.get("metrics", {}) if isinstance(latest, dict) else {}
        system = health if health_fresh else {}
        host = self.host.sample()
        return {
            "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
            "clock": datetime.now().strftime("%H:%M:%S"),
            "motor_power": power if isinstance(power, bool) else None,
            "can_state": can_state if isinstance(can_state, str) else None,
            "axes": axes,
            "fan_mode": fan_mode,
            "fan_driver": fan_driver,
            "fan_duty_percent": fan_duty_percent,
            "fan_failsafe": fan_failsafe,
            "fan_output_error": fan_output_error,
            "fan_over_target": fan_over_target,
            "imu": {
                "fresh": imu_fresh,
                "baseline_valid": bool(imu_doc.get("baseline_valid")) if imu_fresh else False,
                "metrics": metrics if imu_fresh else {},
                "classification": latest.get("classification") if imu_fresh else None,
            },
            "host": host,
            "tailscale": (
                system.get("tailscale_backend") == "Running"
                if health_fresh and isinstance(system.get("tailscale_backend"), str)
                else None
            ),
            "undervoltage": (
                system.get("undervoltage_now")
                if health_fresh and isinstance(system.get("undervoltage_now"), bool)
                else None
            ),
            "throttled_raw": system.get("throttled_raw") if health_fresh else None,
            "ages": {
                "api_seconds": round(api_age, 2) if isinstance(api_age, (int, float)) else None,
                "imu_seconds": round(imu_age, 2) if isinstance(imu_age, (int, float)) else None,
                "fan_seconds": round(fan_age, 2) if isinstance(fan_age, (int, float)) else None,
            },
            "source_errors": {"api": api_error, "fan": fan_error, "imu": None if imu_fresh else "stale"},
        }


def write_status_snapshot(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        temporary.write_text(
            json.dumps(payload, ensure_ascii=False, separators=(",", ":")) + "\n",
            encoding="utf-8",
        )
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def runtime_release_identity() -> dict[str, Any]:
    """Capture a checked source identity and the kernel's process start time."""
    source_path = Path(__file__)
    try:
        with source_path.open("rb") as source_file:
            source_hash = hashlib.file_digest(source_file, "sha256").hexdigest()
    except OSError as error:
        source_hash = None
        LOG.warning("cannot hash the running TFT entrypoint: %s", error)
    expected_hash = os.environ.get("GIMBAL_RELEASE_ARTIFACT_SHA256") or None
    if expected_hash and source_hash != expected_hash:
        raise RuntimeError(
            "TFT release artifact hash mismatch: "
            f"expected {expected_hash}, loaded entrypoint is {source_hash}"
        )
    process_started_at = datetime.now().astimezone().isoformat(timespec="seconds")
    try:
        # /proc/self/stat field 22 is the process start tick count since boot.
        # Use it instead of the time this helper happens to be called.
        stat_fields = Path("/proc/self/stat").read_text(encoding="ascii").rsplit(")", 1)[1].split()
        start_ticks = int(stat_fields[19])
        uptime_seconds = float(Path("/proc/uptime").read_text(encoding="ascii").split()[0])
        clock_ticks = os.sysconf("SC_CLK_TCK")
        started_epoch = time.time() - uptime_seconds + start_ticks / clock_ticks
        process_started_at = datetime.fromtimestamp(started_epoch).astimezone().isoformat(timespec="seconds")
    except (OSError, IndexError, ValueError, ZeroDivisionError):
        LOG.warning("cannot read the kernel process start time; using identity capture time")
    return {
        "release_id": os.environ.get("GIMBAL_RELEASE_ID") or None,
        "artifact": source_path.name,
        "artifact_sha256": source_hash,
        "expected_artifact_sha256": expected_hash,
        "process_started_at": process_started_at,
    }


def run_monitor(
    interval: float,
    device_hint: str,
    gimbal_url: str,
    fan_url: str,
    imu_status_path: Path,
    display_status_path: Path,
) -> int:
    collector = TelemetryCollector(gimbal_url, fan_url, imu_status_path)
    stop_event = threading.Event()
    old_handlers = {}
    for signum in (signal.SIGTERM, signal.SIGINT):
        old_handlers[signum] = signal.signal(signum, lambda *_: stop_event.set())
    last_error = None
    render_count = 0
    runtime_release = runtime_release_identity()
    try:
        while not stop_event.is_set():
            started = time.monotonic()
            snapshot = collector.collect()
            snapshot["runtime_release"] = runtime_release
            try:
                framebuffer = find_tft_framebuffer(device_hint=device_hint)
                rgb_frame = draw_status_frame(snapshot)
                width, height, name = render_framebuffer(framebuffer, rgb_frame)
                last_error = None
                render_count += 1
                display = {
                    "state": "rendered",
                    "framebuffer": str(framebuffer),
                    "name": name,
                    "width": width,
                    "height": height,
                    "render_count": render_count,
                    "last_rendered_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                }
                try:
                    display["mirror"] = write_display_frame(
                        DISPLAY_FRAME_PATH,
                        width,
                        height,
                        rgb_frame,
                        time.monotonic_ns() // 1_000_000,
                    )
                except OSError as error:
                    display["mirror_error"] = f"{type(error).__name__}: {error}"
                    LOG.warning("could not publish TFT mirror frame: %s", error)
                if render_count == 1 or render_count % 60 == 0:
                    LOG.info("TFT frame %d updated (%s, %dx%d)", render_count, name or "DRM fbdev", width, height)
            except (OSError, RuntimeError) as error:
                message = f"{type(error).__name__}: {error}"
                display = {"state": "waiting", "error": message, "render_count": render_count}
                if message != last_error:
                    LOG.warning("TFT not ready: %s", message)
                    last_error = message
            snapshot["display"] = display
            try:
                write_status_snapshot(display_status_path, snapshot)
            except OSError as error:
                LOG.error("cannot write display snapshot: %s", error)
            stop_event.wait(max(0.0, interval - (time.monotonic() - started)))
    finally:
        collector.close()
        for signum, previous in old_handlers.items():
            signal.signal(signum, previous)
    return 0


def wait_and_render(timeout: float, interval: float, device_hint: str) -> None:
    deadline = time.monotonic() + timeout
    last_error: OSError | None = None
    while time.monotonic() < deadline:
        try:
            framebuffer = find_tft_framebuffer(device_hint=device_hint)
            width, height, name = render_framebuffer(framebuffer)
            LOG.info("rendered status frame to %s (%s, %dx%d)", framebuffer, name or "DRM fbdev", width, height)
            return
        except (OSError, RuntimeError) as error:
            last_error = error if isinstance(error, OSError) else OSError(str(error))
            time.sleep(interval)
    raise RuntimeError(f"TFT framebuffer did not become usable within {timeout:g}s: {last_error}")


def build_init_file(path: Path) -> None:
    payload = encode_firmware()
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        temporary.write_bytes(payload)
        os.chmod(temporary, 0o644)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    build = subparsers.add_parser("build-init", help="write kernel MIPI DBI panel init firmware")
    build.add_argument("output", type=Path)
    capture = subparsers.add_parser("capture", help="capture the current TFT framebuffer as a PPM image")
    capture.add_argument("--output", type=Path, required=True)
    capture.add_argument("--device-hint", default="spi0.0")
    render = subparsers.add_parser("render", help="paint one offline-safe frame on the ST7789 framebuffer")
    render.add_argument("--timeout", type=float, default=45.0)
    render.add_argument("--interval", type=float, default=1.0)
    render.add_argument("--device-hint", default="spi0.0")
    render.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")
    monitor = subparsers.add_parser("monitor", help="continuously show read-only system telemetry")
    monitor.add_argument("--interval", type=float, default=1.0)
    monitor.add_argument("--device-hint", default="spi0.0")
    monitor.add_argument("--gimbal-url", default=GIMBAL_URL)
    monitor.add_argument("--fan-url", default=FAN_URL)
    monitor.add_argument("--imu-status", type=Path, default=IMU_STATUS_PATH)
    monitor.add_argument("--display-status", type=Path, default=DISPLAY_STATUS_PATH)
    monitor.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")
    args = parser.parse_args(argv)

    if args.command == "build-init":
        build_init_file(args.output)
        print(f"Wrote {len(encode_firmware())} bytes of ST7789 initialization firmware to {args.output}")
        return 0

    if args.command == "capture":
        framebuffer = find_tft_framebuffer(device_hint=args.device_hint)
        write_framebuffer_capture(framebuffer, args.output)
        print(f"Captured {framebuffer} to {args.output}")
        return 0

    logging.basicConfig(level=getattr(logging, args.log_level), format="%(levelname)s: %(message)s")
    if args.command == "monitor":
        if args.interval < 0.25:
            parser.error("--interval must be at least 0.25 seconds")
        return run_monitor(
            args.interval,
            args.device_hint,
            args.gimbal_url,
            args.fan_url,
            args.imu_status,
            args.display_status,
        )
    try:
        wait_and_render(args.timeout, args.interval, args.device_hint)
    except (OSError, RuntimeError) as error:
        LOG.error("%s", error)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
