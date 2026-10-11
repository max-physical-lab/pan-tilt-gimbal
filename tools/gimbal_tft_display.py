#!/usr/bin/env python3
"""Build the ST7789 init firmware and paint a small status screen via DRM fbdev."""

from __future__ import annotations

import argparse
import ctypes
from dataclasses import dataclass
import fcntl
import hashlib
import json
import logging
import math
import mmap
import os
from pathlib import Path
import pwd
import re
import signal
import stat
import sys
import threading
import time
import struct
import zlib
from datetime import datetime
from collections.abc import Iterable
from typing import Any
from urllib.request import Request, urlopen

from gimbalctl.display.canvas import Canvas
from gimbalctl.display.attitude import RelativeAttitudeEstimator
from gimbalctl.display.history import HistoryBuffer
from gimbalctl.display.layout import ScreenLayout
from gimbalctl.display.runtime import DisplayCompositor, RegionUpdateTracker, default_snapshot
from gimbalctl.display.sources import ImuSseClient, PanRateTracker
from gimbalctl.display.widgets import draw_dashboard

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
IMU_STREAM_URL = "http://127.0.0.1:8767/stream"
DISPLAY_STATUS_PATH = Path("/run/pan-tilt-gimbal-tft-display/status.json")
DISPLAY_FRAME_PATH = Path("/run/pan-tilt-gimbal-tft-display/frame.png")
# Keep the cooperative writer lock outside systemd's service-owned RuntimeDirectory:
# one-shot renderers must work before the monitor service has ever started, and a
# service stop must not unlink a lock inode that another renderer still holds.
# /run/lock is volatile across reboot and does not add SD-card writes.
FRAMEBUFFER_SERVICE_USER = "chenliangyu"
FRAMEBUFFER_LOCK_PATH = Path("/run/lock/pan-tilt-gimbal-tft-display-framebuffer.lock")
SOURCE_MAX_AGE_SECONDS = 2.5
DISPLAY_PACKAGE_MODULES = (
    ("gimbalctl", "src/gimbalctl/__init__.py"),
    ("gimbalctl.telemetry", "src/gimbalctl/telemetry/__init__.py"),
    ("gimbalctl.telemetry.imu_sse", "src/gimbalctl/telemetry/imu_sse.py"),
    ("gimbalctl.display", "src/gimbalctl/display/__init__.py"),
    ("gimbalctl.display.attitude", "src/gimbalctl/display/attitude.py"),
    ("gimbalctl.display.canvas", "src/gimbalctl/display/canvas.py"),
    ("gimbalctl.display.history", "src/gimbalctl/display/history.py"),
    ("gimbalctl.display.layout", "src/gimbalctl/display/layout.py"),
    ("gimbalctl.display.model", "src/gimbalctl/display/model.py"),
    ("gimbalctl.display.runtime", "src/gimbalctl/display/runtime.py"),
    ("gimbalctl.display.scaling", "src/gimbalctl/display/scaling.py"),
    ("gimbalctl.display.sources", "src/gimbalctl/display/sources.py"),
    ("gimbalctl.display.widgets", "src/gimbalctl/display/widgets.py"),
)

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
    """Compose one display frame from normalized, read-only telemetry."""
    if width <= 0 or height <= 0:
        raise ValueError("frame dimensions must be positive")
    canvas = Canvas(width, height)
    draw_dashboard(canvas, snapshot, layout=ScreenLayout(width, height))
    return canvas.rgb


def make_rgb_frame(width: int = WIDTH, height: int = HEIGHT) -> bytearray:
    """Create an offline-safe status frame for boot and diagnostics."""
    return draw_status_frame(default_snapshot(), width, height)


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
FBIOBLANK = 0x4611
FB_BLANK_UNBLANK = 0
UNBLANK_CHECK_INTERVAL_S = 5.0
HISTORY_BUCKET_REFRESH_SECONDS = 0.5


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


@dataclass(frozen=True, slots=True)
class FramebufferWriteResult:
    width: int
    height: int
    name: str
    dirty_rects: tuple[tuple[int, int, int, int], ...]
    changed_pixels: int
    compared_pixels: int
    pixels_written: int
    bytes_written: int
    unique_pages_touched: int
    full_frame: bool
    elapsed_ms: float
    flush_bands: int = 0


_NONZERO_TO_ONE = bytes(0 if value == 0 else 1 for value in range(256))
_CHANGED_RUN = re.compile(b"\\x01+")


def changed_rectangles(
    previous: bytes | bytearray,
    current: bytes | bytearray,
    width: int,
    height: int,
    scan_regions: Iterable[tuple[int, int, int, int]] | None = None,
) -> tuple[tuple[tuple[int, int, int, int], ...], int, int]:
    """Compare declared canvas damage and merge exact changed pixel runs."""
    expected = width * height * 3
    if width <= 0 or height <= 0 or len(previous) != expected or len(current) != expected:
        raise ValueError("RGB frame dimensions do not match the supplied buffers")
    if scan_regions is not None:
        regions = tuple(scan_regions)
        if not regions:
            return (), 0, 0
    else:
        regions = ((0, 0, width, height),)
    prior = memoryview(previous)
    latest = memoryview(current)
    spans_by_row: list[list[tuple[int, int]]] = [[] for _ in range(height)]
    for region in regions:
        if len(region) != 4:
            raise ValueError("scan regions must be x, y, width, height tuples")
        x, y, region_width, region_height = region
        left, top = max(0, x), max(0, y)
        right, bottom = min(width, x + region_width), min(height, y + region_height)
        if left >= right or top >= bottom:
            continue
        for row_index in range(top, bottom):
            spans_by_row[row_index].append((left, right))

    active: dict[tuple[int, int], list[int]] = {}
    completed: list[tuple[int, int, int, int]] = []
    changed_pixels = 0
    compared_pixels = 0
    for y in range(height):
        spans = sorted(spans_by_row[y])
        merged_spans: list[list[int]] = []
        for left, right in spans:
            if merged_spans and left <= merged_spans[-1][1]:
                merged_spans[-1][1] = max(merged_spans[-1][1], right)
            else:
                merged_spans.append([left, right])
        row_start = y * width * 3
        runs: list[tuple[int, int]] = []
        for span_start, span_end in merged_spans:
            compared_pixels += span_end - span_start
            first, last = row_start + span_start * 3, row_start + span_end * 3
            before, after = bytes(prior[first:last]), bytes(latest[first:last])
            if before == after:
                continue
            # A pixel changed when any of its three bytes differ: fold each pixel's XOR into
            # its last byte, then read the changed pixels back as runs.
            difference = int.from_bytes(before, "big") ^ int.from_bytes(after, "big")
            folded = (difference | difference >> 8 | difference >> 16).to_bytes(len(before), "big")
            for match in _CHANGED_RUN.finditer(folded[2::3].translate(_NONZERO_TO_ONE)):
                runs.append((span_start + match.start(), span_start + match.end()))
                changed_pixels += match.end() - match.start()
        current_runs = set(runs)
        for bounds in tuple(active):
            if bounds not in current_runs:
                x1, x2, y1, y2 = active.pop(bounds)
                completed.append((x1, y1, x2 - x1, y2 - y1))
        for x1, x2 in runs:
            bounds = (x1, x2)
            if bounds in active:
                active[bounds][3] = y + 1
            else:
                active[bounds] = [x1, x2, y, y + 1]
    for x1, x2, y1, y2 in active.values():
        completed.append((x1, y1, x2 - x1, y2 - y1))
    return tuple(sorted(completed, key=lambda rect: (rect[1], rect[0]))), changed_pixels, compared_pixels


def flush_bands(
    rectangles: Iterable[tuple[int, int, int, int]],
    *,
    line_length: int,
    pixel_size: int,
    x_offset: int,
    y_offset: int,
    page_size: int,
    limit: int,
) -> list[tuple[tuple[tuple[int, int, int, int], ...], int, int]]:
    """Group rectangles into independent framebuffer page bands, at most `limit` of them.

    fbdev deferred I/O reports the first-to-last dirty page as one whole-width scanline range,
    so rectangles that share or neighbour a page must flush together while distant ones must
    not. When more than `limit` bands remain, the two closest are merged until the count fits,
    trading a few extra scanlines for fewer SPI transactions.
    """
    spans: list[list] = []
    for rect in sorted(rectangles, key=lambda item: item[1]):
        x, y, width, height = rect
        first = ((y + y_offset) * line_length + (x + x_offset) * pixel_size) // page_size
        last = ((y + height - 1 + y_offset) * line_length + (x + x_offset + width) * pixel_size - 1) // page_size
        if spans and first <= spans[-1][2] + 1:
            spans[-1][0].append(rect)
            spans[-1][2] = max(spans[-1][2], last)
            spans[-1][1] = min(spans[-1][1], first)
        else:
            spans.append([[rect], first, last])
    while len(spans) > max(1, limit):
        gaps = [spans[index + 1][1] - spans[index][2] for index in range(len(spans) - 1)]
        index = gaps.index(min(gaps))
        spans[index] = [spans[index][0] + spans[index + 1][0], spans[index][1], max(spans[index][2], spans[index + 1][2])]
        del spans[index + 1]
    return [(tuple(group), first, last) for group, first, last in spans]


def acquire_framebuffer_writer_lock(lock_path: Path = FRAMEBUFFER_LOCK_PATH) -> int:
    """Acquire the process-wide cooperative lock shared by every TFT writer entry point."""
    if not lock_path.parent.is_dir() or lock_path.parent.is_symlink():
        raise RuntimeError(f"TFT renderer lock directory is unavailable: {lock_path.parent}")
    if lock_path == FRAMEBUFFER_LOCK_PATH:
        try:
            service_account = pwd.getpwnam(FRAMEBUFFER_SERVICE_USER)
        except KeyError as error:
            raise RuntimeError(f"TFT renderer service account does not exist: {FRAMEBUFFER_SERVICE_USER}") from error
        expected_uid, expected_gid = service_account.pw_uid, service_account.pw_gid
    else:
        expected_uid, expected_gid = os.geteuid(), os.getegid()
    flags = os.O_RDWR | os.O_CREAT | os.O_CLOEXEC | getattr(os, "O_NOFOLLOW", 0)
    try:
        descriptor = os.open(lock_path, flags, 0o600)
    except OSError as error:
        raise RuntimeError(f"cannot open the TFT renderer lock: {error}") from error
    try:
        info = os.fstat(descriptor)
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_nlink != 1
            or info.st_uid not in {expected_uid, 0}
            or info.st_gid not in {expected_gid, 0}
        ):
            raise RuntimeError("TFT renderer lock is not a private regular file owned by the service account")
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError("another TFT renderer already owns the framebuffer") from error
        if os.geteuid() == 0:
            # A root-run one-shot render must leave a lock the unprivileged
            # systemd service can reopen after the command exits.
            os.fchown(descriptor, expected_uid, expected_gid)
            os.fchmod(descriptor, 0o600)
        info = os.fstat(descriptor)
        if (
            info.st_uid != expected_uid
            or info.st_gid != expected_gid
            or stat.S_IMODE(info.st_mode) != 0o600
        ):
            raise RuntimeError("TFT renderer lock ownership or permissions do not match the service account")
        return descriptor
    except BaseException:
        os.close(descriptor)
        raise


class FramebufferWriter:
    """Keep one fbdev mapping and write only changed pixel rectangles."""

    # The fbdev emulation flushes the bounding page range of everything dirtied since the last
    # flush as whole-width scanlines, so unrelated regions are flushed in separate bands.
    MAX_FLUSH_BANDS = 6

    def __init__(self, framebuffer: Path, *, lock_path: Path = FRAMEBUFFER_LOCK_PATH) -> None:
        self.path = framebuffer
        self.device_id = os.stat(framebuffer).st_rdev
        self.lock_fd = acquire_framebuffer_writer_lock(lock_path)
        self.fd = -1
        try:
            self.fd = os.open(framebuffer, os.O_RDWR | os.O_CLOEXEC)
            self.var = _FbVarInfo()
            self.fixed = _FbFixInfo()
            fcntl.ioctl(self.fd, FBIOGET_VSCREENINFO, self.var, True)
            fcntl.ioctl(self.fd, FBIOGET_FSCREENINFO, self.fixed, True)
            if (self.var.xres, self.var.yres) != (WIDTH, HEIGHT):
                raise RuntimeError(
                    f"unexpected TFT framebuffer mode {self.var.xres}x{self.var.yres}; expected {WIDTH}x{HEIGHT}"
                )
            self.pixel_size = (self.var.bits_per_pixel + 7) // 8
            if self.pixel_size not in (2, 3, 4):
                raise RuntimeError(f"unsupported framebuffer pixel depth: {self.var.bits_per_pixel}")
            validate_framebuffer_pixel_layout(self.var)
            if self.fixed.line_length < (self.var.xoffset + self.var.xres) * self.pixel_size:
                raise RuntimeError("framebuffer line stride is smaller than the visible display width")
            last_byte = (
                (self.var.yoffset + self.var.yres - 1) * self.fixed.line_length
                + (self.var.xoffset + self.var.xres) * self.pixel_size
            )
            if self.fixed.smem_len < last_byte:
                raise RuntimeError("framebuffer memory is smaller than its reported visible mode")
            if self.fixed.smem_len > 64 * 1024 * 1024:
                raise RuntimeError("framebuffer memory exceeds the supported mapping limit")
            self.mapping = mmap.mmap(self.fd, self.fixed.smem_len, access=mmap.ACCESS_WRITE)
            self.previous: bytearray | None = None
            self._closed = False
            self.ensure_unblanked(force=True)
        except BaseException:
            if self.fd >= 0:
                os.close(self.fd)
            os.close(self.lock_fd)
            raise

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self.mapping.close()
        finally:
            try:
                os.close(self.fd)
            finally:
                os.close(self.lock_fd)

    def ensure_unblanked(self, *, force: bool = False) -> bool:
        """Wake a blanked panel; a powered-down CRTC accepts writes but never scans them out.

        Returns True when an unblank request was issued. Failures are logged, never raised,
        so a diagnostic path cannot stop the renderer.
        """
        state = "?"
        try:
            state = Path("/sys/class/graphics", self.path.name, "blank").read_text().strip()
        except OSError:
            pass
        if state == "0" and not force:
            return False
        try:
            fcntl.ioctl(self.fd, FBIOBLANK, FB_BLANK_UNBLANK)
        except OSError as exc:
            LOG.warning("FBIOBLANK unblank failed for %s: %s", self.path, exc)
            return False
        self.previous = None  # force a full redraw after the panel wakes
        if state != "0":
            LOG.warning("TFT %s was blanked (blank=%s); unblanked", self.path.name, state)
        return True

    def __enter__(self) -> FramebufferWriter:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def write(
        self,
        frame: bytes | bytearray | None = None,
        *,
        scan_regions: Iterable[tuple[int, int, int, int]] | None = None,
    ) -> FramebufferWriteResult:
        started = time.monotonic()
        rgb = make_rgb_frame(self.var.xres, self.var.yres) if frame is None else bytearray(frame)
        if len(rgb) != self.var.xres * self.var.yres * 3:
            raise RuntimeError("RGB frame length does not match the visible framebuffer mode")
        if self.previous is None:
            rectangles = ((0, 0, self.var.xres, self.var.yres),)
            changed_pixels = self.var.xres * self.var.yres
            compared_pixels = 0
            full_frame = True
        else:
            rectangles, changed_pixels, compared_pixels = changed_rectangles(
                self.previous, rgb, self.var.xres, self.var.yres, scan_regions
            )
            full_frame = False
        palette: dict[tuple[int, int, int], bytes] = {}
        pixels_written = 0
        touched_pages: set[int] = set()
        page_size = int(os.sysconf("SC_PAGE_SIZE"))
        bands = flush_bands(
            rectangles,
            line_length=self.fixed.line_length,
            pixel_size=self.pixel_size,
            x_offset=self.var.xoffset,
            y_offset=self.var.yoffset,
            page_size=page_size,
            limit=self.MAX_FLUSH_BANDS,
        )
        for band_rectangles, first_page, last_page in bands:
            pixels_written += self._write_rectangles(
                band_rectangles, rgb, palette, touched_pages, page_size
            )
            offset = first_page * page_size
            length = min((last_page + 1) * page_size, self.fixed.smem_len) - offset
            if length > 0:
                self.mapping.flush(offset, length)
        self.previous = rgb
        return FramebufferWriteResult(
            width=self.var.xres,
            height=self.var.yres,
            name=self.fixed.id.decode(errors="replace").rstrip("\0"),
            dirty_rects=rectangles,
            changed_pixels=changed_pixels,
            compared_pixels=compared_pixels,
            pixels_written=pixels_written,
            bytes_written=pixels_written * self.pixel_size,
            unique_pages_touched=len(touched_pages),
            full_frame=full_frame,
            elapsed_ms=round((time.monotonic() - started) * 1000, 3),
            flush_bands=len(bands),
        )

    def _write_rectangles(
        self,
        rectangles: Iterable[tuple[int, int, int, int]],
        rgb: bytearray,
        palette: dict[tuple[int, int, int], bytes],
        touched_pages: set[int],
        page_size: int,
    ) -> int:
        pixels_written = 0
        for x, y, rect_width, rect_height in rectangles:
            pixels_written += rect_width * rect_height
            destination_x = (x + self.var.xoffset) * self.pixel_size
            for row_index in range(y, y + rect_height):
                source = (row_index * self.var.xres + x) * 3
                encoded = bytearray(rect_width * self.pixel_size)
                for pixel_index in range(rect_width):
                    color_start = source + pixel_index * 3
                    color = (rgb[color_start], rgb[color_start + 1], rgb[color_start + 2])
                    packed = palette.get(color)
                    if packed is None:
                        packed = pack_pixel(color, self.var)
                        palette[color] = packed
                    start = pixel_index * self.pixel_size
                    encoded[start : start + self.pixel_size] = packed
                destination = (row_index + self.var.yoffset) * self.fixed.line_length + destination_x
                self.mapping[destination : destination + len(encoded)] = encoded
                if encoded:
                    first_page = destination // page_size
                    last_page = (destination + len(encoded) - 1) // page_size
                    touched_pages.update(range(first_page, last_page + 1))
        return pixels_written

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
    """Write one status frame using the same bounded dirty-region path as live mode."""
    with FramebufferWriter(framebuffer) as writer:
        result = writer.write(frame)
    return result.width, result.height, result.name


def _validate_visible_framebuffer(var: _FbVarInfo, fixed: _FbFixInfo) -> int:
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
    return pixel_size


def _read_visible_framebuffer_rgb(
    mapped: mmap.mmap,
    var: _FbVarInfo,
    fixed: _FbFixInfo,
) -> bytearray:
    """Decode the visible fbdev memory, respecting offsets, stride, and native channels."""
    pixel_size = _validate_visible_framebuffer(var, fixed)
    rgb = bytearray(var.xres * var.yres * 3)
    for y in range(var.yres):
        source_row = (y + var.yoffset) * fixed.line_length + var.xoffset * pixel_size
        output_row = y * var.xres * 3
        for x in range(var.xres):
            start = source_row + x * pixel_size
            red, green, blue = unpack_pixel(mapped[start : start + pixel_size], var)
            target = output_row + x * 3
            rgb[target : target + 3] = bytes((red, green, blue))
    return rgb


def capture_framebuffer_ppm(framebuffer: Path) -> bytes:
    """Read the visible TFT framebuffer into an uncompressed PPM evidence image."""
    fd = os.open(framebuffer, os.O_RDONLY | os.O_CLOEXEC)
    try:
        var = _FbVarInfo()
        fixed = _FbFixInfo()
        fcntl.ioctl(fd, FBIOGET_VSCREENINFO, var, True)
        fcntl.ioctl(fd, FBIOGET_FSCREENINFO, fixed, True)
        _validate_visible_framebuffer(var, fixed)
        with mmap.mmap(fd, fixed.smem_len, access=mmap.ACCESS_READ) as mapped:
            rgb = _read_visible_framebuffer_rgb(mapped, var, fixed)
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
    """Encode an RGB raster as a dependency-free PNG."""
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
    published_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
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
        "source": "renderer-output",
        "rendered_at": published_at,
        "heartbeat_at": published_at,
        "heartbeat_monotonic_ns": time.monotonic_ns(),
    }


def should_publish_display_mirror(
    has_unpublished_changes: bool,
    last_attempt_monotonic: float | None,
    now_monotonic: float,
    *,
    minimum_interval_seconds: float = 0.1,
    heartbeat_seconds: float = 1.0,
) -> bool:
    """Throttle preview writes while bounding liveness staleness."""
    if not isinstance(has_unpublished_changes, bool) or minimum_interval_seconds <= 0 or heartbeat_seconds <= 0:
        raise ValueError("invalid mirror publish state or interval")
    if last_attempt_monotonic is None:
        return True
    elapsed = now_monotonic - last_attempt_monotonic
    if elapsed < 0:
        return False
    return (has_unpublished_changes and elapsed >= minimum_interval_seconds) or elapsed >= heartbeat_seconds


def refresh_display_frame_liveness(
    metadata: dict[str, Any],
    *,
    now: datetime | None = None,
    now_monotonic_ns: int | None = None,
) -> dict[str, Any]:
    """Refresh renderer liveness without rewriting an unchanged PNG."""
    return {
        **metadata,
        "heartbeat_at": (now or datetime.now().astimezone()).isoformat(timespec="milliseconds"),
        "heartbeat_monotonic_ns": (
            time.monotonic_ns() if now_monotonic_ns is None else now_monotonic_ns
        ),
    }


def imu_source_error(stream_status: Any, observer_fresh: bool, attitude_quality: object) -> str | None:
    if stream_status is None:
        return "stream_not_started"
    if not stream_status.connected:
        return stream_status.error or "stream_disconnected"
    if not observer_fresh:
        return "observer_stale"
    if attitude_quality == "stale":
        return "stream_stale"
    return None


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

    def sampled_monotonic(self) -> float | None:
        with self.lock:
            return self.received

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
        imu_stream_url: str = IMU_STREAM_URL,
    ) -> None:
        self.gimbal = JsonPoller(gimbal_url)
        self.fan = JsonPoller(fan_url)
        self.imu_status_path = imu_status_path
        self.host = LocalHostSampler()
        self.imu_stream = ImuSseClient(imu_stream_url)
        self.imu_stream.start()
        configured_pan_sign = os.environ.get("GIMBAL_PAN_DIRECTION_SIGN")
        pan_sign = int(configured_pan_sign) if configured_pan_sign in {"-1", "1"} else None
        pan_direction_verified = os.environ.get("GIMBAL_PAN_DIRECTION_VERIFIED") == "1"
        self.attitude_estimator = RelativeAttitudeEstimator(pan_direction_sign=pan_sign)
        self.pan_direction_verified = pan_direction_verified
        self.pan_rate_tracker = PanRateTracker()
        self._imu_reference_source: str | None = None
        self._last_pan_sample_monotonic: float | None = None
        self._host_sample_monotonic: float | None = None
        self._host_sample: dict[str, Any] = {}
        self.histories = {
            "cpu_percent": HistoryBuffer(120, 180),
            "temperature_c": HistoryBuffer(120, 180),
            "memory_percent": HistoryBuffer(120, 180),
            "load_1m": HistoryBuffer(120, 180),
        }
        self.gimbal.start()
        self.fan.start()

    def close(self) -> None:
        self.gimbal.close()
        self.fan.close()
        if not self.imu_stream.close():
            LOG.warning("IMU SSE reader did not stop before shutdown timeout")

    def collect(self) -> dict[str, Any]:
        now = time.monotonic()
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
        api_sample_monotonic = (
            now - receive_age - service_age
            if isinstance(receive_age, (int, float)) and isinstance(service_age, (int, float))
            else None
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
            pan_axis = next((axis for axis in axes.values() if axis.get("node_id") == 1), None)
            pan_tracker = getattr(self, "pan_rate_tracker", None)
            if pan_tracker is not None and isinstance(pan_axis, dict) and isinstance(api_sample_monotonic, (int, float)):
                last_pan_sample = getattr(self, "_last_pan_sample_monotonic", None)
                if (
                    last_pan_sample is None
                    or api_sample_monotonic - last_pan_sample >= 0.05
                ):
                    pan_tracker.update(
                        pan_axis.get("platform_angle_degrees"), api_sample_monotonic
                    )
                    self._last_pan_sample_monotonic = api_sample_monotonic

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
        imu_error = "unavailable"
        observer_fresh = (
            isinstance(latest, dict)
            and imu_doc.get("state") == "sampling_52hz"
            and isinstance(imu_age, (int, float))
            and imu_age <= SOURCE_MAX_AGE_SECONDS
        )
        metrics = latest.get("metrics", {}) if isinstance(latest, dict) else {}
        system = health if health_fresh else {}
        if not hasattr(self, "_host_sample_monotonic"):
            self._host_sample_monotonic = None
            self._host_sample = {}
        if self._host_sample_monotonic is None or now - self._host_sample_monotonic >= 1.0:
            self._host_sample = self.host.sample()
            self._host_sample_monotonic = now
            history_store = getattr(self, "histories", None)
            if history_store is None:
                self.histories = history_store = {
                    key: HistoryBuffer(120, 180)
                    for key in ("cpu_percent", "temperature_c", "memory_percent", "load_1m")
                }
            for key, history in history_store.items():
                history.append(now, self._host_sample.get(key))
        host = self._host_sample

        stream = getattr(self, "imu_stream", None)
        estimator = getattr(self, "attitude_estimator", None)
        tracker = getattr(self, "pan_rate_tracker", None)
        stream_status = stream.status() if stream is not None else None
        if estimator is not None and stream is not None:
            observer_stream = imu_doc.get("stream") if isinstance(imu_doc.get("stream"), dict) else {}
            baseline_valid = imu_doc.get("baseline_valid") is True and observer_fresh
            reference_source = stream_status.source_id if stream_status else None
            reference_value = imu_doc.get("baseline_gravity_g") if baseline_valid else None
            reference_key = tuple(reference_value) if isinstance(reference_value, list) else None
            reference_changed = reference_key != getattr(self, "_imu_reference_value", None)
            if not baseline_valid:
                if estimator.gravity_reference is not None:
                    estimator.set_reference(None, None)
                self._imu_reference_source = None
                self._imu_reference_value = None
            elif reference_source and (
                reference_source != getattr(self, "_imu_reference_source", None)
                or estimator.gravity_reference is None
                or reference_changed
            ):
                estimator.set_reference(
                    reference_value,
                    None,
                )
                self._imu_reference_source = reference_source
                self._imu_reference_value = reference_key
            configured = estimator.pan_direction_sign in (-1, 1)
            for imu_sample, received in stream.drain():
                gyro_timestamp = imu_sample.get("gyro_monotonic")
                rate, rate_fresh = tracker.current(float(gyro_timestamp)) if (
                    tracker is not None and isinstance(gyro_timestamp, (int, float))
                ) else (None, False)
                estimator.process(
                    imu_sample,
                    received_monotonic=received,
                    pan_rate_dps=rate,
                    pan_direction_verified=(
                        configured and getattr(self, "pan_direction_verified", False) and rate_fresh
                    ),
                )
            attitude = estimator.snapshot(now)
            # A valid observer baseline without a usable gravity vector is a producer
            # contract break, not an ordinary "still calibrating" state.
            attitude_reason = (
                "baseline_gravity_missing"
                if baseline_valid and estimator.gravity_reference is None
                else attitude.reason
            )
            imu_error = imu_source_error(stream_status, observer_fresh, attitude.quality)
            imu_result = {
                "fresh": attitude.quality in {"fresh", "degraded"},
                "observer_fresh": observer_fresh,
                "baseline_valid": baseline_valid,
                "metrics": metrics if imu_fresh else {},
                "classification": latest.get("classification") if observer_fresh and isinstance(latest, dict) else None,
                "attitude": {
                    "roll_degrees": attitude.roll_degrees,
                    "pitch_degrees": attitude.pitch_degrees,
                    "quality": attitude.quality,
                    "reason": attitude_reason,
                    "age_seconds": attitude.age_seconds,
                    "sample_rate_hz": attitude.rate_hz,
                    "sequence": attitude.sequence,
                    "dropped_samples": attitude.dropped_samples,
                    "local_queue_drops": stream_status.dropped_local_samples if stream_status else 0,
                    "received_samples": stream_status.received_samples if stream_status else 0,
                    "queue_depth": stream.samples.qsize(),
                    "stream_connected": stream_status.connected if stream_status else False,
                    "stream_reconnects": stream_status.reconnects if stream_status else 0,
                    "stream_error": stream_status.error if stream_status else "unavailable",
                    "observer_stream_sequence": observer_stream.get("sequence"),
                    "observer_stream_gyro_rate_hz": observer_stream.get("gyro_rate_hz"),
                    "observer_stream_accel_rate_hz": observer_stream.get("accel_rate_hz"),
                    "observer_stream_gyro_gap_estimate": observer_stream.get("gyro_gap_estimate"),
                    "observer_stream_accel_gap_estimate": observer_stream.get("accel_gap_estimate"),
                    "pan_compensated": attitude.pan_compensated,
                    "gyro_bias_applied": False,
                },
            }
        else:
            imu_error = imu_source_error(None, observer_fresh, "unavailable")
            imu_result = {
                "fresh": imu_fresh,
                "observer_fresh": imu_fresh,
                "baseline_valid": bool(imu_doc.get("baseline_valid")) if imu_fresh else False,
                "metrics": metrics if imu_fresh else {},
                "classification": latest.get("classification") if imu_fresh and isinstance(latest, dict) else None,
                "attitude": {
                    "roll_degrees": None,
                    "pitch_degrees": None,
                    "quality": "unavailable",
                    "reason": "stream_not_started",
                },
            }
        history_width = 166
        cached = getattr(self, "_history_output", None)
        if cached is not None and now - cached[0] < HISTORY_BUCKET_REFRESH_SECONDS:
            history_output = cached[1]
        else:
            # The charts redraw once a second; bucketing 4 x 166 points every 100 ms was waste.
            history_output = {
                key: [
                    {"minimum": bucket.minimum, "maximum": bucket.maximum, "gap": bucket.gap}
                    for bucket in history.buckets(history_width, end_monotonic=now)
                ]
                for key, history in getattr(self, "histories", {}).items()
            }
            self._history_output = (now, history_output)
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
            "imu": imu_result,
            "host": host,
            "history": history_output,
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
            "source_errors": {
                "api": api_error,
                "fan": fan_error,
                "imu": imu_error,
            },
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
    package = sys.modules.get("gimbalctl")
    package_path = getattr(package, "__file__", None)
    if not isinstance(package_path, str):
        raise RuntimeError("TFT display package origin is unavailable")
    package_root = Path(package_path).resolve().parent.parent
    package_digest = hashlib.sha256()
    for module_name, artifact_path in DISPLAY_PACKAGE_MODULES:
        module = sys.modules.get(module_name)
        module_path = getattr(module, "__file__", None)
        if not isinstance(module_path, str):
            raise RuntimeError(f"TFT display package module is not loaded: {module_name}")
        resolved_path = Path(module_path).resolve()
        expected_path = (package_root / Path(artifact_path).relative_to("src")).resolve()
        if resolved_path != expected_path:
            raise RuntimeError(f"TFT display package module came from an unexpected path: {module_name}")
        try:
            with resolved_path.open("rb") as source_file:
                module_hash = hashlib.file_digest(source_file, "sha256").hexdigest()
        except OSError as error:
            raise RuntimeError(f"cannot hash TFT display package module: {module_name}") from error
        package_digest.update(f"{artifact_path}={module_hash}\n".encode("ascii"))
    package_hash = package_digest.hexdigest()
    expected_package_hash = os.environ.get("GIMBAL_RELEASE_PACKAGE_SHA256") or None
    if expected_package_hash and (
        not re.fullmatch(r"[0-9a-f]{64}", expected_package_hash)
        or package_hash != expected_package_hash
    ):
        raise RuntimeError(
            "TFT display package hash mismatch: "
            f"expected {expected_package_hash}, loaded package is {package_hash}"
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
        "package_artifact_sha256": package_hash,
        "expected_package_artifact_sha256": expected_package_hash,
        "process_started_at": process_started_at,
    }


def run_monitor(
    interval: float,
    device_hint: str,
    gimbal_url: str,
    fan_url: str,
    imu_status_path: Path,
    display_status_path: Path,
    imu_stream_url: str = IMU_STREAM_URL,
) -> int:
    collector = TelemetryCollector(gimbal_url, fan_url, imu_status_path, imu_stream_url)
    stop_event = threading.Event()
    old_handlers = {}
    for signum in (signal.SIGTERM, signal.SIGINT):
        old_handlers[signum] = signal.signal(signum, lambda *_: stop_event.set())
    last_error = None
    render_count = 0
    full_frame_write_count = 0
    unblank_count = 0
    last_unblank_check = time.monotonic()
    last_mirror_attempt_monotonic: float | None = None
    mirror_has_unpublished_changes = True
    mirror_metadata: dict[str, Any] | None = None
    compositor = DisplayCompositor(attitude_refresh_seconds=interval)
    region_updates = RegionUpdateTracker()
    runtime_release = runtime_release_identity()
    writer: FramebufferWriter | None = None
    try:
        while not stop_event.is_set():
            started = time.monotonic()
            snapshot = collector.collect()
            snapshot["runtime_release"] = runtime_release
            try:
                framebuffer = find_tft_framebuffer(device_hint=device_hint)
                if writer is None or writer.path != framebuffer or writer.device_id != os.stat(framebuffer).st_rdev:
                    if writer is not None:
                        writer.close()
                    writer = FramebufferWriter(framebuffer)
                if time.monotonic() - last_unblank_check >= UNBLANK_CHECK_INTERVAL_S:
                    last_unblank_check = time.monotonic()
                    unblank_count += int(writer.ensure_unblanked())
                composition = compositor.update(snapshot, now_monotonic=time.monotonic())
                rgb_frame = composition.rgb
                framebuffer_write = writer.write(
                    rgb_frame,
                    scan_regions=tuple(
                        (rect.x, rect.y, rect.width, rect.height)
                        for rect in composition.damage
                    ),
                )
                width, height, name = framebuffer_write.width, framebuffer_write.height, framebuffer_write.name
                last_error = None
                render_count += 1
                full_frame_write_count += int(framebuffer_write.full_frame)
                mirror_has_unpublished_changes |= framebuffer_write.changed_pixels > 0
                display = {
                    "state": "rendered",
                    "framebuffer": str(framebuffer),
                    "name": name,
                    "width": width,
                    "height": height,
                    "render_count": render_count,
                    "system_refresh_hz": composition.system_refresh_hz,
                    "attitude_render_hz": composition.attitude_refresh_hz,
                    "control_render_hz": composition.control_refresh_hz,
                    "system_refresh_count": composition.system_refresh_count,
                    "attitude_render_count": composition.attitude_refresh_count,
                    "control_render_count": composition.control_refresh_count,
                    "full_frame_write_count": full_frame_write_count,
                    "unblank_count": unblank_count,
                    "attitude_refresh": composition.attitude_refresh,
                    "control_refresh": composition.control_refresh,
                    "drawn_regions": composition.drawn_regions,
                    "dirty_rect_count": len(framebuffer_write.dirty_rects),
                    "dirty_rects": framebuffer_write.dirty_rects,
                    "changed_pixels": framebuffer_write.changed_pixels,
                    "pixels_compared": framebuffer_write.compared_pixels,
                    "pixels_written": framebuffer_write.pixels_written,
                    "framebuffer_bytes_written": framebuffer_write.bytes_written,
                    "unique_pages_touched": framebuffer_write.unique_pages_touched,
                    "full_frame_write": framebuffer_write.full_frame,
                    "flush_bands": framebuffer_write.flush_bands,
                    "framebuffer_write_ms": framebuffer_write.elapsed_ms,
                    "dirty_pixel_percent": round(100.0 * framebuffer_write.changed_pixels / (width * height), 2),
                    "compared_pixel_percent": round(100.0 * framebuffer_write.compared_pixels / (width * height), 2),
                    "last_rendered_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                }
                display.update(region_updates.record(
                    composition.drawn_regions,
                    wall_time=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                    monotonic_ns=time.monotonic_ns(),
                ))
                mirror_now = time.monotonic()
                if should_publish_display_mirror(
                    mirror_has_unpublished_changes,
                    last_mirror_attempt_monotonic,
                    mirror_now,
                ):
                    last_mirror_attempt_monotonic = mirror_now
                    try:
                        if mirror_has_unpublished_changes:
                            mirror_metadata = write_display_frame(
                                DISPLAY_FRAME_PATH,
                                width,
                                height,
                                rgb_frame,
                                time.monotonic_ns() // 1_000_000,
                            )
                            mirror_has_unpublished_changes = False
                        elif mirror_metadata is not None:
                            mirror_metadata = refresh_display_frame_liveness(mirror_metadata)
                    except (OSError, RuntimeError) as error:
                        display["mirror_error"] = f"{type(error).__name__}: {error}"
                        LOG.warning("could not publish TFT mirror frame: %s", error)
                if mirror_metadata is not None:
                    display["mirror"] = mirror_metadata
                if render_count == 1 or render_count % 60 == 0:
                    LOG.info("TFT frame %d updated (%s, %dx%d)", render_count, name or "DRM fbdev", width, height)
            except (OSError, RuntimeError) as error:
                if writer is not None:
                    writer.close()
                    writer = None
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
        if writer is not None:
            writer.close()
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
    monitor.add_argument("--imu-stream-url", default=IMU_STREAM_URL)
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
        if args.interval < 0.05:
            parser.error("--interval must be at least 0.05 seconds")
        return run_monitor(
            args.interval,
            args.device_hint,
            args.gimbal_url,
            args.fan_url,
            args.imu_status,
            args.display_status,
            args.imu_stream_url,
        )
    try:
        wait_and_render(args.timeout, args.interval, args.device_hint)
    except (OSError, RuntimeError) as error:
        LOG.error("%s", error)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
