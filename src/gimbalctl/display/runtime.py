"""Rate-limited screen composition and dirty-area diagnostics."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
from datetime import datetime
import math
import re
import time
from typing import Any

from gimbalctl.display.canvas import Canvas, Rect
from gimbalctl.display.layout import DEFAULT_LAYOUT, ScreenLayout
from gimbalctl.display.widgets import (
    BACKGROUND,
    draw_attitude,
    draw_dashboard,
    draw_fan,
    draw_footer,
    draw_header,
    draw_motors,
    draw_system_charts,
)


@dataclass(frozen=True, slots=True)
class CompositionResult:
    rgb: bytearray
    damage: tuple[Rect, ...]
    system_refresh: bool
    attitude_refresh: bool
    control_refresh: bool
    drawn_regions: tuple[str, ...]
    system_refresh_hz: float | None
    attitude_refresh_hz: float | None
    damage_area_pixels: int
    control_refresh_hz: float | None
    system_refresh_count: int
    attitude_refresh_count: int
    control_refresh_count: int


class DisplayCompositor:
    """Retain one canvas and redraw only regions whose visible data changed."""

    def __init__(
        self,
        *,
        layout: ScreenLayout = DEFAULT_LAYOUT,
        system_refresh_seconds: float = 1.0,
        attitude_refresh_seconds: float = 0.1,
    ) -> None:
        if system_refresh_seconds <= 0 or attitude_refresh_seconds <= 0:
            raise ValueError("refresh periods must be positive")
        self.layout = layout
        self.system_refresh_seconds = system_refresh_seconds
        self.attitude_refresh_seconds = attitude_refresh_seconds
        self.canvas = Canvas(layout.width, layout.height, BACKGROUND)
        self.last_system_at: float | None = None
        self.last_attitude_check_at: float | None = None
        self.last_attitude_at: float | None = None
        self.last_control_at: float | None = None
        self.system_refresh_count = 0
        self.attitude_refresh_count = 0
        self.control_refresh_count = 0
        self._signatures: dict[str, object] = {}
        self._rates: dict[str, float | None] = {
            "system": None,
            "attitude": None,
            "control": None,
        }

    def update(
        self,
        snapshot: dict[str, object],
        *,
        now_monotonic: float | None = None,
        force_full: bool = False,
    ) -> CompositionResult:
        now = time.monotonic() if now_monotonic is None else now_monotonic
        if not isinstance(now, (int, float)):
            raise ValueError("monotonic time must be numeric")
        initial = self.last_system_at is None
        system_due = (
            force_full
            or initial
            or now - self.last_system_at >= self.system_refresh_seconds
        )
        attitude_due = (
            initial
            or self.last_attitude_check_at is None
            or now - self.last_attitude_check_at >= self.attitude_refresh_seconds
        )
        previous_system = self.last_system_at
        previous_attitude = self.last_attitude_at
        previous_control = self.last_control_at
        signatures = _region_signatures(snapshot, include_system=system_due)

        if initial or force_full:
            draw_dashboard(self.canvas, snapshot, layout=self.layout, include_attitude=True)
            self.last_system_at = now
            self.last_attitude_check_at = now
            self.last_attitude_at = now
            self.last_control_at = now
            self.system_refresh_count += 1
            self.attitude_refresh_count += 1
            self.control_refresh_count += 1
            self._signatures = _region_signatures(snapshot)
            drawn_regions = ("header", "motors", "attitude", "fan", "system", "footer")
            system_refreshed = True
            attitude_refreshed = True
            control_refreshed = True
        else:
            drawn: list[str] = []
            if system_due:
                draw_system_charts(self.canvas, snapshot, self.layout)
                self.last_system_at = now
                self.system_refresh_count += 1
                self._signatures["system"] = signatures["system"]
                drawn.append("system")

            if attitude_due:
                self.last_attitude_check_at = now
                if signatures["attitude"] != self._signatures.get("attitude"):
                    draw_attitude(self.canvas, snapshot, self.layout, incremental=True)
                    self._signatures["attitude"] = signatures["attitude"]
                    self.last_attitude_at = now
                    self.attitude_refresh_count += 1
                    drawn.append("attitude")

            for name, painter in (
                ("header", draw_header),
                ("motors", draw_motors),
                ("fan", draw_fan),
                ("footer", draw_footer),
            ):
                if signatures[name] == self._signatures.get(name):
                    continue
                painter(self.canvas, snapshot, self.layout)
                self._signatures[name] = signatures[name]
                drawn.append(name)

            drawn_regions = tuple(drawn)
            system_refreshed = system_due
            attitude_refreshed = "attitude" in drawn
            control_refreshed = any(name in drawn for name in ("header", "motors", "fan", "footer"))
            if control_refreshed:
                self.last_control_at = now
                self.control_refresh_count += 1

        if system_refreshed:
            self._rates["system"] = _rate(previous_system, now) or self._rates["system"]
        if attitude_refreshed:
            self._rates["attitude"] = _rate(previous_attitude, now) or self._rates["attitude"]
        if control_refreshed:
            self._rates["control"] = _rate(previous_control, now) or self._rates["control"]

        damage = self.canvas.take_damage()
        return CompositionResult(
            self.canvas.rgb,
            damage,
            system_refreshed,
            attitude_refreshed,
            control_refreshed,
            drawn_regions,
            self._rates["system"],
            self._rates["attitude"],
            sum(rect.area for rect in damage),
            self._rates["control"],
            self.system_refresh_count,
            self.attitude_refresh_count,
            self.control_refresh_count,
        )


def _freeze(value: object) -> object:
    if isinstance(value, dict):
        return tuple((str(key), _freeze(item)) for key, item in sorted(value.items(), key=lambda pair: str(pair[0])))
    if isinstance(value, (tuple, list)):
        return tuple(_freeze(item) for item in value)
    if isinstance(value, float) and not math.isfinite(value):
        return repr(value)
    return value


def _region_signatures(snapshot: dict[str, object], *, include_system: bool = True) -> dict[str, object]:
    axes = snapshot.get("axes") if isinstance(snapshot.get("axes"), dict) else {}
    displayed_axes = {
        node_id: {
            key: axis.get(key)
            for key in ("online", "encoder_cumulative_degrees", "can_enabled")
        }
        for node_id, axis in axes.items()
        if isinstance(axis, dict)
    }
    imu = snapshot.get("imu") if isinstance(snapshot.get("imu"), dict) else {}
    attitude = imu.get("attitude") if isinstance(imu.get("attitude"), dict) else {}
    host = snapshot.get("host") if isinstance(snapshot.get("host"), dict) else {}
    history = snapshot.get("history") if isinstance(snapshot.get("history"), dict) else {}
    return {
        "header": _freeze((str(snapshot.get("clock", "--:--"))[:5], snapshot.get("motor_power"), snapshot.get("can_state"))),
        "motors": _freeze(displayed_axes),
        "attitude": _freeze(tuple(attitude.get(key) for key in ("roll_degrees", "pitch_degrees", "quality", "sample_rate_hz"))),
        "fan": _freeze(tuple(snapshot.get(key) for key in (
            "fan_mode", "fan_driver", "fan_duty_percent", "fan_failsafe", "fan_output_error", "fan_over_target"
        ))),
        # Freezing the chart history is the costliest part and is only read on a system refresh.
        "system": _freeze((
            tuple(host.get(key) for key in ("cpu_percent", "temperature_c", "memory_percent", "load_1m")),
            history,
        )) if include_system else None,
        "footer": _freeze(tuple(snapshot.get(key) for key in (
            "undervoltage", "fan_failsafe", "fan_output_error"
        )) + (attitude.get("quality"),)),
    }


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


def render_attitude_ticks(
    collector: Any,
    compositor: DisplayCompositor,
    writer: Any,
    snapshot: dict[str, Any],
    deadline: float,
    stop_event: Any,
    min_spacing: float,
) -> int:
    """Redraw only the attitude whenever IMU samples arrive until the next full collect.

    Returns how many frames were written. A framebuffer error propagates so the caller can
    drop the writer exactly as it does after a full-collect failure.
    """
    frames = 0
    last_frame = 0.0
    while not stop_event.is_set():
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not collector.wait_for_imu_sample(remaining):
            break
        spare = min_spacing - (time.monotonic() - last_frame)
        if spare > 0:
            stop_event.wait(min(spare, max(0.0, deadline - time.monotonic())))
        refreshed = collector.refresh_attitude(snapshot)
        if refreshed is None:
            break
        composition = compositor.update(refreshed, now_monotonic=time.monotonic())
        writer.write(
            composition.rgb,
            scan_regions=tuple((rect.x, rect.y, rect.width, rect.height) for rect in composition.damage),
        )
        frames += 1
        last_frame = time.monotonic()
    return frames


class RegionUpdateTracker:
    """Keep the last visible update per dashboard region and compute monotonic ages."""

    CONTROL_REGIONS = frozenset({"header", "motors", "fan", "footer"})

    def __init__(self) -> None:
        self._updated: dict[str, tuple[str, int]] = {}

    def record(
        self,
        drawn_regions: tuple[str, ...],
        *,
        wall_time: str,
        monotonic_ns: int,
    ) -> dict[str, dict[str, object]]:
        regions = set(drawn_regions)
        if regions & self.CONTROL_REGIONS:
            self._updated["control"] = wall_time, monotonic_ns
        for name in ("attitude", "system"):
            if name in regions:
                self._updated[name] = wall_time, monotonic_ns
        return {
            "regions_updated_at": {name: value[0] for name, value in self._updated.items()},
            "regions_updated_monotonic_ns": {name: value[1] for name, value in self._updated.items()},
            "region_ages_ms": {
                name: max(0.0, (monotonic_ns - value[1]) / 1_000_000)
                for name, value in self._updated.items()
            },
        }


def _rate(previous: float | None, current: float) -> float | None:
    if previous is None or current <= previous:
        return None
    return 1.0 / (current - previous)


def default_snapshot() -> dict[str, object]:
    """An honest startup frame: unavailable measurements stay unavailable."""
    return {
        "clock": datetime.now().strftime("%H:%M:%S"),
        "motor_power": None,
        "can_state": None,
        "axes": {},
        "fan_mode": None,
        "fan_driver": None,
        "fan_duty_percent": None,
        "fan_failsafe": False,
        "fan_output_error": False,
        "fan_over_target": False,
        "imu": {"attitude": {"quality": "unavailable"}},
        "host": {},
        "history": {},
    }
