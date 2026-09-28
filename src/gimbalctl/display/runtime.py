"""Rate-limited screen composition and dirty-area diagnostics."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import time

from .canvas import Canvas, Rect
from .layout import DEFAULT_LAYOUT, ScreenLayout
from .widgets import (
    BACKGROUND,
    draw_attitude,
    draw_dashboard,
    draw_fan,
    draw_footer,
    draw_header,
    draw_motors,
)


@dataclass(frozen=True, slots=True)
class CompositionResult:
    rgb: bytearray
    damage: tuple[Rect, ...]
    full_refresh: bool
    attitude_refresh: bool
    full_refresh_hz: float | None
    attitude_refresh_hz: float | None
    damage_area_pixels: int
    control_refresh_hz: float | None
    full_refresh_count: int
    attitude_refresh_count: int
    control_refresh_count: int


class DisplayCompositor:
    """Keep a retained canvas, refreshing static and high-rate areas separately."""

    def __init__(
        self,
        *,
        layout: ScreenLayout = DEFAULT_LAYOUT,
        full_refresh_seconds: float = 1.0,
        attitude_refresh_seconds: float = 0.1,
    ) -> None:
        if full_refresh_seconds <= 0 or attitude_refresh_seconds <= 0:
            raise ValueError("refresh periods must be positive")
        self.layout = layout
        self.full_refresh_seconds = full_refresh_seconds
        self.attitude_refresh_seconds = attitude_refresh_seconds
        self.canvas = Canvas(layout.width, layout.height, BACKGROUND)
        self.last_full_at: float | None = None
        self.last_attitude_at: float | None = None
        self.last_control_at: float | None = None
        self.full_refresh_count = 0
        self.attitude_refresh_count = 0
        self.control_refresh_count = 0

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
        full_due = (
            force_full
            or self.last_full_at is None
            or now - self.last_full_at >= self.full_refresh_seconds
        )
        attitude_due = (
            full_due
            or self.last_attitude_at is None
            or now - self.last_attitude_at >= self.attitude_refresh_seconds
        )
        control_due = True
        previous_full = self.last_full_at
        previous_attitude = self.last_attitude_at
        previous_control = self.last_control_at
        if full_due:
            draw_dashboard(self.canvas, snapshot, layout=self.layout, include_attitude=True)
            self.last_full_at = now
            self.last_attitude_at = now
            self.last_control_at = now
            self.full_refresh_count += 1
            self.attitude_refresh_count += 1
            self.control_refresh_count += 1
        elif attitude_due:
            draw_attitude(self.canvas, snapshot, self.layout)
            self.last_attitude_at = now
            self.attitude_refresh_count += 1
        if not full_due and control_due:
            # These values come from independent sources and should not wait
            # for the low-rate whole-screen/chart refresh.
            draw_header(self.canvas, snapshot, self.layout)
            draw_motors(self.canvas, snapshot, self.layout)
            draw_fan(self.canvas, snapshot, self.layout)
            draw_footer(self.canvas, snapshot, self.layout)
            self.last_control_at = now
            self.control_refresh_count += 1
        damage = self.canvas.take_damage()
        return CompositionResult(
            self.canvas.rgb,
            damage,
            full_due,
            attitude_due,
            _rate(previous_full, now) if full_due else None,
            _rate(previous_attitude, now) if attitude_due else None,
            sum(rect.area for rect in damage),
            _rate(previous_control, now) if control_due and not full_due else None,
            self.full_refresh_count,
            self.attitude_refresh_count,
            self.control_refresh_count,
        )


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
