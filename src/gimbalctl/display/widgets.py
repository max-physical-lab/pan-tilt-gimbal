"""Small display widgets that consume the shared canvas and typed history."""

from __future__ import annotations

import math

from .canvas import Canvas, Rect
from .history import HistoryBucket


def draw_sparkline(
    canvas: Canvas,
    rect: Rect,
    buckets: tuple[HistoryBucket, ...],
    *,
    minimum: float,
    maximum: float,
    color: tuple[int, int, int],
    missing_color: tuple[int, int, int] = (76, 89, 112),
) -> None:
    """Draw min/max envelopes without joining across any sampled data gap."""
    if rect.width < 2 or rect.height < 2 or not math.isfinite(minimum) or not math.isfinite(maximum):
        return
    if maximum <= minimum:
        raise ValueError("sparkline maximum must be greater than minimum")
    if not buckets:
        return
    canvas.line(rect.x, rect.bottom - 1, rect.right - 1, rect.bottom - 1, missing_color)
    previous: tuple[int, int] | None = None
    for x_offset in range(rect.width):
        index = min(len(buckets) - 1, x_offset * len(buckets) // rect.width)
        bucket = buckets[index]
        if bucket.gap or bucket.minimum is None or bucket.maximum is None:
            previous = None
            continue
        low = min(maximum, max(minimum, bucket.minimum))
        high = min(maximum, max(minimum, bucket.maximum))
        y_low = rect.bottom - 1 - round((low - minimum) * (rect.height - 1) / (maximum - minimum))
        y_high = rect.bottom - 1 - round((high - minimum) * (rect.height - 1) / (maximum - minimum))
        x = rect.x + x_offset
        canvas.line(x, y_low, x, y_high, color)
        middle = (y_low + y_high) // 2
        if previous is not None:
            canvas.line(previous[0], previous[1], x, middle, color)
        previous = (x, middle)


def draw_horizon(
    canvas: Canvas,
    rect: Rect,
    roll_degrees: float | None,
    pitch_degrees: float | None,
    *,
    color: tuple[int, int, int],
    unavailable_color: tuple[int, int, int] = (139, 154, 180),
) -> None:
    """Draw a bounded relative-level indicator, not an absolute heading display."""
    center_x = rect.x + rect.width // 2
    center_y = rect.y + rect.height // 2
    radius = max(2, min(rect.width // 3, rect.height // 2) - 2)
    canvas.circle(center_x, center_y, radius, unavailable_color)
    if roll_degrees is None or pitch_degrees is None or not math.isfinite(roll_degrees + pitch_degrees):
        canvas.text(rect.x + 5, center_y - 3, "CAL --", unavailable_color)
        return
    roll = math.radians(max(-45.0, min(45.0, roll_degrees)))
    pitch = max(-30.0, min(30.0, pitch_degrees))
    half_span = radius - 2
    pitch_shift = round(pitch * (radius - 2) / 30.0)
    dx = round(math.cos(roll) * half_span)
    dy = round(math.sin(roll) * half_span)
    canvas.line(
        center_x - dx,
        center_y + pitch_shift - dy,
        center_x + dx,
        center_y + pitch_shift + dy,
        color,
    )
    canvas.circle(center_x, center_y, 2, color)
